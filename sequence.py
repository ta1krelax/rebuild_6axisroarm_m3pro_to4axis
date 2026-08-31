# -*- coding: utf-8 -*-
"""
指令序列：数据模型 + 执行引擎（不含界面）。

一段"辅助拍摄"的动作被拆成四种指令块，拖成一条链：

    位置 pose    把四个关节摆到指定角度（PC 端插值，按给定角速度走）
    前伸 reach   在当前姿态上跑一趟水平前伸（参数用 reach_method.ReachMethod）
    等待 wait    原地停住等指定时间（保持扭矩，不松）
    循环 loop    回到指定的某一步，再跑指定圈数

界面（sequencer_gui.py）只管画框和连线，**执行顺序和跳转全在这里**，
所以不开界面也能跑：

    import sequence as SQ
    prog = SQ.Program.load("demo.rseq.json")
    run = SQ.SequenceRunner(prog, arm=arm)
    run.start(); run.join()

为什么模型和界面分开：拖拽界面没法自动测，而"循环到底跑几遍""急停时停在
哪一步"这些恰恰是最容易写错、又最不该在真机上试错的部分。分开之后
test_sequence.py 可以拿仿真臂/空跑把它们全测掉。

安全约定（和 horizontal_reach 一致，别改）：
  · 停止 / 急停都是"停下并原地保持扭矩"，**不松扭矩** —— 松了手臂会塌。
  · 关节角一律经 `arm.joints()` 硬钳位再下发。
  · 拆掉的 roll / 夹爪不参与规划，下发时原样抄反馈值。
"""

import json
import math
import os
import threading
import time
from dataclasses import dataclass, field, asdict

import thermocouple as TC
from i18n import t
from reach_method import ReachMethod, run_reach
from horizontal_reach import LOAD_KEY, TORQ_KEY
from roarm_m3 import JOINT_LIMITS_RAD, Joint

DEG = 180.0 / math.pi
RAMP_HZ = 25.0                  # 位置块 PC 端插值的下发频率
ROW_BAND = 40.0                 # 画布上纵向差多少（逻辑单位）之内算"同一行"
# 画布上的两条道（逻辑单位；界面按 DPI / 字号缩放）
MAIN_LANE_X = 80                # 机械臂动作
TRACK_LANE_X = 430              # 温度记录 / 延时摄影
FILE_FORMAT = "roarm.sequence"
FILE_VERSION = 1

KIND_POSE = "pose"
KIND_REACH = "reach"
KIND_WAIT = "wait"
KIND_LOOP = "loop"
# 轨道块：不动机械臂，只是在流程的某一刻开/关记录。像视频剪辑的第二条轨道，
# 画在主链右边，执行顺序仍然按列表来。
KIND_RECORD = "record"          # 温度记录
KIND_SHOT = "shot"              # 延时摄影
KINDS = (KIND_POSE, KIND_REACH, KIND_WAIT, KIND_LOOP, KIND_RECORD, KIND_SHOT)
TRACK_KINDS = (KIND_RECORD, KIND_SHOT)          # 右边那条轨道
MOTION_KINDS = (KIND_POSE, KIND_REACH, KIND_WAIT, KIND_LOOP)

KIND_LABEL = {KIND_POSE: "位置", KIND_REACH: "水平前伸",
              KIND_WAIT: "等待", KIND_LOOP: "循环",
              KIND_RECORD: "温度记录", KIND_SHOT: "延时摄影"}
# 轨道块的动作。语义和面板上的播放器三个键一致。
ACTIONS = ("start", "pause", "stop")
ACTION_LABEL = {"start": "开始", "pause": "暂停", "stop": "终止"}
# 这台机器是 4 轴（roll 和夹爪已经从总线上拆掉，见 AGENTS.md），
# 所以能规划的只有这四个关节。
AXES = ("base", "shoulder", "elbow", "wrist")
AXIS_LABEL = {"base": "底座 base", "shoulder": "肩 shoulder",
              "elbow": "肘 elbow", "wrist": "腕 wrist"}
FB_KEY = {"base": "b", "shoulder": "s", "elbow": "e", "wrist": "t"}

# 等待块的时间单位。存盘存的**永远是秒**（`seconds`），单位只是给人看和编辑的：
# 执行引擎只认秒，换单位不会改变已经排好的流程实际等多久。
TIME_UNITS = {"秒": 1.0, "分钟": 60.0, "小时": 3600.0}
DEFAULT_UNIT = "秒"

# 步骤状态（界面拿它给框描边）
ST_IDLE, ST_RUN, ST_DONE, ST_ERR, ST_SKIP = "idle", "running", "done", "error", "skipped"


def joint_limits_deg():
    return {n: tuple(v * DEG for v in JOINT_LIMITS_RAD[Joint[n.upper()]])
            for n in AXES}


def split_duration(seconds, unit=None):
    """秒 -> (数值, 单位)。没指定单位就挑一个读起来最顺的。"""
    if unit in TIME_UNITS:
        return float(seconds) / TIME_UNITS[unit], unit
    for name in ("小时", "分钟"):
        k = TIME_UNITS[name]
        if seconds >= k and abs(seconds / k - round(seconds / k, 2)) < 1e-9:
            return seconds / k, name
    return float(seconds), DEFAULT_UNIT


def gate_spec(step):
    """取某个块的温度判据设置。没有这一项（比如循环块）就返回一个关着的。"""
    return TC.GateSpec.from_dict(step.params.get("temp_gate"))


def default_params(kind):
    """新块的默认参数。界面右键"编辑参数"改的就是这些键。"""
    if kind == KIND_POSE:
        # 速度 / 等停稳 / 安全都在流程级的 MotionProfile 里，块里只留"去哪儿"
        return {"joints_deg": {a: 0.0 for a in AXES}}
    if kind == KIND_REACH:
        return {"use_start_pose": True,   # 先摆到下面这个姿态再前伸
                "joints_deg": {a: 0.0 for a in AXES},
                # 到了最远点停多久（温度耦合打开时，这是"到温之后"还要保持的时间）
                "seconds": 1.0, "unit": DEFAULT_UNIT,
                "temp_gate": TC.GateSpec().to_dict()}
    if kind == KIND_WAIT:
        # temp_gate 关着的时候就是"死等 seconds"；打开就变成"等到温再算 seconds"
        return {"seconds": 2.0, "unit": DEFAULT_UNIT,
                "temp_gate": TC.GateSpec().to_dict()}
    if kind == KIND_LOOP:
        # loops = 这一段**总共**跑几遍。1 或 0 = 不循环，跑到这儿就往下走；
        # 3 = 那一段（比如一个水平前伸）一共做 3 次。
        # 老文件里的 count 是"回跳次数"，读的时候会换算过来（Step.from_dict）。
        return {"target_id": None, "loops": 2}
    if kind in TRACK_KINDS:
        return {"action": "start"}
    raise KeyError(kind)


# 界面上"编辑参数"要暴露的前伸字段。第四项是 ReachConfig 的字段名，
# 编辑时先按当前 method 展开成有效值显示，保存时只有和预设不同的才写进
# overrides —— 这样换预设时没动过的项会跟着预设走，不会被旧值钉死。
REACH_EDIT_FIELDS = [
    ("运动", [
        ("max_vel", "速度", "mm/s", 1.0, 300.0, 5.0),
        ("max_acc", "加速度", "mm/s²", 5.0, 2000.0, 10.0),
        ("max_jerk", "加加速度", "mm/s³", 10.0, 20000.0, 50.0),
        ("rate_hz", "控制频率", "Hz", 5.0, 50.0, 1.0),
        ("max_travel", "行程上限", "mm", 10.0, 600.0, 10.0),
    ]),
    ("时序", [
        ("dwell_s", "末端停留", "s", 0.0, 300.0, 0.5),
        ("settle_s", "回位稳定", "s", 0.0, 30.0, 0.5),
        ("cycles", "往复次数", "次", 1.0, 999.0, 1.0),
        ("leadin_mm", "起步整定段", "mm", 0.0, 150.0, 5.0),
        ("leadin_vel", "整定速度", "mm/s", 2.0, 100.0, 1.0),
    ]),
    ("闭环", [
        ("kp", "Kp", "", 0.0, 2.0, 0.05),
        ("ki", "Ki", "1/s", 0.0, 8.0, 0.1),
        ("deadband_mm", "死区", "mm", 0.0, 10.0, 0.1),
        ("corr_limit", "修正限幅", "mm", 0.5, 80.0, 0.5),
        ("ema_alpha", "EMA α", "", 0.05, 1.0, 0.05),
        ("corr_freeze_frac", "冻结比例", "", 0.0, 1.0, 0.05),
    ]),
    ("姿态保持", [
        ("pitch_deadband_deg", "俯仰死区", "°", 0.0, 3.0, 0.03),
        ("pitch_kp", "俯仰 kp", "", 0.0, 2.0, 0.05),
        ("pitch_ki", "俯仰 ki", "", 0.0, 10.0, 0.2),
        ("pitch_corr_limit_deg", "俯仰限幅", "°", 0.1, 30.0, 0.5),
        ("pitch_ff_deg_per_100mm", "俯仰前馈", "°/100mm", -5.0, 5.0, 0.05),
    ]),
    ("安全", [
        ("z_tol", "直线度公差", "mm", 0.2, 30.0, 0.2),
        ("z_hard", "硬保护", "mm", 3.0, 80.0, 1.0),
        ("load_limit", "碰撞负载阈值", "", 50.0, 2000.0, 25.0),
        ("collide_ticks", "连续新帧数", "帧", 1.0, 20.0, 1.0),
        ("tool_along", "工具偏置 沿轴", "mm", -600.0, 600.0, 5.0),
        ("tool_perp", "工具偏置 垂直", "mm", -600.0, 600.0, 5.0),
    ]),
]
REACH_INT_FIELDS = {"cycles", "load_limit", "collide_ticks"}


# ------------------------------------------------------------------ 数据模型

@dataclass
class MotionProfile:
    """整段流程共用的一套运动参数（面板上的「运动调整」菜单）。

    以前每个前伸块自己存一份方法，实际用起来是同一套数 —— 一处改完得挨个块
    再改一遍，还容易漏。现在上提到流程级：**前伸的算法、速度、闭环、安全设置
    一套，位置块的移动也用同一套**（速度、等停稳、负载保护）。

    块里只剩"去哪儿""停多久"这种每一步真的不一样的东西。
    """

    method: dict = field(default_factory=lambda: ReachMethod().to_dict())
    joint_speed_deg_s: float = 20.0     # 位置块的关节角速度
    joint_settle_s: float = 0.5         # 到位后再停多久
    wait_settle: bool = True            # 轮询反馈等停稳
    settle_timeout_s: float = 20.0
    # 位置块也做负载保护：阈值和前伸共用（method 里的 load_limit / collide_ticks）。
    # 用户明确要"安全设置也应用到位置变化上"。
    guard_load: bool = True

    def reach_method(self):
        return ReachMethod.from_dict(self.method)

    def config(self):
        return self.reach_method().config()

    def to_dict(self):
        d = asdict(self)
        d["method"] = dict(self.method)
        return d

    @classmethod
    def from_dict(cls, d):
        if isinstance(d, cls):
            return cls(**asdict(d))
        d = dict(d or {})
        valid = set(cls.__dataclass_fields__)
        out = cls(**{k: v for k, v in d.items() if k in valid})
        out.method = dict(out.method or {})
        return out

    def summary(self):
        m = self.reach_method()
        c = m.config()
        return [f"前伸 {m.preset.upper()}  {c.max_vel:.0f}mm/s  "
                f"终点 {'几何×%.0f%%' % (m.stroke_frac * 100) if m.auto_stroke else '%.0fmm' % c.stroke_mm}",
                f"位置 {self.joint_speed_deg_s:.0f}°/s  "
                f"{'等停稳' if self.wait_settle else '不等停稳'}  "
                f"再停 {self.joint_settle_s:.1f}s",
                f"安全 关节行程 {c.joint_limit_frac * 100:.0f}%  "
                f"直线度 ±{c.z_tol:.1f}mm  硬保护 {c.z_hard:.0f}mm  "
                f"负载阈值 {c.load_limit}"
                + ("（位置移动也保护）" if self.guard_load else "（位置移动不保护）")]



@dataclass
class Step:
    """一个指令块。`x/y` 只是画布位置，执行时不看。"""

    id: int
    kind: str
    params: dict = field(default_factory=dict)
    x: float = 60.0
    y: float = 40.0
    note: str = ""

    @classmethod
    def make(cls, sid, kind, x=60.0, y=40.0):
        return cls(id=sid, kind=kind, params=default_params(kind), x=x, y=y)

    @property
    def label(self):
        return KIND_LABEL.get(self.kind, self.kind)

    def method(self):
        """前伸块的 ReachMethod。"""
        return ReachMethod.from_dict(self.params.get("method"))

    def to_dict(self):
        return {"id": self.id, "kind": self.kind, "params": self.params,
                "x": self.x, "y": self.y, "note": self.note}

    @classmethod
    def from_dict(cls, d):
        kind = d["kind"]
        params = default_params(kind)
        got = dict(d.get("params") or {})
        # 老文件缺字段时用默认值补齐，多出来的键丢掉（换版本不至于读不开）
        for k in list(params):
            if k in got:
                if isinstance(params[k], dict) and isinstance(got[k], dict):
                    params[k] = {**params[k], **got[k]}
                else:
                    params[k] = got[k]
        if kind == KIND_LOOP and "loops" not in got and "count" in got:
            # 老文件里 count 是"回跳次数"（那段跑 count+1 遍），现在存的是总遍数
            params["loops"] = int(got["count"]) + 1
        if kind == KIND_REACH and "seconds" not in got and got.get("method"):
            # 老文件里停留时间藏在每个块自己的 method 里，搬到块的"等待时间"上
            params["seconds"] = float(
                ReachMethod.from_dict(got["method"]).config().dwell_s)
        return cls(id=int(d["id"]), kind=kind, params=params,
                   x=float(d.get("x", 60.0)), y=float(d.get("y", 40.0)),
                   note=str(d.get("note", "")))

    def dwell_s(self):
        """前伸块/等待块的那段时间，秒。"""
        return float(self.params.get("seconds", 0.0))

    def action(self):
        a = self.params.get("action", "start")
        return a if a in ACTIONS else "start"


class Program:
    """一串按顺序执行的指令块。列表顺序 = 执行顺序 = 界面上箭头的走向。"""

    def __init__(self, steps=None, name="未命名流程", motion=None):
        self.steps = list(steps or [])
        self.name = name
        # 整段共用的一套运动参数（面板上的「运动调整」）
        self.motion = MotionProfile.from_dict(motion)
        self.path = None
        self._next_id = 1 + max((s.id for s in self.steps), default=0)

    # ---- 增删改查 ----

    def new_id(self):
        sid = self._next_id
        self._next_id += 1
        return sid

    def add(self, kind, x=60.0, y=40.0, index=None):
        st = Step.make(self.new_id(), kind, x, y)
        if index is None:
            self.steps.append(st)
        else:
            self.steps.insert(index, st)
        return st

    def remove(self, sid):
        st = self.by_id(sid)
        if st is None:
            return False
        self.steps.remove(st)
        # 指着被删掉那一步的循环块会变成悬空，清掉目标而不是留个坏引用
        for other in self.steps:
            if other.kind == KIND_LOOP and other.params.get("target_id") == sid:
                other.params["target_id"] = None
        return True

    def duplicate(self, sid, dx=24.0, dy=24.0):
        st = self.by_id(sid)
        if st is None:
            return None
        new = Step.from_dict({**st.to_dict(), "id": self.new_id(),
                              "x": st.x + dx, "y": st.y + dy})
        self.steps.insert(self.index_of(sid) + 1, new)
        return new

    def by_id(self, sid):
        return next((s for s in self.steps if s.id == sid), None)

    def index_of(self, sid):
        return next((i for i, s in enumerate(self.steps) if s.id == sid), -1)

    def move(self, sid, delta):
        """在执行顺序里上移/下移一位。"""
        i = self.index_of(sid)
        j = i + delta
        if i < 0 or not (0 <= j < len(self.steps)):
            return False
        self.steps[i], self.steps[j] = self.steps[j], self.steps[i]
        return True

    @staticmethod
    def _pos_key(step):
        """画布位置换成"排在谁前面"的比较键：先上后下，同一行再从左到右。

        "同一行"按 `ROW_BAND` 分带，否则手拖出来的一两像素高低差就会让顺序乱跳。
        """
        return (round(step.y / ROW_BAND), step.x)

    def reorder_by_position(self):
        """整段按画布位置重排执行顺序。"""
        self.steps.sort(key=self._pos_key)

    def reinsert_by_position(self, sid):
        """把**一个**块按它现在的落点插进执行顺序里，其余块的相对顺序不动。

        这是"框框摆在哪儿 = 程序什么时候跑它"这条直觉：把一个块拖到另外两个块
        中间，它就变成中间那一步，后面的步骤编号自动顺延。
        整段重排（`reorder_by_position`）会把手工调过的顺序全冲掉，所以拖动
        用的是这个 —— 只动被拖的那一个。

        返回新的下标；顺序没变则返回 -1。
        """
        st = self.by_id(sid)
        if st is None:
            return -1
        old = self.index_of(sid)
        rest = [s for s in self.steps if s.id != sid]
        key = self._pos_key(st)
        # 落点严格在前面的才算"排在它前面"；并列时被拖的那个排后面
        idx = sum(1 for s in rest if self._pos_key(s) < key)
        self.steps = rest[:idx] + [st] + rest[idx:]
        return -1 if idx == old else idx

    # ---- 校验 ----

    def validate(self):
        """返回 (错误, 提醒)。错误会拦住运行，提醒只显示。"""
        errs, warns = [], []
        if not self.steps:
            errs.append("流程是空的")
        for i, s in enumerate(self.steps, 1):
            if s.kind == KIND_LOOP:
                tid = s.params.get("target_id")
                if tid is None:
                    errs.append(f"第 {i} 步（循环）还没有选回跳目标")
                    continue
                j = self.index_of(tid)
                if j < 0:
                    errs.append(f"第 {i} 步（循环）指向的步骤已经不存在了")
                elif j > i - 1:
                    warns.append(f"第 {i} 步（循环）指向后面的第 {j + 1} 步，"
                                 f"跳过去会跳过中间的步骤")
                if int(s.params.get("loops", 1)) < 0:
                    errs.append(f"第 {i} 步（循环）的循环次数不能是负数")
            if s.kind in (KIND_WAIT, KIND_REACH) and s.dwell_s() < 0:
                errs.append(f"第 {i} 步的时间不能是负数")
            if s.kind in TRACK_KINDS and s.params.get("action") not in ACTIONS:
                errs.append(f"第 {i} 步（{s.label}）的动作不认识："
                            f"{s.params.get('action')!r}")
            g = gate_spec(s)
            if g.enabled:
                if not TC.valid_temp(g.target_c):
                    errs.append(f"第 {i} 步的目标温度 {g.target_c} 超出 K 型热电偶"
                                f"量程（{TC.T_MIN:.0f}~{TC.T_MAX:.0f}℃）")
                if g.tol_c() <= 0:
                    errs.append(f"第 {i} 步的温度容差必须大于 0")
                elif g.tol_c() < TC.SENSOR_STEP:
                    # 传感器一步就是 0.25℃，容差比它还小的话判据永远进不去
                    errs.append(f"第 {i} 步的温度容差 ±{g.tol_c():.2f}℃ 比传感器"
                                f"分辨率 {TC.SENSOR_STEP}℃ 还小，判据可能永远不成立")
                if g.timeout_s <= 0:
                    warns.append(f"第 {i} 步没设到温超时，温度上不去就会一直等下去"
                                 f"（可以按停止）")
        return errs, warns

    def needs_temp(self):
        """有没有步骤要用温度判据 / 温度记录。界面拿它决定开跑前拦不拦。"""
        return [i for i, s in enumerate(self.steps, 1)
                if gate_spec(s).enabled or s.kind == KIND_RECORD]

    def needs_camera(self):
        """有没有"延时摄影"块。"""
        return [i for i, s in enumerate(self.steps, 1) if s.kind == KIND_SHOT]

    # ---- 摘要（界面写在框下面的那几行）----

    def summary(self, step):
        """块里显示的全部文字（左列 + 右列），导出流程说明也用它。"""
        left, right = self.summary_columns(step)
        return left + right

    def summary_columns(self, step):
        """(左列, 右列)。左边是"在哪儿 / 干什么"，右边是"多久"。

        用户要的就是这个：所有块左边只显示起始位置，时间另起一列。
        运动参数（速度、闭环、安全）不在块里显示了 —— 它们是流程级的，
        写在「运动调整」菜单里，每个块都抄一遍只会挤满屏幕。
        """
        p = step.params
        if step.kind == KIND_POSE:
            key = "等停稳  再停 {s}s" if self.motion.wait_settle \
                else "不等停稳  再停 {s}s"
            return (self._joints_lines(p),
                    [t(key).format(s=f"{self.motion.joint_settle_s:.1f}")])
        if step.kind == KIND_REACH:
            left = (self._joints_lines(p) if p.get("use_start_pose")
                    else [t("从当前位置开始")])
            return left, self._time_lines(step, verb="到位停留")
        if step.kind == KIND_WAIT:
            return [t("原地不动（保持扭矩）")], self._time_lines(step, verb="停")
        if step.kind == KIND_LOOP:
            tid = p.get("target_id")
            j = self.index_of(tid) if tid is not None else -1
            where = (t("回到 第 {i} 步").format(i=j + 1) if j >= 0
                     else t("回到 （未指定）"))
            k = int(p.get("loops", 1))
            key = "循环 {n} 次" if k > 1 else "循环 {n} 次（不回跳，直接往下）"
            return [where], [t(key).format(n=k)]
        if step.kind in TRACK_KINDS:
            # 只写"干什么"。参数在菜单里，块上不再重复提示（用户要求）。
            what = "温度记录" if step.kind == KIND_RECORD else "延时摄影"
            return [t(ACTION_LABEL[step.action()] + what)], []
        return [], []

    @staticmethod
    def _joints_lines(p):
        """关节角分两行写：四个角挤一行会顶到右边那列的时间上。"""
        js = p.get("joints_deg", {})
        cell = [f"{a[:2]}{float(js.get(a, 0.0)):+.1f}°" for a in AXES]
        return ["  ".join(cell[:2]), "  ".join(cell[2:])]

    @staticmethod
    def _time_lines(step, verb="停"):
        sec = step.dwell_s()
        val, unit = split_duration(sec, step.params.get("unit"))
        g = gate_spec(step)
        if g.enabled:
            lo, hi = g.band()
            return [t("到温后" + verb + " {v} {u}").format(v=f"{val:g}", u=t(unit)),
                    g.short(),
                    t("判据带 {lo}~{hi}℃").format(lo=f"{lo:g}", hi=f"{hi:g}")]
        out = [t(verb + " {v} {u}").format(v=f"{val:g}", u=t(unit))]
        if unit != DEFAULT_UNIT:
            # 换算一眼可见，免得记错量级
            out.append(t("= {s} 秒").format(s=f"{sec:g}"))
        return out

    # ---- 存取 ----

    def to_dict(self):
        return {"format": FILE_FORMAT, "version": FILE_VERSION, "name": self.name,
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "motion": self.motion.to_dict(),
                "steps": [s.to_dict() for s in self.steps]}

    @classmethod
    def from_dict(cls, d):
        if d.get("format") not in (None, FILE_FORMAT):
            raise ValueError(f"这不是流程文件（format={d.get('format')!r}）")
        raw = d.get("steps", [])
        motion = d.get("motion")
        if motion is None:
            # 老文件：运动参数存在每个前伸块里。把第一个块的搬上来当流程级的，
            # 剩下的丢掉 —— 本来大家用的就是同一套。
            for r in raw:
                if r.get("kind") == KIND_REACH and (r.get("params") or {}).get("method"):
                    motion = {"method": r["params"]["method"]}
                    break
        return cls([Step.from_dict(x) for x in raw],
                   name=d.get("name", "未命名流程"), motion=motion)

    def save(self, path):
        with open(path, "w", encoding="utf-8") as fp:
            json.dump(self.to_dict(), fp, ensure_ascii=False, indent=1)
        self.path = path
        return path

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as fp:
            prog = cls.from_dict(json.load(fp))
        prog.path = path
        if not prog.name or prog.name == "未命名流程":
            prog.name = os.path.splitext(os.path.basename(path))[0]
        return prog

    def to_text(self):
        """导出成人能读的流程说明（存档 / 贴进实验记录用）。"""
        lines = [f"# {self.name}",
                 f"# 导出于 {time.strftime('%Y-%m-%d %H:%M:%S')}", ""]
        for i, s in enumerate(self.steps, 1):
            lines.append(f"{i:2d}. {s.label}" + (f"   « {s.note}" if s.note else ""))
            lines += ["      " + t for t in self.summary(s)]
        return "\n".join(lines)


# ------------------------------------------------------------------ 执行引擎

class SequenceRunner:
    """在后台线程里按顺序执行一段流程。

    回调都从工作线程调用，界面侧请自己转回主线程（sequencer_gui 用队列转）。

      on_event(msg, level)          一行日志
      on_step(step_id, state, info) 某一步的状态变了（界面拿它高亮）
      on_done(result)               整段跑完

    `dry_run=True` 时不碰机械臂，只走一遍控制流（时间按 `time_scale` 缩放）。
    界面上的"空跑"和自动测试都靠它。
    """

    MAX_STEPS = 100000          # 死循环兜底：真跑不到这个数

    def __init__(self, program, arm=None, model=None, on_event=None, on_step=None,
                 on_done=None, dry_run=False, time_scale=1.0, temp_source=None,
                 track_ctl=None):
        self.program = program
        self.arm = arm
        self.model = model
        # 温度源：一个 () -> (温度℃, 数据年龄秒) 的可调用对象（热电偶的 read）。
        # 只有用了温度判据的块才需要它；没有就在开跑前拦下来，不许盲等。
        self.temp_source = temp_source
        # 轨道块的执行器：track_ctl(kind, action) -> 一行说明。
        # 引擎不认识"温度记录器"和"摄像头"，只管在对的时刻喊一声，
        # 具体谁去开关由界面接（这样引擎照样能离线测）。
        self.track_ctl = track_ctl
        self.dry_run = dry_run or arm is None
        self.time_scale = float(time_scale)
        self.on_event = on_event or (lambda m, lv="info": None)
        self.on_step = on_step or (lambda sid, state, info=None: None)
        self.on_done = on_done or (lambda r: None)

        self._stop = threading.Event()      # 平稳停止（跑完当前动作就收工）
        self._abort = threading.Event()     # 急停（当场停住并保持）
        self._pause = threading.Event()
        self._thread = None
        self.current_id = None
        self.executed = 0
        self.errors = []
        self.results = []                   # 每个前伸块的 ReachResult
        self.finished_reason = ""

    # ---- 对外 ----

    def start(self):
        if self.is_running():
            return False
        errs, _ = self.program.validate()
        if errs:
            for e in errs:
                self.on_event(e, "error")
            self.errors = list(errs)
            self.finished_reason = "校验没过"
            self.on_done(self.report())
            return False
        self._stop.clear()
        self._abort.clear()
        self._pause.clear()
        self.executed = 0
        self.errors = []
        self.results = []
        self.finished_reason = ""
        self._thread = threading.Thread(target=self._run, name="sequence", daemon=True)
        self._thread.start()
        return True

    def request_stop(self):
        """跑完当前这一步就停（前伸块会走它自己的"平滑刹停->返回"）。"""
        self._stop.set()
        self._pause.clear()

    def abort(self):
        """急停：当场停住并原地保持扭矩（不松扭矩，松了手臂会塌）。"""
        self._abort.set()
        self._stop.set()
        self._pause.clear()

    def pause(self):
        self._pause.set()

    def resume(self):
        self._pause.clear()

    @property
    def paused(self):
        return self._pause.is_set()

    def is_running(self):
        return self._thread is not None and self._thread.is_alive()

    def join(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)

    def report(self):
        return {"executed": self.executed, "errors": list(self.errors),
                "reason": self.finished_reason,
                "reaches": [r for r in self.results]}

    # ---- 内部 ----

    def _sleep(self, seconds):
        """可被停止打断的睡眠。dry_run 时按 time_scale 压缩。"""
        seconds = float(seconds) * (self.time_scale if self.dry_run else 1.0)
        end = time.time() + max(0.0, seconds)
        while time.time() < end:
            if self._abort.is_set() or self._stop.is_set():
                return False
            time.sleep(min(0.05, max(0.0, end - time.time())))
        return True

    def _wait_if_paused(self):
        while self._pause.is_set() and not self._abort.is_set() and not self._stop.is_set():
            time.sleep(0.05)

    def _feedback(self):
        if self.dry_run:
            return {}
        return self.arm.feedback(timeout=3.0)

    def _run(self):
        prog = self.program
        counters = {}                   # {循环块 id: 还要回跳几次}
        pc = 0
        try:
            while pc < len(prog.steps):
                if self._abort.is_set():
                    self.finished_reason = "急停"
                    break
                if self._stop.is_set():
                    self.finished_reason = "已停止"
                    break
                self._wait_if_paused()
                if self._abort.is_set() or self._stop.is_set():
                    self.finished_reason = "急停" if self._abort.is_set() else "已停止"
                    break

                step = prog.steps[pc]
                self.executed += 1
                if self.executed > self.MAX_STEPS:
                    self.finished_reason = f"执行步数超过 {self.MAX_STEPS}，怀疑死循环"
                    self.errors.append(self.finished_reason)
                    break
                self.current_id = step.id
                self.on_step(step.id, ST_RUN)

                try:
                    jump = self._exec(step, counters, pc)
                except Exception as exc:                # noqa: BLE001 —— 一步炸掉不该带走整段
                    self.on_step(step.id, ST_ERR, {"msg": str(exc)})
                    self.on_event(f"第 {pc + 1} 步（{step.label}）出错：{exc}", "error")
                    self.errors.append(f"第 {pc + 1} 步：{exc}")
                    self.finished_reason = "出错中止"
                    break
                self.on_step(step.id, ST_DONE)
                pc = pc + 1 if jump is None else jump
            else:
                self.finished_reason = self.finished_reason or "正常结束"
        finally:
            self.current_id = None
            if self._abort.is_set():
                self._hold_in_place()
            self.on_event(f"流程结束：{self.finished_reason}"
                          f"（执行 {self.executed} 步）",
                          "error" if self.errors else "info")
            self.on_done(self.report())

    def _hold_in_place(self):
        """急停动作：停掉连续运动，然后按实测关节角原地钉住。**不松扭矩。**"""
        if self.dry_run or self.arm is None:
            return
        try:
            for m in (0, 1):
                for axis in range(1, 7):
                    self.arm.send({"T": 123, "m": m, "axis": axis, "cmd": 0, "spd": 0})
            fb = self.arm.latest(1051)
            if fb:
                self.arm.send({"T": 102,
                               "base": round(float(fb.get("b", 0.0)), 5),
                               "shoulder": round(float(fb.get("s", 0.0)), 5),
                               "elbow": round(float(fb.get("e", 1.57)), 5),
                               "wrist": round(float(fb.get("t", 0.0)), 5),
                               "roll": round(float(fb.get("r", 0.0)), 4),
                               "hand": round(float(fb.get("g", 3.14)), 4),
                               "spd": 0, "acc": 0})
        except Exception as exc:                        # noqa: BLE001
            self.on_event(f"急停指令发送失败: {exc}", "error")

    def _exec(self, step, counters, pc):
        """执行一步。返回 None = 顺序执行下一步，返回 int = 跳到那个下标。"""
        if step.kind == KIND_WAIT:
            sec = float(step.params.get("seconds", 0.0))
            if gate_spec(step).enabled:
                self._wait_temp(step, pc, sec)
                return None
            self.on_event(f"第 {pc + 1} 步 等待 {TC.hms(sec)}", "info")
            self._sleep(sec)
            return None

        if step.kind in TRACK_KINDS:
            self._do_track(step, pc)
            return None

        if step.kind == KIND_LOOP:
            tid = step.params.get("target_id")
            j = self.program.index_of(tid)
            if j < 0:
                raise RuntimeError("循环目标不存在")
            left = counters.get(step.id)
            if left is None:
                # loops 是"这段总共跑几遍"，所以回跳次数是 loops-1；
                # loops<=1 就是不循环，跑到这儿直接往下走
                left = max(0, int(step.params.get("loops", 1)) - 1)
            if left > 0:
                counters[step.id] = left - 1
                self.on_event(f"第 {pc + 1} 步 循环 -> 回到第 {j + 1} 步"
                              f"（还剩 {left - 1} 遍）", "info")
                self.on_step(step.id, ST_DONE, {"left": left - 1})
                return j
            counters.pop(step.id, None)     # 复位，外层循环再进来时能重新计数
            self.on_event(f"第 {pc + 1} 步 循环次数已用完，继续往下", "info")
            return None

        if step.kind == KIND_POSE:
            self._goto_pose(step.params.get("joints_deg", {}),
                            tag=f"第 {pc + 1} 步 位置")
            return None

        if step.kind == KIND_REACH:
            self._do_reach(step, pc)
            return None

        raise RuntimeError(f"不认识的指令块 {step.kind!r}")

    # ---- 具体动作 ----

    # ---- 轨道块（温度记录 / 延时摄影）----

    def _do_track(self, step, pc):
        """开关记录。不动机械臂，所以空跑时也照样喊 —— 空跑本来就是拿来
        验证"记录有没有在该开的时候开"的。"""
        act = step.action()
        tag = f"第 {pc + 1} 步 {step.label} {ACTION_LABEL[act]}"
        if self.track_ctl is None:
            self.on_event(f"{tag}（没有接记录器，跳过）", "warn")
            return
        try:
            note = self.track_ctl(step.kind, act)
        except Exception as exc:                        # noqa: BLE001
            raise RuntimeError(f"{step.label}{ACTION_LABEL[act]}失败：{exc}") from exc
        self.on_event(tag + (f"：{note}" if note else ""), "info")

    # ---- 温度判据 ----

    def _make_gate(self, step, hold_s, tag):
        """建一个温度判据，顺便把"没有温度源"这种情况在开跑前挡掉。"""
        spec = gate_spec(step)
        if self.temp_source is None:
            raise RuntimeError("这一步要用温度判据，但没有连热电偶")
        self.on_event(f"{tag}：{spec.describe()}，到温后保持 {TC.hms(hold_s)}"
                      + ("，沿趋势过冲不打断计时" if spec.allow_overshoot else ""),
                      "info")
        return TC.TempGate(spec, hold_s)

    def _pump_gate(self, gate, step, tag, state):
        """喂一次温度并把状态推给界面。返回 (是否结束, 是否失败)。

        `state` 是个 dict，用来记上一次推送/打印的时刻，免得刷屏。
        """
        temp, age = self.temp_source()
        gate.update(temp, age)
        now = time.time()
        text = gate.status()
        if text != state.get("text") or now - state.get("push", 0.0) > 1.0:
            state["text"], state["push"] = text, now
            # 快照给界面把判据带画到温度曲线上（"到没到"一眼能看出来）
            self.on_step(step.id, ST_RUN, {"phase": text, "gate": gate.snapshot()})
        # 日志里不要一秒一条：状态变了才写，否则每 5 分钟写一条进度
        if gate.state != state.get("st") or now - state.get("log", 0.0) > 300.0:
            state["st"], state["log"] = gate.state, now
            self.on_event(f"  {tag} {text}", "info")
        return gate.done, gate.failed

    def _wait_temp(self, step, pc, hold_s):
        """等待块的温度耦合版：等到温再开始计时。"""
        tag = f"第 {pc + 1} 步 等待（温度耦合）"
        if self.dry_run:
            self.on_event(f"{tag}（空跑跳过温度判据）", "info")
            self._sleep(min(hold_s, 2.0))
            return
        gate = self._make_gate(step, hold_s, tag)
        state = {}
        while True:
            if self._abort.is_set() or self._stop.is_set():
                self.on_event(f"{tag} 被中止，已计 {TC.hms(gate.held_s)}", "warn")
                return
            self._wait_if_paused()
            done, failed = self._pump_gate(gate, step, tag, state)
            if failed:
                raise RuntimeError(gate.reason)
            if done:
                self.on_event(f"{tag} 完成（共计 {TC.hms(gate.held_s)}）", "ok")
                return
            time.sleep(0.2)

    def _goto_pose(self, joints_deg, tag="位置"):
        """把四个关节插值着摆到目标角度。速度和安全都用流程级的运动参数。

        为什么 PC 端插值而不是把 spd 交给固件：固件的 spd=0 是"全速冲"，
        而这条流程是在人和相机旁边跑的，速度必须是可预期的。插值下发还能
        随时被停止事件打断，停下来就是停在中途那一帧，不会继续冲。

        **移动过程中也做负载保护**（用户要求"安全设置也用到位置变化上"）：
        判据和前伸那边一致 —— 只信 torswitch=1 的关节、跳过 base（这台机器
        base 的负载字段恒为 0），连续 N 个新反馈帧超阈值就停下并原地保持。
        """
        mo = self.program.motion
        target = {a: math.radians(float(joints_deg.get(a, 0.0))) for a in AXES}
        speed = max(1.0, float(mo.joint_speed_deg_s)) / DEG          # rad/s
        if self.dry_run:
            span = max(abs(target[a]) for a in AXES)                 # 起点当 0 估时间
            self.on_event(f"{tag} -> " + "  ".join(
                f"{a[:2]}{target[a] * DEG:+.1f}°" for a in AXES), "info")
            self._sleep(span / speed + mo.joint_settle_s)
            return

        fb = self._feedback()
        start = {a: float(fb.get(FB_KEY[a], 0.0)) for a in AXES}
        # 拆掉的 roll / 夹爪不参与规划，但 T:102 的报文里要带，原样抄反馈值
        roll, hand = float(fb.get("r", 0.0)), float(fb.get("g", 3.14))
        delta = max(abs(target[a] - start[a]) for a in AXES)
        cfg = mo.config()
        self.on_event(f"{tag} -> " + "  ".join(
            f"{a[:2]}{target[a] * DEG:+.1f}°" for a in AXES)
            + f"   最大转角 {delta * DEG:.1f}°  @{speed * DEG:.0f}°/s"
            + (f"  负载保护 {cfg.load_limit}" if mo.guard_load else ""), "info")
        n = max(1, int(math.ceil(delta / max(speed / RAMP_HZ, 1e-6))))
        n = min(n, 6000)
        dt = 1.0 / RAMP_HZ
        hot, last_fb = 0, None
        for i in range(1, n + 1):
            if self._abort.is_set() or self._stop.is_set():
                self.on_event(f"{tag} 被中止，停在中途", "warn")
                return
            f = i / n
            self.arm.joints(**{a: start[a] + (target[a] - start[a]) * f for a in AXES},
                            roll=roll, hand=hand, spd=0, acc=0)
            if mo.guard_load and i % 5 == 0:
                # 5Hz 要一帧反馈就够看负载了；再密只会挤占串口
                self.arm.send({"T": 105})
                cur = self.arm.latest(1051)
                if cur is not None and cur is not last_fb:
                    last_fb = cur
                    joint, load = self._load_peak(cur)
                    if load > cfg.load_limit:
                        hot += 1
                        if hot >= max(1, cfg.collide_ticks):
                            self._hold_in_place()
                            raise RuntimeError(
                                f"{tag} 移动中 {joint} 负载 {load:.0f} 超过阈值 "
                                f"{cfg.load_limit}（撞到东西了？）已停下并保持扭矩")
                    else:
                        hot = 0
            time.sleep(dt)
        if mo.wait_settle:
            try:
                self.arm.wait_until_settled(timeout=float(mo.settle_timeout_s))
            except Exception as exc:                    # noqa: BLE001
                self.on_event(f"{tag} 等停稳超时（{exc}），继续", "warn")
        self._sleep(mo.joint_settle_s)

    @staticmethod
    def _load_peak(fb):
        """反馈帧里的负载峰值 (关节名, |负载|)。

        和 horizontal_reach 一个口径：**跳过 base**（这台机器它恒为 0）、
        只信 torswitch=1 的关节（拆掉的 roll/夹爪负载是垃圾值，见 FINDINGS）。
        """
        worst, name = 0.0, ""
        for a in ("shoulder", "elbow", "wrist"):
            if int(fb.get(TORQ_KEY[a], 0) or 0) != 1:
                continue
            v = abs(float(fb.get(LOAD_KEY[a], 0) or 0))
            if v > worst:
                worst, name = v, a
        return name, worst

    def _do_reach(self, step, pc):
        p = step.params
        # 运动参数是流程级的；块里只有"从哪儿开始"和"到位停多久"
        method = self.program.motion.reach_method()
        method.overrides = dict(method.overrides)
        method.overrides["dwell_s"] = step.dwell_s()
        if p.get("use_start_pose"):
            self._goto_pose(p.get("joints_deg", {}),
                            tag=f"第 {pc + 1} 步 前伸·摆起始姿态")
            if self._abort.is_set() or self._stop.is_set():
                return

        if self.dry_run:
            c = method.config()
            stroke = c.stroke_mm or method.stroke_frac * 250.0
            est = 2 * stroke / max(c.max_vel, 1.0) + c.dwell_s + c.settle_s
            self.on_event(f"第 {pc + 1} 步 前伸（空跑）{method.summary()[0]}"
                          f"  预计 {est * c.cycles:.1f}s", "info")
            self._sleep(est * c.cycles)
            self.results.append({"step": step.id, "dry": True})
            return

        self.on_event(f"第 {pc + 1} 步 前伸：{method.summary()[0]}", "info")
        # 停留的温度耦合：判据接管"在最远点停多久"。这时候 dwell_s 的含义变成
        # "到温之后还要保持多久"，判据没满足之前手臂就一直停在最远点（闭环照常
        # 压抖动、姿态照常锁着）。
        dwell_gate = None
        gate_fail = {}
        if gate_spec(step).enabled:
            tag = f"第 {pc + 1} 步 前伸·停留（温度耦合）"
            gate = self._make_gate(step, step.dwell_s(), tag)
            gstate = {}

            def dwell_gate(_elapsed, _g=gate, _st=gstate, _tag=tag):
                done, failed = self._pump_gate(_g, step, _tag, _st)
                if failed:
                    # 判据废了不能把手臂晾在最远点：结束停留让它照常返回，
                    # 回来之后再把这一步判失败、整段停下。
                    gate_fail["why"] = _g.reason
                    return True, "温度判据失败：" + _g.reason
                return done, _g.status()

        res = run_reach(
            self.arm, method, model=self.model,
            on_event=lambda m, lv="info": self.on_event("  " + m, lv),
            on_phase=lambda ph: self.on_step(step.id, ST_RUN, {"phase": ph}),
            stop_event=self._abort, dwell_gate=dwell_gate)
        self.results.append(res)
        self.on_event(res.describe(), "info" if res.ok else "warn")
        if gate_fail:
            raise RuntimeError(f"停留的温度判据失败：{gate_fail['why']}")
        if not res.ok:
            # 碰撞 / 塌陷 / 急停都会走到这儿。**不继续往下跑** ——
            # 后面的步骤是按"前伸正常完成、手臂已经回到起点"写的。
            raise RuntimeError(f"前伸没有正常完成：{res.phase} / {res.stop_reason}")


def new_demo_program():
    """开面板时先摆一个能直接跑的样例：
    开记录 -> 摆位置 -> 前伸 -> 等一下 -> 循环两遍 -> 停记录。"""
    # 坐标是**逻辑单位**（面板会按 DPI / 字号缩放），一步一行、轨道块单独一道，
    # 和「一键整理」排出来的一样 —— 每个块自己一行，位置和执行顺序才对得上。
    prog = Program(name="示例流程")
    rec = prog.add(KIND_RECORD, TRACK_LANE_X, 30)
    rec.params["action"] = "start"
    a = prog.add(KIND_POSE, MAIN_LANE_X, 130)
    a.params["joints_deg"] = {"base": -87.0, "shoulder": -35.0,
                              "elbow": 150.0, "wrist": 65.0}
    r = prog.add(KIND_REACH, MAIN_LANE_X, 260)
    r.params["joints_deg"] = dict(a.params["joints_deg"])
    r.params["seconds"] = 1.0
    w = prog.add(KIND_WAIT, MAIN_LANE_X, 390)
    w.params["seconds"] = 1.5
    lp = prog.add(KIND_LOOP, MAIN_LANE_X, 500)
    lp.params["target_id"] = r.id                 # 回到前伸那一步
    lp.params["loops"] = 2                        # 前伸一共做 2 次
    stop = prog.add(KIND_RECORD, TRACK_LANE_X, 610)
    stop.params["action"] = "stop"
    return prog
