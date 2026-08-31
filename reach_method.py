# -*- coding: utf-8 -*-
"""
把"水平前伸"打包成一个随时能调用的方法。

在这之前，跑一趟前伸要自己拼六件事：连模型、抓起始姿态、按几何算终点、
组 ReachConfig、起控制器、收结果。GUI 里一套、reach_cli 里又一套，两边
各自抄了一遍 —— 这个模块把它们合成一处，别处只管调：

    import reach_method as RM
    from roarm_m3 import RoArmM3

    arm = RoArmM3("COM5")
    res = RM.run_reach(arm)                     # 用 v5 现场手调档，终点 70%
    print(res.describe())

要改参数就改在 method 上，不改控制器：

    m = RM.ReachMethod(stroke_frac=0.6, overrides={"max_vel": 50.0, "dwell_s": 2.0})
    res = RM.run_reach(arm, m)

`ReachMethod` 只有三样东西：哪一档预设、终点怎么定、以及"在预设之上再改哪几个
字段"（`overrides`，键就是 ReachConfig 的字段名）。它能 to_dict/from_dict，
所以能直接存进序列面板的 .json 程序文件里。

**默认档是 `v5`** —— 真机上手调出来的那一套（80mm/s、反馈不低通、姿态修正
限幅 1°、过 90% 行程冻结修正）。数值和它为什么这么定，见 horizontal_reach.py
里 PRESETS["v5"] 上面的注释。

单跑一趟（会真的动机械臂）：

    py reach_method.py --port COM5 --frac 0.7
    py reach_method.py --port COM5 --dry        # 只算终点，不动
"""

import json
import math
import os
import sys
import time
from dataclasses import dataclass, field, fields

import kinematics as K
from horizontal_reach import (GUARD_JOINTS, PHASE_COLLIDE, PHASE_DONE,
                              PRESETS, HomePose, HorizontalReach, ReachConfig,
                              apply_preset)
from roarm_m3 import JOINT_LIMITS_RAD, Joint

DEG = 180.0 / math.pi
DEFAULT_PRESET = "v6"
def _find_data(name):
    """在几个地方找数据文件：源码目录 / 打包进 exe 的临时目录 / exe 旁边 / 当前目录。

    打包成单文件 exe 之后，源码那个 `__file__` 指向 PyInstaller 解出来的临时
    目录，而用户可能把 data/ 放在 exe 旁边（想换一份标定模型）。所以按
    "用户放的优先"顺序找：exe 旁边 -> 当前目录 -> 打包进去的那份。
    """
    here = os.path.dirname(os.path.abspath(__file__))
    cands = []
    if getattr(sys, "frozen", False):                       # 打包运行
        exe_dir = os.path.dirname(os.path.abspath(sys.executable))
        cands += [os.path.join(exe_dir, "data", name),
                  os.path.join(os.getcwd(), "data", name)]
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            cands.append(os.path.join(meipass, "data", name))
    cands += [os.path.join(here, "data", name),
              os.path.join(os.getcwd(), "data", name)]
    for p in cands:
        if os.path.exists(p):
            return p
    return cands[0]


DEFAULT_MODEL_PATH = _find_data("link_model.json")
# 正解自检的容差。连杆模型是从跑测 CSV 标定出来的（位置残差 RMS 0.0016mm），
# 和固件报的 xyz 差这么多就说明模型或反馈字段不对，这时候算出来的行程不能用。
FK_TOL_MM = 2.0

JOINT_LIMITS = {n: JOINT_LIMITS_RAD[Joint[n.upper()]] for n in GUARD_JOINTS}
_CFG_FIELDS = {f.name for f in fields(ReachConfig)}
_model_cache = {}


# ------------------------------------------------------------------ 方法定义

@dataclass
class ReachMethod:
    """一次水平前伸的完整定义：预设 + 终点怎么定 + 少量字段覆盖。

    `overrides` 的键必须是 ReachConfig 的字段名，写错会在 `config()` 里报错
    （而不是静默忽略 —— 静默忽略等于按错的参数跑机械臂）。
    """

    preset: str = DEFAULT_PRESET
    auto_stroke: bool = True          # True = 终点按起始姿态的几何极限 × frac 算
    stroke_frac: float = 0.70
    stroke_mm: float = 0.0            # auto_stroke=False 时用这个（0 = 走到上限）
    droop_file: str = ""              # 载入一条下垂曲线（v5 不在线学习，见预设注释）
    overrides: dict = field(default_factory=dict)

    def config(self):
        """展开成 ReachConfig。"""
        if self.preset not in PRESETS:
            raise KeyError(f"没有 {self.preset!r} 这一档预设，可选：{sorted(PRESETS)}")
        cfg = apply_preset(ReachConfig(), self.preset)
        for k, v in self.overrides.items():
            if k not in _CFG_FIELDS:
                raise KeyError(f"overrides 里的 {k!r} 不是 ReachConfig 的字段")
            setattr(cfg, k, v)
        if not self.auto_stroke:
            cfg.stroke_mm = float(self.stroke_mm)
        # int 字段别被 JSON / Spinbox 的 float 污染：控制器里拿它们当计数用
        for k in ("fb_divisor", "collide_ticks", "track_err_ticks", "cycles",
                  "z_guard_ticks", "droop_smooth", "load_limit"):
            setattr(cfg, k, int(getattr(cfg, k)))
        return cfg

    def value(self, field_name):
        """这个方法最终会用的某个 ReachConfig 字段值。"""
        return getattr(self.config(), field_name)

    def replace(self, **kw):
        d = self.to_dict()
        ov = dict(d.pop("overrides", {}))
        ov.update(kw.pop("overrides", {}))
        d.update(kw)
        return ReachMethod(overrides=ov, **d)

    def to_dict(self):
        return {"preset": self.preset, "auto_stroke": bool(self.auto_stroke),
                "stroke_frac": float(self.stroke_frac),
                "stroke_mm": float(self.stroke_mm),
                "droop_file": self.droop_file,
                "overrides": dict(self.overrides)}

    @classmethod
    def from_dict(cls, d):
        d = dict(d or {})
        ov = {k: v for k, v in dict(d.get("overrides") or {}).items()
              if k in _CFG_FIELDS}
        return cls(preset=d.get("preset", DEFAULT_PRESET),
                   auto_stroke=bool(d.get("auto_stroke", True)),
                   stroke_frac=float(d.get("stroke_frac", 0.70)),
                   stroke_mm=float(d.get("stroke_mm", 0.0)),
                   droop_file=str(d.get("droop_file", "")),
                   overrides=ov)

    def summary(self):
        """给界面用的两三行摘要。"""
        c = self.config()
        end = (f"终点 几何×{self.stroke_frac:.0%}" if self.auto_stroke
               else (f"终点 {c.stroke_mm:.0f}mm" if c.stroke_mm > 0
                     else f"终点 走到上限 {c.max_travel:.0f}mm"))
        out = [f"{self.preset.upper()}  {c.max_vel:.0f}mm/s  {end}",
               f"停留 {c.dwell_s:.1f}s  往复 {c.cycles} 次  回位稳定 {c.settle_s:.1f}s"]
        if self.overrides:
            out.append("改了 " + " ".join(sorted(self.overrides)))
        return out

    def describe(self):
        return "\n".join(self.summary())


# ------------------------------------------------------------------ 基础件

def load_link_model(path=DEFAULT_MODEL_PATH):
    """读连杆模型（按路径+mtime 缓存）。关节空间直驱必须有它才能算逆解。"""
    key = os.path.abspath(path)
    try:
        stamp = os.path.getmtime(key)
    except OSError as exc:
        raise FileNotFoundError(
            f"读不到连杆模型 {path}（先跑 py kinematics.py 标定）") from exc
    hit = _model_cache.get(key)
    if hit and hit[0] == stamp:
        return hit[1]
    with open(key, encoding="utf-8") as fp:
        model = K.LinkModel.from_dict(json.load(fp))
    _model_cache[key] = (stamp, model)
    return model


def capture_home(arm, timeout=3.0):
    """把机械臂**当前**的姿态记成起始姿态。

    前伸全程锁的就是这一帧里的 base 角和 Σ=qs+qe+qw，所以要在机械臂停稳
    之后再抓 —— 边动边抓会把瞬态的角度锁进去。
    """
    return HomePose.from_feedback(arm.feedback(timeout=timeout))


@dataclass
class StrokePlan:
    """终点是怎么算出来的，连同一路上的自检结果。"""

    ok: bool
    stroke_mm: float = 0.0
    max_travel: float = 0.0
    geom_mm: float = 0.0
    limiter: str = ""
    fk_err_mm: float = 0.0
    q_target_deg: list = field(default_factory=list)
    notes: list = field(default_factory=list)
    problems: list = field(default_factory=list)
    message: str = ""

    def describe(self):
        return self.message


def plan_stroke(home, cfg, method=None, model=None):
    """按起始姿态算"保持高度和姿态还能水平伸多远"，并做开跑前的两项自检。

    两项自检缺一不可，都是真机上踩出来的：
      1. 正解自检：连杆模型算出来的 xyz 要对得上固件报的，差太多说明模型
         或反馈字段不对，这时候的行程数字是假的。
      2. 起始姿态校验：肩/肘/腕得在可用区间里，而且剩下的行程要够走。
         （**不查任何笛卡尔量** —— 固件报的 xyz 是那个已经拆掉的夹爪尖，
         手臂折回来时会落到轴心反侧，那些判据会把能跑的姿态否掉。）

    返回 StrokePlan；`ok=False` 时 `problems` 里是拒绝的理由。
    """
    method = method or ReachMethod()
    try:
        model = model or load_link_model()
    except FileNotFoundError as exc:
        return StrokePlan(False, problems=[str(exc)], message=str(exc))

    j = home.joints
    fx, fy, fz, _ = model.fk(j["base"], j["shoulder"], j["elbow"], j["wrist"])
    err = math.dist((fx, fy, fz), (home.x, home.y, home.z))
    if err > FK_TOL_MM:
        msg = (f"连杆模型和固件报的 xyz 差 {err:.1f}mm，行程算不准。"
               f"先跑 py kinematics.py 重新标定。")
        return StrokePlan(False, fk_err_mm=err, problems=[msg], message=msg)

    bands = K.bands_from_limits(
        {k: JOINT_LIMITS[k] for k in ("shoulder", "elbow", "wrist")},
        cfg.joint_limit_frac)
    probs, notes = K.check_start_pose_joint(model, home, bands)
    if probs:
        msg = "起始姿态不能用：\n" + "\n".join("· " + p for p in probs)
        return StrokePlan(False, fk_err_mm=err, problems=probs, notes=notes,
                          message=msg)

    rep = K.reach_report_joint(model, j["shoulder"], j["elbow"], j["wrist"],
                               bands, method.stroke_frac)
    if method.auto_stroke:
        stroke = min(rep["s_target"], cfg.max_travel)
    else:
        stroke = float(method.stroke_mm)
    # 安全上限永远比终点高一截：终点是"走到这里就到位停"，上限是"再怎么样
    # 也不许超过"。两个合成一个的话就走不到"点到点、到位即停"那条干净路径。
    cap = max(cfg.max_travel, stroke * 1.12) if stroke > 0 else cfg.max_travel

    msg = (f"正解自检 {err:.3f}mm   几何可用行程 {rep['s_geom']:.1f}mm"
           f"（卡在: {rep['limiter']}）\n")
    if method.auto_stroke:
        msg += (f"终点 = {method.stroke_frac * 100:.0f}% × {rep['s_geom']:.1f}"
                f" = {stroke:.1f}mm")
    else:
        msg += (f"终点 = 手工指定 {stroke:.1f}mm"
                if stroke > 0 else f"终点 = 走到上限 {cap:.0f}mm")
    msg += f"   安全上限 {cap:.0f}mm   到位关节角 {rep['q_target_deg']}"

    if cfg.tool_along or cfg.tool_perp:
        tool = K.Tool(cfg.tool_along, cfg.tool_perp)
        dr, dz_t = model.tool_offset(home.tit, tool)
        lev = K.tilt_lever_z(model, home.tit, tool)
        msg += (f"\n杆尖 (r={home.radius + dr:.0f}, z={home.z + dz_t:.0f}) -> "
                f"(r={home.radius + dr + stroke:.0f}, z={home.z + dz_t:.0f})"
                f"   姿态恒定，杆尖位移 = 法兰位移"
                f"\n姿态抖动的水平力臂 {lev:.0f}mm："
                f"俯仰抖 0.01° -> 杆尖高度抖 {lev * math.radians(0.01):.3f}mm")
    return StrokePlan(True, stroke_mm=stroke, max_travel=cap,
                      geom_mm=rep["s_geom"], limiter=rep["limiter"],
                      fk_err_mm=err, q_target_deg=rep["q_target_deg"] or [],
                      notes=notes, message=msg)


def make_controller(arm, method=None, home=None, model=None, on_event=None,
                    on_sample=None, on_phase=None, dwell_gate=None):
    """组好一个随时可以 start() 的 HorizontalReach，外加终点是怎么算的。

    返回 (controller, plan)。plan.ok 为假时 controller 是 None ——
    自检没过就**不要**开跑，那时候的终点数字是假的。
    """
    method = method or ReachMethod()
    cfg = method.config()
    model = model or load_link_model()
    home = home or capture_home(arm)

    plan = plan_stroke(home, cfg, method, model)
    if not plan.ok:
        return None, plan
    cfg.stroke_mm = plan.stroke_mm
    cfg.max_travel = plan.max_travel

    rc = HorizontalReach(arm, home, cfg, JOINT_LIMITS, model=model,
                         on_event=on_event or (lambda m, l="info": None),
                         on_sample=on_sample or (lambda s: None),
                         on_phase=on_phase or (lambda p: None),
                         # 温度耦合：给了判据就由它决定在最远点停多久
                         dwell_gate=dwell_gate)
    if method.droop_file and os.path.exists(method.droop_file):
        n = rc.load_droop(method.droop_file)
        rc.on_event(f"已载入下垂曲线 {n} 个点 <- {method.droop_file}", "info")
    elif method.droop_file:
        rc.on_event(f"下垂曲线文件不存在，跳过：{method.droop_file}", "warn")
    return rc, plan


# ------------------------------------------------------------------ 跑一趟

@dataclass
class ReachResult:
    ok: bool
    phase: str = ""
    stop_reason: str = ""
    reached: float = 0.0
    reached_cmd: float = 0.0
    elapsed: float = 0.0
    collision: dict = None
    plan: StrokePlan = None
    stats: dict = field(default_factory=dict)
    controller: object = None

    def describe(self):
        if self.plan is not None and not self.plan.ok:
            return "没开跑：" + self.plan.message
        out = [f"{self.phase}  实测前伸 {self.reached:.1f}mm"
               f"（指令 {self.reached_cmd:.1f}）  用时 {self.elapsed:.1f}s",
               f"停止原因: {self.stop_reason}"]
        if self.collision:
            c = self.collision
            out.append(f"!! 碰撞: {c['joint']} 负载 {c['load']:.0f} > {c['limit']}"
                       f"，发生在 {c['phase']} 阶段、行程 {c['s_meas']:.1f}mm")
        s = self.stats
        if s:
            out.append(f"前伸段 {s['n']} 拍   腕心高度 峰峰 {s['z']['pp']:.2f}mm"
                       f"   姿态 Σ 峰峰 {s['tit']['pp']:.3f}°")
        return "\n".join(out)


def run_reach(arm, method=None, home=None, model=None, on_event=None,
              on_sample=None, on_phase=None, stop_event=None, poll=0.1,
              timeout=None, dwell_gate=None):
    """跑完一整趟水平前伸，**阻塞到结束**，返回 ReachResult。

    `stop_event` 是给上层用的急停开关（序列面板的停止按钮就挂在这儿）：
    一旦置位就调 controller.abort()，机械臂原地保持扭矩（不松，松了会塌）。
    """
    rc, plan = make_controller(arm, method, home, model,
                               on_event=on_event, on_sample=on_sample,
                               on_phase=on_phase, dwell_gate=dwell_gate)
    if rc is None:
        return ReachResult(False, phase="未开跑", stop_reason=plan.message,
                           plan=plan)
    t0 = time.time()
    rc.start()
    while rc.is_running():
        if stop_event is not None and stop_event.is_set():
            rc.abort()
            break
        if timeout is not None and time.time() - t0 > timeout:
            rc.abort()
            break
        time.sleep(poll)
    rc.join(5)
    el = time.time() - t0

    last_pass = rc.samples[-1].get("pass_no", 1) if rc.samples else 1
    stats = rc.jitter_stats("前伸", pass_no=last_pass) or {}
    ok = rc.phase == PHASE_DONE
    return ReachResult(ok, phase=rc.phase, stop_reason=rc.stop_reason,
                       reached=rc.reached, reached_cmd=rc.reached_cmd,
                       elapsed=el, collision=rc.collision, plan=plan,
                       stats=stats, controller=rc)


def preview(arm, method=None, model=None):
    """只算终点、不动机械臂。开跑前想确认"这一趟会伸多远"就调它。"""
    method = method or ReachMethod()
    return plan_stroke(capture_home(arm), method.config(), method, model)


# ------------------------------------------------------------------ 命令行

def main():
    import argparse

    from roarm_m3 import RoArmM3

    p = argparse.ArgumentParser(description="按封装好的方法跑一趟水平前伸")
    p.add_argument("--port", default=None, help="串口，省略则自动找")
    p.add_argument("--preset", default=DEFAULT_PRESET, choices=sorted(PRESETS))
    p.add_argument("--frac", type=float, default=0.70, help="终点 = 几何行程 × 该比例")
    p.add_argument("--stroke", type=float, default=None,
                   help="直接指定终点 mm（给了就不按几何算）")
    p.add_argument("--vel", type=float, default=None, help="覆盖速度 mm/s")
    p.add_argument("--dwell", type=float, default=None, help="覆盖末端停留 s")
    p.add_argument("--cycles", type=int, default=None, help="覆盖往复次数")
    p.add_argument("--droop-file", default="", help="载入一条下垂曲线")
    p.add_argument("--out", default=None, help="把采样导出成 CSV")
    p.add_argument("--dry", action="store_true", help="只算终点，不动机械臂")
    a = p.parse_args()

    ov = {}
    if a.vel is not None:
        ov["max_vel"] = a.vel
    if a.dwell is not None:
        ov["dwell_s"] = a.dwell
    if a.cycles is not None:
        ov["cycles"] = a.cycles
    m = ReachMethod(preset=a.preset, stroke_frac=a.frac,
                    auto_stroke=a.stroke is None,
                    stroke_mm=a.stroke or 0.0, droop_file=a.droop_file,
                    overrides=ov)

    arm = RoArmM3(a.port)
    print(f"已连接 {arm.port}")
    try:
        home = capture_home(arm)
        print("起始姿态: " + home.describe())
        print(m.describe())
        plan = plan_stroke(home, m.config(), m)
        print(plan.message)
        if a.dry:
            return 0 if plan.ok else 2
        if not plan.ok:
            return 2
        res = run_reach(arm, m, home=home,
                        on_event=lambda msg, lv="info": print(f"  [{lv}] {msg}",
                                                              flush=True))
        print("\n" + res.describe())
        if a.out and res.controller is not None:
            n = res.controller.to_csv(a.out)
            print(f"已导出 {n} 条采样 -> {a.out}")
        return 0 if res.phase in (PHASE_DONE, PHASE_COLLIDE) else 1
    finally:
        arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
