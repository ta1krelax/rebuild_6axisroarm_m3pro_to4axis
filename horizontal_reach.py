# -*- coding: utf-8 -*-
"""
水平前伸控制器。

流程：
  1. 用户先手动把机械臂调水平（底座/肩/肘/腕），点"记录初始位置"。
  2. 点"开始前伸"：末端沿 X 轴（或底座朝向的径向）匀速前伸，
     y、z 和末端俯仰角全程锁定在记录值上，所以末端只在一条直线上走、始终保持水平。
  3. 一旦触发任一停止判据就平滑刹停（不是急停），在最远点停留指定时间，然后原路返回。

停止判据（任一满足即刹停）：
  · 底座/肩/肘/腕任一关节到达其行程的 95%（比例可调）
  · 末端跟不上指令超过阈值 —— 说明逆解够不着了
  · 任一关节负载超过阈值
  · 走满设定的最大行程
  · 末端偏离记录的水平面（y 或 z 偏差超限）

抖动抑制：
  · 反馈先过 EMA 低通再参与判据和闭环，避免编码器噪声直接进控制回路
  · 锁定轴（y/z/俯仰）闭环修正带死区，死区内不动，防止在目标附近来回微调
  · 修正量限幅，任何情况下单周期修正不超过 corr_limit
  · 轨迹由 trajectory.py 生成，速度/加速度/jerk 全程受限
"""

import math
import threading
import time
from dataclasses import dataclass, field, fields, asdict

from trajectory import EMA, PI, clamp, deadband, make_profile

# 关节在反馈里的字段名
FB_KEY = {"base": "b", "shoulder": "s", "elbow": "e", "wrist": "t", "roll": "r", "hand": "g"}
LOAD_KEY = {"base": "tB", "shoulder": "tS", "elbow": "tE",
            "wrist": "tT", "roll": "tR", "hand": "tG"}
# 参与限位判据的四个轴（就是用户调水平时会动的那四个）
GUARD_JOINTS = ("base", "shoulder", "elbow", "wrist")

PHASE_READY = "准备"
PHASE_LEADIN = "起步整定"
PHASE_EXTEND = "前伸"
PHASE_BRAKE = "刹停"
PHASE_DWELL = "停留"
PHASE_RETURN = "返回"
PHASE_SETTLE = "回位稳定"
PHASE_DONE = "完成"
PHASE_ABORT = "已急停"


@dataclass
class ReachConfig:
    # 运动方向
    #   "radial" = 沿底座朝向前伸，base 角全程不变（默认）
    #   "x"      = 锁定 y/z 只改 x；只有 base 角为 0 时才等价于上面那种，
    #              base 角不为 0 时 atan2(y,x) 会随 x 变化，base 会跟着转
    axis_mode: str = "radial"
    # 轨迹
    profile: str = "scurve"
    # 10Hz 而不是 25Hz：舵机本身的时间常数约 0.3s，相当于 0.5Hz 的低通，
    # 指令再快也被滤掉；而固件每条 T:1041 都要跑逆解 + 写总线，喂太快只会积压。
    # 拆掉过舵机的话固件还要等缺失 ID 的总线超时，吞吐会进一步降到 8~10Hz。
    rate_hz: float = 10.0
    rate_floor: float = 4.0         # 自适应降速的下限
    stale_warn_s: float = 1.5       # 多久没有新反馈就认为固件在积压
    max_vel: float = 40.0           # mm/s
    max_acc: float = 80.0           # mm/s^2
    max_jerk: float = 400.0         # mm/s^3
    # 限位与安全
    max_travel: float = 200.0       # mm，安全行程上限
    joint_limit_frac: float = 0.95  # 关节可用行程比例
    # 预测性刹车：按关节当前角速度 × 刹车时间预判会不会冲出可用区间，
    # 提前开始刹停。关掉的话就是撞到边界才刹，刹停过程中还会往外走一截。
    lookahead_brake: bool = True
    lookahead_scale: float = 1.0    # 预判时间的放大系数，越大越保守
    # "够不着"的判据用堵转检测：指令还在往前推，实测速度却掉下来了。
    # 不能用"指令-实测"的位置差，因为那里面本来就含有正比于速度的测量滞后
    # （舵机响应 + EMA 滤波 + 反馈延迟），速度一高就会误判。
    stall_frac: float = 0.30        # 实测速度低于指令速度的这个比例即视为堵住
    track_err_limit: float = 40.0   # mm，位置差的兜底阈值（仅在关掉抗饱和时用）
    track_err_ticks: int = 8        # 连续多少拍才判定
    plane_tol: float = 25.0         # mm，偏离记录平面的容忍度
    load_limit: int = 800
    use_load_limit: bool = True
    # 反馈与闭环
    fb_divisor: int = 3             # 每几拍请求一次反馈（固件反馈约 4Hz 封顶）
    ema_alpha: float = 0.35
    lock_axes: bool = True          # 闭环锁定 y/z（径向模式下是 z + 侧向）
    lock_base: bool = True          # 闭环锁定 base 角（仅径向模式）
    lock_pitch: bool = False        # 闭环锁定末端俯仰
    base_tol_deg: float = 3.0       # base 角偏离记录值超过这个就判定异常并刹停
    drive_closed_loop: bool = False  # 前伸方向也做闭环修正
    kp: float = 0.25
    ki: float = 1.0                 # 积分项（1/s），用来消除 z 方向的稳态下垂
    deadband_mm: float = 0.4        # 直线度要求高，死区要小；太小又会来回微调
    corr_limit: float = 30.0        # mm，修正量限幅（下垂能到 20mm+，给够余量）
    # 速度前馈：舵机跟随有 ~0.3s 的滞后，稳态跟踪误差 = v·τ（60mm/s 时约 19mm）。
    # 把 v·τ 加到指令上，实测位置就能贴住轨迹。τ 可以在线辨识，也可以手动给。
    lag_ff: float = 0.0             # 手动 τ（秒）；lag_ff_auto 为真时作为初值
    lag_ff_auto: bool = False       # 在线辨识 τ
    lag_ff_max: float = 0.6         # τ 的上限，防止辨识跑飞
    settle_s: float = 0.0           # 返回后再保持这么久，等 z 也回到位
    # ---- 起步整定 ----
    # 手臂从静止起步时，静摩擦一释放末端会先掉十几到二十几毫米，再被闭环拉回。
    # 这段瞬态压不干净，也没必要压：先慢速走一小段把它引发出来，等 z 回到公差内，
    # 再开始正式前伸。正式段才是要求绝对平直的那一段，统计也只算这一段。
    leadin_mm: float = 25.0         # 整定段走多远（0 = 关闭）
    leadin_vel: float = 15.0        # 整定段速度 mm/s
    leadin_settle_s: float = 3.0    # 等 z 回位的最长时间
    # ---- 直线度 ----
    # z_tol 是"质量要求"：末端在整条直线上允许偏离多少，起步瞬态也算在内。
    # 可用行程 = 能把 |dz| 压在 z_tol 之内的最远点，而不是"塌下去之前"。
    # z_hard 是硬保护，真掉下去了就刹停。
    z_tol: float = 2.0              # mm，直线度公差
    z_hard: float = 15.0            # mm，超过就判定塌陷并刹停
    use_z_guard: bool = True
    z_guard_grace_s: float = 0.6    # 只跳过最开始几拍的测量噪声
    z_guard_min_s: float = 5.0
    z_guard_ticks: int = 4
    # ---- 下垂曲线在线学习 ----
    # 记录每个行程处"真正需要的 z 补偿" = corr_z - dz。
    # 注意不是 corr_z：corr_z 是当前给出的补偿，两者差的正是还没补上的那部分。
    # 一开始动起来时手臂会因为静摩擦释放突然下沉 ~25mm，这条曲线就是用来前馈掉它的。
    droop_ff: bool = True
    droop_learn: bool = True        # 每一趟都继续修正曲线（连续运行会越跑越准）
    droop_bin: float = 5.0          # mm，曲线的行程分辨率
    droop_lr: float = 0.35          # 学习率
    # ---- 连续往复 ----
    cycles: int = 1                 # 前伸-停留-返回 循环多少次
    cycle_pause_s: float = 0.5      # 每个循环之间的间隔
    # ---- 两阶段 ----
    probe_first: bool = False
    probe_vel: float = 25.0         # 探测阶段速度 mm/s
    probe_margin: float = 0.98      # 正式阶段取"安全极限"的这个比例
    # 抗指令饱和：够不着时不让指令位置一路跑到前面去
    anti_windup: bool = True
    windup_limit: float = 12.0      # mm，指令允许超前实测的基础量
    lag_allow_s: float = 0.35       # 再额外允许这么多秒的速度滞后（v*该值）
    # 末端俯仰取哪个反馈字段（见 README"俯仰字段"一节）
    #   "tit" = 末端绝对倾角（默认，T:1041 的 t 参数是末端 Pitch）
    #   "t"   = 反馈里的 t（如果实测发现是它才对，就切到这个）
    pitch_source: str = "tit"
    preflight: bool = True          # 开跑前先做一次"原地不动"的空指令自检
    preflight_tol: float = 8.0      # mm，空指令后允许的位移
    preflight_tilt_tol: float = 5.0  # 度，空指令后允许的姿态变化
    # 时序
    dwell_s: float = 2.0
    return_home: bool = True


# 三档预设。都建立在"沿底座朝向、base 角不变"之上，逐档叠加补偿手段。
# 数值来自 RoArm-M3 Pro 实测（底座 -87.5°，起始半径约 200mm）。
PRESETS = {
    "v1": {
        "_desc": "闭环补偿：锁定轴用 PI（带抗饱和积分）而不是纯 P。"
                 "纯 P 对重力这种恒定偏置只能补掉 kp/(1+kp)，kp=0.25 时仅 20%",
        "lock_axes": True, "lock_base": True, "lock_pitch": True,
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 0.4,
        "lag_ff_auto": False, "lag_ff": 0.0,
        "droop_ff": False, "droop_learn": True,
        "probe_first": False, "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "settle_s": 3.0, "plane_tol": 60.0, "cycles": 1,
    },
    "v2": {
        "_desc": "在 V1 上加速度前馈：在线辨识伺服滞后 τ（实测约 310ms），"
                 "把 v·τ 补进指令，跟踪误差从十几毫米降到一两毫米",
        "lock_axes": True, "lock_base": True, "lock_pitch": True,
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 0.4,
        "lag_ff_auto": True, "lag_ff": 0.30,
        "droop_ff": False, "droop_learn": True,
        "probe_first": False, "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "settle_s": 3.0, "plane_tol": 60.0, "cycles": 1,
    },
    "v3": {
        "_desc": "在 V2 上加下垂前馈：在线学习每个行程处真正需要的 z 补偿并前馈掉，"
                 "消掉起步那 25mm 的静摩擦释放下沉；两阶段探出直线度还在公差内的可用行程；"
                 "支持连续往复，曲线每轮继续修正",
        "lock_axes": True, "lock_base": True, "lock_pitch": True,
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 0.4,
        "lag_ff_auto": True, "lag_ff": 0.30,
        "droop_ff": True, "droop_learn": True, "droop_lr": 0.35,
        "probe_first": True, "probe_vel": 60.0, "probe_margin": 0.98,
        "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "settle_s": 3.0, "plane_tol": 60.0, "cycles": 1,
    },
}


def apply_preset(cfg, name):
    """把预设写进已有的 ReachConfig（不覆盖速度/行程这类由用户决定的项）。"""
    valid = {f.name for f in fields(ReachConfig)}
    for k, v in PRESETS[name].items():
        if k.startswith("_"):
            continue
        if k not in valid:
            raise KeyError(f"预设 {name} 里的 {k!r} 不是 ReachConfig 的字段")
        setattr(cfg, k, v)
    return cfg


@dataclass
class HomePose:
    x: float
    y: float
    z: float
    t: float                        # 下发给 T:1041 的末端俯仰
    r: float
    g: float
    tit: float = 0.0                # 反馈里的 tit（末端绝对倾角）
    t_field: float = 0.0            # 反馈里的 t（腕关节角）
    joints: dict = field(default_factory=dict)   # 弧度

    @property
    def radius(self):
        return math.hypot(self.x, self.y)

    @property
    def theta(self):
        return math.atan2(self.y, self.x)

    @classmethod
    def from_feedback(cls, fb, pitch_source="tit"):
        tit = float(fb.get("tit", 0.0))
        t_field = float(fb.get("t", 0.0))
        pitch = tit if pitch_source == "tit" else t_field
        return cls(x=float(fb["x"]), y=float(fb["y"]), z=float(fb["z"]),
                   t=pitch, r=float(fb.get("r", 0.0)), g=float(fb.get("g", 3.14)),
                   tit=tit, t_field=t_field,
                   joints={k: float(fb.get(v, 0.0)) for k, v in FB_KEY.items()})

    def describe(self):
        d = 180.0 / math.pi
        js = "  ".join(f"{k[:2]}:{self.joints.get(k, 0.0) * d:.1f}°" for k in GUARD_JOINTS)
        gap = abs(self.tit - self.t_field) * d
        warn = "   ← 两者差得多，注意俯仰字段选择" if gap > 10 else ""
        return (f"xyz=({self.x:.1f}, {self.y:.1f}, {self.z:.1f}) mm\n"
                f"    末端倾角 tit={self.tit * d:.2f}°   腕关节 t={self.t_field * d:.2f}°{warn}\n"
                f"    {js}")


def limit_band(lo, hi, frac):
    """把 [lo,hi] 按中心缩到 frac 比例，返回可用区间。"""
    mid, half = (lo + hi) / 2.0, (hi - lo) / 2.0
    return mid - half * frac, mid + half * frac


class HorizontalReach:
    """在后台线程里跑水平前伸。所有回调都从该线程调用，GUI 侧请自行转到主线程。"""

    def __init__(self, arm, home, cfg, joint_limits, on_event=None, on_sample=None,
                 on_phase=None):
        self.arm = arm
        self.home = home
        self.cfg = cfg
        self.joint_limits = joint_limits          # {"base": (lo, hi), ...} 弧度
        self.on_event = on_event or (lambda msg, level="info": None)
        self.on_sample = on_sample or (lambda s: None)
        self.on_phase = on_phase or (lambda p: None)

        self._abort = threading.Event()
        self._stop_req = threading.Event()
        self._thread = None
        self.phase = PHASE_READY
        self.stop_reason = ""
        self.reached = 0.0            # 实测前伸了多少 mm（以这个为准）
        self.reached_cmd = 0.0        # 指令位置走了多少 mm
        self.samples = []
        self.pass_no = 1              # 两阶段模式下：1=探测，2=正式
        self.cycle = 1                # 连续往复的第几个循环
        self.probe_limit = 0.0        # 探测阶段"第一次压不住"的位置 mm
        self.probe_safe = 0.0         # 探测阶段直线度还在公差内的最远位置 mm
        self.worst_dz = 0.0           # 正式前伸段的最大偏离（直线度）
        self.main_start = 0.0         # 正式前伸段从哪个行程开始
        self._pending_target = 0.0    # 整定结束后要去的正式终点
        self._pending_vel = 0.0
        self.fb_rate = 0.0            # 实测到的反馈帧率
        self.final_rate = cfg.rate_hz  # 自适应之后的控制频率
        self._droop_bins = {}         # {行程分箱: 需要的 z 补偿 mm}
        self._droop_ready = False     # 曲线是否已经可用于前馈

    # ------------------------------------------------------------ 对外接口

    def start(self):
        if self.is_running():
            return False
        self._abort.clear()
        self._stop_req.clear()
        self.samples = []
        self.stop_reason = ""
        self.reached = self.reached_cmd = 0.0
        self.pass_no = 1
        self.cycle = 1
        self.probe_limit = self.probe_safe = 0.0
        self.worst_dz = self.main_start = 0.0
        # 下垂曲线跨次运行保留：连续往复时越跑越准，重新 start() 不该丢掉
        self._thread = threading.Thread(target=self._run, name="reach", daemon=True)
        self._thread.start()
        return True

    def request_stop(self):
        """正常停止：平滑刹停 -> 停留 -> 返回。"""
        self._stop_req.set()

    def abort(self):
        """急停：立刻停止下发轨迹，发 T:123 停止并原地保持。"""
        self._abort.set()

    def is_running(self):
        return self._thread is not None and self._thread.is_alive()

    def join(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)

    # ------------------------------------------------------------ 内部实现

    def _set_phase(self, p):
        self.phase = p
        self.on_phase(p)

    def _emergency(self):
        """急停动作：停掉连续运动，并把末端钉在当前测量位置。"""
        try:
            for m in (0, 1):
                for axis in range(1, 7):
                    self.arm.send({"T": 123, "m": m, "axis": axis, "cmd": 0, "spd": 0})
            fb = self.arm.latest(1051)
            if fb:
                self.arm.send({"T": 1041, "x": round(float(fb["x"]), 2),
                               "y": round(float(fb["y"]), 2), "z": round(float(fb["z"]), 2),
                               "t": round(float(fb.get("t", self.home.t)), 4),
                               "r": round(float(fb.get("r", self.home.r)), 4),
                               "g": round(float(fb.get("g", self.home.g)), 4)})
        except Exception as exc:
            self.on_event(f"急停指令发送失败: {exc}", "error")

    def _send_pose(self, s_out, corr, with_feedback=False):
        h, cfg = self.home, self.cfg
        if cfg.axis_mode == "radial":
            # 沿记录时的底座朝向前伸：θ 恒等于 θ0，所以逆解算出的 base 角不变。
            # 只有这样 base 才不会转 —— 锁 y 是不行的，x 一变 atan2(y,x) 就变了。
            th = h.theta + corr.get("th", 0.0)
            rr = h.radius + s_out
            x = rr * math.cos(th)
            y = rr * math.sin(th)
        else:
            x = h.x + s_out
            y = h.y + corr.get("y", 0.0)
        z = h.z + corr.get("z", 0.0)
        t = h.t + corr.get("t", 0.0)
        move = {"T": 1041, "x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
                "t": round(t, 4), "r": round(h.r, 4), "g": round(h.g, 4)}
        # 运动指令和反馈请求合成一次 write，少一半系统调用和 USB 事务
        if with_feedback:
            self.arm.send_many([move, {"T": 105}])
        else:
            self.arm.send(move)
        return x, y, z, t

    def _preflight(self):
        """把"当前位姿"原样下发一次，机械臂不应该动。

        这是个零位移的空指令：如果末端反而动了，说明我们发过去的某个字段
        和机械臂理解的不是同一个量（最常见的就是俯仰到底该用 tit 还是 t）。
        与其在 200mm 的前伸过程中才发现，不如开跑前用一条无害的指令试出来。
        """
        fb0 = self.arm.latest(1051)
        if fb0 is None:
            return False, "拿不到反馈，无法自检"
        d = 180.0 / math.pi
        p0 = (float(fb0["x"]), float(fb0["y"]), float(fb0["z"]))
        tilt0 = float(fb0.get("tit", 0.0))
        wrist0 = float(fb0.get("t", 0.0))
        gap = abs(self.home.tit - self.home.t_field) * d
        if gap > 10:
            self.on_event(f"注意：反馈里 tit 与 t 相差 {gap:.1f}°，"
                          f"当前按 俯仰来源='{self.cfg.pitch_source}' 下发", "warn")

        self._send_pose(0.0, {})
        for _ in range(8):
            if self._abort.is_set():
                return False, "已取消"
            self.arm.send({"T": 105})
            time.sleep(0.06)

        fb1 = self.arm.latest(1051)
        p1 = (float(fb1["x"]), float(fb1["y"]), float(fb1["z"]))
        drift = math.dist(p0, p1)
        # 俯仰字段选错时，末端位置未必会动（逆解照样把末端放到 x,y,z），
        # 动的是姿态。所以位置和姿态都要看。
        tilt_drift = abs(float(fb1.get("tit", 0.0)) - tilt0) * d
        wrist_drift = abs(float(fb1.get("t", 0.0)) - wrist0) * d
        other = "t" if self.cfg.pitch_source == "tit" else "tit"

        if drift > self.cfg.preflight_tol:
            return False, (f"自检未通过：下发当前位姿后末端移动了 {drift:.1f}mm"
                           f"（阈值 {self.cfg.preflight_tol:.0f}mm）。"
                           f"可能是机械臂还没停稳，也可能是俯仰字段选错了"
                           f"（试试把'俯仰来源'切到 {other}）。")
        if max(tilt_drift, wrist_drift) > self.cfg.preflight_tilt_tol:
            return False, (f"自检未通过：下发当前位姿后末端姿态变了"
                           f"（倾角 {tilt_drift:.1f}°、腕关节 {wrist_drift:.1f}°，"
                           f"阈值 {self.cfg.preflight_tilt_tol:.0f}°）。"
                           f"说明俯仰字段选错了，把'俯仰来源'切到 {other} 再试。")
        self.on_event(f"自检通过：位置漂移 {drift:.2f}mm，姿态漂移 "
                      f"{max(tilt_drift, wrist_drift):.2f}°", "ok")
        return True, ""

    def _rebuild(self, prof, dt, vel):
        """按新的控制周期重建轨迹生成器，保留当前位置/速度/加速度。

        dt 是生成器的内部参数，直接改会让限速失真，必须重建。
        """
        p = make_profile(self.cfg.profile, dt, vel, self.cfg.max_acc, self.cfg.max_jerk)
        p.reset(prof.pos, prof.vel, prof.acc)
        return p

    def _begin_stroke(self, prof, dt, vel, main_target, s_now):
        """开始新的一趟：有整定段就先进整定段，没有就直接进正式前伸。

        返回 (新的轨迹生成器, 本阶段的目标行程)。
        """
        cfg = self.cfg
        if cfg.leadin_mm > 0:
            p = make_profile(cfg.profile, dt, cfg.leadin_vel, cfg.max_acc, cfg.max_jerk)
            p.reset(s_now)
            self._pending_target = main_target
            self._pending_vel = vel
            self._set_phase(PHASE_LEADIN)
            return p, cfg.leadin_mm
        p = make_profile(cfg.profile, dt, vel, cfg.max_acc, cfg.max_jerk)
        p.reset(s_now)
        self.main_start = s_now
        self._set_phase(PHASE_EXTEND)
        return p, main_target

    def _measure_s(self, fb):
        if self.cfg.axis_mode == "radial":
            # 沿前伸方向的投影，而不是简单的 hypot —— 侧向偏差不该被算进行程
            x, y = float(fb["x"]), float(fb["y"])
            proj = x * math.cos(self.home.theta) + y * math.sin(self.home.theta)
            return proj - self.home.radius
        return float(fb["x"]) - self.home.x

    def _theta(self, fb):
        """末端在水平面内的方位角（= 底座朝向）。"""
        return math.atan2(float(fb["y"]), float(fb["x"]))

    def _lateral(self, fb):
        """末端到"底座朝向那条射线"的垂直距离，带符号。"""
        x, y = float(fb["x"]), float(fb["y"])
        return -x * math.sin(self.home.theta) + y * math.cos(self.home.theta)

    @property
    def droop_table(self):
        """按行程排序的下垂曲线 [(mm, 需要的补偿 mm)]。"""
        return [(b * self.cfg.droop_bin, v) for b, v in sorted(self._droop_bins.items())]

    def save_droop(self, path):
        """把学到的下垂曲线存下来，下次可以直接载入，省掉第一趟的摸索。"""
        import json
        with open(path, "w", encoding="utf-8") as fp:
            # speed 必须存：下垂量跟速度有关，换个速度用同一条曲线会补偏。
            json.dump({"bin": self.cfg.droop_bin, "vel": self.cfg.max_vel,
                       "table": self.droop_table}, fp, ensure_ascii=False, indent=1)
        return len(self._droop_bins)

    def load_droop(self, path):
        import json
        with open(path, encoding="utf-8") as fp:
            d = json.load(fp)
        bin_ = float(d.get("bin", self.cfg.droop_bin))
        lim = self.cfg.corr_limit
        vel0 = d.get("vel")
        if vel0 and abs(vel0 - self.cfg.max_vel) > 0.2 * max(vel0, self.cfg.max_vel):
            self.on_event(
                f"这条下垂曲线是在 {vel0:.0f}mm/s 下学的，现在要跑 "
                f"{self.cfg.max_vel:.0f}mm/s。下垂量跟速度有关，直接套用会补偏，"
                f"建议删掉曲线文件重新学一遍。", "warn")
        raw = {int(round(s / bin_)): float(v) for s, v in d["table"]}
        # 载入的曲线要过一遍安全检查：一条被污染的曲线会被当成前馈直接下发，
        # 末端可能被顶起几十毫米。超限的值裁掉并告警，而不是照单全收。
        bad = [b for b, v in raw.items() if abs(v) > lim]
        if bad:
            self.on_event(f"下垂曲线里有 {len(bad)} 个点超过修正限幅 {lim:.0f}mm，已裁剪。"
                          f"最大值 {max(abs(raw[b]) for b in bad):.1f}mm", "warn")
        self._droop_bins = {b: clamp(v, -lim, lim) for b, v in raw.items()}
        self.cfg.droop_bin = bin_
        self._droop_ready = bool(self._droop_bins)
        return len(self._droop_bins)

    @staticmethod
    def _interp(table, s):
        """在 (行程, 值) 表上线性插值，超出范围就取端点。"""
        if not table:
            return 0.0
        if s <= table[0][0]:
            return table[0][1]
        if s >= table[-1][0]:
            return table[-1][1]
        lo, hi = 0, len(table) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if table[mid][0] <= s:
                lo = mid
            else:
                hi = mid
        s0, v0 = table[lo]
        s1, v1 = table[hi]
        if s1 == s0:
            return v0
        return v0 + (v1 - v0) * (s - s0) / (s1 - s0)

    def _check_limits(self, fb, s_cmd, s_meas, sat_ticks, lead, rates=None, t_brake=0.0,
                      dz=0.0, dz_rate=0.0, z_trip=False):
        """返回停止原因，没到极限就返回 None。

        rates 是各关节的角速度（rad/s），t_brake 是当前速度下刹停需要的时间。
        有这两个就能预判"再走 t_brake 秒会不会冲出可用区间"，提前刹车。
        """
        cfg = self.cfg
        d = 180.0 / math.pi
        rates = rates or {}

        for name in GUARD_JOINTS:
            lo, hi = self.joint_limits[name]
            lo_b, hi_b = limit_band(lo, hi, cfg.joint_limit_frac)
            a = float(fb.get(FB_KEY[name], 0.0))
            if a <= lo_b or a >= hi_b:
                return (f"{name} 到达 {cfg.joint_limit_frac * 100:.0f}% 限位"
                        f"（{a * d:.1f}°，可用区间 {lo_b * d:.1f}°~{hi_b * d:.1f}°）")
            if cfg.lookahead_brake and t_brake > 0:
                pred = a + rates.get(name, 0.0) * t_brake * cfg.lookahead_scale
                if pred <= lo_b or pred >= hi_b:
                    return (f"{name} 预计 {t_brake:.2f}s 后冲出 "
                            f"{cfg.joint_limit_frac * 100:.0f}% 限位"
                            f"（当前 {a * d:.1f}°，预测 {pred * d:.1f}°，"
                            f"边界 {lo_b * d:.1f}°~{hi_b * d:.1f}°），提前刹车")

        # z 硬保护：按当前下垂速率预判刹停结束时会掉到哪里。
        # 判定条件由调用方（主循环）攒够连续拍数后才传 z_trip=True 进来。
        if cfg.use_z_guard and z_trip:
            dz_pred = dz + dz_rate * t_brake * cfg.lookahead_scale
            return (f"末端偏离直线 {dz:.1f}mm（预计 {dz_pred:.1f}mm），"
                    f"超过硬限 {cfg.z_hard:.0f}mm，已经压不住了")

        # 堵转判据：指令还在推，实测速度却掉到指令速度的 stall_frac 以下。
        # 用速度而不是位置差，是因为位置差里含有正比于速度的测量滞后。
        if sat_ticks >= cfg.track_err_ticks:
            return (f"末端不再前进（实测速度掉到指令的 {cfg.stall_frac * 100:.0f}% 以下，"
                    f"持续 {sat_ticks} 拍，超前 {lead:.1f}mm），逆解已经够不着了")

        if cfg.use_load_limit:
            for name, key in LOAD_KEY.items():
                v = fb.get(key)
                if isinstance(v, (int, float)) and abs(v) > cfg.load_limit:
                    return f"{name} 负载 {v} 超过阈值 {cfg.load_limit}", err_ticks

        dz = abs(float(fb["z"]) - self.home.z)
        if dz > cfg.plane_tol:
            return f"偏离记录平面 {dz:.1f}mm（z 方向）"
        if cfg.axis_mode == "x":
            dy = abs(float(fb["y"]) - self.home.y)
            if dy > cfg.plane_tol:
                return f"偏离记录直线 {dy:.1f}mm（y 方向）"
        else:
            # 径向模式：查末端到"底座朝向那条射线"的垂直距离，以及 base 角本身
            lat = abs(self._lateral(fb))
            if lat > cfg.plane_tol:
                return f"偏离前伸方向 {lat:.1f}mm（侧向）"
            dth = abs(self._theta(fb) - self.home.theta) * d
            if dth > cfg.base_tol_deg:
                return f"base 角偏离记录值 {dth:.2f}°（超过 {cfg.base_tol_deg:.1f}°）"

        if s_cmd >= cfg.max_travel - 0.5 or s_meas >= cfg.max_travel:
            return f"走满设定的最大行程 {cfg.max_travel:.0f}mm"

        return None

    def _run(self):
        cfg = self.cfg
        dt = 1.0 / max(1.0, cfg.rate_hz)
        try:
            prof = make_profile(cfg.profile, dt, cfg.max_vel, cfg.max_acc, cfg.max_jerk)
        except Exception as exc:
            self.on_event(f"轨迹算法初始化失败: {exc}", "error")
            self._set_phase(PHASE_ABORT)
            return
        if cfg.probe_first:
            # 探测阶段先用低速跑，学到极限和下垂曲线之后再换回全速
            prof = make_profile(cfg.profile, dt, cfg.probe_vel,
                                cfg.max_acc, cfg.max_jerk)
        prof.reset(0.0)

        f_s = EMA(cfg.ema_alpha)
        f_y = EMA(cfg.ema_alpha)
        f_z = EMA(cfg.ema_alpha)
        f_th = EMA(cfg.ema_alpha)
        f_lat = EMA(cfg.ema_alpha)
        f_tit = EMA(cfg.ema_alpha)

        pi_z = PI(cfg.kp, cfg.ki, dt, cfg.corr_limit, cfg.deadband_mm)
        pi_y = PI(cfg.kp, cfg.ki, dt, cfg.corr_limit, cfg.deadband_mm)
        pi_lat = PI(cfg.kp, cfg.ki, dt, cfg.corr_limit, cfg.deadband_mm)
        pi_s = PI(cfg.kp, cfg.ki, dt, cfg.corr_limit, cfg.deadband_mm)
        # 俯仰的误差和输出都是弧度，限幅 0.15rad ≈ 8.6°，死区 0.3°
        pi_pitch = PI(cfg.kp, cfg.ki, dt, 0.15, math.radians(0.3))

        if cfg.preflight:
            ok, msg = self._preflight()
            if not ok:
                self.on_event(msg, "error")
                self.stop_reason = msg
                self._set_phase(PHASE_ABORT)
                return

        if cfg.probe_first:
            self.on_event(f"【第1趟·探测】低速 {cfg.probe_vel:.0f}mm/s 找可用极限，"
                          f"同时记录下垂曲线", "info")
        else:
            self.on_event(f"开始前伸：算法={cfg.profile}  {cfg.max_vel:.0f}mm/s  "
                          f"{cfg.rate_hz:.0f}Hz  行程上限 {cfg.max_travel:.0f}mm", "info")
        if cfg.leadin_mm > 0:
            self.on_event(f"起步整定：慢速走 {cfg.leadin_mm:.0f}mm 释放静摩擦，"
                          f"等末端回到 ±{cfg.z_tol:.1f}mm 再开始正式前伸", "info")
        prof, target_s = self._begin_stroke(
            prof, dt, cfg.probe_vel if cfg.probe_first else cfg.max_vel,
            cfg.max_travel, 0.0)

        sat_ticks = 0
        dwell_until = 0.0
        t_start = time.time()
        tick = 0
        # 关节角速度估计（差分 + EMA，反馈有噪声，不滤会误触发预测刹车）
        f_rate = {n: EMA(0.3) for n in GUARD_JOINTS}
        f_vmeas = EMA(0.25)
        f_vcmd = EMA(0.25)          # 与 f_vmeas 同参数，保证两者滞后一致
        prev_ang = None
        prev_t = None
        prev_s = None
        prev_s_t = 0.0
        prev_fb = None
        v_meas = 0.0
        rate_now = cfg.rate_hz
        fresh_count = 0
        last_fresh_t = time.perf_counter()
        prev_s_out = None
        tau_est = cfg.lag_ff
        f_tau = EMA(0.10, init=cfg.lag_ff or None)   # τ 变化慢，滤重一点
        settle_until = 0.0
        prev_dz = prev_dz_t = None
        dz_rate = 0.0
        f_dzrate = EMA(0.12)          # 下垂速率变化慢，滤重一点压掉微分噪声
        z_ticks = 0
        extend_t0 = time.perf_counter()
        motion = 0.0                 # 运动强度 0~1，用来给下垂前馈渐入渐出
        leadin_until = 0.0
        main_vel = cfg.max_vel

        next_tick = time.perf_counter()
        while not self._abort.is_set():
            tick += 1
            fb_due = tick % max(1, cfg.fb_divisor) == 0

            fb = self.arm.latest(1051)
            if fb is None:
                try:
                    self.arm.send({"T": 105})
                except Exception as exc:
                    self.on_event(f"串口发送失败: {exc}", "error")
                    break
                time.sleep(dt)
                next_tick = time.perf_counter()
                continue

            s_meas_raw = self._measure_s(fb)
            s_meas = f_s.update(s_meas_raw)
            y_meas = f_y.update(float(fb["y"]))
            z_meas = f_z.update(float(fb["z"]))
            th_meas = f_th.update(self._theta(fb))
            lat_meas = f_lat.update(self._lateral(fb))
            pitch_meas = f_tit.update(float(fb.get(cfg.pitch_source, fb.get("t", 0.0))))

            # ---- 关节角速度估计 ----
            now = time.perf_counter()
            ang = {n: float(fb.get(FB_KEY[n], 0.0)) for n in GUARD_JOINTS}
            rates = {}
            if prev_ang is not None and prev_t is not None and now > prev_t:
                span = now - prev_t
                for n in GUARD_JOINTS:
                    rates[n] = f_rate[n].update((ang[n] - prev_ang[n]) / span)
            else:
                for n in GUARD_JOINTS:
                    rates[n] = 0.0
            prev_ang, prev_t = ang, now
            # 当前速度下平滑刹停要多久
            t_brake = abs(prof.vel) / cfg.max_acc if cfg.max_acc > 0 else 0.0
            if cfg.max_jerk:
                t_brake += cfg.max_acc / cfg.max_jerk

            # ---- 高度下垂及其变化率 ----
            dz = z_meas - self.home.z
            if prev_dz is not None and prev_dz_t is not None and now > prev_dz_t:
                dz_rate = f_dzrate.update((dz - prev_dz) / (now - prev_dz_t))
            prev_dz, prev_dz_t = dz, now

            # z 塌陷判定：过了起步瞬态、走出了最小行程，才开始数连续超限拍数。
            # 预测项要限幅：z 反馈有噪声，微分出来偶尔会有上百 mm/s 的假尖峰，
            # 不限的话预测值能到几十毫米，光凭预测就把运动掐了。
            # 所以纯预测不能单独触发，必须实际下垂也已经过半。
            dz_pred = dz + clamp(dz_rate * t_brake * cfg.lookahead_scale,
                                 -2 * cfg.z_hard, 2 * cfg.z_hard)
            z_armed = (self.phase == PHASE_EXTEND
                       and now - extend_t0 > cfg.z_guard_grace_s
                       and s_meas > cfg.z_guard_min_s)
            z_hit = (abs(dz) > cfg.z_hard
                     or (abs(dz) > 0.5 * cfg.z_hard and abs(dz_pred) > cfg.z_hard))
            if z_armed and z_hit:
                z_ticks += 1
            else:
                z_ticks = 0
            z_trip = z_ticks >= cfg.z_guard_ticks
            # 探测阶段记下"直线度还在公差内"的最远点，这就是可用行程。
            if (self.pass_no == 1 and self.phase == PHASE_EXTEND
                    and abs(dz) <= cfg.z_tol):
                self.probe_safe = max(self.probe_safe, s_meas)
            if self.phase == PHASE_EXTEND:
                self.worst_dz = max(self.worst_dz, abs(dz))

            # ---- 堵转检测 ----
            lead = prof.pos - s_meas
            # 反馈帧比控制周期慢，同一帧会被连续几拍读到。拿重复帧算速度会
            # 得到 0 或者除以极小时间差得到几千 mm/s，两者都会毒化堵转判据。
            # latest() 在新帧到来前返回同一个 dict 对象，用对象身份判新旧最省事。
            fresh = fb is not prev_fb
            prev_fb = fb
            if fresh:
                fresh_count += 1
                last_fresh_t = now
                if prev_s is not None and now - prev_s_t > 0.25 * dt:
                    v_meas = f_vmeas.update((s_meas - prev_s) / (now - prev_s_t))
                prev_s, prev_s_t = s_meas, now
            elif now - last_fresh_t > cfg.stale_warn_s and rate_now > cfg.rate_floor:
                # 反馈迟迟不来 = 固件在积压。主动降速，别把队列越堆越深。
                # （拆过舵机的话固件每条指令都要等总线超时，吞吐会明显下降。）
                rate_now = max(cfg.rate_floor, rate_now * 0.6)
                dt = 1.0 / rate_now
                prof = self._rebuild(prof, dt, prof.max_vel)
                last_fresh_t = now
                self.on_event(f"反馈超过 {cfg.stale_warn_s:.1f}s 没更新，固件跟不上，"
                              f"控制频率降到 {rate_now:.1f}Hz", "warn")
            v_cmd_now = abs(prof.vel)
            # 指令速度过同一个滤波器（匹配滤波），这样两者滞后相同，可以直接比。
            v_cmd_f = abs(f_vcmd.update(prof.vel))
            moving = v_cmd_now > max(2.0, 0.10 * cfg.max_vel)
            # 只在匀速段判定：加减速阶段实测速度必然落后于指令，会误判成堵转。
            cruising = moving and abs(prof.acc) < 0.20 * cfg.max_acc
            stalled = cruising and abs(v_meas) < cfg.stall_frac * v_cmd_f
            if not cfg.anti_windup:
                stalled = stalled or (moving and lead > cfg.track_err_limit)
            if self.phase == PHASE_EXTEND and stalled:
                sat_ticks += 1
            else:
                sat_ticks = 0

            # ---- 状态机 ----
            if self.phase == PHASE_LEADIN:
                if self._stop_req.is_set() or self._abort.is_set():
                    target_s = prof.stop_target()
                    self.stop_reason = "整定阶段被用户停止"
                    self._set_phase(PHASE_BRAKE)
                elif prof.at_rest(target_s, pos_tol=0.8, vel_tol=1.0):
                    settled = abs(dz) <= cfg.z_tol
                    if leadin_until == 0.0:
                        leadin_until = time.time() + cfg.leadin_settle_s
                    if settled or time.time() >= leadin_until:
                        self.on_event(
                            f"整定完成：末端偏离 {dz:+.2f}mm"
                            + ("" if settled else f"（{cfg.leadin_settle_s:.0f}s 超时）")
                            + f"，从 {s_meas:.1f}mm 开始正式前伸", "ok" if settled else "warn")
                        resume_at = prof.pos
                        prof = make_profile(cfg.profile, dt, self._pending_vel,
                                            cfg.max_acc, cfg.max_jerk)
                        prof.reset(resume_at)
                        target_s = self._pending_target
                        self.main_start = s_meas
                        extend_t0 = time.perf_counter()
                        leadin_until = 0.0
                        z_ticks = sat_ticks = 0
                        self._set_phase(PHASE_EXTEND)

            elif self.phase == PHASE_EXTEND:
                if self._stop_req.is_set():
                    self.stop_reason = "用户手动停止"
                    target_s = prof.stop_target()
                    self.on_event(f"{self.stop_reason} -> 刹停", "warn")
                    self._set_phase(PHASE_BRAKE)
                else:
                    fixed_target = target_s < cfg.max_travel - 1.0
                    if fixed_target and prof.at_rest(target_s, pos_tol=0.8, vel_tol=1.5):
                        # 终点已知的点到点运动，到位就收
                        self.stop_reason = f"到达预定终点 {target_s:.1f}mm"
                        self.on_event(self.stop_reason, "ok")
                        self._set_phase(PHASE_BRAKE)
                        reason = None
                    else:
                        reason = self._check_limits(fb, prof.pos, s_meas, sat_ticks, lead,
                                                    rates, t_brake, dz, dz_rate, z_trip)
                    if reason:
                        self.stop_reason = reason
                        target_s = prof.stop_target()
                        self.on_event(f"触发停止判据：{reason}", "warn")
                        self.on_event(f"刹停中，预计再走 {target_s - prof.pos:.1f}mm", "info")
                        self._set_phase(PHASE_BRAKE)

            elif self.phase == PHASE_BRAKE:
                if prof.at_rest(target_s, pos_tol=0.5, vel_tol=1.5):
                    self.reached_cmd = prof.pos
                    self.reached = s_meas
                    self.on_event(f"已停在最远点：实测前伸 {self.reached:.1f}mm"
                                  f"（指令 {self.reached_cmd:.1f}mm）", "ok")
                    if cfg.probe_first and self.pass_no == 1:
                        self.probe_limit = s_meas
                        if self.probe_safe <= 0:
                            self.probe_safe = s_meas
                        self.on_event(
                            f"【第1趟·探测】压不住的位置 {self.probe_limit:.1f}mm，"
                            f"还压得住的最远点 {self.probe_safe:.1f}mm，"
                            f"下垂曲线 {len(self.droop_table)} 个点，先回原位", "ok")
                        target_s = 0.0
                        self._set_phase(PHASE_RETURN)
                    elif cfg.dwell_s > 0:
                        dwell_until = time.time() + cfg.dwell_s
                        self.on_event(f"停留 {cfg.dwell_s:.1f}s", "info")
                        self._set_phase(PHASE_DWELL)
                    elif cfg.return_home:
                        target_s = 0.0
                        self._set_phase(PHASE_RETURN)
                    else:
                        settle_until = time.time() + cfg.settle_s
                        self._set_phase(PHASE_SETTLE)

            elif self.phase == PHASE_DWELL:
                target_s = prof.pos          # 保持不动，闭环继续压抖动
                if time.time() >= dwell_until:
                    if cfg.return_home:
                        self.on_event("开始返回初始位置", "info")
                        target_s = 0.0
                        self._set_phase(PHASE_RETURN)
                    else:
                        settle_until = time.time() + cfg.settle_s
                        self._set_phase(PHASE_SETTLE)

            elif self.phase == PHASE_RETURN:
                if prof.at_rest(0.0, pos_tol=0.5, vel_tol=1.5):
                    if cfg.probe_first and self.pass_no == 1:
                        # 探测结束，换成全速轨迹，终点已知 -> 变成标准的点到点运动
                        self.pass_no = 2
                        pi_z.reset()      # 前馈接手稳态，积分器必须清零，否则重复补偿
                        pi_pitch.reset()
                        leadin_until = 0.0
                        main_vel = cfg.max_vel
                        sat_ticks = z_ticks = 0
                        self._droop_ready = bool(self._droop_bins)
                        extend_t0 = time.perf_counter()   # 第二趟的瞬态窗口重新开始
                        self.on_event(
                            f"【第2趟·正式】终点 {self.probe_safe * cfg.probe_margin:.1f}mm"
                            f"（直线度公差内的最远点 {self.probe_safe:.1f}"
                            f" × {cfg.probe_margin:.2f}），{cfg.max_vel:.0f}mm/s"
                            + ("，下垂曲线前馈已启用" if cfg.droop_ff and self.droop_table
                               else ""), "info")
                        prof, target_s = self._begin_stroke(
                            prof, dt, cfg.max_vel,
                            self.probe_safe * cfg.probe_margin, s_meas)
                    else:
                        # 一律走 SETTLE，循环/收尾的判断集中在那一处
                        settle_until = time.time() + cfg.settle_s
                        self._set_phase(PHASE_SETTLE)

            elif self.phase == PHASE_SETTLE:
                # 停止下发之后机械臂就停在最后一条指令上。如果这时 z 的补偿还没
                # 退完，末端会比出发时低一截，跑几轮就越来越低。这里多保持一会，
                # 让闭环把 z 和行程都收回去再收工。
                target_s = 0.0
                ok = abs(z_meas - self.home.z) < 1.5 and abs(s_meas) < 2.0
                if ok or time.time() >= settle_until:
                    self.on_event(f"回位稳定结束：行程偏差 {s_meas:.2f}mm，"
                                  f"z 偏差 {z_meas - self.home.z:.2f}mm"
                                  + ("" if ok else "（超时）"), "ok" if ok else "warn")
                    if self.cycle < cfg.cycles:
                        self.on_event(
                            f"—— 第 {self.cycle} 轮完成（最大偏离 {self.worst_dz:.2f}mm），"
                            f"开始第 {self.cycle + 1}/{cfg.cycles} 轮 ——", "ok")
                        self.cycle += 1
                        self.worst_dz = 0.0
                        self._droop_ready = bool(self._droop_bins)
                        pi_z.reset()
                        pi_pitch.reset()
                        sat_ticks = z_ticks = 0
                        if cfg.cycle_pause_s > 0:
                            time.sleep(cfg.cycle_pause_s)
                        extend_t0 = time.perf_counter()
                        leadin_until = 0.0
                        # 每轮都重新整定：回到原位停住之后静摩擦又回来了
                        main_t = (self.probe_safe * cfg.probe_margin
                                  if cfg.probe_first and self.probe_safe > 0
                                  else cfg.max_travel)
                        prof, target_s = self._begin_stroke(
                            prof, dt, cfg.max_vel, main_t, s_meas)
                    else:
                        self._set_phase(PHASE_DONE)
                        break

            # ---- 抗指令饱和 ----
            # 机械臂够不着时，指令位置会一路跑到前面去（越跑越超前），
            # 结果就是"报告前伸了 250mm 其实只走了 200mm"，而且返程开头会空走一段。
            # 这里发现超前太多就把指令拽回来（速度保留，不影响平滑性）。
            if cfg.anti_windup and self.phase in (PHASE_EXTEND, PHASE_BRAKE):
                # 允许量要随速度放大：舵机响应和滤波带来的滞后本来就正比于速度，
                # 用固定阈值会在高速段把正常的滞后当成饱和给钳掉。
                lag_allow = max(cfg.windup_limit, v_cmd_now * cfg.lag_allow_s)
                if lead > lag_allow:
                    prof.resync(s_meas + lag_allow)
                    if self.phase == PHASE_BRAKE:
                        target_s = min(target_s, prof.pos)

            # ---- 轨迹推进 ----
            s_cmd, v_cmd, a_cmd = prof.step(target_s)

            # ---- 闭环修正 ----
            corr = {}
            if cfg.lock_axes:
                # PI 而不是纯 P：重力下垂是个恒定偏置，纯 P 只能补掉 kp/(1+kp)。
                # 第二趟还会叠加探测阶段学到的下垂前馈，PI 只需要修残差。
                # 需要的补偿在"运动中"和"静止"是两回事：静摩擦在停住时又把手臂
                # 撑住了。所以前馈按速度渐入渐出，停留时不会把末端顶上去。
                motion = clamp(abs(v_cmd) / max(1.0, 0.25 * min(main_vel, cfg.max_vel)),
                           0.0, 1.0)
                z_ff = 0.0
                if cfg.droop_ff and self._droop_ready:
                    z_ff = self._interp(self.droop_table, max(0.0, s_meas)) * motion
                corr["z"] = clamp(z_ff + pi_z.update(self.home.z - z_meas),
                                  -cfg.corr_limit, cfg.corr_limit)
                if cfg.axis_mode == "x":
                    corr["y"] = pi_y.update(self.home.y - y_meas)
            if cfg.axis_mode == "radial" and cfg.lock_base:
                # 在"侧向 mm"上做闭环再换算成角度：lat ≈ r·Δθ，
                # 这样死区和限幅的单位始终是末端的实际偏移量，与半径无关。
                r_now = max(50.0, self.home.radius + max(0.0, s_meas))
                corr["th"] = pi_lat.update(-lat_meas) / r_now
            if cfg.lock_pitch:
                corr["t"] = pi_pitch.update(self.home.t - pitch_meas)

            # ---- 在线学习下垂曲线 ----
            # 记的是"这个位置真正需要多少 z 补偿" = 当前给的补偿 - 还差的那部分：
            #     dz = corr_z - droop   =>   droop = corr_z - dz
            # 直接记 corr_z 是不对的（少记了残余误差 -dz），起步那几十毫米就是这么漏掉的。
            # 整定段也要学 —— 静摩擦释放那一下正是需要前馈掉的部分。
            # 只在"接近满速"时学，而且直接记原值、不按 motion 归一化：
            # 归一化（除以 motion）在加减速段会把值放大，下一趟在同一位置
            # 以 motion=1 应用就成了双倍补偿，末端会被顶上去几十毫米。
            # 应用时乘 motion 做渐入渐出，学习时就只取 motion≈1 的样本，两边才自洽。
            if (cfg.droop_learn and cfg.lock_axes
                    and self.phase in (PHASE_EXTEND, PHASE_LEADIN)
                    and s_meas > -5.0 and motion > 0.9):
                need = corr.get("z", 0.0) - dz
                b = int(max(0.0, s_meas) / cfg.droop_bin)
                old = self._droop_bins.get(b)
                self._droop_bins[b] = (need if old is None
                                       else old + cfg.droop_lr * (need - old))

            # ---- 速度前馈（滞后补偿）----
            # τ 从"上一拍实际发出去的指令"和实测位置的差反推：
            #   s_meas ≈ s_out(t-τ) ≈ s_out - v·τ  =>  τ = (s_out_prev - s_meas)/v
            # 用 s_out 而不是 s_cmd 很关键：用 s_cmd 的话前馈一起效误差就变小，
            # 辨识出的 τ 跟着变小，前馈又退回去，会自己荡起来。
            # 这个式子对前伸和返回都成立：两边同时变号，商仍然是正的 τ
            if (cfg.lag_ff_auto and fresh and prev_s_out is not None
                    and cruising and v_cmd_now > 0.5 * cfg.max_vel):
                tau_est = f_tau.update(
                    clamp((prev_s_out - s_meas) / v_cmd, 0.0, cfg.lag_ff_max))

            s_out = s_cmd + v_cmd * (tau_est if cfg.lag_ff_auto else cfg.lag_ff)
            if cfg.drive_closed_loop:
                s_out += pi_s.update(s_cmd - s_meas)
            # 兜底：无论轨迹生成器出什么问题，绝不把末端指到行程之外
            s_out = clamp(s_out, -0.2 * cfg.max_travel, cfg.max_travel * 1.05 + 20.0)

            try:
                x_cmd, y_cmd, z_cmd, t_cmd = self._send_pose(s_out, corr, fb_due)
            except Exception as exc:
                self.on_event(f"串口发送失败: {exc}", "error")
                break
            prev_s_out = s_out

            sample = {
                "t": time.time() - t_start, "phase": self.phase,
                "s_cmd": s_cmd, "s_meas": s_meas, "s_raw": s_meas_raw,
                "v_cmd": v_cmd, "a_cmd": a_cmd,
                "x_cmd": x_cmd, "x_meas": float(fb["x"]),
                "y_cmd": y_cmd, "y_meas": float(fb["y"]),
                "z_cmd": z_cmd, "z_meas": float(fb["z"]),
                "t_cmd": t_cmd, "tit_meas": float(fb.get("tit", 0.0)),
                "pitch_meas": pitch_meas,
                "corr_y": corr.get("y", 0.0), "corr_z": corr.get("z", 0.0),
                "corr_th": corr.get("th", 0.0),
                "theta_meas": self._theta(fb), "lat_meas": lat_meas,
                "base_dev_deg": (self._theta(fb) - self.home.theta) * 180 / math.pi,
                "err": s_cmd - s_meas, "v_meas": v_meas, "sat_ticks": sat_ticks,
                "v_cmd_f": v_cmd_f, "lead": lead, "cruising": int(cruising),
                "stalled": int(stalled), "fb_fresh": int(fresh),
                "s_out": s_out, "tau_est": tau_est or 0.0, "pass_no": self.pass_no,
                "cycle": self.cycle, "z_ff": z_ff if cfg.lock_axes else 0.0,
                "dz": dz, "dz_rate": dz_rate, "z_ticks": z_ticks,
            }
            for name in GUARD_JOINTS:
                sample[name] = float(fb.get(FB_KEY[name], 0.0))
                sample["load_" + name] = fb.get(LOAD_KEY[name], 0)
            self.samples.append(sample)
            self.on_sample(sample)

            # ---- 节拍 ----
            # 用绝对时刻排程，而不是"dt 减去本拍耗时"。后者遇到一次阻塞就会让
            # 下一拍 sleep 算成负数立刻再发一条，实际发送速率翻倍、串口被打满、
            # 指令在固件里排队——表现就是机械臂"愣住两秒再猛地跟上"。
            # max(..., now) 表示落后了就放弃补发，不追帧。
            next_tick = max(next_tick + dt, time.perf_counter())
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)

        span = time.time() - t_start
        self.fb_rate = fresh_count / span if span > 0 else 0.0
        self.final_rate = rate_now
        if self.fb_rate < 2.0:
            self.on_event(f"注意：实际反馈只有 {self.fb_rate:.1f} Hz，闭环带宽很低。"
                          f"如果拆过总线舵机，固件每条指令都要等缺失 ID 超时。", "warn")

        if self._abort.is_set():
            self._emergency()
            self.stop_reason = self.stop_reason or "急停"
            self.on_event("急停：已停止运动并原地保持", "error")
            self._set_phase(PHASE_ABORT)
        elif self.phase != PHASE_DONE:
            self._set_phase(PHASE_DONE)

    # ------------------------------------------------------------ 结果统计

    def jitter_stats(self, phase=None, pass_no=None):
        """统计抖动：锁定轴的偏差峰峰值和标准差，用来横向比较不同算法。

        两阶段模式下传 pass_no=2 只看正式那一趟。
        """
        rows = [s for s in self.samples
                if (phase is None or s["phase"] == phase)
                and (pass_no is None or s.get("pass_no", 1) == pass_no)]
        if len(rows) < 3:
            return {}

        def stat(vals):
            n = len(vals)
            mean = sum(vals) / n
            var = sum((v - mean) ** 2 for v in vals) / n
            return {"pp": max(vals) - min(vals), "std": math.sqrt(var), "mean": mean}

        return {
            "y": stat([s["y_meas"] - self.home.y for s in rows]),
            "z": stat([s["z_meas"] - self.home.z for s in rows]),
            "tit": stat([(s["pitch_meas"] - self.home.t) * 180 / math.pi for s in rows]),
            "err": stat([s["err"] for s in rows]),
            "base": stat([s.get("base_dev_deg", 0.0) for s in rows]),
            # 记录点按定义就落在射线上，所以侧向基准是 0
            "lat": stat([s.get("lat_meas", 0.0) for s in rows]),
            "n": len(rows),
        }

    def to_csv(self, path):
        import csv
        if not self.samples:
            return 0
        keys = list(self.samples[0].keys())
        with open(path, "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.DictWriter(fp, fieldnames=keys)
            w.writeheader()
            w.writerows(self.samples)
        return len(self.samples)


def config_summary(cfg):
    return ", ".join(f"{k}={v}" for k, v in asdict(cfg).items())
