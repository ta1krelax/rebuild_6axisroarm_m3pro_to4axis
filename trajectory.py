# -*- coding: utf-8 -*-
"""
单自由度在线轨迹生成器。

机械臂的 T:1041 是"立刻以最快速度冲过去"，没有任何速度/加速度约束，
所以平滑运动必须由 PC 端生成轨迹点。这里提供几种常见做法，接口统一：

    prof = SCurveProfile(dt=0.04, max_vel=60, max_acc=120, max_jerk=600)
    prof.reset(pos=0.0)
    while ...:
        pos, vel, acc = prof.step(target)      # 每个控制周期调一次

所有生成器都是"在线"的：目标可以随时改，不需要事先知道终点在哪。
这一点对"前伸到极限为止"很关键——极限位置是运动过程中才发现的。

可选算法：
  step      直接下发（无限速，等价于原来的一步到位，用作对照）
  trapezoid 梯形速度剖面，加速度受限
  scurve    S 曲线（对梯形速度做 FIR 滑动平均，等价于 jerk 受限）
  quintic   五次多项式，位置/速度/加速度边界连续
  ruckig    Ruckig 在线时间最优轨迹（需 pip install ruckig）
"""

import math
from collections import deque

try:
    from ruckig import Ruckig, InputParameter, OutputParameter, Result
    RUCKIG_AVAILABLE = True
    RUCKIG_ERROR = ""
except Exception as _exc:            # pragma: no cover - 取决于环境
    RUCKIG_AVAILABLE = False
    RUCKIG_ERROR = str(_exc)


class Profile:
    """在线轨迹生成器基类。位置单位由调用方决定（本项目里是 mm）。"""

    key = "base"
    label = "基类"
    uses_jerk = False

    def __init__(self, dt, max_vel, max_acc, max_jerk=None):
        self.dt = float(dt)
        self.max_vel = abs(float(max_vel))
        self.max_acc = abs(float(max_acc))
        self.max_jerk = abs(float(max_jerk)) if max_jerk else None
        self.pos = self.vel = self.acc = 0.0

    def reset(self, pos=0.0, vel=0.0, acc=0.0):
        self.pos, self.vel, self.acc = float(pos), float(vel), float(acc)
        return self

    def step(self, target):
        raise NotImplementedError

    def resync(self, pos):
        """把内部位置状态拉回 pos（速度保留）。

        用于抗积分饱和：机械臂够不着时，指令位置会一路跑到前面去，
        再回来时就会有一段"空走"。发现指令跑太超前就用这个把它拽回来。
        """
        self.pos = float(pos)

    # ---- 通用工具 ----

    def stop_distance(self):
        """按当前速度平滑刹停还需要走多远（带符号）。"""
        v = abs(self.vel)
        if self.max_acc <= 0:
            return 0.0
        d = v * v / (2.0 * self.max_acc)
        if self.max_jerk:
            # 加加速度受限时还要多走一段把加速度降下来
            d += v * self.max_acc / (2.0 * self.max_jerk)
        return math.copysign(d, self.vel)

    def stop_target(self):
        """把这个值当作新目标下发，就能不反向、不过冲地平滑停下来。"""
        return self.pos + self.stop_distance()

    def at_rest(self, target, pos_tol=0.2, vel_tol=1.0):
        return abs(target - self.pos) <= pos_tol and abs(self.vel) <= vel_tol

    @property
    def state(self):
        return self.pos, self.vel, self.acc


class StepProfile(Profile):
    """不做任何限速，直接跳到目标。用来对照"一步到位"有多冲。"""

    key = "step"
    label = "直接下发（无限速，对照用）"

    def step(self, target):
        target = float(target)
        self.vel = (target - self.pos) / self.dt
        self.acc = 0.0
        self.pos = target
        return self.state

    def stop_distance(self):
        # 它本来就是瞬移，没有刹车距离。
        # 不重写的话基类会按 v²/2a 算，而这里的 v 是 (Δs/dt) 量级的假速度，
        # 会算出几百米的"刹车距离"，直接把指令送到天上去。
        return 0.0


class TrapezoidProfile(Profile):
    """梯形速度剖面：加速度受限，速度是折线。

    用的是标准的时间最优双积分器控制律：离目标还有 e 时，允许的最大速度是
    sqrt(2*a*|e|)，这样刚好能在目标处停住。
    """

    key = "trapezoid"
    label = "梯形速度（加速度受限）"

    def step(self, target):
        target = float(target)
        e = target - self.pos
        dv_max = self.max_acc * self.dt

        if self.max_acc > 0:
            # 连续时间的 sqrt(2a|e|) 在离散步进下刹不住（最后一拍会残留很大速度，
            # 强行归零就是个加速度尖峰）。这里用离散时间的精确解：
            #   v = (-a*dt + sqrt((a*dt)^2 + 8*a*|e|)) / 2
            # 它保证按 a 减速能在整数个周期内正好停在目标上。
            v_cap = (-dv_max + math.sqrt(dv_max * dv_max + 8.0 * self.max_acc * abs(e))) / 2.0
        else:
            v_cap = self.max_vel
        v_des = math.copysign(min(self.max_vel, v_cap), e) if e != 0.0 else 0.0

        v_new = self.vel + max(-dv_max, min(dv_max, v_des - self.vel))
        p_new = self.pos + v_new * self.dt

        # 万一还是跨过了目标，位置吸附上去，但速度只按加速度上限收，不做瞬时归零
        if (target - self.pos) * (target - p_new) < 0.0:
            p_new = target
            v_new = self.vel - math.copysign(min(abs(self.vel), dv_max), self.vel)

        self.acc = (v_new - self.vel) / self.dt
        self.vel, self.pos = v_new, p_new
        return self.state


class SCurveProfile(Profile):
    """S 曲线：对梯形速度剖面做长度 N 的滑动平均（FIR）。

    把矩形窗卷积到梯形速度上，数学上就得到带抛物线过渡的 S 曲线，
    jerk 上界 ≈ max_acc / (N*dt)。这是数控和工业机器人里常用的做法，
    比手写七段式简单得多，而且天然支持目标随时变。
    代价是引入 (N-1)/2 个周期的延迟。
    """

    key = "scurve"
    label = "S 曲线（FIR 平滑，加加速度受限）"
    uses_jerk = True

    def __init__(self, dt, max_vel, max_acc, max_jerk=None):
        super().__init__(dt, max_vel, max_acc, max_jerk or max_acc * 10)
        self._raw = TrapezoidProfile(dt, max_vel, max_acc)
        n = int(round((self.max_acc / self.max_jerk) / self.dt)) if self.max_jerk else 1
        self.window = max(1, min(n, 50))
        self._buf = deque([0.0] * self.window, maxlen=self.window)

    def reset(self, pos=0.0, vel=0.0, acc=0.0):
        super().reset(pos, vel, acc)
        self._raw.reset(pos, vel, acc)
        self._buf = deque([float(pos)] * self.window, maxlen=self.window)
        return self

    def step(self, target):
        p_raw, _, _ = self._raw.step(target)
        self._buf.append(p_raw)
        p_new = sum(self._buf) / len(self._buf)
        v_new = (p_new - self.pos) / self.dt
        self.acc = (v_new - self.vel) / self.dt
        self.vel, self.pos = v_new, p_new
        return self.state

    def resync(self, pos):
        delta = float(pos) - self.pos
        self.pos = float(pos)
        self._raw.pos += delta
        self._buf = deque([v + delta for v in self._buf], maxlen=self.window)

    def stop_distance(self):
        # FIR 缓冲里还有没吐完的位移，刹车距离要把它算进去
        d = super().stop_distance()
        pending = (self._raw.pos - self.pos)
        return d + pending


class QuinticProfile(Profile):
    """五次多项式：位置、速度、加速度在起终点都连续。

    目标一变就按当前状态重新规划一条，时长由速度/加速度上限反推
    （静止到静止时峰值速度 = 15Δ/(8T)、峰值加速度 = 10Δ/(√3 T²)）。
    起点速度不为零时上式只是近似，所以最后还是会用上限截一刀。
    """

    key = "quintic"
    label = "五次多项式（边界连续）"

    def __init__(self, dt, max_vel, max_acc, max_jerk=None):
        super().__init__(dt, max_vel, max_acc, max_jerk)
        self._target = None
        self._c = None
        self._t = 0.0
        self._T = 0.0

    def reset(self, pos=0.0, vel=0.0, acc=0.0):
        super().reset(pos, vel, acc)
        self._target, self._c, self._t, self._T = None, None, 0.0, 0.0
        return self

    def resync(self, pos):
        self.pos = float(pos)
        self._target = None          # 位置被改了，必须重新规划

    def _plan(self, target):
        p0, v0, a0 = self.pos, self.vel, self.acc
        d = abs(target - p0)
        T = self.dt
        if d > 1e-9:
            T = max(T,
                    15.0 * d / (8.0 * self.max_vel) if self.max_vel > 0 else T,
                    math.sqrt(10.0 * d / (math.sqrt(3.0) * self.max_acc)) if self.max_acc > 0 else T)
        # 起点带速度时留一点余量，避免峰值超限
        T = max(T, abs(v0) / self.max_acc if self.max_acc > 0 else T)
        pf = float(target)
        h = pf - p0
        T2, T3, T4, T5 = T * T, T ** 3, T ** 4, T ** 5
        # 终点条件是 v(T)=0、a(T)=0，下面是五次多项式系数的标准解
        self._c = (
            p0,
            v0,
            a0 / 2.0,
            (20 * h - 12 * v0 * T - 3 * a0 * T2) / (2 * T3),
            (-30 * h + 16 * v0 * T + 3 * a0 * T2) / (2 * T4),
            (12 * h - 6 * v0 * T - a0 * T2) / (2 * T5),
        )
        self._T, self._t, self._target = T, 0.0, pf

    def step(self, target):
        target = float(target)
        if self._target is None or abs(target - self._target) > 1e-9:
            self._plan(target)
        self._t = min(self._t + self.dt, self._T)
        t = self._t
        c0, c1, c2, c3, c4, c5 = self._c
        p = c0 + c1 * t + c2 * t * t + c3 * t ** 3 + c4 * t ** 4 + c5 * t ** 5
        v = c1 + 2 * c2 * t + 3 * c3 * t * t + 4 * c4 * t ** 3 + 5 * c5 * t ** 4
        a = 2 * c2 + 6 * c3 * t + 12 * c4 * t * t + 20 * c5 * t ** 3
        # 多项式本身不保证不超限，最后统一截一刀
        if abs(v) > self.max_vel:
            v = math.copysign(self.max_vel, v)
            p = self.pos + v * self.dt
        self.pos, self.vel, self.acc = p, v, a
        return self.state


class RuckigProfile(Profile):
    """Ruckig 在线时间最优轨迹（jerk 受限，逐周期重规划）。"""

    key = "ruckig"
    label = "Ruckig 在线时间最优（jerk 受限）"
    uses_jerk = True

    def __init__(self, dt, max_vel, max_acc, max_jerk=None):
        if not RUCKIG_AVAILABLE:
            raise RuntimeError(f"未安装 ruckig：pip install ruckig（{RUCKIG_ERROR}）")
        super().__init__(dt, max_vel, max_acc, max_jerk or max_acc * 10)
        self._otg = Ruckig(1, self.dt)
        self._inp = InputParameter(1)
        self._out = OutputParameter(1)
        self._inp.max_velocity = [self.max_vel]
        self._inp.max_acceleration = [self.max_acc]
        self._inp.max_jerk = [self.max_jerk]
        self._inp.target_velocity = [0.0]
        self._inp.target_acceleration = [0.0]

    def reset(self, pos=0.0, vel=0.0, acc=0.0):
        super().reset(pos, vel, acc)
        self._inp.current_position = [self.pos]
        self._inp.current_velocity = [self.vel]
        self._inp.current_acceleration = [self.acc]
        return self

    def step(self, target):
        self._inp.current_position = [self.pos]
        self._inp.current_velocity = [self.vel]
        self._inp.current_acceleration = [self.acc]
        self._inp.target_position = [float(target)]
        res = self._otg.update(self._inp, self._out)
        if res == Result.Working or res == Result.Finished:
            self.pos = self._out.new_position[0]
            self.vel = self._out.new_velocity[0]
            self.acc = self._out.new_acceleration[0]
        return self.state


PROFILES = {
    p.key: p for p in (StepProfile, TrapezoidProfile, SCurveProfile, QuinticProfile, RuckigProfile)
}


def profile_choices():
    """给 GUI 用：[(key, 显示名, 是否可用)]"""
    out = []
    for key, cls in PROFILES.items():
        ok = RUCKIG_AVAILABLE if key == "ruckig" else True
        label = cls.label if ok else cls.label + "  [未安装]"
        out.append((key, label, ok))
    return out


def make_profile(key, dt, max_vel, max_acc, max_jerk=None):
    cls = PROFILES.get(key)
    if cls is None:
        raise ValueError(f"未知轨迹算法: {key}")
    return cls(dt, max_vel, max_acc, max_jerk)


# ------------------------------------------------------------------ 滤波

class EMA:
    """一阶指数滑动平均，用来压反馈里的抖动。alpha 越小越平滑、延迟越大。"""

    def __init__(self, alpha=0.35, init=None):
        self.alpha = float(alpha)
        self.value = init

    def reset(self, init=None):
        self.value = init
        return self

    def update(self, x):
        x = float(x)
        if self.value is None:
            self.value = x
        else:
            self.value += self.alpha * (x - self.value)
        return self.value


class PI:
    """带死区和条件积分（抗饱和）的 PI 控制器。

    纯 P 修正消不掉稳态误差：被控对象有恒定偏置 d 时，闭环收敛到
    corr = d·kp/(1+kp)，kp=0.25 就只能补掉 20%。重力下垂正是这种恒定偏置，
    所以锁定 z 必须要有积分项。

    积分只在输出没饱和、或者积分方向有助于退出饱和时才累加，避免积分饱和。
    """

    def __init__(self, kp, ki, dt, out_limit, db=0.0):
        self.kp, self.ki, self.dt = float(kp), float(ki), float(dt)
        self.limit = abs(float(out_limit))
        self.db = float(db)
        self.i = 0.0

    def reset(self):
        self.i = 0.0
        return self

    def update(self, err):
        e = deadband(float(err), self.db)
        raw = self.kp * e + self.i
        out = max(-self.limit, min(self.limit, raw))
        if self.ki:
            step = self.ki * e * self.dt
            # 没饱和，或者这一步是往回退的，才允许累积
            if abs(raw) < self.limit or (raw - out) * step < 0:
                self.i = max(-self.limit, min(self.limit, self.i + step))
        return out


def deadband(x, width):
    """|x| < width 时归零，避免在目标附近来回微调导致的抖动。"""
    if abs(x) <= width:
        return 0.0
    return x - math.copysign(width, x)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))
