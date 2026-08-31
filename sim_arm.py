# -*- coding: utf-8 -*-
"""
机械臂仿真器（假串口）。

用来在没有真机 / 不想让真机乱动的情况下测试水平前伸控制器。
模拟的是一个平面两连杆 + 腕的结构：

  · 收到 T:1041 就把它当成目标位姿
  · 舵机用一阶惯性跟随目标（有滞后），并叠加编码器噪声
  · 目标超出臂展时会被钳位 —— 这样就能复现"逆解够不着、末端跟不上指令"
  · 每次收到 T:105 就按当前状态算一遍逆解，回一帧 T:1051

对外接口和 pyserial 的 Serial 一致，直接 monkeypatch 到 roarm_m3.serial.Serial 即可。
"""

import json
import math
import queue
import random
import threading
import time

L1 = 237.0          # 肩 -> 肘
L2 = 316.0          # 肘 -> 末端
Z_BASE = 130.0      # 肩关节离地高度
REACH = L1 + L2 - 1.0


class SimArmSerial:
    """假串口 + 一个能摆障碍物的机械臂。

    `obstacle_r` 是障碍物所在的半径（mm）。指令越过它之后：

      · 实际位置被钳在障碍物上（末端顶住了，走不过去）
      · 关节负载按"指令越过了多少"上涨 —— 这就是碰撞检测要看的信号

    有了它，碰撞检测和沿原路退回的整条通路都能在仿真里验证，
    不用在真机上真的去撞一次。负载只加在肩/肘/腕上，**不加在底座上**：
    真机上 base 的负载字段恒为 0（见 FINDINGS），检测不到底座方向的碰撞，
    仿真也要如实反映这一点，否则测试会给出假的安心感。
    """

    # 真机的编码器是 4096 步/圈 = 0.0879°/步。仿真默认**不量化**（0），
    # 因为老测试的判据是按"干净反馈"定的；要考"量化噪声经过闭环有多少进指令"
    # 这类问题时把它打开（measure_jitter 那个脚本就是这么用的）。
    ENCODER_STEP_DEG = 0.0879

    def __init__(self, *a, noise=0.15, tau=0.06, obstacle_r=None,
                 load_gain=40.0, step_deg=0.0, **kw):
        self.is_open = True
        self.sent = []
        self.noise = noise
        self.tau = tau
        self.obstacle_r = obstacle_r
        self.load_gain = load_gain
        self.step_deg = float(step_deg)      # >0 = 把反馈的关节角量化到这个步长
        self._push = 0.0            # 指令越过障碍物多少 mm
        self._rx = queue.Queue()
        self._lock = threading.Lock()

        # 目标与实际位姿
        self.cmd = {"x": 345.0, "y": 0.0, "z": 207.0, "t": 0.0, "r": 0.0, "g": 3.14}
        self.act = dict(self.cmd)
        self.torque = 1
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._sim_loop, daemon=True)
        self._t.start()

    # ------------------------------------------------------- pyserial 接口

    def setRTS(self, v): pass
    def setDTR(self, v): pass
    def reset_input_buffer(self): pass
    def flush(self): pass

    def close(self):
        self._stop.set()
        self.is_open = False
        self._rx.put(b"")

    def write(self, data):
        # 一次 write 里可能有多条指令（send_many），真固件是按行读的
        for line in data.decode().splitlines():
            if line.strip():
                self._handle(line.strip())
        return len(data)

    def _handle(self, line):
        try:
            cmd = json.loads(line)
        except json.JSONDecodeError:
            return
        with self._lock:
            self.sent.append(cmd)
        t = cmd.get("T")
        if t == 102:
            # 关节空间直驱：拿连杆正解算出对应的 xyz，再交给同一套一阶惯性跟随。
            # 这样关节模式和笛卡尔模式共用同一个"被控对象"，两边的仿真结果可比。
            qs = float(cmd.get("shoulder", 0.0))
            qe = float(cmd.get("elbow", 1.57))
            qw = float(cmd.get("wrist", 0.0))
            qb = float(cmd.get("base", 0.0))
            r = L1 * math.sin(qs) + L2 * math.sin(qs + qe)
            z = Z_BASE + L1 * math.cos(qs) + L2 * math.cos(qs + qe)
            with self._lock:
                self.cmd["x"] = r * math.cos(qb)
                self.cmd["y"] = r * math.sin(qb)
                self.cmd["z"] = z
                self.cmd["t"] = qs + qe + qw - math.pi / 2
            return
        if t in (1041, 104):
            with self._lock:
                for k in ("x", "y", "z", "t", "r", "g"):
                    if k in cmd:
                        self.cmd[k] = float(cmd[k])
        elif t == 210:
            self.torque = int(cmd.get("cmd", 1))
        elif t == 105:
            self._rx.put((json.dumps(self._feedback()) + "\n").encode())

    def readline(self):
        try:
            return self._rx.get(timeout=0.05)
        except queue.Empty:
            return b""

    # ---------------------------------------------------------- 仿真核心

    def _clamp_to_reach(self, x, y, z):
        """把目标钳位到臂展之内 —— 这就是真机"够不着"的表现。"""
        r = math.hypot(x, y)
        dz = z - Z_BASE
        d = math.hypot(r, dz)
        if d <= REACH:
            return x, y, z, False
        k = REACH / d
        r2, dz2 = r * k, dz * k
        th = math.atan2(y, x)
        return r2 * math.cos(th), r2 * math.sin(th), Z_BASE + dz2, True

    def _sim_loop(self):
        dt = 1.0 / 200.0
        while not self._stop.is_set():
            with self._lock:
                cx, cy, cz, _ = self._clamp_to_reach(self.cmd["x"], self.cmd["y"], self.cmd["z"])
                if self.obstacle_r is not None:
                    r = math.hypot(cx, cy)
                    if r > self.obstacle_r:
                        # 顶住了：实际位置停在障碍物上，越过的那部分变成负载
                        self._push = r - self.obstacle_r
                        k2 = self.obstacle_r / r
                        cx, cy = cx * k2, cy * k2
                    else:
                        self._push = 0.0
                k = 1.0 - math.exp(-dt / self.tau)
                if self.torque:
                    self.act["x"] += (cx - self.act["x"]) * k
                    self.act["y"] += (cy - self.act["y"]) * k
                    self.act["z"] += (cz - self.act["z"]) * k
                    for f in ("t", "r", "g"):
                        self.act[f] += (self.cmd[f] - self.act[f]) * k
            time.sleep(dt)

    def _ik(self, x, y, z, pitch):
        """两连杆逆解，返回 (base, shoulder, elbow, wrist)，弧度。"""
        base = math.atan2(y, x)
        r = math.hypot(x, y)
        dz = z - Z_BASE
        d = min(math.hypot(r, dz), REACH)
        c = (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)
        interior = math.acos(max(-1.0, min(1.0, c)))
        elbow = math.pi - interior                    # 伸直 = 0，折叠 = pi
        ca = (d * d + L1 * L1 - L2 * L2) / (2 * d * L1) if d > 1e-6 else 1.0
        alpha = math.acos(max(-1.0, min(1.0, ca)))
        shoulder = math.pi / 2 - (math.atan2(dz, r) + alpha)
        wrist = max(-1.57, min(1.57, pitch - (shoulder + elbow - math.pi / 2)))
        return base, shoulder, elbow, wrist

    def _feedback(self):
        with self._lock:
            a = dict(self.act)
        n = self.noise
        x = a["x"] + random.gauss(0, n)
        y = a["y"] + random.gauss(0, n)
        z = a["z"] + random.gauss(0, n)
        b, s, e, t = self._ik(a["x"], a["y"], a["z"], a["t"])
        jn = n * 0.002
        if self.step_deg > 0:
            # 量化到编码器步长：真机上这是抖动的主要来源之一
            q = math.radians(self.step_deg)
            b, s, e, t = (round(v / q) * q for v in (b, s, e, t))
        # 顶住障碍物时负载上涨。base 恒为 0，和真机一致。
        push = self._push * self.load_gain
        return {
            "T": 1051, "x": round(x, 4), "y": round(y, 4), "z": round(z, 4),
            "tit": round(a["t"] + random.gauss(0, jn), 6),
            "b": round(b + random.gauss(0, jn), 6),
            "s": round(s + random.gauss(0, jn), 6),
            "e": round(e + random.gauss(0, jn), 6),
            "t": round(t + random.gauss(0, jn), 6),
            "r": round(a["r"], 6), "g": round(a["g"], 6),
            "tB": 0, "tS": round(90 + push), "tE": round(60 + push),
            "tT": round(20 + push * 0.5), "tR": 8, "tG": -5,
            "torswitchB": self.torque, "torswitchS": self.torque, "torswitchE": self.torque,
            "torswitchT": self.torque, "torswitchR": self.torque, "torswitchG": self.torque,
            "v": 1210,
        }

    # ------------------------------------------------------------ 测试辅助

    def set_pose(self, **kw):
        with self._lock:
            for k, v in kw.items():
                self.cmd[k] = float(v)
                self.act[k] = float(v)

    def set_obstacle(self, r=None, load_gain=None):
        """在半径 r 处摆一个障碍物；r=None 撤掉。"""
        with self._lock:
            self.obstacle_r = r
            if load_gain is not None:
                self.load_gain = load_gain
            self._push = 0.0

    @property
    def push(self):
        """当前指令越过障碍物多少 mm（测试用）。"""
        return self._push

    def last(self):
        with self._lock:
            return self.sent[-1] if self.sent else None
