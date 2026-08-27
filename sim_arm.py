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
    def __init__(self, *a, noise=0.15, tau=0.06, **kw):
        self.is_open = True
        self.sent = []
        self.noise = noise
        self.tau = tau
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
        return {
            "T": 1051, "x": round(x, 4), "y": round(y, 4), "z": round(z, 4),
            "tit": round(a["t"] + random.gauss(0, jn), 6),
            "b": round(b + random.gauss(0, jn), 6),
            "s": round(s + random.gauss(0, jn), 6),
            "e": round(e + random.gauss(0, jn), 6),
            "t": round(t + random.gauss(0, jn), 6),
            "r": round(a["r"], 6), "g": round(a["g"], 6),
            "tB": 12, "tS": 90, "tE": 60, "tT": 20, "tR": 8, "tG": -5,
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

    def last(self):
        with self._lock:
            return self.sent[-1] if self.sent else None
