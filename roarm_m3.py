# -*- coding: utf-8 -*-
"""
RoArm-M3 / RoArm-M3-Pro 有线（UART / USB Type-C）Python 控制库

协议来源：Waveshare 官方 wiki
  https://www.waveshare.net/wiki/RoArm-M3
  https://www.waveshare.net/wiki/RoArm-M3-S_机械臂控制
  https://www.waveshare.net/wiki/RoArm-M3-S_Python串口通信控制

通信方式：USB Type-C 直连 ESP32，115200 8N1，一行一条 JSON，换行符结尾；
         机械臂的回复同样是一行一条 JSON。

用法::

    from roarm_m3 import RoArmM3

    with RoArmM3("COM20") as arm:          # 端口留空则自动探测
        print(arm.feedback())              # 读取当前位姿
        arm.move_init()                    # 回初始位姿
        arm.joints_deg(b=0, s=0, e=90, t=0, r=0, h=180, spd=30)
        arm.move_xyz(x=235, y=0, z=234, t=0, r=0, g=3.14, spd=0.25)
        arm.gripper_deg(90)                # 夹爪
"""

from __future__ import annotations

import json
import math
import queue
import threading
import time
from enum import IntEnum

import serial
from serial.tools import list_ports

__all__ = [
    "RoArmM3", "Joint", "Axis", "CMD", "JOINT_LIMITS_RAD",
    "RoArmError", "RoArmTimeout", "find_arm_ports",
]

BAUDRATE = 115200

# 板载 USB 转串口芯片（CP2102 / CH340）的 VID:PID，用于自动找端口
_KNOWN_VID_PID = {
    (0x10C4, 0xEA60),  # Silicon Labs CP2102
    (0x1A86, 0x7523),  # WCH CH340
    (0x1A86, 0x55D4),  # WCH CH9102
    (0x303A, 0x1001),  # Espressif 原生 USB
}


class RoArmError(RuntimeError):
    """通用错误。"""


class RoArmTimeout(RoArmError):
    """在超时时间内没有收到期望的回复。"""


class Joint(IntEnum):
    """关节编号（T:101 / T:121 的 joint 字段，1~6）。"""
    BASE = 1        # 底座回转
    SHOULDER = 2    # 肩
    ELBOW = 3       # 肘
    WRIST = 4       # 腕俯仰（pitch）
    ROLL = 5        # 腕回转（roll）
    HAND = 6        # 夹爪


class Axis(IntEnum):
    """笛卡尔轴编号（T:103 / T:123 坐标模式的 axis 字段，1~6）。"""
    X = 1
    Y = 2
    Z = 3
    PITCH = 4       # t
    ROLL = 5        # r
    GRIPPER = 6     # g


class CMD(IntEnum):
    """官方 json_cmd.h 中的 T 值。"""
    MOVE_INIT = 100             # 回初始位姿（阻塞）
    SINGLE_JOINT_CTRL = 101     # 单关节，弧度
    JOINTS_RAD_CTRL = 102       # 全关节，弧度
    SINGLE_AXIS_CTRL = 103      # 单轴笛卡尔（阻塞，逆解）
    XYZT_GOAL_CTRL = 104        # 笛卡尔目标位姿，带速度曲线（阻塞，逆解）
    SERVO_RAD_FEEDBACK = 105    # 请求反馈 -> 回复 T:1051
    EOAT_HAND_CTRL = 106        # 夹爪，弧度
    SET_JOINT_PID = 108
    RESET_PID = 109
    DYNAMIC_ADAPTATION = 112    # 动态外力自适应
    LIGHT_CTRL = 114            # LED 亮度 0~255
    SINGLE_JOINT_ANGLE = 121    # 单关节，角度
    JOINTS_ANGLE_CTRL = 122     # 全关节，角度
    CONSTANT_CTRL = 123         # 连续（点动）控制
    TORQUE_CTRL = 210           # 扭矩锁开关
    SET_SERVO_MIDDLE = 502      # 设置舵机中位（id 11~17）
    XYZT_DIRECT_CTRL = 1041     # 笛卡尔直接控制（非阻塞、无插值）
    FEEDBACK_REPLY = 1051       # 反馈回复的 T 值


# 关节软限位（弧度）。数值取自官方 wiki 的“机械臂参数”一节。
# 注意：ELBOW 官方只写了“180°、初始 1.57”，此处按 0 ~ 3.14 处理；
# 如果你的实机能超出该范围，把 arm.clamp = False 关掉软限位即可。
JOINT_LIMITS_RAD = {
    Joint.BASE:     (-3.14, 3.14),
    Joint.SHOULDER: (-1.57, 1.57),
    Joint.ELBOW:    (0.0, 3.14),
    Joint.WRIST:    (-1.57, 1.57),
    Joint.ROLL:     (-3.14, 3.14),
    Joint.HAND:     (1.08, 3.14),   # 3.14 = 张开，1.08 = 闭合
}

# 反馈里各关节角度对应的字段名
_FB_JOINT_KEYS = {
    Joint.BASE: "b", Joint.SHOULDER: "s", Joint.ELBOW: "e",
    Joint.WRIST: "t", Joint.ROLL: "r", Joint.HAND: "g",
}


def find_arm_ports():
    """返回可能是机械臂的串口列表，按可信度排序（VID/PID 命中的排前面）。"""
    hits, others = [], []
    for p in list_ports.comports():
        if (p.vid, p.pid) in _KNOWN_VID_PID:
            hits.append(p.device)
        elif p.vid is not None:
            others.append(p.device)
    return hits + others


class RoArmM3:
    """RoArm-M3 / M3-Pro 串口控制器。线程安全，自带后台接收线程。"""

    def __init__(self, port=None, baudrate=BAUDRATE, timeout=1.0,
                 clamp=True, debug=False, on_message=None, connect=True):
        """
        :param port:      串口号，如 "COM20" / "/dev/ttyUSB0"；None 表示自动探测
        :param clamp:     是否按 JOINT_LIMITS_RAD 做软限位裁剪
        :param debug:     打印收发的每一行原始数据
        :param on_message: 回调 fn(dict)，每收到一条 JSON 就调用一次
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.clamp = clamp
        self.debug = debug
        self.on_message = on_message

        self._ser = None
        self._rx_thread = None
        self._stop = threading.Event()
        self._write_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._waiters = []          # [(t_value_or_None, Queue)]
        self._latest = {}           # {T: 最近一条该类型的消息}
        self._last_raw = None

        if connect:
            self.connect()

    # ------------------------------------------------------------------ 连接

    def connect(self):
        if self._ser is not None and self._ser.is_open:
            return self
        if self.port is None:
            candidates = find_arm_ports()
            if not candidates:
                raise RoArmError("没有找到任何串口设备，请检查 USB 线和 CP2102 驱动")
            self.port = candidates[0]

        self._ser = serial.Serial(self.port, baudrate=self.baudrate,
                                  timeout=self.timeout, dsrdtr=None)
        # ESP32 的 EN/BOOT 挂在 RTS/DTR 上，必须拉低，否则打开串口会复位主控
        try:
            self._ser.setRTS(False)
            self._ser.setDTR(False)
        except Exception:
            pass
        self._ser.reset_input_buffer()

        self._stop.clear()
        self._rx_thread = threading.Thread(target=self._reader, name="roarm-rx", daemon=True)
        self._rx_thread.start()
        return self

    def close(self):
        self._stop.set()
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=2.0)
            self._rx_thread = None
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    def __enter__(self):
        return self.connect()

    def __exit__(self, exc_type, exc, tb):
        self.close()

    @property
    def is_open(self):
        return self._ser is not None and self._ser.is_open

    # ------------------------------------------------------------ 收发底层

    def _reader(self):
        while not self._stop.is_set():
            try:
                raw = self._ser.readline()
            except Exception:
                break
            if not raw:
                continue
            text = raw.decode("utf-8", errors="replace").strip()
            if not text:
                continue
            if self.debug:
                print(f"<< {text}")
            with self._state_lock:
                self._last_raw = text
            try:
                msg = json.loads(text)
            except json.JSONDecodeError:
                continue            # 开机日志之类的非 JSON 行，忽略
            if not isinstance(msg, dict):
                continue
            self._dispatch(msg)

    def _dispatch(self, msg):
        t = msg.get("T")
        with self._state_lock:
            if t is not None:
                self._latest[t] = msg
            hit = [w for w in self._waiters if w[0] is None or w[0] == t]
            for w in hit:
                self._waiters.remove(w)
        for _, q in hit:
            q.put(msg)
        if self.on_message is not None:
            try:
                self.on_message(msg)
            except Exception:
                pass

    def send(self, cmd, expect=None, timeout=3.0):
        """
        发送一条 JSON 指令。

        :param cmd:     dict，例如 {"T":102,"base":0,...}
        :param expect:  期望回复的 T 值；None 表示不等待回复
        :returns:       expect 为 None 时返回 None，否则返回回复的 dict
        """
        if not self.is_open:
            raise RoArmError("串口未打开，请先 connect()")
        payload = json.dumps(cmd, separators=(",", ":"))

        q = None
        if expect is not None:
            q = queue.Queue(maxsize=1)
            with self._state_lock:
                self._waiters.append((int(expect), q))

        if self.debug:
            print(f">> {payload}")
        with self._write_lock:
            # 不调 flush()：它会阻塞等驱动把数据真正送出去，配上 CP210x 的
            # 延迟定时器一拍能卡几十毫秒，把控制循环的节拍打乱。
            # 数据交给操作系统缓冲即可，顺序不受影响。
            self._ser.write(payload.encode("utf-8") + b"\n")

        if q is None:
            return None
        try:
            return q.get(timeout=timeout)
        except queue.Empty:
            with self._state_lock:
                self._waiters = [w for w in self._waiters if w[1] is not q]
            raise RoArmTimeout(f"等待 T:{int(expect)} 回复超时（{timeout}s）：{payload}")

    def send_many(self, cmds):
        """把多条指令拼成一次 write 发出去。

        控制循环里每拍要发"运动指令 + 反馈请求"，分两次写就是两次系统调用、
        两次 USB 事务；合成一次能明显降低串口占用和抖动。
        """
        if not self.is_open:
            raise RoArmError("串口未打开，请先 connect()")
        blob = b"".join(json.dumps(c, separators=(",", ":")).encode("utf-8") + b"\n"
                        for c in cmds)
        if self.debug:
            print(f">> {blob!r}")
        with self._write_lock:
            self._ser.write(blob)

    def send_raw(self, line, expect=None, timeout=3.0):
        """直接发一行字符串（自己拼好的 JSON）。"""
        return self.send(json.loads(line), expect=expect, timeout=timeout)

    @property
    def last_raw(self):
        with self._state_lock:
            return self._last_raw

    def latest(self, t_value=CMD.FEEDBACK_REPLY):
        """取最近收到的一条指定 T 值的消息，不阻塞、不等待。

        控制循环里用这个读反馈：自己按节拍发 T:105，下一拍来取结果，
        就不会被 send(expect=...) 的等待卡住。
        """
        with self._state_lock:
            return self._latest.get(int(t_value))

    # ---------------------------------------------------------------- 反馈

    def feedback(self, timeout=3.0):
        """T:105 —— 请求一次完整反馈，返回 T:1051 的 dict。

        字段：x/y/z 末端坐标(mm)，tit/b/s/e/t/r/g 各关节角度(弧度)，
             tB..tG 各关节负载，torswitchB..G 扭矩锁状态，v 电压(0.01V)。
        """
        return self.send({"T": int(CMD.SERVO_RAD_FEEDBACK)},
                         expect=CMD.FEEDBACK_REPLY, timeout=timeout)

    def pose(self, timeout=3.0):
        """返回整理过的位姿：xyz / 各关节弧度 / 各关节角度 / 负载 / 扭矩锁 / 电压。"""
        fb = self.feedback(timeout=timeout)
        rad = {j.name.lower(): float(fb.get(k, 0.0)) for j, k in _FB_JOINT_KEYS.items()}
        return {
            "xyz": (fb.get("x"), fb.get("y"), fb.get("z")),
            "joints_rad": rad,
            "joints_deg": {k: math.degrees(v) for k, v in rad.items()},
            "loads": {k: fb.get(v) for k, v in
                      {"base": "tB", "shoulder": "tS", "elbow": "tE",
                       "wrist": "tT", "roll": "tR", "hand": "tG"}.items()},
            "torque_on": {k: fb.get(v) for k, v in
                          {"base": "torswitchB", "shoulder": "torswitchS", "elbow": "torswitchE",
                           "wrist": "torswitchT", "roll": "torswitchR", "hand": "torswitchG"}.items()},
            "voltage": (fb.get("v") or 0) / 100.0,
            "raw": fb,
        }

    def wait_until_settled(self, tol=0.01, stable_rounds=3, timeout=15.0, poll=0.12):
        """轮询反馈，直到各关节角度连续 stable_rounds 次变化都小于 tol（弧度）。

        T:1041 / T:101 之类的非阻塞指令发完就返回，需要靠这个等运动结束。
        """
        deadline = time.time() + timeout
        prev, stable = None, 0
        while time.time() < deadline:
            cur = self.pose()["joints_rad"]
            if prev is not None and all(abs(cur[k] - prev[k]) < tol for k in cur):
                stable += 1
                if stable >= stable_rounds:
                    return cur
            else:
                stable = 0
            prev = cur
            time.sleep(poll)
        raise RoArmTimeout(f"等待机械臂停稳超时（{timeout}s）")

    # ------------------------------------------------------------ 关节控制

    def _clamp(self, joint, rad):
        if not self.clamp:
            return float(rad)
        lo, hi = JOINT_LIMITS_RAD[Joint(joint)]
        return max(lo, min(hi, float(rad)))

    def move_init(self, wait=True, timeout=20.0):
        """T:100 —— 所有关节回初始位姿（固件内部阻塞执行）。"""
        self.send({"T": int(CMD.MOVE_INIT)})
        if wait:
            time.sleep(0.3)
            try:
                self.wait_until_settled(timeout=timeout)
            except RoArmTimeout:
                pass
        return self

    def joint(self, joint, rad, spd=0, acc=10):
        """T:101 —— 单关节，弧度。spd=0 为最大速度，acc 单位 100 步/s^2（0~254）。"""
        j = int(Joint(joint))
        return self.send({"T": int(CMD.SINGLE_JOINT_CTRL), "joint": j,
                          "rad": self._clamp(j, rad), "spd": int(spd), "acc": int(acc)})

    def joint_deg(self, joint, angle, spd=10, acc=10):
        """T:121 —— 单关节，角度制。spd 单位 °/s，acc 单位 °/s^2。"""
        j = int(Joint(joint))
        ang = math.degrees(self._clamp(j, math.radians(angle)))
        return self.send({"T": int(CMD.SINGLE_JOINT_ANGLE), "joint": j,
                          "angle": round(ang, 3), "spd": int(spd), "acc": int(acc)})

    def joints(self, base=0.0, shoulder=0.0, elbow=1.57, wrist=0.0,
               roll=0.0, hand=3.14, spd=0, acc=10):
        """T:102 —— 六个关节一起走，弧度制。"""
        return self.send({
            "T": int(CMD.JOINTS_RAD_CTRL),
            "base": self._clamp(Joint.BASE, base),
            "shoulder": self._clamp(Joint.SHOULDER, shoulder),
            "elbow": self._clamp(Joint.ELBOW, elbow),
            "wrist": self._clamp(Joint.WRIST, wrist),
            "roll": self._clamp(Joint.ROLL, roll),
            "hand": self._clamp(Joint.HAND, hand),
            "spd": int(spd), "acc": int(acc),
        })

    def joints_deg(self, b=0.0, s=0.0, e=90.0, t=0.0, r=0.0, h=180.0, spd=10, acc=10):
        """T:122 —— 六个关节一起走，角度制。"""
        pairs = ((Joint.BASE, "b", b), (Joint.SHOULDER, "s", s), (Joint.ELBOW, "e", e),
                 (Joint.WRIST, "t", t), (Joint.ROLL, "r", r), (Joint.HAND, "h", h))
        cmd = {"T": int(CMD.JOINTS_ANGLE_CTRL), "spd": int(spd), "acc": int(acc)}
        for j, key, val in pairs:
            cmd[key] = round(math.degrees(self._clamp(j, math.radians(val))), 3)
        return self.send(cmd)

    # -------------------------------------------------------------- 夹爪

    def gripper(self, rad, spd=0, acc=0):
        """T:106 —— 夹爪，弧度。1.08=闭合，3.14=张开。"""
        return self.send({"T": int(CMD.EOAT_HAND_CTRL),
                          "cmd": self._clamp(Joint.HAND, rad),
                          "spd": int(spd), "acc": int(acc)})

    def gripper_deg(self, angle, spd=0, acc=0):
        """夹爪，角度制（约 62°~180°）。"""
        return self.gripper(math.radians(angle), spd, acc)

    def open_gripper(self, spd=0, acc=0):
        return self.gripper(3.14, spd, acc)

    def close_gripper(self, spd=0, acc=0):
        return self.gripper(1.08, spd, acc)

    # ------------------------------------------------------ 笛卡尔（逆解）

    def move_xyz(self, x, y, z, t=0.0, r=0.0, g=3.14, spd=0.25):
        """T:104 —— 末端走到 (x,y,z) mm + 姿态 t(pitch)/r(roll)/g(夹爪)，带速度曲线。

        固件内部是阻塞执行的：这条指令期间机械臂不响应新指令。
        """
        return self.send({"T": int(CMD.XYZT_GOAL_CTRL),
                          "x": float(x), "y": float(y), "z": float(z),
                          "t": float(t), "r": float(r), "g": float(g), "spd": float(spd)})

    def move_xyz_direct(self, x, y, z, t=0.0, r=0.0, g=3.14):
        """T:1041 —— 同上，但不阻塞、无插值、以最快速度过去。适合高频连续下发。"""
        return self.send({"T": int(CMD.XYZT_DIRECT_CTRL),
                          "x": float(x), "y": float(y), "z": float(z),
                          "t": float(t), "r": float(r), "g": float(g)})

    def move_axis(self, axis, pos, spd=0.25):
        """T:103 —— 只动一个笛卡尔轴（阻塞）。axis 见 Axis 枚举，pos 单位 mm 或弧度。"""
        return self.send({"T": int(CMD.SINGLE_AXIS_CTRL), "axis": int(Axis(axis)),
                          "pos": float(pos), "spd": float(spd)})

    def move_relative(self, dx=0.0, dy=0.0, dz=0.0, dt=0.0, dr=0.0, g=None, direct=True):
        """在当前位姿基础上做增量移动（先读反馈再下发绝对目标）。"""
        fb = self.feedback()
        x, y, z = fb["x"] + dx, fb["y"] + dy, fb["z"] + dz
        t, r = fb["t"] + dt, fb["r"] + dr
        gg = fb["g"] if g is None else g
        if direct:
            return self.move_xyz_direct(x, y, z, t, r, gg)
        return self.move_xyz(x, y, z, t, r, gg)

    # -------------------------------------------------------- 连续/点动控制

    def jog(self, axis, direction, spd=5, joint_mode=True):
        """T:123 —— 连续运动。direction: +1 增大 / -1 减小 / 0 停止。

        joint_mode=True 时 axis 用 Joint（角度控制），False 时用 Axis（逆解坐标控制）。
        必须显式调用 jog_stop() 才会停下来。
        """
        cmd = 0 if direction == 0 else (1 if direction > 0 else 2)
        return self.send({"T": int(CMD.CONSTANT_CTRL), "m": 0 if joint_mode else 1,
                          "axis": int(axis), "cmd": cmd, "spd": int(spd)})

    def jog_stop(self, axis=1, joint_mode=True):
        return self.jog(axis, 0, 0, joint_mode)

    # ------------------------------------------------------------ 其他设置

    def torque(self, on):
        """T:210 —— 扭矩锁。关掉之后可以用手拖动机械臂（配合 feedback 做示教）。"""
        return self.send({"T": int(CMD.TORQUE_CTRL), "cmd": 1 if on else 0})

    def dynamic_adaptation(self, mode=1, b=60, s=110, e=50, t=50, r=50, h=50):
        """T:112 —— 动态外力自适应；mode=0 关闭（各值给 1000 即恢复默认上限）。"""
        return self.send({"T": int(CMD.DYNAMIC_ADAPTATION), "mode": int(mode),
                          "b": int(b), "s": int(s), "e": int(e),
                          "t": int(t), "r": int(r), "h": int(h)})

    def set_pid(self, joint, p=16, i=0):
        """T:108 —— 设置某个关节的 PID（p 默认 16，i 默认 0）。"""
        return self.send({"T": int(CMD.SET_JOINT_PID), "joint": int(Joint(joint)),
                          "p": int(p), "i": int(i)})

    def reset_pid(self):
        """T:109 —— 所有关节 PID 恢复默认。"""
        return self.send({"T": int(CMD.RESET_PID)})

    def led(self, brightness):
        """T:114 —— 板载 LED 亮度 0~255。"""
        return self.send({"T": int(CMD.LIGHT_CTRL),
                          "led": max(0, min(255, int(brightness)))})

    def set_servo_middle(self, servo_id):
        """T:502 —— 把某个舵机的当前位置设为中位（id 11~17，仅在重新装配后使用）。"""
        return self.send({"T": int(CMD.SET_SERVO_MIDDLE), "id": int(servo_id)})


# --------------------------------------------------------------------- CLI

_SHORTCUTS = """\
简易指令（也可以直接粘贴任意 JSON）：
  fb                     读取一次原始反馈
  pose                   读取并格式化打印位姿
  init                   回初始位姿
  open / close           夹爪张开 / 闭合
  torque on|off          扭矩锁
  led <0-255>            LED 亮度
  j <1-6> <角度>         单关节角度控制
  xyz <x> <y> <z>        末端移动到坐标(mm)
  q / quit               退出
"""


def _repl(port=None, debug=False):
    arm = RoArmM3(port, debug=debug)
    print(f"已连接 {arm.port} @ {arm.baudrate}")
    print(_SHORTCUTS)
    try:
        while True:
            try:
                line = input("roarm> ").strip()
            except EOFError:
                break
            if not line:
                continue
            low = line.lower()
            try:
                if low in ("q", "quit", "exit"):
                    break
                elif low == "fb":
                    print(arm.feedback())
                elif low == "pose":
                    p = arm.pose()
                    print(f"  xyz  = {p['xyz']}")
                    print("  角度 = " + ", ".join(f"{k}:{v:7.2f}" for k, v in p["joints_deg"].items()))
                    print(f"  电压 = {p['voltage']:.2f} V")
                elif low == "init":
                    arm.move_init()
                elif low == "open":
                    arm.open_gripper()
                elif low == "close":
                    arm.close_gripper()
                elif low.startswith("torque"):
                    arm.torque(low.split()[1] in ("on", "1", "true"))
                elif low.startswith("led"):
                    arm.led(int(low.split()[1]))
                elif low.startswith("j "):
                    _, j, a = low.split()
                    arm.joint_deg(int(j), float(a), spd=30)
                elif low.startswith("xyz"):
                    _, x, y, z = low.split()
                    arm.move_xyz(float(x), float(y), float(z))
                elif line.startswith("{"):
                    arm.send_raw(line)
                else:
                    print("无法识别，输入合法 JSON 或参考上面的简易指令")
            except (RoArmError, ValueError, IndexError) as exc:
                print(f"  错误: {exc}")
    except KeyboardInterrupt:
        pass
    finally:
        arm.close()
        print("已断开")


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="RoArm-M3 串口交互控制台")
    ap.add_argument("port", nargs="?", default=None,
                    help="串口号，如 COM20 或 /dev/ttyUSB0；留空自动探测")
    ap.add_argument("-d", "--debug", action="store_true", help="打印收发原始数据")
    ap.add_argument("-l", "--list", action="store_true", help="列出可用串口后退出")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            print(f"{p.device:10s}  {p.description}  VID:PID={p.vid}:{p.pid}")
    else:
        _repl(args.port, args.debug)
