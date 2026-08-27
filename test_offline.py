# -*- coding: utf-8 -*-
"""
离线自测：用一个假串口模拟 RoArm-M3 固件，验证 JSON 报文格式和收发逻辑。
不需要连接真机。

    py test_offline.py
"""

import json
import math
import queue
import threading
import time

import roarm_m3
from roarm_m3 import RoArmM3, Joint, Axis, CMD


class FakeArmSerial:
    """模拟固件：收到 T:105 就回一条 T:1051 反馈，其余指令只记录。"""

    def __init__(self, *a, **kw):
        self.is_open = True
        self.sent = []                      # 收到的所有 JSON dict
        self._rx = queue.Queue()            # 待读回的行
        self._lock = threading.Lock()
        self.state = dict(x=344.93, y=4.76, z=206.99, tit=0.056,
                          b=0.0138, s=0.0, e=1.6153, t=0.0123, r=-0.0061, g=3.1309)

    # --- pyserial 接口 ---
    def setRTS(self, v): pass
    def setDTR(self, v): pass
    def reset_input_buffer(self): pass
    def flush(self): pass

    def close(self):
        self.is_open = False
        self._rx.put(b"")

    def write(self, data):
        # 一次 write 里可能有多条指令（send_many），真固件是按行读的
        for line in data.decode().splitlines():
            if line.strip():
                self._handle(line.strip())
        return len(data)

    def _handle(self, line):
        cmd = json.loads(line)
        with self._lock:
            self.sent.append(cmd)
        if cmd.get("T") == int(CMD.SERVO_RAD_FEEDBACK):
            fb = {"T": 1051, **self.state,
                  "tB": -44, "tS": 0, "tE": 128, "tT": 48, "tR": 32, "tG": -20,
                  "torswitchB": 1, "torswitchS": 1, "torswitchE": 1,
                  "torswitchT": 1, "torswitchR": 1, "torswitchG": 1, "v": 1210}
            self._rx.put((json.dumps(fb) + "\n").encode())

    def readline(self):
        try:
            return self._rx.get(timeout=0.05)
        except queue.Empty:
            return b""

    # --- 测试辅助 ---
    def last(self):
        with self._lock:
            return self.sent[-1] if self.sent else None


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}{(' -> ' + str(extra)) if extra else ''}")
    if not cond:
        check.failed += 1


check.failed = 0


def main():
    roarm_m3.serial.Serial = FakeArmSerial          # 打桩
    arm = RoArmM3("FAKE")
    fake = arm._ser

    print("1) 反馈解析")
    fb = arm.feedback(timeout=2.0)
    check("T:105 收到 T:1051 回复", fb.get("T") == 1051)
    p = arm.pose()
    check("xyz 解析", p["xyz"] == (344.93, 4.76, 206.99), p["xyz"])
    check("肘关节角度换算", abs(p["joints_deg"]["elbow"] - math.degrees(1.6153)) < 1e-6)
    check("电压换算 12.10V", abs(p["voltage"] - 12.10) < 1e-9, p["voltage"])

    print("2) 关节指令报文")
    arm.joints(base=0, shoulder=0, elbow=1.57, wrist=0, roll=0, hand=1.57, spd=0, acc=10)
    check("T:102 字段完整",
          fake.last() == {"T": 102, "base": 0.0, "shoulder": 0.0, "elbow": 1.57,
                          "wrist": 0.0, "roll": 0.0, "hand": 1.57, "spd": 0, "acc": 10},
          fake.last())
    arm.joints_deg(b=0, s=0, e=90, t=0, r=0, h=180, spd=10, acc=10)
    check("T:122 字段完整", fake.last()["T"] == 122 and fake.last()["e"] == 90.0, fake.last())
    arm.joint_deg(Joint.BASE, 30, spd=40)
    check("T:121 单关节", fake.last() == {"T": 121, "joint": 1, "angle": 30.0, "spd": 40, "acc": 10},
          fake.last())

    print("3) 软限位")
    arm.joint(Joint.SHOULDER, 99)
    check("肩关节被裁到 1.57", fake.last()["rad"] == 1.57, fake.last())
    arm.gripper(0.0)
    check("夹爪被裁到 1.08", fake.last()["cmd"] == 1.08, fake.last())
    arm.clamp = False
    arm.joint(Joint.SHOULDER, 99)
    check("关闭软限位后不裁剪", fake.last()["rad"] == 99.0, fake.last())
    arm.clamp = True

    print("4) 笛卡尔指令")
    arm.move_xyz(235, 0, 234, t=0, r=0, g=3.14, spd=0.25)
    check("T:104", fake.last() == {"T": 104, "x": 235.0, "y": 0.0, "z": 234.0,
                                   "t": 0.0, "r": 0.0, "g": 3.14, "spd": 0.25}, fake.last())
    arm.move_xyz_direct(235, 0, 234)
    check("T:1041", fake.last()["T"] == 1041 and "spd" not in fake.last(), fake.last())
    arm.move_axis(Axis.Z, 300, spd=0.25)
    check("T:103", fake.last() == {"T": 103, "axis": 3, "pos": 300.0, "spd": 0.25}, fake.last())
    arm.move_relative(dz=10)
    check("增量移动基于反馈", abs(fake.last()["z"] - 216.99) < 1e-6, fake.last())

    print("5) 其他指令")
    arm.torque(False)
    check("T:210 off", fake.last() == {"T": 210, "cmd": 0}, fake.last())
    arm.led(300)
    check("T:114 亮度上限 255", fake.last() == {"T": 114, "led": 255}, fake.last())
    arm.jog(Joint.BASE, -1, spd=5)
    check("T:123 反向", fake.last() == {"T": 123, "m": 0, "axis": 1, "cmd": 2, "spd": 5}, fake.last())
    arm.jog_stop(Joint.BASE)
    check("T:123 停止", fake.last()["cmd"] == 0, fake.last())
    arm.dynamic_adaptation(1, 60, 110, 50, 50, 50, 50)
    check("T:112", fake.last()["T"] == 112 and fake.last()["mode"] == 1, fake.last())
    arm.set_pid(Joint.ELBOW, 16, 0)
    check("T:108", fake.last() == {"T": 108, "joint": 3, "p": 16, "i": 0}, fake.last())
    arm.send_raw('{"T":109}')
    check("原始 JSON 透传", fake.last() == {"T": 109}, fake.last())

    print("6) 超时处理")
    t0 = time.time()
    try:
        arm.send({"T": 999}, expect=1234, timeout=0.3)
        ok = False
    except roarm_m3.RoArmTimeout:
        ok = True
    check("等不到回复抛 RoArmTimeout", ok and 0.25 < time.time() - t0 < 1.0)

    print("7) 等待停稳")
    settled = arm.wait_until_settled(tol=0.01, stable_rounds=2, timeout=3, poll=0.02)
    check("位置不变时能返回", settled is not None)

    arm.close()
    check("close 后串口关闭", not arm.is_open)

    print()
    if check.failed:
        print(f"{check.failed} 项失败")
        raise SystemExit(1)
    print("全部通过：报文格式与收发逻辑正确（未连接真机）")


if __name__ == "__main__":
    main()
