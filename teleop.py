# -*- coding: utf-8 -*-
"""
RoArm-M3 键盘遥操作（有线）。

    py teleop.py            # 自动探测串口
    py teleop.py COM20

按键：
  笛卡尔模式（默认，末端 mm）
    w / s   X 前 / 后        a / d   Y 左 / 右        r / f   Z 上 / 下
    t / g   俯仰 pitch +/-   q / e   翻转 roll  +/-
  关节模式（按 m 切换）
    1~6 选关节，w / s 增减该关节角度
  通用
    z / x   夹爪 闭合 / 张开      [ / ]   步长 减小 / 增大
    h       回初始位姿            p       打印当前位姿
    c       用实际反馈同步目标值（撞到限位后用）
    o       扭矩锁 开/关
    ESC     退出
"""

import argparse
import math
import sys
import time

from roarm_m3 import RoArmM3, Joint

# ------------------------------------------------------------- 跨平台读键

if sys.platform == "win32":
    import msvcrt

    def getkey():
        if not msvcrt.kbhit():
            return None
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):      # 功能键 / 方向键，吃掉第二个字节
            msvcrt.getwch()
            return None
        return ch
else:
    import select
    import termios
    import tty

    _old_term = None

    def _setup_tty():
        global _old_term
        _old_term = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

    def _restore_tty():
        if _old_term is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, _old_term)

    def getkey():
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None


class Teleop:
    XYZ_STEP = 5.0          # mm
    ANG_STEP = math.radians(3)   # 弧度
    JOINT_STEP = math.radians(3)

    def __init__(self, arm):
        self.arm = arm
        self.joint_mode = False
        self.sel_joint = Joint.BASE
        self.scale = 1.0
        self.torque_on = True
        self.sync()

    # 从实际反馈同步内部目标值，避免累计误差 / 撞限位后失同步
    def sync(self):
        fb = self.arm.feedback()
        self.x, self.y, self.z = fb["x"], fb["y"], fb["z"]
        self.t, self.r, self.g = fb["t"], fb["r"], fb["g"]
        self.j = {int(k): float(fb[v]) for k, v in
                  {Joint.BASE: "b", Joint.SHOULDER: "s", Joint.ELBOW: "e",
                   Joint.WRIST: "t", Joint.ROLL: "r", Joint.HAND: "g"}.items()}

    def push(self):
        if self.joint_mode:
            self.arm.joints(base=self.j[1], shoulder=self.j[2], elbow=self.j[3],
                            wrist=self.j[4], roll=self.j[5], hand=self.j[6],
                            spd=0, acc=10)
        else:
            self.arm.move_xyz_direct(self.x, self.y, self.z, self.t, self.r, self.g)

    def status(self):
        mode = f"关节[{self.sel_joint.name}]" if self.joint_mode else "笛卡尔"
        if self.joint_mode:
            body = " ".join(f"{Joint(i).name[:2]}:{math.degrees(v):7.2f}" for i, v in self.j.items())
        else:
            body = (f"x:{self.x:7.1f} y:{self.y:7.1f} z:{self.z:7.1f} "
                    f"t:{math.degrees(self.t):6.1f} r:{math.degrees(self.r):6.1f} "
                    f"g:{math.degrees(self.g):6.1f}")
        return f"[{mode}] step x{self.scale:.1f} | {body}    "

    def handle(self, key):
        """返回 False 表示退出。"""
        k = key.lower()
        xyz = self.XYZ_STEP * self.scale
        ang = self.ANG_STEP * self.scale
        jst = self.JOINT_STEP * self.scale
        moved = True

        if key == "\x1b":                       # ESC
            return False
        elif k == "m":
            self.joint_mode = not self.joint_mode
            self.sync()
            moved = False
        elif k in "123456" and self.joint_mode:
            self.sel_joint = Joint(int(k))
            moved = False
        elif k == "w":
            if self.joint_mode:
                self.j[int(self.sel_joint)] += jst
            else:
                self.x += xyz
        elif k == "s":
            if self.joint_mode:
                self.j[int(self.sel_joint)] -= jst
            else:
                self.x -= xyz
        elif k == "a":
            self.y += xyz
        elif k == "d":
            self.y -= xyz
        elif k == "r":
            self.z += xyz
        elif k == "f":
            self.z -= xyz
        elif k == "t":
            self.t += ang
        elif k == "g":
            self.t -= ang
        elif k == "q":
            self.r += ang
        elif k == "e":
            self.r -= ang
        elif k == "z":
            self.g = max(1.08, self.g - ang * 2)
            self.j[6] = self.g
        elif k == "x":
            self.g = min(3.14, self.g + ang * 2)
            self.j[6] = self.g
        elif k == "[":
            self.scale = max(0.2, self.scale - 0.2)
            moved = False
        elif k == "]":
            self.scale = min(5.0, self.scale + 0.2)
            moved = False
        elif k == "h":
            self.arm.move_init()
            self.sync()
            moved = False
        elif k == "c":
            self.sync()
            moved = False
        elif k == "o":
            self.torque_on = not self.torque_on
            self.arm.torque(self.torque_on)
            moved = False
        elif k == "p":
            p = self.arm.pose()
            print(f"\n  xyz={p['xyz']}  {p['joints_deg']}  {p['voltage']:.2f}V")
            moved = False
        else:
            moved = False

        if moved:
            self.push()
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default=None)
    args = ap.parse_args()

    if sys.platform != "win32":
        _setup_tty()
    try:
        with RoArmM3(args.port) as arm:
            print(__doc__)
            print(f"已连接 {arm.port}\n")
            tele = Teleop(arm)
            while True:
                key = getkey()
                if key is not None and not tele.handle(key):
                    break
                print("\r" + tele.status(), end="", flush=True)
                time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        if sys.platform != "win32":
            _restore_tty()
        print("\n退出")


if __name__ == "__main__":
    main()
