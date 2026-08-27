# -*- coding: utf-8 -*-
"""
RoArm-M3 有线控制示例。

    py demo.py                 # 自动探测串口
    py demo.py COM20           # 指定串口
    py demo.py COM20 --debug   # 顺便打印收发的原始 JSON

每一步都会等你回车再执行，方便随时 Ctrl+C 停下。
"""

import argparse
import math
import time

from roarm_m3 import RoArmM3, Joint, Axis


def step(title):
    input(f"\n== {title}（回车执行，Ctrl+C 退出）")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default=None)
    ap.add_argument("--debug", action="store_true")
    args = ap.parse_args()

    with RoArmM3(args.port, debug=args.debug) as arm:
        print(f"已连接：{arm.port} @ {arm.baudrate}")

        # ---------------------------------------------------------- 1. 读状态
        step("读取当前位姿")
        p = arm.pose()
        print(f"  末端坐标 xyz = {p['xyz']} mm")
        for k, v in p["joints_deg"].items():
            print(f"  {k:9s} {v:8.2f}deg   负载 {p['loads'][k]}")
        print(f"  母线电压 = {p['voltage']:.2f} V")

        # ---------------------------------------------------------- 2. 回原点
        step("回初始位姿 T:100")
        arm.move_init()
        print("  已到位")

        # ------------------------------------------------------ 3. 单关节控制
        step("底座左右各转 30 度（单关节角度控制 T:121）")
        arm.joint_deg(Joint.BASE, 30, spd=40)
        arm.wait_until_settled()
        arm.joint_deg(Joint.BASE, -30, spd=40)
        arm.wait_until_settled()
        arm.joint_deg(Joint.BASE, 0, spd=40)
        arm.wait_until_settled()

        # ------------------------------------------------------ 4. 全关节控制
        step("六轴联动到一个姿态（全关节角度控制 T:122）")
        arm.joints_deg(b=0, s=-20, e=70, t=20, r=0, h=180, spd=30, acc=10)
        arm.wait_until_settled()

        # ------------------------------------------------------ 5. 夹爪
        step("夹爪开合三次（T:106）")
        for _ in range(3):
            arm.close_gripper()
            time.sleep(0.8)
            arm.open_gripper()
            time.sleep(0.8)

        # -------------------------------------------------- 6. 笛卡尔空间控制
        step("末端在笛卡尔空间走一个方块（T:104，带速度曲线）")
        x0, z0 = 250.0, 200.0
        square = [(x0, -60, z0), (x0, 60, z0), (x0, 60, z0 + 90), (x0, -60, z0 + 90), (x0, -60, z0)]
        for (x, y, z) in square:
            print(f"  -> ({x:.0f}, {y:.0f}, {z:.0f})")
            arm.move_xyz(x, y, z, t=0, r=0, g=3.14, spd=0.25)
            arm.wait_until_settled()

        # ------------------------------------- 7. 高频直接控制：画一个圆
        step("高频下发 T:1041 画圆（非阻塞、无插值，20 Hz）")
        cx, cz, rad = 250.0, 250.0, 60.0
        for i in range(120):
            a = 2 * math.pi * i / 60.0
            arm.move_xyz_direct(cx, rad * math.cos(a), cz + rad * math.sin(a), t=0, r=0, g=3.14)
            time.sleep(0.05)

        # ---------------------------------------------------------- 8. LED
        step("LED 呼吸一次（T:114）")
        for v in list(range(0, 256, 8)) + list(range(255, -1, -8)):
            arm.led(v)
            time.sleep(0.01)
        arm.led(0)

        # -------------------------------------------------- 9. 拖动示教（可选）
        step("关闭扭矩锁 5 秒，可用手拖动机械臂并实时打印角度（T:210）")
        arm.torque(False)
        t_end = time.time() + 5
        while time.time() < t_end:
            d = arm.pose()["joints_deg"]
            print("  " + " ".join(f"{k[:2]}:{v:7.2f}" for k, v in d.items()), end="\r")
            time.sleep(0.1)
        print()
        arm.torque(True)
        print("  扭矩锁已恢复")

        step("回初始位姿并结束")
        arm.move_init()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已中断")
