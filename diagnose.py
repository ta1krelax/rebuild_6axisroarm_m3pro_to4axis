# -*- coding: utf-8 -*-
"""
RoArm-M3 串口连不上时的诊断工具。

    py diagnose.py            # 自动找 CP2102
    py diagnose.py COM4

依次检查：
  1. 端口能否打开（是否被别的程序占用）
  2. 上电后是否有主动上报的数据
  3. 发 {"T":105} 有没有回复
  4. 复位 ESP32 后有没有启动日志
  5. 换其它波特率试（判断是不是波特率不对）
  6. 换行符换成 \\r\\n 再试
"""

import json
import sys
import time

import serial
from serial.tools import list_ports


def show(label, data):
    if not data:
        print(f"    {label}: (无数据)")
        return False
    print(f"    {label}: 收到 {len(data)} 字节")
    try:
        text = data.decode("utf-8")
        printable = sum(1 for c in text if c.isprintable() or c in "\r\n")
        print(f"      解码: {text.strip()[:300]}")
        if printable / max(1, len(text)) < 0.7:
            print("      ！可打印字符太少，像是波特率不对")
    except UnicodeDecodeError:
        print(f"      原始: {data[:120]!r}")
        print("      ！无法按 UTF-8 解码，多半是波特率不对或线路干扰")
    return True


def listen(ser, seconds, label):
    end = time.time() + seconds
    buf = b""
    while time.time() < end:
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
        else:
            time.sleep(0.02)
    return show(label, buf)


def link_throughput(port):
    """量固件的反馈吞吐 —— 闭环控制能跑多快由它决定。

    健康的整机大约能到 10Hz 以上。如果只有几赫兹，最常见的原因是
    总线上少了舵机：固件每轮都要等缺失 ID 超时，一次几十上百毫秒。
    """
    print()
    print("=" * 66)
    print("步骤 6  链路吞吐（决定闭环能跑多快）")
    print("=" * 66)
    ser = serial.Serial(port, 115200, timeout=0.3, dsrdtr=None)
    ser.setRTS(False)
    ser.setDTR(False)

    print("  先静默 4 秒，看固件有没有积压没吐完…")
    t0 = time.time()
    backlog = 0
    while time.time() - t0 < 4.0:
        if ser.readline().strip():
            backlog += 1
    if backlog > 4:
        print(f"  ！静默期还收到 {backlog} 帧，固件里有积压。等它排空或给机械臂断电重启。")
    else:
        print(f"  静默期收到 {backlog} 帧，正常")

    # 从一帧反馈里找"总线上少了舵机"的指纹：
    # 读不到的 ID，固件报出来的扭矩位会是 0，而正常在线的是 1。
    ser.reset_input_buffer()
    ser.write(b'{"T":105}\n')
    end = time.time() + 2.0
    frame = None
    while time.time() < end:
        line = ser.readline()
        if b'"T":1051' in line:
            try:
                frame = json.loads(line.decode())
            except Exception:
                pass
            break
    if frame:
        names = {"torswitchB": "base", "torswitchS": "shoulder", "torswitchE": "elbow",
                 "torswitchT": "wrist", "torswitchR": "roll", "torswitchG": "gripper"}
        off = [n for k, n in names.items() if frame.get(k) == 0]
        on = [n for k, n in names.items() if frame.get(k) == 1]
        if off:
            print(f"  ！扭矩位为 0 的关节: {', '.join(off)}（在线的: {', '.join(on)}）")
            print("    如果你并没有手动关它们的扭矩，那就是固件根本读不到这些 ID —— "
                  "舵机被拆了或没接上总线。")

    ser.reset_input_buffer()
    print("  连发 15 次 {\"T\":105}，统计能收到几帧反馈…")
    t0 = time.time()
    n = 0
    for _ in range(15):
        ser.write(b'{"T":105}\n')
        end = time.time() + 0.25
        while time.time() < end:
            if b'"T":1051' in ser.readline():
                n += 1
                break
    el = time.time() - t0
    rate = n / el if el else 0
    print(f"  {n}/15 帧，用时 {el:.1f}s  ->  约 {rate:.1f} Hz")
    if rate >= 10:
        print("  [√] 吞吐正常，闭环可以跑到 20Hz 以上")
    elif rate >= 5:
        print("  [!] 吞吐偏低，闭环建议不要超过 10Hz")
    else:
        print(f"  [X] 吞吐只有 {rate:.1f}Hz，闭环带宽严重不足。")
        print("      最常见原因：总线上少了舵机（拆过 roll / 夹爪？）。")
        print("      固件每轮都要等缺失 ID 超时，一次几十到上百毫秒。")
        print("      办法：把舵机接回总线（可以只接线不装到臂上，避免末端负载），")
        print("            或者把控制频率降到 4~6Hz 并主要依靠前馈。")
    ser.close()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else None

    print("=" * 66)
    print("步骤 1  枚举串口")
    print("=" * 66)
    found = None
    for p in list_ports.comports():
        mark = ""
        if (p.vid, p.pid) == (0x10C4, 0xEA60):
            mark = "  <- CP2102，机械臂应该是这个"
            found = found or p.device
        elif (p.vid, p.pid) in ((0x1A86, 0x7523), (0x1A86, 0x55D4)):
            mark = "  <- CH340/CH9102"
            found = found or p.device
        print(f"  {p.device:8s} {p.description}{mark}")
    port = port or found
    if not port:
        print("\n没找到 USB 转串口设备。检查 USB 线是否插好、是否是数据线而不是纯充电线。")
        return
    print(f"\n使用端口: {port}")

    print()
    print("=" * 66)
    print("步骤 2  打开端口（RTS/DTR 拉低，避免复位 ESP32）")
    print("=" * 66)
    try:
        ser = serial.Serial(port, 115200, timeout=0.2, dsrdtr=None)
    except serial.SerialException as exc:
        print(f"  打不开: {exc}")
        print("  → 端口被占用。关掉 Arduino 串口监视器 / 官方 serial_simple_ctrl.py /")
        print("    另一个 roarm_gui.py 窗口 / 任何串口助手，再试。")
        return
    ser.setRTS(False)
    ser.setDTR(False)
    ser.reset_input_buffer()
    print("  打开成功")

    got_any = False

    print()
    print("=" * 66)
    print("步骤 3  被动监听 2 秒（看有没有主动上报）")
    print("=" * 66)
    got_any |= listen(ser, 2.0, "被动监听")

    print()
    print("=" * 66)
    print('步骤 4  发送 {"T":105} 请求反馈')
    print("=" * 66)
    for i in range(3):
        ser.reset_input_buffer()
        ser.write(b'{"T":105}\n')
        ser.flush()
        print(f"  第 {i + 1} 次:")
        got_any |= listen(ser, 1.5, "回复")

    print()
    print("=" * 66)
    print("步骤 5  复位 ESP32（脉冲 DTR/RTS），看有没有启动日志")
    print("=" * 66)
    ser.setDTR(False)
    ser.setRTS(True)          # EN 拉低 = 复位
    time.sleep(0.15)
    ser.setRTS(False)         # 释放
    got_any |= listen(ser, 4.0, "启动日志")
    ser.close()

    if got_any:
        link_throughput(port)
        return

    print()
    print("=" * 66)
    print("步骤 6  换波特率试（判断是不是波特率不对）")
    print("=" * 66)
    for baud in (9600, 57600, 74880, 230400, 460800, 921600):
        try:
            s = serial.Serial(port, baud, timeout=0.2, dsrdtr=None)
            s.setRTS(False)
            s.setDTR(False)
            s.reset_input_buffer()
            s.write(b'{"T":105}\n')
            s.flush()
            print(f"  {baud}:")
            listen(s, 1.0, "   回复")
            s.close()
        except serial.SerialException as exc:
            print(f"  {baud}: 打不开 ({exc})")

    print()
    print("=" * 66)
    print("步骤 7  换成 \\r\\n 结尾再试 115200")
    print("=" * 66)
    s = serial.Serial(port, 115200, timeout=0.2, dsrdtr=None)
    s.setRTS(False)
    s.setDTR(False)
    s.reset_input_buffer()
    s.write(b'{"T":105}\r\n')
    s.flush()
    listen(s, 1.5, "回复")
    s.close()

    print()
    print("=" * 66)
    print("结论：完全收不到任何数据。按可能性排序：")
    print("=" * 66)
    print("""
  1) 【最常见】机械臂没接 12V 电源。
     USB 只给 CP2102 供电，所以电脑能认出串口，但 ESP32 主控是靠 12V
     电源供电的，没插电源它根本没在运行。
     → 插上随机附带的 12V 电源适配器，驱动板上的电源指示灯应该亮。

  2) USB-C 插错口了。
     驱动板上有多个 Type-C 口（一个是给主控 ESP32 的 UART，另一个可能是
     副控/雷达）。换另一个口试试，看设备管理器里 COM 号是否变化。

  3) 驱动板上的 UART 拨码开关 / 跳线不在正确位置（如果你的板子有）。

  4) 主控固件被刷坏或没有固件。
     → 用 wiki 下载区的 RoArm-M3_FACTORY 初始化工具重新烧录。

  5) USB 线是纯充电线，没有数据线芯（但这种情况一般连 COM 口都不会出现）。
""")


if __name__ == "__main__":
    main()
