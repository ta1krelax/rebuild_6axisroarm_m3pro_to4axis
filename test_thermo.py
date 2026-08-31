# -*- coding: utf-8 -*-
"""
热电偶模块的离线测试（不需要真板子，也不需要机械臂）。

    py test_thermo.py

重点在**温度判据**：它决定"炉子到没到温、5 小时该从哪一刻开始算"，
错了就是一整炉实验白做，而且在真炉子上试错一次要几个小时。
所以这里把升温、过冲、掉温、降温实验、超时、掉线全用假时钟走一遍。
"""

import os
import sys
import tempfile
import time
import types

import thermocouple as TC

fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        fails.append(name)


def head(t):
    print(f"\n{'=' * 70}\n{t}\n{'=' * 70}")


class Clock:
    """假时钟：测试里直接把时间推着走，不用真等 5 小时。"""

    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t

    def step(self, dt):
        self.t += dt
        return self.t


def drive(gate, clock, temps, dt=1.0, age=0.0):
    """按序喂一串温度，每次推进 dt 秒。返回最后的状态。"""
    for v in temps:
        clock.step(dt)
        gate.update(v, age=age, now=clock())
    return gate.state


def main():
    head("1) 解析真板子的报文")
    # 这就是插上 COM6 嗅出来的格式：<上电毫秒>,<摄氏度>
    check("认识 <ms>,<℃>", TC.parse_line("666609,24.000") == (666609, 24.0),
          TC.parse_line("666609,24.000"))
    check("带回车也行", TC.parse_line(" 1409,24.250\r\n") == (1409, 24.25))
    check("只有温度也认", TC.parse_line("24.25") == (None, 24.25))
    check("带单位也认", TC.parse_line("24.25 C") == (None, 24.25))
    check("JSON 也认", TC.parse_line('{"temp":123.5}') == (None, 123.5),
          TC.parse_line('{"temp":123.5}'))
    check("key=value 也认", TC.parse_line("tc = 88.5") == (None, 88.5))
    check("开机噪声认不出来（返回 None）", TC.parse_line("ets Jul 29 2019") is None)
    check("空行返回 None", TC.parse_line("") is None)
    # 断偶时 MAX6675 会报满量程；这种值绝不能进曲线，更不能拿去满足温度判据
    check("超量程的值判为无效", not TC.valid_temp(3000.0))
    check("室温有效", TC.valid_temp(24.25))

    head("2) 串口读取（仿真板子）")
    tc = TC.sim_thermocouple(profile=lambda t: 25.0 + 100.0 * t)   # 100℃/s 快进
    time.sleep(1.2)
    temp, age = tc.read()
    check("读到温度", temp is not None and temp > 25.0, f"{temp}℃")
    check("数据是新的（年龄 < 0.5s）", age < 0.5, f"{age:.3f}s")
    snap = tc.snapshot()
    check("速率接近 20Hz", 12.0 <= snap["rate"] <= 25.0, f"{snap['rate']:.1f}Hz")
    check("升温趋势为正", tc.trend(10) > 10.0, f"{tc.trend(10):.1f}℃/s")
    check("量化到 0.25℃ 一档", abs(temp / TC.SENSOR_STEP - round(temp / TC.SENSOR_STEP))
          < 1e-6, temp)
    tc.close()
    check("断开后 is_open 为假", not tc.is_open)

    head("3) 记录与导出")
    rec = TC.TempRecorder(interval_s=1.0)
    rec.start()
    # 用记录器自己的起点，不要再取一次 time.monotonic() —— 两次调用之间那点
    # 微秒差会让"相对时间"这条断言偶发失败（真的偶发过一次）
    base = rec.t0_mono
    for i in range(10):                      # 0~4.5s，每 0.5s 喂一次
        rec.tick(100.0 + i, now_mono=base + i * 0.5, now_wall=1e9 + i * 0.5)
    check("按 1s 间隔记，不是每次 tick 都记", rec.count == 5, rec.count)
    rec.pause()
    rec.tick(999.0, now_mono=base + 9.0)
    check("暂停期间不记", rec.count == 5)
    rec.resume()
    rec.tick(200.0, now_mono=base + 9.5, now_wall=1e9 + 9.5)
    check("恢复后接着记", rec.count == 6)
    check("相对时间是墙钟时间（暂停那段照算）",
          abs(rec.rows[-1][1] - 9.5) < 1e-6, rec.rows[-1][1])
    check("温度范围对", rec.span() == (100.0, 200.0), rec.span())

    out = tempfile.mkdtemp(prefix="thermo_")
    xlsx = os.path.join(out, "t.xlsx")
    n = rec.export(xlsx)
    check("导出了 xlsx", os.path.exists(xlsx) and n == 6, f"{n} 行")
    try:
        from openpyxl import load_workbook
        ws = load_workbook(xlsx).active
        hdr = [c.value for c in ws[1]]
        row2 = [c.value for c in ws[2]]
        check("第一列是绝对时间", hdr[0] == "绝对时间" and "-" in str(row2[0])
              and ":" in str(row2[0]), row2[0])
        check("第二列是相对时间", hdr[1].startswith("相对时间") and row2[1] == 0.0,
              row2[1])
        check("第三列是温度", row2[2] == 100.0, row2[2])
    except ImportError:
        check("openpyxl 可用", False, "没装 openpyxl")
    csv_path = os.path.join(out, "t.csv")
    rec.export(csv_path)
    with open(csv_path, encoding="utf-8-sig") as fp:
        lines = fp.read().strip().splitlines()
    check("也能导出 CSV", len(lines) == 7, len(lines))
    rec.clear()
    check("清空之后没有数据", rec.count == 0)

    head("4) 温度判据：升温到 900℃ 保温")
    # 用户的例子：900℃、容差、保温。这里用 ±10℃，判据带 890~910。
    spec = TC.GateSpec(enabled=True, target_c=900.0, tol=10.0, tol_mode="abs")
    check("判据带算对了", spec.band() == (890.0, 910.0), spec.band())
    check("百分比容差也对",
          TC.GateSpec(target_c=900.0, tol=10.0, tol_mode="percent").band()
          == (810.0, 990.0))

    clk = Clock()
    g = TC.TempGate(spec, hold_s=100.0, clock=clk)
    drive(g, clk, [700 + 10 * i for i in range(15)])        # 700 -> 840，没到
    check("没到温之前一直在等", g.state == TC.STATE_WAIT, g.status())
    check("等的时候不累计时间", g.held_s == 0.0)
    drive(g, clk, [850, 870, 889, 891])                     # 跨过 890
    check("够到判据带下沿就开始计时", g.state == TC.STATE_HOLD, g.status())
    t_entered = g.held_s
    drive(g, clk, [900] * 10)
    check("在带里正常累计", abs(g.held_s - (t_entered + 10.0)) < 1e-6, g.held_s)

    head("5) 沿趋势方向过冲：950℃ 也继续计时")
    drive(g, clk, [915, 930, 950, 950])      # 冲出带外，但方向和升温一致
    check("过冲不打断计时", g.state == TC.STATE_HOLD, g.status())
    check("记下了过冲幅度", g.peak_over >= 39.0, f"+{g.peak_over:.0f}℃")
    held_before = g.held_s
    drive(g, clk, [950] * 5)
    check("过冲期间照样在累计", g.held_s > held_before, g.held_s)

    # 关掉这一条就该暂停 —— 留着这个开关是因为有的实验要求严格在带内
    g2 = TC.TempGate(TC.GateSpec(target_c=900.0, tol=10.0, allow_overshoot=False),
                     hold_s=100.0, clock=(c2 := Clock()))
    drive(g2, c2, [880, 895, 900])
    drive(g2, c2, [950, 950])
    check("关掉允许过冲后，冲出带外会暂停", g2.state == TC.STATE_PAUSE, g2.status())

    head("6) 反方向跌出判据带：炉子掉了")
    g3 = TC.TempGate(TC.GateSpec(target_c=900.0, tol=10.0), hold_s=50.0,
                     clock=(c3 := Clock()))
    drive(g3, c3, [880, 895] + [900] * 10)
    held = g3.held_s
    drive(g3, c3, [860] * 5)                 # 升温上来的，掉到 860 是反方向
    check("反方向跌出去 -> 暂停计时", g3.state == TC.STATE_PAUSE, g3.status())
    check("暂停期间时间不涨", abs(g3.held_s - held) < 1e-6,
          f"{held} -> {g3.held_s}")
    drive(g3, c3, [900] * 3)
    check("回到带里接着累加（不是从头来）", g3.state == TC.STATE_HOLD
          and g3.held_s > held, g3.held_s)
    check("记了一次掉温", g3.drops == 1, g3.drops)

    g4 = TC.TempGate(TC.GateSpec(target_c=900.0, tol=10.0, on_drop="restart"),
                     hold_s=50.0, clock=(c4 := Clock()))
    drive(g4, c4, [880, 895] + [900] * 10)
    drive(g4, c4, [860])
    check("restart 模式会清零重来", g4.held_s == 0.0, g4.held_s)

    head("7) 降温实验")
    # 从 900 往下降到 300：掉到判据带上沿（310）就该开始计时
    g5 = TC.TempGate(TC.GateSpec(target_c=300.0, tol=10.0), hold_s=20.0,
                     clock=(c5 := Clock()))
    drive(g5, c5, [900, 800, 700, 600, 500, 400, 350])
    check("还没降到就继续等", g5.state == TC.STATE_WAIT, g5.status())
    check("认出是从上面降下来的", g5.approach == -1, g5.approach)
    drive(g5, c5, [309])
    check("掉到带上沿就开始计时", g5.state == TC.STATE_HOLD, g5.status())
    drive(g5, c5, [250, 250])
    check("继续往下降（沿趋势方向）不打断", g5.state == TC.STATE_HOLD, g5.status())
    drive(g5, c5, [250] * 25)
    check("保温够了就完成", g5.state == TC.STATE_DONE, g5.status())
    check("完成后 remaining 归零", g5.remaining_s == 0.0)

    head("8) 超时与掉线")
    g6 = TC.TempGate(TC.GateSpec(target_c=900.0, tol=10.0, timeout_s=30.0),
                     hold_s=10.0, clock=(c6 := Clock()))
    drive(g6, c6, [100] * 40)
    check("等不到就超时失败", g6.state == TC.STATE_FAIL, g6.status())

    g7 = TC.TempGate(TC.GateSpec(target_c=900.0, tol=10.0, stale_abort_s=20.0),
                     hold_s=100.0, clock=(c7 := Clock()))
    drive(g7, c7, [880, 895] + [900] * 5)
    held = g7.held_s
    drive(g7, c7, [900] * 5, age=999.0)      # 数据很陈（热电偶掉线）
    check("数据陈了就不计时", abs(g7.held_s - held) < 1e-6, g7.held_s)
    drive(g7, c7, [900] * 20, age=999.0)
    check("掉线太久判失败，不盲等", g7.state == TC.STATE_FAIL, g7.status())

    head("8b) 开跑前的链路自检")
    rec2 = TC.TempRecorder(interval_s=1.0)
    check("没有用温度判据的步骤就不查",
          TC.readiness_problems(None, rec2, []) == [])
    probs = TC.readiness_problems(None, rec2, [3])
    check("没连热电偶 -> 拦下来", any("没有连接" in p for p in probs), probs)
    check("报错里写了是哪一步", any("第 3 步" in p for p in probs), probs)

    tc2 = TC.sim_thermocouple(profile=lambda t: 25.0)
    time.sleep(0.4)
    check("连上而且有新数据就放行",
          TC.readiness_problems(tc2, rec2, [1]) == [],
          TC.readiness_problems(tc2, rec2, [1]))
    probs = TC.readiness_problems(tc2, rec2, [1], interval_s=0)
    check("记录间隔没设好 -> 拦下来", any("记录间隔" in p for p in probs), probs)
    probs = TC.readiness_problems(tc2, rec2, [1], auto_record=False)
    check("关了自动记录又没在记 -> 拦下来",
          any("还没开始" in p for p in probs), probs)
    rec2.start()
    check("已经在记就放行",
          TC.readiness_problems(tc2, rec2, [1], auto_record=False) == [])
    tc2.close()

    # 连着但收不到数据（波特率不对 / 板子没在吐）也要拦
    dead = TC.Thermocouple(port="DEAD")
    dead._ser = types.SimpleNamespace(is_open=True, readline=lambda: b"",
                                      close=lambda: None,
                                      reset_input_buffer=lambda: None)
    probs = TC.readiness_problems(dead, rec2, [1])
    check("连上了但一直没有有效读数 -> 拦下来",
          any("没收到有效读数" in p for p in probs), probs)

    head("9) 状态文字（界面直接显示这一行）")
    g8 = TC.TempGate(TC.GateSpec(target_c=900.0, tol=10.0), hold_s=18000.0,
                     clock=(c8 := Clock()))
    drive(g8, c8, [700 + 5 * i for i in range(10)])
    s = g8.status()
    check("等待时写了当前温度和目标", "等待到温" in s and "890" in s, s)
    drive(g8, c8, [895] + [900] * 60)
    s = g8.status()
    check("计时中写了已计时/总时长", "计时中" in s and "5:00:00" in s, s)
    snap = g8.snapshot()
    check("snapshot 带判据带给曲线画阴影",
          snap["lo"] == 890.0 and snap["hi"] == 910.0, snap)

    print()
    if fails:
        print(f"{len(fails)} 项失败: " + "; ".join(fails))
        return 1
    print("热电偶测试全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
