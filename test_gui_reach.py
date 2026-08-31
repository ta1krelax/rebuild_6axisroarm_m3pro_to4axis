# -*- coding: utf-8 -*-
"""
GUI 水平前伸页的接线测试（接仿真臂，不需要真机）。

    py test_gui_reach.py

GUI 的参数是靠"控件名 -> ReachConfig 字段"手工对上的，加字段的时候极容易
漏掉一处：预设刷不到控件上、或者控件的值传不进 ReachConfig。两种都不会报错，
只会让机械臂按错的参数跑。所以这里做三件事：

  1. 预设刷到控件：套 v4，逐字段对比控件值和 `apply_preset` 的结果
  2. 控件传进配置：`_reach_config()` 出来的 ReachConfig 要和预设完全一致
  3. 跑一遍真流程：在仿真里撞一次，检查状态栏、碰撞标签、开始按钮的收尾

第 3 项抓到过一个真 bug：收尾原来看"相位是不是终态"，而"碰撞停止"这个相位在
判定那一刻（还要接着退回）和真正结束时都会出现，于是判定那一刻就把开始按钮
放开了。现在改成看"控制线程结束了没有"。

窗口不会真的弹出来（`withdraw()`），但仍然需要一个可用的显示环境。
"""

import math
import sys
import time
from dataclasses import fields

import roarm_m3
import sim_arm

roarm_m3.serial.Serial = sim_arm.SimArmSerial

from horizontal_reach import ReachConfig, PRESETS, apply_preset, PHASE_COLLIDE

fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        fails.append(name)


def head(t):
    print(f"\n{'=' * 70}\n{t}\n{'=' * 70}")


def main():
    try:
        import roarm_gui
        app = roarm_gui.RoArmGUI()
    except Exception as exc:                     # 没有显示环境就跳过
        print(f"起不了 Tk，跳过 GUI 测试：{exc}")
        return 0
    app.withdraw()
    app.update()

    head("1) 新控件都在")
    for name in ("rc_preset", "rc_auto_stroke", "rc_stroke_frac", "rc_droop_src",
                 "rc_droop_fit", "rc_pi_on_fresh", "rc_load", "rc_collide_lbl",
                 "rc_stroke_lbl"):
        check(f"有 {name}", hasattr(app, name))
    for k in ("stroke_mm", "load_limit", "collide_ticks", "collide_backoff_mm",
              "collide_hold_s", "retrace_vel", "corr_slew", "corr_freeze_frac"):
        check(f"有 rc_vals[{k}]", k in app.rc_vals)

    head("1b) 界面默认值不许和 ReachConfig 默认值分叉")
    # 这一条是真踩过的：`windup_limit` 在 ReachConfig 里改成 25 之后，
    # 界面上还手抄着 12，于是一打开 GUI 就把"抗饱和一直触发"那个回归带回来了。
    # 预设不设这个字段，所以第 2 项的预设比对查不到它 —— 必须单独查默认值。
    #
    # 有些字段界面**故意**和 dataclass 不同（下面白名单），都是有理由的；
    # 白名单之外的一律要求相等。加字段时如果确实要不同，在这里登记并写明原因。
    DELIBERATE = {
        "rate_hz": "界面默认 25Hz（固件补丁后的实际可用值），dataclass 留 10 是保守值",
        "fb_divisor": "同上，界面按 25/2=12.5Hz 给",
        "max_vel": "速度是任务参数，界面给一个常用值",
        "max_acc": "同上", "max_jerk": "同上",
        "max_travel": "行程上限是任务参数",
        "dwell_s": "停留时间是任务参数",
        "settle_s": "界面默认开着回位稳定（dataclass 默认 0 是为了兼容老脚本）",
        "joint_limit_frac": "界面用百分数（95），dataclass 用比例（0.95）",
        "deadband_mm": "界面留一个中间值，靠预设覆盖",
        "corr_limit": "同上", "ki": "同上",
        "leadin_mm": "同上",
        "track_err_ticks": "界面叫「连续超限拍数」，量纲相同但默认更保守",
        "stroke_mm": "终点由「终点自动算」填，界面默认 0",
        "tool_along": "工具偏置按机器实际情况填，界面默认 0",
        "tool_perp": "同上",
        "pitch_kp": "界面默认 0 = 跟 kp 相同，靠预设覆盖",
        "pitch_ki": "同上", "pitch_deadband_deg": "同上",
        "pitch_corr_limit_deg": "同上",
        "corr_freeze_frac": "界面默认开着 0.85，dataclass 默认 0 是为了兼容",
        "probe_vel": "界面给 v3 实测调出来的 60mm/s；v4 不探测，这个字段用不到",
        "lag_ff": "界面那个框是「τ 初值」，勾上速度前馈时才用，默认给 0.30；"
                  "dataclass 默认 0 表示不加前馈。v4 实测 τ=0 最好，靠预设覆盖",
    }
    fields = ReachConfig.__dataclass_fields__
    drift = []
    # 必须用**套预设之前**的控件默认值：GUI 构造时会自动套一次默认预设（v4），
    # 直接读 rc_vals 拿到的是预设后的值，不是控件默认值。
    defaults = app._rc_defaults
    for k, got in sorted(defaults.items()):
        if k in DELIBERATE or k not in fields:
            continue
        want = getattr(ReachConfig(), k)
        if isinstance(want, (int, float)) and abs(float(want) - float(got)) > 1e-9:
            drift.append(f"{k}: dataclass={want!r} 界面={got!r}")
    check("界面默认值和 ReachConfig 一致（白名单之外）", not drift,
          "; ".join(drift))
    # 白名单里出现已删字段 = 白名单没跟上重构，也要报出来
    check("白名单里的字段都还存在（没有漏删的）",
          all(k in fields for k in DELIBERATE),
          [k for k in DELIBERATE if k not in fields])
    # windup_limit 是那次回归的当事人，单独钉死
    check("windup_limit 没有再分叉",
          abs(defaults["windup_limit"] - ReachConfig().windup_limit) < 1e-9,
          f"界面 {defaults['windup_limit']} vs "
          f"dataclass {ReachConfig().windup_limit}")

    head("2) 每个预设都能刷到控件、再原样传回 ReachConfig")
    # ReachConfig 里所有预设可能会设的字段，都必须能在界面上表达出来。
    # 对不上就说明界面漏了一个开关。
    for name in sorted(PRESETS):
        app.rc_preset.set(name)
        app._reach_apply_preset()
        app.update()
        want = apply_preset(ReachConfig(), name)
        got = app._reach_config()
        bad = []
        for k in PRESETS[name]:
            if k.startswith("_"):
                continue
            a, b = getattr(want, k), getattr(got, k)
            if isinstance(a, float) and isinstance(b, (int, float)):
                same = abs(a - b) < 1e-6
            else:
                same = a == b
            if not same:
                bad.append(f"{k}: 预设={a!r} 界面={b!r}")
        check(f"{name} 预设的每一项都对上了", not bad, "; ".join(bad))

    head("3) 终点自动算：模型对不上要拒绝，不能瞎算")
    app.arm = roarm_m3.RoArmM3("SIM")            # connected 是只读属性
    app.arm.send({"T": 105})
    time.sleep(0.3)
    app.fb = app.arm.latest(1051)
    app._reach_record_home()
    app.update()
    check("记录到初始位置", app.reach_home is not None)
    app._reach_preview_stroke()
    app.update()
    txt = app.rc_stroke_lbl.cget("text")
    # sim_arm 用的是另一套（估的）连杆参数，正解自检必然过不去
    check("仿真臂对不上标定模型时被拒绝", txt.startswith("⚠") and "标定" in txt,
          txt.replace("\n", " | ")[:80])

    head("4) 在仿真里撞一次，走完整条通路")
    app.rc_preset.set("v4")
    app._reach_apply_preset()
    app.rc_auto_stroke.set(False)                # 仿真臂算不了，手动给终点
    app.rc_vals["stroke_mm"].set(200.0)
    app.rc_vals["max_travel"].set(230.0)
    app.rc_vals["max_vel"].set(50.0)
    app.rc_droop_ff.set(False)
    app.rc_droop_learn.set(False)
    app.rc_preflight.set(False)
    app.update()
    r0 = app.reach_home.radius
    OBST = 90.0
    app.arm._ser.set_obstacle(r0 + OBST, load_gain=40.0)

    app._reach_start()
    t0 = time.time()
    while time.time() - t0 < 90:
        app.update()
        time.sleep(0.05)
        if app.reach is not None and not app.reach.is_running() \
                and app._reach_finalized:
            break
    app.update()
    time.sleep(0.3)
    app.update()

    rc = app.reach
    check("终态是碰撞停止", rc is not None and rc.phase == PHASE_COLLIDE,
          rc.phase if rc else "没跑起来")
    check("记下了碰撞信息", rc is not None and rc.collision is not None)
    if rc and rc.collision:
        c = rc.collision
        check("在障碍物附近判定的", abs(c["s_meas"] - OBST) < 25.0,
              f"障碍物 {OBST:.0f}mm，判定于 {c['s_meas']:.1f}mm")
    check("状态栏写了停止原因",
          rc is not None and "碰撞" in app.rc_status.cget("text"),
          app.rc_status.cget("text")[:90])
    check("碰撞标签有内容", "碰撞" in app.rc_collide_lbl.cget("text"),
          app.rc_collide_lbl.cget("text")[:110])
    check("退回到了起点",
          rc is not None and abs(rc.samples[-1]["s_meas"]) < 3.0,
          f"最终 {rc.samples[-1]['s_meas']:.2f}mm" if rc else "")
    check("开始按钮已经放开（收尾按线程结束判定，不是按相位）",
          "disabled" not in app.rc_start_btn.state(),
          str(app.rc_start_btn.state()))
    check("出了统计", bool(app.rc_stats.cget("text")))

    app.arm._ser.set_obstacle(None)
    app.arm.close()
    app.destroy()

    print()
    if fails:
        print(f"{len(fails)} 项失败: " + "; ".join(fails))
        return 1
    print("GUI 水平前伸页接线测试全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
