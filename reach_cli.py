# -*- coding: utf-8 -*-
"""
水平前伸的命令行跑测工具（不开 GUI，方便批量对比算法）。

    py reach_cli.py --port COM5 --profile scurve --vel 60 --travel 300 --out run.csv

Ctrl+C 会触发急停（平滑停不了就直接停并原地保持）。
"""

import argparse
import math
import os
import signal
import sys
import time

from roarm_m3 import RoArmM3, JOINT_LIMITS_RAD, Joint
from horizontal_reach import (HorizontalReach, ReachConfig, HomePose, GUARD_JOINTS,
                              PHASE_DONE, PHASE_ABORT, PRESETS, apply_preset)
from trajectory import profile_choices

DEG = 180.0 / math.pi
JOINT_LIMITS = {n: JOINT_LIMITS_RAD[Joint[n.upper()]] for n in GUARD_JOINTS}


# 命令行选项 -> ReachConfig 字段。用来判断"这个参数用户显式敲过没有"，
# 敲过的就不该被 --preset 覆盖掉。
_CLI2CFG = {
    "--kp": "kp", "--ki": "ki", "--deadband": "deadband_mm",
    "--corr-limit": "corr_limit", "--ema": "ema_alpha",
    "--windup": "windup_limit", "--lag-ff": "lag_ff",
    "--z-tol": "z_tol", "--z-hard": "z_hard", "--plane-tol": "plane_tol",
    "--load": "load_limit", "--limit": "joint_limit_frac",
    "--stall-frac": "stall_frac", "--stall-ticks": "track_err_ticks",
    "--settle": "settle_s", "--cycles": "cycles",
    "--leadin": "leadin_mm", "--leadin-vel": "leadin_vel",
    "--leadin-settle": "leadin_settle_s",
    "--probe-vel": "probe_vel", "--probe-margin": "probe_margin",
}


def build_cfg(a):
    return ReachConfig(
        axis_mode=a.axis, profile=a.profile, rate_hz=a.rate,
        fb_divisor=max(1, a.fb_div),
        max_vel=a.vel, max_acc=a.acc, max_jerk=a.jerk,
        max_travel=a.travel, joint_limit_frac=a.limit / 100.0,
        lookahead_brake=not a.no_lookahead,
        track_err_ticks=a.stall_ticks, stall_frac=a.stall_frac,
        plane_tol=a.plane_tol, load_limit=a.load, use_load_limit=not a.no_load,
        ema_alpha=a.ema, lock_axes=not a.no_lock, lock_base=not a.no_lock_base,
        lock_pitch=a.lock_pitch, drive_closed_loop=a.drive_cl,
        kp=a.kp, ki=a.ki, deadband_mm=a.deadband, corr_limit=a.corr_limit,
        anti_windup=not a.no_windup, windup_limit=a.windup,
        pitch_source=a.pitch, preflight=not a.no_preflight,
        dwell_s=a.dwell, return_home=not a.no_return,
        lag_ff=a.lag_ff, lag_ff_auto=a.ff_auto, probe_first=a.probe,
        settle_s=a.settle, probe_vel=a.probe_vel, probe_margin=a.probe_margin,
        z_tol=a.z_tol, z_hard=a.z_hard, use_z_guard=not a.no_z_guard,
        droop_ff=not a.no_droop_ff, droop_learn=not a.no_droop_learn,
        cycles=max(1, a.cycles),
        leadin_mm=a.leadin, leadin_vel=a.leadin_vel, leadin_settle_s=a.leadin_settle,
    )


def main():
    _d0 = ReachConfig()
    p = argparse.ArgumentParser()
    p.add_argument("--port", default=None)
    p.add_argument("--profile", default="scurve",
                   choices=[k for k, _, _ in profile_choices()])
    p.add_argument("--axis", default="radial", choices=("radial", "x"))
    p.add_argument("--vel", type=float, default=60.0)
    p.add_argument("--acc", type=float, default=120.0)
    p.add_argument("--jerk", type=float, default=600.0)
    p.add_argument("--rate", type=float, default=_d0.rate_hz)
    p.add_argument("--fb-div", type=int, default=_d0.fb_divisor,
                   help="每几拍请求一次反馈（反馈率 = rate/该值，别超过固件吞吐）")
    p.add_argument("--travel", type=float, default=300.0)
    p.add_argument("--dwell", type=float, default=1.0)
    p.add_argument("--limit", type=float, default=95.0, help="关节可用行程 %%")
    p.add_argument("--plane-tol", type=float, default=25.0)
    p.add_argument("--load", type=int, default=800)
    p.add_argument("--ema", type=float, default=0.35)
    # 默认值跟 ReachConfig 保持一致，别在这里另立一套
    p.add_argument("--kp", type=float, default=_d0.kp)
    p.add_argument("--ki", type=float, default=_d0.ki)
    p.add_argument("--deadband", type=float, default=_d0.deadband_mm)
    p.add_argument("--corr-limit", type=float, default=_d0.corr_limit)
    p.add_argument("--windup", type=float, default=12.0)
    p.add_argument("--stall-frac", type=float, default=0.30)
    p.add_argument("--stall-ticks", type=int, default=8)
    p.add_argument("--lag-ff", type=float, default=0.0, help="速度前馈 τ（秒）")
    p.add_argument("--ff-auto", action="store_true", help="在线辨识 τ")
    p.add_argument("--settle", type=float, default=0.0, help="返回后保持多久等 z 回位")
    p.add_argument("--probe", action="store_true", help="先慢速探极限再正式跑")
    p.add_argument("--probe-vel", type=float, default=_d0.probe_vel)
    p.add_argument("--probe-margin", type=float, default=_d0.probe_margin)
    p.add_argument("--z-tol", type=float, default=_d0.z_tol, help="直线度公差 mm")
    p.add_argument("--z-hard", type=float, default=_d0.z_hard, help="硬保护 mm")
    p.add_argument("--no-z-guard", action="store_true")
    p.add_argument("--no-droop-ff", action="store_true")
    p.add_argument("--no-droop-learn", action="store_true")
    p.add_argument("--cycles", type=int, default=1, help="连续往复次数")
    p.add_argument("--droop-file", default=None, help="下垂曲线的存/取路径")
    p.add_argument("--leadin", type=float, default=_d0.leadin_mm,
                   help="起步整定段长度 mm（0=关闭）")
    p.add_argument("--leadin-vel", type=float, default=_d0.leadin_vel)
    p.add_argument("--leadin-settle", type=float, default=_d0.leadin_settle_s)
    p.add_argument("--pitch", default="tit", choices=("tit", "t"))
    p.add_argument("--no-return", action="store_true")
    p.add_argument("--no-lookahead", action="store_true")
    p.add_argument("--no-load", action="store_true")
    p.add_argument("--no-lock", action="store_true")
    p.add_argument("--no-lock-base", action="store_true")
    p.add_argument("--lock-pitch", action="store_true")
    p.add_argument("--drive-cl", action="store_true")
    p.add_argument("--no-windup", action="store_true")
    p.add_argument("--no-preflight", action="store_true")
    p.add_argument("--preset", default=None, choices=sorted(PRESETS),
                   help="v1=闭环补偿  v2=+滞后前馈  v3=+两阶段探测（在其它参数之后套用）")
    p.add_argument("--out", default=None, help="CSV 输出路径")
    p.add_argument("--tag", default="", help="打印时的标签")
    args = p.parse_args()

    arm = RoArmM3(args.port)
    print(f"已连接 {arm.port}")
    fb = arm.feedback(timeout=3)
    cfg = build_cfg(args)
    if args.preset:
        from_cli = cfg                      # 命令行解析出来的完整配置
        cfg = apply_preset(build_cfg(args), args.preset)
        print(f"预设 {args.preset}: {PRESETS[args.preset]['_desc']}")
        # 预设会覆盖同名字段，但命令行上显式敲出来的应该说了算。
        # 判断"敲没敲过"最可靠的办法就是看 argv 里有没有那个选项。
        overridden = []
        for opt, field in _CLI2CFG.items():
            if opt in sys.argv:
                val = getattr(from_cli, field)
                if getattr(cfg, field) != val:
                    setattr(cfg, field, val)
                    overridden.append(f"{field}={val}")
        if overridden:
            print(f"  命令行覆盖预设: {', '.join(overridden)}")
    home = HomePose.from_feedback(fb, cfg.pitch_source)
    print("初始位置: " + home.describe())
    print(f"配置: {cfg.profile}  {cfg.max_vel:.0f}mm/s  {cfg.max_acc:.0f}mm/s²  "
          f"{cfg.rate_hz:.0f}Hz  行程≤{cfg.max_travel:.0f}mm  "
          f"kp={cfg.kp} ki={cfg.ki} 前馈={cfg.lag_ff}s")

    rc = HorizontalReach(arm, home, cfg, JOINT_LIMITS,
                         on_event=lambda m, l="info": print(f"  [{l}] {m}", flush=True))
    if a_droop := args.droop_file:
        if os.path.exists(a_droop):
            n = rc.load_droop(a_droop)
            print(f"  已载入下垂曲线 {n} 个点 <- {a_droop}（省掉第一趟的摸索）")

    def on_sigint(*_):
        print("\n!! Ctrl+C -> 急停")
        rc.abort()
    signal.signal(signal.SIGINT, on_sigint)

    t0 = time.time()
    rc.start()
    while rc.is_running():
        time.sleep(0.2)
    rc.join(5)
    el = time.time() - t0

    last_pass = rc.samples[-1].get("pass_no", 1) if rc.samples else 1
    st = rc.jitter_stats("前伸", pass_no=last_pass)
    tag = f"[{args.tag}] " if args.tag else ""
    print(f"\n{tag}结果: {rc.phase}  实测前伸 {rc.reached:.1f}mm（指令 {rc.reached_cmd:.1f}）"
          f"  用时 {el:.1f}s")
    print(f"  停止原因: {rc.stop_reason}")
    print(f"  链路: 实测反馈 {rc.fb_rate:.1f} Hz   最终控制频率 {rc.final_rate:.1f} Hz"
          + ("   ← 反馈太慢，闭环带宽受限" if rc.fb_rate < 2.0 else ""))

    # ---- 直线度：这是本场景的核心指标，只算正式前伸段 ----
    main = [s for s in rc.samples if s["phase"] == "前伸"]
    if main:
        print(f"  【正式前伸段直线度】公差 ±{cfg.z_tol:.1f}mm，"
              f"从 {rc.main_start:.1f}mm 开始")
        by_cycle = {}
        for s in main:
            by_cycle.setdefault(s.get("cycle", 1), []).append(s)
        for c, rows in sorted(by_cycle.items()):
            dzs = [r["dz"] for r in rows]
            lats = [abs(r["lat_meas"]) for r in rows]
            bad = sum(1 for v in dzs if abs(v) > cfg.z_tol)
            # 抖动：相邻两拍高度变化的 RMS，越小越稳
            d1 = [dzs[i + 1] - dzs[i] for i in range(len(dzs) - 1)]
            rms = math.sqrt(sum(v * v for v in d1) / len(d1)) if d1 else 0.0
            print(f"    第{c}轮 {len(rows):3d}拍  "
                  f"z 偏离 {min(dzs):+6.2f}~{max(dzs):+6.2f}mm  "
                  f"最大 |dz| {max(abs(v) for v in dzs):5.2f}mm  "
                  f"超差 {bad:3d}拍({100 * bad / len(rows):4.1f}%)  "
                  f"逐拍抖动RMS {rms:5.3f}mm  侧向最大 {max(lats):4.2f}mm")
    if st:
        print(f"  前伸段 {st['n']} 拍   跟踪误差 均值 {st['err']['mean']:6.2f} σ {st['err']['std']:5.2f} "
              f"峰峰 {st['err']['pp']:6.2f} mm")
        print(f"  z 偏差   均值 {st['z']['mean']:6.2f} σ {st['z']['std']:5.2f} 峰峰 {st['z']['pp']:6.2f} mm")
        print(f"  侧向     峰峰 {st['lat']['pp']:5.2f} mm    base 角 峰峰 {st['base']['pp']:.3f}°"
              f"    末端倾角 峰峰 {st['tit']['pp']:.2f}°")
        # 两阶段模式下只统计正式那一趟，否则两趟之间的跳变会污染平顺度
        last_pass = rc.samples[-1].get("pass_no", 1) if rc.samples else 1
        ex = [s for s in rc.samples
              if s["phase"] == "前伸" and s.get("pass_no", 1) == last_pass]
        if len(ex) > 3:
            sm = [s["s_meas"] for s in ex]
            d2 = [sm[i + 1] - 2 * sm[i] + sm[i - 1] for i in range(1, len(sm) - 1)]
            n = len(d2)
            mean = sum(d2) / n
            rough = math.sqrt(sum((v - mean) ** 2 for v in d2) / n)
            dts = sorted(ex[i + 1]["t"] - ex[i]["t"] for i in range(len(ex) - 1))
            print(f"  平顺度（行程二阶差分 σ）{rough:.3f} mm    "
                  f"周期中位 {dts[len(dts) // 2] * 1000:.1f} ms（期望 {1000 / cfg.rate_hz:.0f}）")
            # 起步瞬态（惯性引起的下沉）会主导峰峰值，单独把稳态段拎出来看
            t0e = ex[0]["t"]
            tail = [s["dz"] for s in ex if s["t"] - t0e > 2.0 and "dz" in s]
            if tail:
                print(f"  稳态段（起步 2s 后）z 偏差 峰峰 {max(tail) - min(tail):6.2f} mm  "
                      f"均值 {sum(tail) / len(tail):6.2f} mm  n={len(tail)}")

    if args.droop_file:
        n = rc.save_droop(args.droop_file)
        print(f"  下垂曲线 {n} 个点 -> {args.droop_file}")
    if args.out:
        n = rc.to_csv(args.out)
        print(f"  已保存 {n} 条采样 -> {args.out}")
    arm.close()
    return 0 if rc.phase == PHASE_DONE else 1


if __name__ == "__main__":
    sys.exit(main())
