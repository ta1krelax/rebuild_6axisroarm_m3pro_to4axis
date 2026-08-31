# -*- coding: utf-8 -*-
"""
水平前伸控制器的仿真测试（不需要真机）。

    py test_reach_sim.py

验证：状态机流程、95% 限位判据、够不着判据、刹停不过冲、
      停留时长、返回精度、锁定轴不漂、急停、各轨迹算法都能跑、
      碰撞检测与沿原路退回（用 sim_arm 的障碍物功能，不用真机去撞）。
"""

import math
import sys
import time

import roarm_m3
import sim_arm

roarm_m3.serial.Serial = sim_arm.SimArmSerial

from roarm_m3 import RoArmM3, JOINT_LIMITS_RAD, Joint
from horizontal_reach import (HorizontalReach, ReachConfig, HomePose,
                              PHASE_DONE, PHASE_ABORT, PHASE_COLLIDE,
                              PHASE_RETRACE, limit_band)
from trajectory import RUCKIG_AVAILABLE
import kinematics as K

# 仿真臂用的是它自己那套连杆参数，关节空间逆解必须按同一套来，
# 不然算出来的关节角和仿真的正解对不上。
SIM_MODEL = K.LinkModel(L1=sim_arm.L1, L2=sim_arm.L2, L3=0.0,
                        z_base=sim_arm.Z_BASE, c1=math.pi / 2, c2=0.0, c3=0.0,
                        s1=-1.0, s2=-1.0, s3=-1.0,
                        tit_alpha=-1.0, tit_beta=0.0, elbow_up=True)

DEG = 180.0 / math.pi
JOINT_LIMITS = {"base": JOINT_LIMITS_RAD[Joint.BASE],
                "shoulder": JOINT_LIMITS_RAD[Joint.SHOULDER],
                "elbow": JOINT_LIMITS_RAD[Joint.ELBOW],
                "wrist": JOINT_LIMITS_RAD[Joint.WRIST]}
fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}{('  ' + str(extra)) if extra else ''}")
    if not cond:
        fails.append(name)


def connect():
    arm = RoArmM3("SIM")
    arm.send({"T": 105})
    time.sleep(0.2)
    return arm


def record_home(arm, cfg):
    arm.send({"T": 105})
    time.sleep(0.15)
    fb = arm.latest(1051)
    return HomePose.from_feedback(fb)


def run_reach(arm, cfg, timeout=60, abort_after=None):
    home = record_home(arm, cfg)
    events = []
    phases = []
    rc = HorizontalReach(arm, home, cfg, JOINT_LIMITS, model=SIM_MODEL,
                         on_event=lambda m, l="info": events.append((l, m)),
                         on_phase=phases.append)
    rc.start()
    t0 = time.time()
    if abort_after is not None:
        time.sleep(abort_after)
        rc.abort()
    rc.join(timeout)
    return rc, events, phases, time.time() - t0


print("=" * 70)
print("1) 完整流程：前伸 -> 刹停 -> 停留 -> 返回")
print("=" * 70)
arm = connect()
cfg = ReachConfig(profile="scurve", max_vel=60, max_acc=120, max_jerk=600,
                  max_travel=300, dwell_s=1.0, rate_hz=25, settle_s=1.0)
rc, events, phases, elapsed = run_reach(arm, cfg)
for lvl, m in events:
    print(f"     [{lvl}] {m}")
check("跑完了", rc.phase == PHASE_DONE, f"终态 {rc.phase}，耗时 {elapsed:.1f}s")
check("状态顺序正确",
      phases == ["起步整定", "前伸", "刹停", "停留", "返回", "回位稳定", "完成"], phases)
check("停止原因是到达极限", ("限位" in rc.stop_reason or "不再前进" in rc.stop_reason),
      rc.stop_reason)
check("前伸了有意义的距离", 50 < rc.reached < 300, f"实测 {rc.reached:.1f} mm")
check("抗饱和生效：指令没跑到实测前面太多",
      rc.reached_cmd - rc.reached < cfg.windup_limit + 5,
      f"指令 {rc.reached_cmd:.1f} vs 实测 {rc.reached:.1f}")

s_meas = [s["s_meas"] for s in rc.samples]
check("实测行程和报告一致", abs(max(s_meas) - rc.reached) < 5,
      f"实测最远 {max(s_meas):.1f}，报告 {rc.reached:.1f}")
back = rc.samples[-1]["s_meas"]
check("返回到初始位置附近", abs(back) < 6.0, f"最终偏差 {back:.2f} mm")

print()
print("=" * 70)
print("2) 95% 限位确实提前于物理极限触发")
print("=" * 70)
lo, hi = JOINT_LIMITS["elbow"]
lo_b, hi_b = limit_band(lo, hi, 0.95)
elbows = [s["elbow"] for s in rc.samples]
print(f"     肘关节可用区间 {lo_b * DEG:.2f}° ~ {hi_b * DEG:.2f}°（全量程 {lo * DEG:.0f}~{hi * DEG:.0f}°）")
print(f"     实际走到最小 {min(elbows) * DEG:.2f}°")
check("肘关节没有越过 95% 下界太多", min(elbows) > lo_b - 0.02,
      f"{min(elbows) * DEG:.2f}° vs 下界 {lo_b * DEG:.2f}°")
check("确实逼近了限位（说明是被限位卡住的）", min(elbows) < lo_b + 0.15)

print()
print("=" * 70)
print("2b) 把可用行程收紧到 60%，应该由关节限位判据抢先触发")
print("=" * 70)
arm_j = connect()
cfg_j = ReachConfig(profile="scurve", max_vel=60, max_acc=120, joint_limit_frac=0.60,
                    max_travel=400, dwell_s=0.2, rate_hz=25)
rc_j, ev_j, _, _ = run_reach(arm_j, cfg_j)
for lvl, m in ev_j:
    print(f"     [{lvl}] {m}")
check("停止原因是关节限位", "限位" in rc_j.stop_reason, rc_j.stop_reason)
check("比 95% 时停得更早", rc_j.reached < rc.reached,
      f"60% 停在 {rc_j.reached:.1f}mm，95% 停在 {rc.reached:.1f}mm")
hit = rc_j.stop_reason.split()[0]                 # 触发限位的那个关节
lo_j, hi_j = limit_band(*JOINT_LIMITS[hit], 0.60)
vals = [s[hit] for s in rc_j.samples]
over = max(max(vals) - hi_j, lo_j - min(vals), 0.0) * DEG
print(f"     {hit} 走到 {min(vals) * DEG:.1f}°~{max(vals) * DEG:.1f}°，"
      f"边界 {lo_j * DEG:.1f}°~{hi_j * DEG:.1f}°，刹停过冲 {over:.1f}°")
check(f"{hit} 刹停过冲有限（预测性刹车生效）", over < 8.0, f"过冲 {over:.1f}°")
arm_j.close()

print()
print("=" * 70)
print("2c) 关掉预测性刹车做对照，过冲应该明显变大")
print("=" * 70)
arm_n = connect()
cfg_n = ReachConfig(profile="scurve", max_vel=60, max_acc=120, joint_limit_frac=0.60,
                    max_travel=400, dwell_s=0.2, rate_hz=25,
                    lookahead_brake=False)
rc_n, _, _, _ = run_reach(arm_n, cfg_n)
hit_n = rc_n.stop_reason.split()[0]
lo_n, hi_n = limit_band(*JOINT_LIMITS[hit_n], 0.60)
vals_n = [s[hit_n] for s in rc_n.samples]
over_n = max(max(vals_n) - hi_n, lo_n - min(vals_n), 0.0) * DEG
print(f"     {hit_n} 刹停过冲 {over_n:.1f}°（开预测时是 {over:.1f}°）")
check("预测性刹车确实减小了过冲", over < over_n, f"{over:.1f}° < {over_n:.1f}°")
arm_n.close()

print()
print("=" * 70)
print("2e) 默认配置就是 base 不变的那种")
print("=" * 70)
check("默认锁定姿态 Σ", ReachConfig().lock_pitch is True)
check("默认锁定腕心高度", ReachConfig().lock_axes is True)

print()
print("=" * 70)
print("3) 锁定量：腕心高度不漂、姿态 Σ 不变、base 关节不动")
print("=" * 70)
st = rc.jitter_stats()
print(f"     腕心高度偏差 峰峰值 {st['z']['pp']:6.2f} mm   标准差 {st['z']['std']:5.2f} mm")
print(f"     姿态 Σ 偏差  峰峰值 {st['tit']['pp']:.3f}°")
print(f"     base 关节    峰峰值 {st['base']['pp']:.4f}°")
print(f"     跟踪误差     峰峰值 {st['err']['pp']:6.2f} mm   标准差 {st['err']['std']:5.2f} mm")
check("腕心高度偏差在容忍范围内", st["z"]["pp"] < 8.0, f"{st['z']['pp']:.2f}mm")
check("姿态 Σ 基本不变", st["tit"]["pp"] < 2.0, f"{st['tit']['pp']:.3f}°")
# base 是直接下发的关节角，只可能因为舵机自己的噪声动一点
check("base 关节基本不动", st["base"]["pp"] < 0.5, f"{st['base']['pp']:.4f}°")

print()
print("=" * 70)
print("3b) 关节模式的空指令自检：下发当前关节角，关节不该动")
print("=" * 70)
arm_p = connect()
cfg_p = ReachConfig(max_travel=200, dwell_s=0.2, stroke_mm=80)
rc_p, ev_p, _, _ = run_reach(arm_p, cfg_p, timeout=40)
for lvl, m in ev_p:
    print(f"     [{lvl}] {m}")
check("自检通过并正常跑完", rc_p.phase == PHASE_DONE, rc_p.phase)
check("自检报了关节变化量", any("自检通过" in m and "°" in m for _, m in ev_p),
      [m for _, m in ev_p if "自检" in m][:1])
arm_p.close()
arm_p.close()

print()
print("=" * 70)
print("3c) 起步整定：瞬态在整定段消化掉，正式前伸段必须是平直的")
print("=" * 70)
arm_l = connect()
cfg_l = ReachConfig(profile="scurve", max_vel=60, max_acc=120, max_travel=200,
                    dwell_s=0.2, rate_hz=25, settle_s=1.0,
                    leadin_mm=25, leadin_vel=15, z_tol=2.0, lag_ff_auto=True,
                    lag_ff=0.3, lock_pitch=True)
rc_l, ev_l, ph_l, _ = run_reach(arm_l, cfg_l, timeout=90)
for lvl, m in ev_l:
    print(f"     [{lvl}] {m}")
check("有起步整定阶段", "起步整定" in ph_l, ph_l)
lead = [s for s in rc_l.samples if s["phase"] == "起步整定"]
main = [s for s in rc_l.samples if s["phase"] == "前伸"]
check("整定段和正式段都有数据", len(lead) > 5 and len(main) > 20,
      f"整定 {len(lead)} 拍，正式 {len(main)} 拍")
check("正式段从整定终点开始", rc_l.main_start > cfg_l.leadin_mm * 0.6,
      f"main_start={rc_l.main_start:.1f}mm")
if main:
    dzm = [s["dz"] for s in main]
    print(f"     整定段 dz 范围 {min(s['dz'] for s in lead):+.2f} ~ "
          f"{max(s['dz'] for s in lead):+.2f} mm")
    print(f"     正式段 dz 范围 {min(dzm):+.2f} ~ {max(dzm):+.2f} mm  "
          f"（最大偏离 {rc_l.worst_dz:.2f}mm）")
    # 仿真器没有静摩擦，整定段本来就接近 0，不能拿两段互相比。
    # 这里断言的是正式段本身在公差内（真机上的对比看 reach_cli 的分轮统计）。
    check("正式段直线度在公差内",
          max(abs(v) for v in dzm) <= cfg_l.z_tol,
          f"最大 |dz| {max(abs(v) for v in dzm):.2f}mm <= {cfg_l.z_tol}mm")
arm_l.close()

print()
print("=" * 70)
print("3d) 连续往复：多轮循环，下垂曲线逐轮修正")
print("=" * 70)
arm_c = connect()
cfg_c = ReachConfig(profile="scurve", max_vel=60, max_acc=120, max_travel=150,
                    dwell_s=0.2, rate_hz=25, settle_s=0.8,
                    leadin_mm=20, cycles=3, cycle_pause_s=0.1,
                    droop_ff=True, droop_learn=True, lock_pitch=True)
rc_c, ev_c, ph_c, el_c = run_reach(arm_c, cfg_c, timeout=180)
check("跑满 3 轮", rc_c.cycle == 3, f"cycle={rc_c.cycle}")
check("完成", rc_c.phase == PHASE_DONE, rc_c.phase)
n_ext = ph_c.count("前伸")
check("每轮都有前伸段", n_ext == 3, f"{n_ext} 段")
check("学到了下垂曲线", len(rc_c.droop_table) > 5, f"{len(rc_c.droop_table)} 个点")
worst = {}
for s in rc_c.samples:
    if s["phase"] == "前伸":
        c = s.get("cycle", 1)
        worst[c] = max(worst.get(c, 0.0), abs(s["dz"]))
print("     各轮正式段最大偏离: " + "  ".join(f"第{k}轮 {v:.2f}mm" for k, v in sorted(worst.items())))
import os
dp = os.path.join(os.environ.get("TEMP", "."), "droop_test.json")
n = rc_c.save_droop(dp)
rc_c2 = HorizontalReach(arm_c, rc_c.home, cfg_c, JOINT_LIMITS, model=SIM_MODEL)
check("曲线能存能读", rc_c2.load_droop(dp) == n, f"{n} 个点")
os.remove(dp)
arm_c.close()

print()
print("=" * 70)
print("4) 轨迹限速：命令速度不超设定")
print("=" * 70)
vmax = max(abs(s["v_cmd"]) for s in rc.samples)
amax = max(abs(s["a_cmd"]) for s in rc.samples)
check("速度不超限", vmax <= cfg.max_vel * 1.05, f"峰值 {vmax:.1f} <= {cfg.max_vel}")
check("加速度不超限", amax <= cfg.max_acc * 1.2, f"峰值 {amax:.1f} <= {cfg.max_acc}")

print()
print("=" * 70)
print("5) 关掉关节判据和预测刹车 -> 只剩“够不着”判据可用")
print("=" * 70)
arm2 = connect()
cfg2 = ReachConfig(profile="trapezoid", max_vel=60, max_acc=120, joint_limit_frac=1.0,
                   max_travel=400, dwell_s=0.3, rate_hz=25, track_err_limit=12, lookahead_brake=False)
rc2, ev2, ph2, _ = run_reach(arm2, cfg2)
for lvl, m in ev2:
    print(f"     [{lvl}] {m}")
check("跑完了", rc2.phase == PHASE_DONE, rc2.phase)
check("停止原因确实是够不着", "不再前进" in rc2.stop_reason, rc2.stop_reason)

print()
print("=" * 70)
print("6) 急停")
print("=" * 70)
arm3 = connect()
cfg3 = ReachConfig(profile="scurve", max_vel=40, max_travel=300, dwell_s=5, rate_hz=25)
rc3, ev3, ph3, _ = run_reach(arm3, cfg3, abort_after=1.2)
check("进入急停态", rc3.phase == PHASE_ABORT, rc3.phase)
check("急停后没有继续下发轨迹", not rc3.is_running())
sent = arm3._ser.sent
stops = [c for c in sent if c.get("T") == 123 and c.get("cmd") == 0]
check("发出了 T:123 停止", len(stops) >= 12, f"{len(stops)} 条")
# 急停走 T:102（关节角），不走 T:1041 —— 那要过固件逆解，急停时不该再引入
# 一次逆解的不确定性
check("急停没有下发笛卡尔指令", not any(c.get("T") == 1041 for c in sent))
last102 = [c for c in sent if c.get("T") == 102][-1]
fb_now = arm3.latest(1051)
worst = max(abs(last102[k] - fb_now[f]) for k, f in
            (("shoulder", "s"), ("elbow", "e"), ("wrist", "t"), ("base", "b")))
check("急停后钉在当前关节角", math.degrees(worst) < 3.0,
      f"最大偏差 {math.degrees(worst):.3f}°")

print()
print("=" * 70)
print("7) 四种算法都能完整跑一遍，并给出抖动对比")
print()
print("=" * 70)
print("8) 碰撞检测 + 沿原路退回")
print("=" * 70)
# 在半径 = 起始半径 + 110mm 处摆一个障碍物。目标行程 220mm，所以必撞。
arm4 = connect()
fb0 = arm4.latest(1051)
r0 = math.hypot(float(fb0["x"]), float(fb0["y"]))
OBST = 110.0
arm4._ser.set_obstacle(r0 + OBST, load_gain=40.0)
cfg = ReachConfig(profile="ruckig", max_vel=50, max_acc=100, max_jerk=400,
                  stroke_mm=220, max_travel=250, rate_hz=25, fb_divisor=2,
                  dwell_s=0.3, settle_s=1.0, leadin_mm=25, leadin_vel=15,
                  lock_pitch=True, lag_ff_auto=False, lag_ff=0.0,
                  droop_ff=False, droop_learn=False,
                  use_load_limit=True, load_limit=300, collide_ticks=2,
                  collide_backoff_mm=3.0, collide_hold_s=0.4, retrace_vel=30.0)
rc, events, phases, elapsed = run_reach(arm4, cfg, timeout=90)
for lvl, m in events:
    print(f"     [{lvl}] {m}")

check("判定为碰撞", rc.collision is not None, rc.stop_reason)
check("终态是碰撞停止", rc.phase == PHASE_COLLIDE, rc.phase)
check("走过了退回阶段", PHASE_RETRACE in phases, phases)
check("没有走完全程（被障碍物拦住了）", rc.reached_cmd < 200,
      f"指令最远 {rc.reached_cmd:.1f}mm")
if rc.collision:
    c = rc.collision
    over = c["s_meas"] - OBST
    check("在障碍物附近判定的", abs(over) < 25.0,
          f"障碍物 {OBST:.0f}mm，判定于 {c['s_meas']:.1f}mm（超 {over:+.1f}mm）")
    check("负载确实超了阈值", c["load"] > c["limit"],
          f"{c['joint']} 负载 {c['load']:.0f} > {c['limit']}")
    check("停住的位置在实测位置之后没有再往前",
          c["s_hold"] <= c["s_meas"] + 1e-6,
          f"s_hold {c['s_hold']:.1f} <= s_meas {c['s_meas']:.1f}")

# 判定之后指令绝不允许再越过 s_hold —— 这是"不再往障碍物里怼"的硬保证
if rc.collision:
    t_hit = rc.collision["t"]
    after = [x for x in rc.samples if x["t"] >= t_hit]
    worst = max((x["s_out"] for x in after), default=0.0)
    check("判定之后指令没有再越过停住点", worst <= rc.collision["s_hold"] + 1e-6,
          f"之后指令最大 {worst:.2f}mm，停住点 {rc.collision['s_hold']:.2f}mm")

# 退回到起点
check("退回到了起点", abs(rc.samples[-1]["s_meas"]) < 4.0,
      f"最后实测行程 {rc.samples[-1]['s_meas']:.2f}mm")
retr = [x for x in rc.samples if x["phase"] == PHASE_RETRACE]
check("退回过程行程单调下降",
      all(retr[i + 1]["s_out"] <= retr[i]["s_out"] + 0.6
          for i in range(len(retr) - 1)) if len(retr) > 3 else False,
      f"{len(retr)} 拍")
check("退回时闭环不参与",
      all(x["corr_live"] == 0 for x in retr) if retr else False)
check("来路记录非空且单调",
      len(rc.trail) > 5 and all(rc.trail[i + 1][0] > rc.trail[i][0]
                                for i in range(len(rc.trail) - 1)),
      f"{len(rc.trail)} 个点，{rc.trail[0][0]:.1f}~{rc.trail[-1][0]:.1f}mm")
# 退回用的修正量必须来自来路，不是重新算的
if retr and rc.trail:
    zs = [z for _, z, _, _ in rc.trail]
    check("退回时的 corr_z 落在来路记录的范围内",
          all(min(zs) - 0.6 <= x["corr_z"] <= max(zs) + 0.6 for x in retr),
          f"来路 corr_z {min(zs):+.2f}~{max(zs):+.2f}")
arm4._ser.set_obstacle(None)
arm4.close()

print()
print("=" * 70)
print("9) 没有障碍物时碰撞检测不误报")
print("=" * 70)
arm5 = connect()
cfg = ReachConfig(profile="ruckig", max_vel=50, max_acc=100, max_jerk=400,
                  stroke_mm=180, max_travel=210, rate_hz=25, fb_divisor=2,
                  dwell_s=0.3, settle_s=1.0, leadin_mm=25, leadin_vel=15,
                  lock_pitch=True, lag_ff_auto=False, lag_ff=0.0,
                  use_load_limit=True, load_limit=300, collide_ticks=2)
rc, events, phases, elapsed = run_reach(arm5, cfg, timeout=90)
check("正常跑完，没有误报碰撞",
      rc.phase == PHASE_DONE and rc.collision is None,
      f"{rc.phase}, collision={rc.collision}, 停止原因={rc.stop_reason}")
peak = max((x["load_peak"] for x in rc.samples), default=0)
check("全程负载峰值远低于阈值", peak < cfg.load_limit,
      f"峰值 {peak:.0f} vs 阈值 {cfg.load_limit}")
arm5.close()

print()
print("=" * 70)
print(f"     {'算法':<12}{'行程mm':>9}{'耗时s':>8}{'Σ峰峰°':>9}{'腕心z峰峰':>9}{'跟踪误差std':>13}")
for key in ("trapezoid", "scurve", "quintic", "ruckig"):
    if key == "ruckig" and not RUCKIG_AVAILABLE:
        print(f"     {key:<12} 跳过（未安装）")
        continue
    a = connect()
    c = ReachConfig(profile=key, max_vel=60, max_acc=120, max_jerk=600,
                    max_travel=300, dwell_s=0.3, rate_hz=25)
    r, _, _, el = run_reach(a, c, timeout=90)
    s = r.jitter_stats()
    ok = r.phase == PHASE_DONE and r.reached > 40
    print(f"     {key:<12}{r.reached:9.1f}{el:8.1f}"
          f"{s['tit']['pp']:9.3f}{s['z']['pp']:9.2f}{s['err']['std']:13.2f}")
    check(f"{key} 完整跑通", ok, f"{r.phase}, 行程 {r.reached:.1f}mm")
    a.close()

# ---------------------------------------------------------------- 冻结区间
print()
print("=" * 70)
print("  末端那一段：高度修正钉住，姿态修正必须还在跟")
print("=" * 70)
# 为什么要钉这一条：corr_freeze_frac 是"靠近极限不再微调"，那条要求是冲**高度**
# 抖动去的。姿态误差恰恰在行程末端最大（力臂最长），跟着一起冻掉的话残差会一直
# 挂到停留结束 —— 挂长杆时会被杆长放大成肉眼可见的翘。
# 死区设 0，让仿真的编码器噪声足够让 PI 输出变化，"有没有在更新"才分得出来。
for freeze_pitch, want_live in ((False, True), (True, False)):
    a = connect()
    c = ReachConfig(profile="scurve", max_vel=60, max_acc=120, max_travel=200,
                    stroke_mm=80, dwell_s=0.3, settle_s=0.2, rate_hz=25,
                    leadin_mm=0.0, preflight=False, droop_ff=False,
                    corr_freeze_frac=0.5, deadband_mm=0.0,
                    pitch_deadband_deg=0.0, freeze_pitch=freeze_pitch)
    r, _, _, _ = run_reach(a, c, timeout=90)
    rows = [x for x in r.samples if x["phase"] == "前伸" and x["frozen"]]
    nz = len({round(x["corr_z"], 9) for x in rows})
    nt = len({round(x["corr_t"], 12) for x in rows})
    check(f"freeze_pitch={freeze_pitch}: 冻结区间确实有拍", len(rows) > 5, len(rows))
    check(f"freeze_pitch={freeze_pitch}: 高度修正被钉住", nz == 1, f"{nz} 个取值")
    check(f"freeze_pitch={freeze_pitch}: 姿态修正"
          + ("还在跟" if want_live else "也被钉住"),
          (nt > 1) == want_live, f"{nt} 个取值")
    check(f"freeze_pitch={freeze_pitch}: 采样里记了限幅饱和位",
          "pitch_sat" in rows[0] if rows else False)
    a.close()

for a in (arm, arm2, arm3):
    a.close()

print()
if fails:
    print(f"{len(fails)} 项失败: {fails}")
    sys.exit(1)
print("水平前伸控制器仿真测试全部通过")
