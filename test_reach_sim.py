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
    return HomePose.from_feedback(fb, cfg.pitch_source)


def run_reach(arm, cfg, timeout=60, abort_after=None):
    home = record_home(arm, cfg)
    events = []
    phases = []
    rc = HorizontalReach(arm, home, cfg, JOINT_LIMITS,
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
                    max_travel=400, dwell_s=0.2, rate_hz=25, plane_tol=60)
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
                    max_travel=400, dwell_s=0.2, rate_hz=25, plane_tol=60,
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
print("2d) base 角不为 0 时，前伸过程中 base 必须保持不变")
print("=" * 70)
arm_b = connect()
# 把机械臂摆到一个明显偏离正前方的姿态（底座朝向约 22°）
arm_b._ser.set_pose(x=320.0, y=130.0, z=207.0)
time.sleep(0.3)

for mode, expect_fixed in (("radial", True), ("x", False)):
    a = connect()
    a._ser.set_pose(x=320.0, y=130.0, z=207.0)
    time.sleep(0.3)
    c = ReachConfig(axis_mode=mode, profile="scurve", max_vel=60, max_acc=120,
                    max_travel=120, dwell_s=0.2, rate_hz=25, plane_tol=200,
                    base_tol_deg=90)
    r, _, _, _ = run_reach(a, c, timeout=60)
    bases = [s["base"] * DEG for s in r.samples]
    devs = [abs(b - bases[0]) for b in bases]
    lat = [abs(s["lat_meas"]) for s in r.samples]
    name = "沿底座朝向" if mode == "radial" else "沿世界 X 轴"
    print(f"     {name:<10} 起始 base {bases[0]:6.2f}°  "
          f"范围 {min(bases):6.2f}°~{max(bases):6.2f}°  最大偏差 {max(devs):5.2f}°  "
          f"侧向最大 {max(lat):5.2f}mm  行程 {r.reached:.0f}mm")
    if expect_fixed:
        check("径向模式：base 角基本不动", max(devs) < 0.5, f"最大偏差 {max(devs):.3f}°")
        check("径向模式：侧向不漂", max(lat) < 3.0, f"最大 {max(lat):.2f}mm")
        check("径向模式：确实走了行程", r.reached > 80, f"{r.reached:.1f}mm")
        radial_dev = max(devs)
    else:
        check("X 轴模式：base 确实会转（这就是原来的问题）", max(devs) > 2.0,
              f"最大偏差 {max(devs):.2f}°")
        check("修正后的默认模式明显更好", radial_dev < max(devs) / 5,
              f"径向 {radial_dev:.3f}° vs X 轴 {max(devs):.2f}°")
    a.close()
arm_b.close()

print()
print("=" * 70)
print("2e) 默认配置就是 base 不变的那种")
print("=" * 70)
check("ReachConfig 默认 axis_mode 是 radial", ReachConfig().axis_mode == "radial",
      ReachConfig().axis_mode)
check("默认开启 base 闭环锁定", ReachConfig().lock_base is True)

print()
print("=" * 70)
print("3) 锁定轴：全程只在 X 上走，Y/Z 不漂")
print("=" * 70)
st = rc.jitter_stats()
for k in ("y", "z"):
    print(f"     {k} 偏差  峰峰值 {st[k]['pp']:6.2f} mm   标准差 {st[k]['std']:5.2f} mm")
print(f"     末端倾角偏差 峰峰值 {st['tit']['pp']:.3f}°")
print(f"     跟踪误差    峰峰值 {st['err']['pp']:6.2f} mm   标准差 {st['err']['std']:5.2f} mm")
check("Y 偏差在容忍范围内", st["y"]["pp"] < 8.0)
check("Z 偏差在容忍范围内", st["z"]["pp"] < 8.0)
check("末端俯仰基本不变", st["tit"]["pp"] < 2.0, f"{st['tit']['pp']:.3f}°")

print()
print("=" * 70)
print("3b) 俯仰字段选错时，开跑前的自检要能拦住")
print("=" * 70)
arm_p = connect()
cfg_p = ReachConfig(pitch_source="t", max_travel=200, dwell_s=0.2)
rc_p, ev_p, _, _ = run_reach(arm_p, cfg_p, timeout=20)
for lvl, m in ev_p:
    print(f"     [{lvl}] {m}")
check("自检拦住了（没有开始前伸）", rc_p.phase == PHASE_ABORT, rc_p.phase)
check("给出了可操作的提示", "俯仰" in rc_p.stop_reason, rc_p.stop_reason)
arm_p.close()

print()
print("=" * 70)
print("3c) 起步整定：瞬态在整定段消化掉，正式前伸段必须是平直的")
print("=" * 70)
arm_l = connect()
cfg_l = ReachConfig(profile="scurve", max_vel=60, max_acc=120, max_travel=200,
                    dwell_s=0.2, rate_hz=25, settle_s=1.0, plane_tol=100,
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
                    dwell_s=0.2, rate_hz=25, settle_s=0.8, plane_tol=100,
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
rc_c2 = HorizontalReach(arm_c, rc_c.home, cfg_c, JOINT_LIMITS)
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
                   max_travel=400, dwell_s=0.3, rate_hz=25, track_err_limit=12,
                   plane_tol=60, lookahead_brake=False)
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
last1041 = [c for c in sent if c.get("T") == 1041][-1]
fb_now = arm3.latest(1051)
check("急停后钉在当前位置", abs(last1041["x"] - fb_now["x"]) < 8.0,
      f"保持点 x={last1041['x']:.1f}, 实测 x={fb_now['x']:.1f}")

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
print(f"     {'算法':<12}{'行程mm':>9}{'耗时s':>8}{'Y峰峰':>9}{'Z峰峰':>9}{'跟踪误差std':>13}")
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
          f"{s['y']['pp']:9.2f}{s['z']['pp']:9.2f}{s['err']['std']:13.2f}")
    check(f"{key} 完整跑通", ok, f"{r.phase}, 行程 {r.reached:.1f}mm")
    a.close()

for a in (arm, arm2, arm3):
    a.close()

print()
if fails:
    print(f"{len(fails)} 项失败: {fails}")
    sys.exit(1)
print("水平前伸控制器仿真测试全部通过")
