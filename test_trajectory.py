# -*- coding: utf-8 -*-
"""
轨迹生成器自测：验证各算法都能到达目标、且不超速/不超加速度。

    py test_trajectory.py
"""

import math
import sys

from trajectory import (PROFILES, RUCKIG_AVAILABLE, EMA, deadband, clamp,
                        make_profile, QuinticProfile)

DT = 0.04
VMAX, AMAX, JMAX = 60.0, 120.0, 600.0
fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}{('  ' + str(extra)) if extra else ''}")
    if not cond:
        fails.append(name)


def run(prof, target, ticks=400, tol=0.5):
    """跑到静止或超时，返回采样序列。"""
    samples = []
    for _ in range(ticks):
        p, v, a = prof.step(target)
        samples.append((p, v, a))
        if abs(target - p) <= tol and abs(v) <= 1.0:
            break
    return samples


print("1) 每种算法都能从 0 走到 200mm 并停住")
for key, cls in PROFILES.items():
    if key == "ruckig" and not RUCKIG_AVAILABLE:
        print(f"  [跳过] {key}（未安装）")
        continue
    prof = make_profile(key, DT, VMAX, AMAX, JMAX).reset(0.0)
    s = run(prof, 200.0)
    p, v, _ = s[-1]
    check(f"{key:10s} 到达目标", abs(p - 200.0) <= 0.5, f"终点 {p:.3f}mm，用了 {len(s)} 拍")
    if key != "step":
        vmax = max(abs(x[1]) for x in s)
        amax = max(abs(x[2]) for x in s)
        # scurve 的速度/加速度是对滤波后位置做差分估的，留一点数值余量
        tol_a = 1.15 if key == "scurve" else 1.02
        check(f"{key:10s} 速度不超限", vmax <= VMAX * 1.05, f"峰值 {vmax:.1f} <= {VMAX}")
        check(f"{key:10s} 加速度不超限", amax <= AMAX * tol_a, f"峰值 {amax:.1f} <= {AMAX}")

print("2) step 就是一步到位（对照组）")
prof = make_profile("step", DT, VMAX, AMAX).reset(0.0)
p, v, _ = prof.step(200.0)
check("一拍直达", abs(p - 200.0) < 1e-9, f"瞬时速度 {v:.0f} mm/s（= 冲击）")

print("3) jerk 受限的算法确实更平滑（加速度变化率更小）")
res = {}
for key in ("trapezoid", "scurve", "ruckig"):
    if key == "ruckig" and not RUCKIG_AVAILABLE:
        continue
    prof = make_profile(key, DT, VMAX, AMAX, JMAX).reset(0.0)
    s = run(prof, 200.0)
    jerks = [abs(b[2] - a[2]) / DT for a, b in zip(s, s[1:])]
    res[key] = max(jerks) if jerks else 0.0
    print(f"     {key:10s} 峰值 jerk = {res[key]:8.1f} mm/s^3")
check("S 曲线 jerk 明显低于梯形", res["scurve"] < res["trapezoid"],
      f"{res['scurve']:.0f} < {res['trapezoid']:.0f}")
if "ruckig" in res:
    check("Ruckig jerk 在设定上限附近", res["ruckig"] <= JMAX * 1.6,
          f"{res['ruckig']:.0f} <= {JMAX}")

print("4) 五次多项式的边界条件（终点速度、加速度归零）")
prof = QuinticProfile(DT, VMAX, AMAX).reset(0.0)
run(prof, 150.0, tol=0.01)
for _ in range(30):                 # 多跑几拍让多项式走满整个时长 T
    p, v, a = prof.step(150.0)
check("终点位置", abs(p - 150.0) < 0.05, f"{p:.4f}")
check("终点速度 ~ 0", abs(v) < 1.0, f"{v:.4f}")
check("终点加速度 ~ 0", abs(a) < 5.0, f"{a:.4f}")

print("5) 运动中途改目标（在线特性）—— 前伸到一半发现到极限了")
for key in ("trapezoid", "scurve", "quintic", "ruckig"):
    if key == "ruckig" and not RUCKIG_AVAILABLE:
        continue
    prof = make_profile(key, DT, VMAX, AMAX, JMAX).reset(0.0)
    for _ in range(15):                       # 先朝 500 跑一段，跑到全速
        prof.step(500.0)
    v_at_stop = prof.vel
    p_at_request = prof.pos
    stop_at = prof.stop_target()              # 请求刹停
    seq = []
    for _ in range(200):
        p, v, _ = prof.step(stop_at)
        seq.append((p, v))
        if abs(v) < 0.5:
            break
    p_end, v_end = seq[-1]
    check(f"{key:10s} 能刹停", abs(v_end) < 1.0, f"刹停用了 {len(seq)} 拍")
    check(f"{key:10s} 不反向倒车", p_end >= p_at_request - 0.5,
          f"请求时 {p_at_request:.1f} -> 停在 {p_end:.1f}")
    overshoot = p_end - stop_at
    check(f"{key:10s} 停在预测点附近", abs(overshoot) < 12.0,
          f"预测 {stop_at:.1f}，实际 {p_end:.1f}（速度 {v_at_stop:.1f} mm/s）")

print("6) EMA 滤波与死区")
ema = EMA(0.3)
for _ in range(60):
    ema.update(10.0)
check("EMA 收敛到常值", abs(ema.value - 10.0) < 0.01, f"{ema.value:.4f}")
noisy = EMA(0.3, init=0.0)
vals = [noisy.update(10.0 + (1 if i % 2 else -1)) for i in range(60)]
ripple = max(vals[-10:]) - min(vals[-10:])
check("EMA 把 ±1 抖动压到 <0.6", ripple < 0.6, f"残余抖动 {ripple:.3f}")
check("死区内归零", deadband(0.3, 0.5) == 0.0)
check("死区外扣掉死区宽度", abs(deadband(2.0, 0.5) - 1.5) < 1e-9)
check("clamp", clamp(99, -8, 8) == 8 and clamp(-99, -8, 8) == -8)

print()
if fails:
    print(f"{len(fails)} 项失败: {fails}")
    sys.exit(1)
print("轨迹生成器全部通过")
