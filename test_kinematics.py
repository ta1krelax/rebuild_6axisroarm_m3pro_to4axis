# -*- coding: utf-8 -*-
"""
连杆模型与抖动指标的离线测试（不需要真机）。

    py test_kinematics.py
"""

import glob
import json
import math
import os
import sys

import kinematics as K
import metrics as M

FAIL = []


def ok(cond, label, detail=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {label}" + (f"  {detail}" if detail else ""))
    if not cond:
        FAIL.append(label)


def head(t):
    print(f"\n{'=' * 70}\n{t}\n{'=' * 70}")


def test_model_matches_firmware():
    head("1) 标定出来的连杆模型能复现固件报的 xyz")
    files = sorted(glob.glob("data/run_*.csv"))
    if not files:
        print("  跳过：没有 data/run_*.csv")
        return None
    m = K.calibrate_from_csv(files, stride=13)
    # 门槛按"跨姿态族"定，不是按"同一族内"定。
    # 历史上只有 tit≈0 / r≈200~430 那一族数据时，残差是 0.0016mm；
    # 加入 tit≈+97° / r≈94 那一族之后涨到 0.028mm（逐点最大 0.14mm）——
    # 说明模型有个未建模的小项，只在姿态范围拉开时才显出来。
    # 0.03mm 对毫米级的直线度完全无所谓，但门槛不能再按 0.002mm 那一档定。
    ok(m.rms < 0.10, "位置残差 < 0.10mm（跨姿态族）", f"{m.rms:.4f}mm  n={m.n_fit}")
    ok(m.tit_rms_deg < 0.01, "tit 与 a3 是精确的直线关系",
       f"残差 {m.tit_rms_deg:.5f}°")
    ok(abs(abs(m.tit_alpha) - 1.0) < 1e-6, "a3 = -tit + 常数",
       f"alpha={m.tit_alpha:.6f}")
    # 逐点核对正解
    rows = M.load_csv(files[0])[::37]
    err = []
    for r in rows:
        x, y, z, tit = m.fk(r["base"], r["shoulder"], r["elbow"], r["wrist"])
        err.append(math.dist((x, y, z), (r["x_meas"], r["y_meas"], r["z_meas"])))
    ok(max(err) < 0.30, "正解逐点误差 < 0.30mm", f"max {max(err):.4f}mm")
    return m


def test_ik_roundtrip(m):
    head("2) 逆解 / 正解自洽")
    worst = 0.0
    n = 0
    for r0 in (150.0, 200.0, 300.0, 380.0):
        for z0 in (60.0, 120.0, 200.0):
            for tit in (-0.3, 0.0, 0.3):
                sol = m.ik_plane(r0, z0, tit)
                if sol is None:
                    continue
                n += 1
                r1, z1, a3 = m.fk_plane(*sol)
                worst = max(worst, abs(r1 - r0), abs(z1 - z0),
                            abs(m.tit_of(a3) - tit) * 200.0)
    ok(n > 20, "有足够多可达组合", f"n={n}")
    ok(worst < 1e-6, "逆解->正解回到原值", f"最大偏差 {worst:.2e}")

    ok(m.ik_plane(2000.0, 100.0, 0.0) is None, "够不着时返回 None")


def test_reach_monotone(m):
    head("3) 可用行程：单调、随姿态变化合理（关节空间）")
    JL = {"shoulder": (-1.57, 1.57), "elbow": (0.0, 3.14), "wrist": (-1.57, 1.57)}
    bands = K.bands_from_limits(JL, 0.95)
    R = math.radians

    def reach(qs, qe, qw):
        return K.max_reach_joint(m, R(qs), R(qe), R(qw), bands)[0]

    # 腕心起始半径越大，还能往外走的越少；而且两者的终点半径应该几乎相同
    a = reach(-30, 140, 70)
    b = reach(-10, 120, 70)
    rwa = m.wrist_center(R(-30), R(140))[0]
    rwb = m.wrist_center(R(-10), R(120))[0]
    ok(rwb > rwa, "第二个姿态腕心更靠外", f"{rwa:.1f} vs {rwb:.1f}mm")
    ok(b < a, "腕心越靠外、还能伸的越少", f"{a:.1f}mm vs {b:.1f}mm")

    # 到位那一点仍然可行，再往外一点不可行
    sigma = R(-30 + 140 + 70)
    rw0, zw0 = m.wrist_center(R(-30), R(140))
    inside = m.joints_for_reach(rw0 + a - 0.2, zw0, sigma)
    outside = m.joints_for_reach(rw0 + a + 3.0, zw0, sigma)
    inb = lambda sol: sol is not None and all(
        bands[k][0] <= q <= bands[k][1]
        for k, q in zip(("shoulder", "elbow", "wrist"), sol))
    ok(inb(inside), "极限内侧可行")
    ok(not inb(outside), "极限外侧不可行")

    rep = K.reach_report_joint(m, R(-30), R(140), R(70), bands, 0.70)
    ok(abs(rep["s_target"] - 0.70 * rep["s_geom"]) < 1e-9, "70% 就是 70%",
       f"{rep['s_target']:.1f} / {rep['s_geom']:.1f}mm")
    # 关节行程收紧，可用行程不该变大
    tight = K.bands_from_limits(JL, 0.60)
    s3 = K.max_reach_joint(m, R(-30), R(140), R(70), tight)[0]
    ok(s3 <= a + 1e-9, "关节可用区间收紧后行程不增", f"{s3:.1f} <= {a:.1f}mm")
    # 沿途姿态必须恒定 —— 这是"朝向不变"的几何保证
    worst = 0.0
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        sol = m.joints_for_reach(rw0 + frac * a, zw0, sigma)
        if sol:
            worst = max(worst, abs(sum(sol) - sigma))
    ok(worst < 1e-12, "全程三轴之和恒等于 Σ0", f"最大偏差 {math.degrees(worst):.2e}°")


JL_W = (-1.57, 1.57)          # wrist 的关节行程（弧度），和 roarm_m3 一致


def test_start_pose_guard(m):
    head("3b) 起始姿态校验：只查关节空间的两条，不查任何笛卡尔量")
    from horizontal_reach import HomePose
    R = math.radians
    bands = K.bands_from_limits(
        {"shoulder": (-1.57, 1.57), "elbow": (0.0, 3.14), "wrist": JL_W}, 0.95)

    def mk(qb, qs, qe, qw):
        x, y, z, tit = m.fk(R(qb), R(qs), R(qe), R(qw))
        return HomePose(x=x, y=y, z=z, t=tit, r=0.0, g=3.14, tit=tit,
                        t_field=R(qw),
                        joints={"base": R(qb), "shoulder": R(qs), "elbow": R(qe),
                                "wrist": R(qw), "roll": 0.0, "hand": 3.14})

    # 用户报的那个被误拒的姿态：固件那个幻影点离底座轴心只有 0.8mm、
    # atan2(y,x) 和 base 差 180°。笛卡尔判据会否掉它，关节判据必须放行 ——
    # 它物理上有 287mm 可用行程。
    folded = mk(-88.2, -33.4, 150.2, 66.8)
    probs, notes = K.check_start_pose_joint(m, folded, bands)
    ok(not probs, "被笛卡尔判据误拒的姿态现在放行",
       f"幻影点离轴心 {math.hypot(folded.x, folded.y):.1f}mm；" + "; ".join(probs))
    s_max, why = K.max_reach_joint(m, folded.joints["shoulder"],
                                   folded.joints["elbow"],
                                   folded.joints["wrist"], bands)
    ok(s_max > 250.0, "  而且确实有可用行程", f"{s_max:.1f}mm，卡在 {why}")
    ok(any("Σ" in x for x in notes), "  提示里报了姿态 Σ", notes[:1])

    # 关节已经出界的姿态必须拦
    bad = mk(-90.0, -88.0, 170.0, 84.0)
    p2, _ = K.check_start_pose_joint(m, bad, bands)
    ok(bool(p2), "关节出界的姿态被拦", "; ".join(x[:40] for x in p2))

    # 末端朝下 / 朝上都放行（装转接座是正常工况）
    for qw_t, label in ((-80.0, "末端大幅朝下"), (20.0, "末端朝上")):
        d = mk(-90.0, -35.1, 152.5, qw_t)
        pd, _ = K.check_start_pose_joint(m, d, bands)
        ok(not pd, f"{label}（wrist {qw_t:+.0f}°）放行", "; ".join(pd))

    # 调参真实用过的起点必须放行
    real = mk(-84.2, -34.7, 144.5, -20.5)
    p3, _ = K.check_start_pose_joint(m, real, bands)
    ok(not p3, "调参实际用的起点放行")


def test_bandpass():
    head("4) 抖动指标：该为零的必须为零")
    n = 200
    ok(M._rms(M.bandpass([5.0] * n)) < 1e-9, "常量 -> 0")
    ok(M._rms(M.bandpass([2.0 * i for i in range(n)])) < 1e-9, "线性斜坡 -> 0")
    quad = [0.5 * 100.0 * (i * 0.08) ** 2 for i in range(n)]
    r_quad = M._rms(M.bandpass(quad))
    ok(r_quad < 1e-6, "匀加速（二次）-> 0",
       f"{r_quad:.2e}mm   ← 用滑动平均去趋势的话这里会是十几毫米")
    # 真抖动要被测出来，而且幅度对得上
    amp, f = 0.5, 1.5
    sine = [amp * math.sin(2 * math.pi * f * i * 0.08) for i in range(n)]
    r_sine = M._rms(M.bandpass(sine))
    ok(0.5 * amp / math.sqrt(2) < r_sine < 1.3 * amp / math.sqrt(2),
       f"{f}Hz 正弦被测出来", f"{r_sine:.3f} vs 理论 RMS {amp / math.sqrt(2):.3f}")
    # 6Hz（远超舵机带宽，全是量化噪声）应该被压掉
    hi = [amp * math.sin(2 * math.pi * 6.0 * i * 0.08) for i in range(n)]
    ok(M._rms(M.bandpass(hi)) < 0.5 * r_sine, "6Hz 被压制",
       f"{M._rms(M.bandpass(hi)):.3f}mm")


def test_core_window():
    head("5) 统计窗口：掐掉起步段和靠近极限段")
    rows = [{"s_raw": i, "s_cmd": i, "fb_fresh": 1} for i in range(0, 201)]
    core, info = M.core_window(rows)
    lo = min(r["s_raw"] for r in core)
    hi = max(r["s_raw"] for r in core)
    ok(lo >= M.CORE_LEAD_MM - 1e-9, "起步 8mm 不计入", f"下界 {lo}")
    ok(abs(hi - M.CORE_HI_FRAC * 200) <= 1.0, "只统计到 85%", f"上界 {hi}")
    ok(info["stroke"] == 200, "行程识别正确", f"{info['stroke']}")


def test_real_csv_metrics():
    head("6) 拿真机 CSV 跑一遍完整指标")
    p = "data/run_final_3cycles.csv"
    if not os.path.exists(p):
        print("  跳过：没有历史数据")
        return
    rows = M.load_csv(p)
    import statistics
    th0 = statistics.median(r["theta_meas"] - math.radians(r["base_dev_deg"])
                            for r in rows)
    hz = statistics.median(r["z_meas"] - r["dz"] for r in rows)
    reps = [M.analyse(rows, hz, th0, cycle=c) for c in (1, 2, 3)]
    ok(all(r["ok"] for r in reps), "三轮都能出指标")
    s = M.summarize(reps)
    ok(0.2 < s["jitter"] < 10.0, "总抖动量级合理", f"{s['jitter']:.3f}mm")
    ok(s["jit_cmd_z"] > 0.5 * s["jit_dz"],
       "实测 z 抖动主要由指令 z 抖动解释",
       f"指令 {s['jit_cmd_z']:.3f} vs 实测 {s['jit_dz']:.3f}mm")
    # 历史数据是"越跑越抖"的，这条结论是后面所有优化的出发点
    js = [r["jitter"] for r in reps]
    ok(js[-1] > js[0], "历史数据逐轮变抖（下垂表越学越锯齿）",
       " -> ".join(f"{v:.2f}" for v in js))


def main():
    m = test_model_matches_firmware()
    if m is None:
        p = "data/link_model.json"
        if not os.path.exists(p):
            print("没有数据也没有已存模型，无法继续")
            return 1
        m = K.LinkModel.from_dict(json.load(open(p, encoding="utf-8")))
    test_ik_roundtrip(m)
    test_reach_monotone(m)
    test_start_pose_guard(m)
    test_bandpass()
    test_core_window()
    test_real_csv_metrics()
    print()
    if FAIL:
        print(f"{len(FAIL)} 项失败: " + "; ".join(FAIL))
        return 1
    print("连杆模型与抖动指标测试全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
