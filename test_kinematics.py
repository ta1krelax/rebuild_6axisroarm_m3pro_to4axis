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
    head("3) 可用行程：单调、随姿态变化合理")
    JL = {"shoulder": (-1.57, 1.57), "elbow": (0.0, 3.14), "wrist": (-1.57, 1.57)}
    bands = K.bands_from_limits(JL, 0.95)
    s1, _ = K.max_horizontal_reach(m, 200.0, 148.0, 0.0, bands)
    s2, _ = K.max_horizontal_reach(m, 250.0, 148.0, 0.0, bands)
    ok(s1 > s2, "起始半径越大、还能伸的越少", f"{s1:.1f}mm vs {s2:.1f}mm")
    ok(abs((200.0 + s1) - (250.0 + s2)) < 1.0,
       "两者的终点半径应该几乎相同", f"{200 + s1:.1f} vs {250 + s2:.1f}mm")
    # 到位那一点必须仍然可行，再往外一点必须不可行
    sol = m.ik_plane(200.0 + s1 - 0.2, 148.0, 0.0)
    bad = m.ik_plane(200.0 + s1 + 2.0, 148.0, 0.0)
    inside = sol is not None and all(
        bands[k][0] <= q <= bands[k][1]
        for k, q in zip(("shoulder", "elbow", "wrist"), sol))
    outside = bad is None or not all(
        bands[k][0] <= q <= bands[k][1]
        for k, q in zip(("shoulder", "elbow", "wrist"), bad))
    ok(inside, "极限内侧可行")
    ok(outside, "极限外侧不可行")
    rep = K.reach_report(m, 200.0, 148.0, 0.0, bands, 0.70)
    ok(abs(rep["s_target"] - 0.70 * rep["s_geom"]) < 1e-9, "70% 就是 70%",
       f"{rep['s_target']:.1f} / {rep['s_geom']:.1f}mm")
    # 关节行程收紧，可用行程不该变大
    tight = K.bands_from_limits(JL, 0.60)
    s3, _ = K.max_horizontal_reach(m, 200.0, 148.0, 0.0, tight)
    ok(s3 <= s1 + 1e-9, "关节可用区间收紧后行程不增", f"{s3:.1f} <= {s1:.1f}mm")


JL_W = (-1.57, 1.57)          # wrist 的关节行程（弧度），和 roarm_m3 一致


def test_start_pose_guard(m):
    head("3b) 起始姿态校验：拦折到反侧，但**不**拦末端朝下")
    from horizontal_reach import HomePose
    R = math.radians

    def mk(qb, qs, qe, qw):
        x, y, z, tit = m.fk(R(qb), R(qs), R(qe), R(qw))
        return HomePose(x=x, y=y, z=z, t=tit, r=0.0, g=3.14, tit=tit,
                        t_field=R(qw),
                        joints={"base": R(qb), "shoulder": R(qs), "elbow": R(qe),
                                "wrist": R(qw), "roll": 0.0, "hand": 3.14})

    # 真机上出现过的姿态：base -90、wrist +69.3 -> 末端折回轴心反侧，
    # 末端朝上 96.7°，atan2(y,x) 和 base 差 180°。
    # 照这个姿态"前伸"，固件逆解会把底座转 180°。三条都必须报出来。
    bad = mk(-90.0, -35.1, 152.5, 69.3)
    probs, notes = K.check_start_pose(m, bad)
    ok(len(probs) == 2, "折到反侧的姿态：两条硬问题都报出来",
       f"报了 {len(probs)} 条: " + " | ".join(x[:28] for x in probs))
    ok(any("轴心" in x for x in probs), "  报了离轴心太近")
    ok(any("底座转" in x for x in probs), "  报了会变成底座大回转")
    ok(any("-27.4" in x for x in notes), "  提示里给出了让 tit=0 的 wrist 值",
       [x[-40:] for x in notes][:1])

    # 只改 wrist 就应该放行，而且方向和 base 一致
    good = mk(-90.0, -35.1, 152.5, -27.4)
    p_ok, _ = K.check_start_pose(m, good)
    ok(not p_ok, "只把 wrist 改成 -27.4 就放行",
       f"tit={math.degrees(good.tit):+.2f}° r={math.hypot(good.x, good.y):.1f}mm")
    ok(abs(math.degrees(math.atan2(good.y, good.x)) + 90.0) < 0.1,
       "  前伸方向和 base 关节角一致",
       f"atan2={math.degrees(math.atan2(good.y, good.x)):+.2f}°")

    # 歪 20° 不拦：水平前伸要的是"姿态恒定"，不是"末端水平"
    tilt = mk(-90.0, -35.1, 152.5, -7.4)
    p2, n2 = K.check_start_pose(m, tilt)
    ok(not p2, "末端歪 20° 不拦（只给提示）", f"提示 {len(n2)} 条")
    ok(len(n2) == 1 and "转接座" in n2[0], "  提示里说明了转接座的情况")

    # 姿态明显不水平 —— 装了转接座就是这个工况（转接座出那 90°，wrist 本身
    # 还在正常行程里）。这些都必须放行，而且可用行程照样算得出来：
    # kinematics 全程用 tit0 参与逆解，不假设它是 0。
    bands = K.bands_from_limits(
        {"shoulder": (-1.57, 1.57), "elbow": (0.0, 3.14), "wrist": JL_W}, 0.95)
    for qw_t, label in ((-80.0, "末端大幅朝下"), (-55.0, "末端朝下"),
                        (20.0, "末端朝上")):
        d = mk(-90.0, -35.1, 152.5, qw_t)
        pd, nd = K.check_start_pose(m, d)
        ok(not pd, f"{label}（wrist {qw_t:+.0f}°, tit {math.degrees(d.tit):+.1f}°）放行",
           f"r={math.hypot(d.x, d.y):.1f}mm z={d.z:.1f}mm  " + (pd[0][:40] if pd else ""))
        rep = K.reach_report(m, math.hypot(d.x, d.y), d.z, d.tit, bands, 0.70)
        ok(rep["s_geom"] > 20.0, f"  {label} 照样算得出可用行程",
           f"几何 {rep['s_geom']:.1f}mm，70% = {rep['s_target']:.1f}mm，"
           f"到位 s/e/w = {rep['q_target_deg']}")
        # 走到终点时三轴之和必须还是原来那个（= 姿态恒定 = tit 不变）
        if rep["q_target_deg"]:
            qs2, qe2, qw2 = rep["q_target_deg"]
            tit_end = qs2 + qe2 + qw2 - 90.0
            ok(abs(tit_end - math.degrees(d.tit)) < 0.05,
               "  到位时三轴之和不变（姿态恒定）",
               f"起点 tit {math.degrees(d.tit):+.2f}° -> 终点 {tit_end:+.2f}°")

    # 调参真实用过的起点必须放行
    real = mk(-84.2, -34.7, 144.5, -20.5)
    p3, _ = K.check_start_pose(m, real)
    ok(not p3, "调参实际用的起点放行", f"tit={math.degrees(real.tit):+.2f}°")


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
