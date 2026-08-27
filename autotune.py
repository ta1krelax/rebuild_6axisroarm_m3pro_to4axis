# -*- coding: utf-8 -*-
"""
水平前伸的本地调参台。

整个调参过程留在本机跑完，只在最后吐一张紧凑的表出来（`--stage report`）。
中间每一趟的完整采样都存成 CSV，可以离线重算指标而不用再动机械臂。

流程：

    plan     只算不动：量链路吞吐、记录起始姿态、按几何算出可用行程和本次终点
    warmup   在目标速度下学下垂曲线，存盘并冻结 —— 之后所有试验共用同一条曲线
    round1   四种轨迹算法各一套合理参数，各跑 --repeats 遍，挑出最优方法
    round2   只用挑出来的方法，扫参数网格，每组跑 --repeats 遍
    report   读 results.jsonl，打印排名表

    py autotune.py --port COM5 --stage plan
    py autotune.py --port COM5 --stage warmup --yes
    py autotune.py --port COM5 --stage round1 --yes --repeats 1
    py autotune.py --port COM5 --stage round2 --yes --repeats 5
    py autotune.py --stage report

几个刻意的设计决定，改之前先看这里：

* **终点由 kinematics 算，不再靠探测。** 起始姿态一定，保持末端水平能伸多远
  就是被连杆长度和关节行程唯一确定的。所以 `probe_first=False`，省掉一整趟
  低速探测，而且每次试验的终点严格相同 —— 不然行程不一样，抖动没法比。
* **下垂曲线在试验期间冻结**（`droop_learn=False`）。开着学的话第 N 趟会吃到
  第 N-1 趟的成果，试验之间就耦合了，参数好不好完全看不出来。
* **每趟之间强制回位 + 静置**。静摩擦的状态取决于停了多久，不统一的话
  起步瞬态会带着中段一起变。
* **指标只算中段**，见 metrics.py。起步整定段允许微调、靠近极限允许抖，
  这两段都不进目标函数。
"""

import argparse
import json
import math
import os
import signal
import statistics
import sys
import time
from dataclasses import asdict

import kinematics as K
import metrics as M
from horizontal_reach import (HorizontalReach, ReachConfig, HomePose, GUARD_JOINTS,
                              PHASE_DONE, PHASE_ABORT)
from roarm_m3 import RoArmM3, JOINT_LIMITS_RAD, Joint

DEG = 180.0 / math.pi
JOINT_LIMITS = {n: JOINT_LIMITS_RAD[Joint[n.upper()]] for n in GUARD_JOINTS}
OUT_DIR = "tune"
RESULTS = "results.jsonl"
_MODEL = [None]        # 连杆模型，make_plan 里填进来，run_trial 报杆尖指标要用


# --------------------------------------------------------------- 公共配置

def base_config(args, stroke):
    """所有试验共用的底子。只有被 overrides 显式改掉的项才会不同。"""
    return dict(
        axis_mode=args.axis,
        rate_hz=args.rate, fb_divisor=args.fb_div,
        max_vel=args.vel, max_acc=100.0, max_jerk=400.0,
        stroke_mm=stroke,
        # 安全上限留 12% 余量：终点已经是几何极限的 70%，这里只是兜底
        max_travel=stroke * 1.12,
        joint_limit_frac=args.limit_frac,
        lock_axes=True, lock_base=True, lock_pitch=True,
        kp=0.25, ki=1.6, corr_limit=45.0, deadband_mm=0.4,
        ema_alpha=0.35,
        lag_ff_auto=True, lag_ff=0.30,
        droop_ff=True, droop_learn=False,
        probe_first=False,                 # 终点是算出来的，不用探
        use_z_guard=True, z_hard=15.0, z_tol=2.0,
        plane_tol=60.0,
        leadin_mm=args.leadin, leadin_vel=15.0, leadin_settle_s=3.0,
        dwell_s=0.5, settle_s=3.0, return_home=True,
        cycles=1, preflight=False,
        tool_along=args.tool_along, tool_perp=args.tool_perp,
    )


# 第一轮：四种方法，各一套"合理"参数。
# 加速度/jerk 三家统一，比的就是同样限制下的剖面形状；trapezoid 和 quintic
# 用不到 jerk（前者只限加速度，后者由多项式本身决定）。
ROUND1 = [
    ("trapezoid", {"profile": "trapezoid", "max_acc": 100.0, "max_jerk": 0.0}),
    ("scurve",    {"profile": "scurve",    "max_acc": 100.0, "max_jerk": 400.0}),
    ("quintic",   {"profile": "quintic",   "max_acc": 100.0, "max_jerk": 0.0}),
    ("ruckig",    {"profile": "ruckig",    "max_acc": 100.0, "max_jerk": 400.0}),
]


def round2_grid(profile, uses_jerk):
    """第二轮的参数网格。

    离线把历史数据分解过（见 ReachConfig 里 droop_src 那一段的注释）：
    中段抖动七成来自下垂前馈通道，其次是 PI 通道，轨迹本身只占零点几毫米。
    所以网格重点放在这两条通道上，轨迹参数只扫一档粗细。
    """
    g = []
    # A 组：前馈通道降噪（预期收益最大）
    g.append(("A0_基准", {}))
    g.append(("A1_前馈按指令查表", {"droop_src": "cmd"}))
    g.append(("A2_前馈拟合直线", {"droop_src": "cmd", "droop_fit": "linear"}))
    g.append(("A3_前馈拟合常数", {"droop_src": "cmd", "droop_fit": "const"}))
    g.append(("A4_前馈表平滑5", {"droop_src": "cmd", "droop_smooth": 5}))
    # B 组：闭环通道降噪（在 A 组最优之上叠加，由 --base-overrides 传进来）
    g.append(("B1_只在新帧更新", {"pi_on_fresh": True}))
    g.append(("B2_斜率限幅0.3", {"corr_slew": 0.3}))
    g.append(("B3_斜率限幅0.15", {"corr_slew": 0.15}))
    g.append(("B4_死区1.0", {"deadband_mm": 1.0}))
    g.append(("B5_ki减半", {"ki": 0.8}))
    g.append(("B6_EMA0.20", {"ema_alpha": 0.20}))
    # C 组：靠近极限不再微调（用户明确允许这一段抖）
    g.append(("C1_过80%冻结", {"corr_freeze_frac": 0.80}))
    # D 组：轨迹参数
    g.append(("D1_加速度60", {"max_acc": 60.0}))
    if uses_jerk:
        g.append(("D2_jerk200", {"max_jerk": 200.0}))
        g.append(("D3_jerk800", {"max_jerk": 800.0}))
    return g


# --------------------------------------------------------------- 链路 / 起始姿态

def link_check(arm, secs=3.0, hz=30.0):
    """量反馈吞吐。只发 T:105，不复位 ESP32 —— 复位会让手臂自己开到初始位姿，
    把用户设定好的起始角度冲掉（diagnose.py 的步骤 5 就会干这件事）。"""
    t_end = time.perf_counter() + secs
    prev, n = None, 0
    dt = 1.0 / hz
    nxt = time.perf_counter()
    while time.perf_counter() < t_end:
        arm.send({"T": 105})
        fb = arm.latest(1051)
        if fb is not None and fb is not prev:
            n += 1
            prev = fb
        nxt = max(nxt + dt, time.perf_counter())
        time.sleep(max(0.0, nxt - time.perf_counter()))
    return n / secs


def load_model(path="data/link_model.json"):
    with open(path, encoding="utf-8") as fp:
        return K.LinkModel.from_dict(json.load(fp))


def make_plan(arm, args, log):
    hz = link_check(arm, args.link_secs)
    model = load_model()
    if args.goto:
        r_to, z_to, tit_to = [float(v) for v in args.goto.split(",")]
        if not args.yes:
            log("有 --goto 但没有 --yes，不动机械臂", "warn")
            raise SystemExit(2)
        goto_pose(arm, model, args, log, r_to, z_to, math.radians(tit_to),
                  base_to=args.goto_base, vel=args.goto_vel)
    fb = arm.feedback(timeout=3)
    home = HomePose.from_feedback(fb, "tit")
    log(f"链路反馈吞吐 {hz:.1f} Hz"
        + ("   ← 低于 5Hz，闭环数据不可信，先查固件补丁" if hz < 5 else ""))
    log("起始姿态: " + home.describe().replace("\n", "\n  "))
    log("连杆模型: " + model.describe().replace("\n", "\n  "))
    # 用模型正解核对一次固件报的 xyz。对不上就说明模型或反馈字段有问题，
    # 这时候算出来的行程不能用。
    j = home.joints
    fx, fy, fz, ftit = model.fk(j["base"], j["shoulder"], j["elbow"], j["wrist"])
    err = math.dist((fx, fy, fz), (home.x, home.y, home.z))
    log(f"正解自检: 模型算 ({fx:.1f}, {fy:.1f}, {fz:.1f}) vs 固件报 "
        f"({home.x:.1f}, {home.y:.1f}, {home.z:.1f})   差 {err:.3f}mm；"
        f"倾角 模型 {ftit * DEG:+.2f}° vs tit {home.tit * DEG:+.2f}°")
    if err > 2.0:
        # sim_arm 用的是另一套（估的）连杆参数，对不上是正常的
        msg = f"正解自检不过（差 {err:.1f}mm），行程算不准，先重新标定（py kinematics.py）"
        if not args.sim:
            raise SystemExit(msg)
        log("  " + msg + "   —— 仿真模式，忽略", "warn")

    # 起始姿态的两条硬要求（离轴心够远 / 前伸方向和 base 一致），
    # 见 kinematics.check_start_pose。第二条最危险：手臂折到反侧的时候
    # "前伸"会变成底座 180° 大回转。
    # 注意**不查** tit 是否为 0：水平前伸要的是"姿态恒定"而不是"末端水平"，
    # 末端朝下（装了转接座）是正常工况。
    bands = K.bands_from_limits(
        {k: v for k, v in JOINT_LIMITS.items() if k != "base"}, args.limit_frac)
    if args.axis == "joint":
        probs, notes = K.check_start_pose_joint(model, home, bands)
    else:
        probs, notes = K.check_start_pose(model, home,
                                          tit_note_deg=args.tit_note_deg)
    for x in notes:
        log("  提示：" + x, "warn")
    if probs:
        raise SystemExit("起始姿态不能用：\n"
                         + "\n".join("  · " + x for x in probs)
                         + "\n  先调好姿态：手动摆，或者用 --goto R,Z,0 挪过去。")

    if args.axis == "joint":
        j2 = home.joints
        rep = K.reach_report_joint(model, j2["shoulder"], j2["elbow"], j2["wrist"],
                                   bands, args.frac)
    else:
        rep = K.reach_report(model, home.radius, home.z, home.tit, bands, args.frac)
    stroke = min(rep["s_target"], args.travel_cap)
    if args.sim:
        stroke = min(args.travel_cap, 200.0)   # 仿真的连杆参数不是这一套
    log(f"几何可用行程 {rep['s_geom']:.1f}mm（卡在: {rep['limiter']}）")
    log(f"  关节角  起点 {rep['q0_deg']}  ->  几何极限 {rep['q_geom_deg']}")
    log(f"本次终点 = {args.frac * 100:.0f}% × {rep['s_geom']:.1f} = "
        f"{rep['s_target']:.1f}mm"
        + (f"，被 --travel-cap 压到 {stroke:.1f}mm" if stroke < rep["s_target"] - 0.1
           else "")
        + f"   到位时关节角 {rep['q_target_deg']}")
    _MODEL[0] = model
    return home, model, rep, stroke, hz


def goto_pose(arm, model, args, log, r_to, z_to, tit_to, base_to=None,
              vel=25.0, rate=25.0):
    """把手臂慢慢挪到指定的起始姿态：半径 r、高度 z、末端倾角 tit。

    先用连杆模型把整条路径的逆解算一遍，全程都在关节可用区间里才下发。
    这一步是"用户设定起始角度"的实现 —— 手动摆也行，但摆不准，
    而且摆完的 tit 往往差几度，末端就不是真的水平。
    """
    fb = arm.feedback(timeout=3)
    r0 = math.hypot(float(fb["x"]), float(fb["y"]))
    z0 = float(fb["z"])
    tit0 = float(fb.get("tit", 0.0))
    th0 = math.atan2(float(fb["y"]), float(fb["x"]))
    th_to = th0 if base_to is None else math.radians(base_to)
    bands = K.bands_from_limits(
        {k: v for k, v in JOINT_LIMITS.items() if k != "base"}, args.limit_frac)

    dist = math.hypot(r_to - r0, z_to - z0) + abs(math.degrees(tit_to - tit0)) * 2.0 \
        + abs(math.degrees(th_to - th0)) * 3.0
    n = max(2, int(rate * max(0.8, dist / max(5.0, vel))))
    log(f"  移动到起始姿态: r {r0:.1f}->{r_to:.1f}mm  z {z0:.1f}->{z_to:.1f}mm  "
        f"tit {tit0 * DEG:+.1f}->{tit_to * DEG:+.1f}°  "
        f"base {th0 * DEG:+.1f}->{th_to * DEG:+.1f}°   {n} 步 / {n / rate:.1f}s")

    path = []
    for i in range(1, n + 1):
        u = i / n
        r = r0 + (r_to - r0) * u
        z = z0 + (z_to - z0) * u
        tit = tit0 + (tit_to - tit0) * u
        th = th0 + (th_to - th0) * u
        sol = model.ik_plane(r, z, tit)
        if sol is None:
            raise SystemExit(f"移动路径第 {i}/{n} 步逆解够不着 "
                             f"(r={r:.1f}, z={z:.1f}, tit={tit * DEG:.1f}°)，不动")
        for name, q in zip(("shoulder", "elbow", "wrist"), sol):
            lo, hi = bands[name]
            if not (lo <= q <= hi):
                raise SystemExit(
                    f"移动路径第 {i}/{n} 步 {name} 出界 {q * DEG:.1f}°"
                    f"（可用 {lo * DEG:.1f}~{hi * DEG:.1f}°），不动")
        path.append((r * math.cos(th), r * math.sin(th), z, tit))

    dt = 1.0 / rate
    nxt = time.perf_counter()
    for x, y, z, tit in path:
        arm.send({"T": 1041, "x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
                  "t": round(tit, 4), "r": round(float(fb.get("r", 0.0)), 4),
                  "g": round(float(fb.get("g", 3.14)), 4)})
        nxt = max(nxt + dt, time.perf_counter())
        time.sleep(max(0.0, nxt - time.perf_counter()))
    # 舵机滞后约 0.3s，等它真的走到
    time.sleep(1.5)
    fb2 = arm.feedback(timeout=3)
    r1 = math.hypot(float(fb2["x"]), float(fb2["y"]))
    log(f"  到位: r={r1:.1f}mm  z={float(fb2['z']):.1f}mm  "
        f"tit={float(fb2.get('tit', 0.0)) * DEG:+.2f}°  "
        f"base={math.atan2(float(fb2['y']), float(fb2['x'])) * DEG:+.2f}°")
    return fb2


def ensure_home(arm, home, log, tol=1.5, timeout=10.0):
    """把手臂送回记录的起始位姿并等它停稳。每趟试验的初始条件必须一样。"""
    cmd = {"T": 1041, "x": round(home.x, 2), "y": round(home.y, 2),
           "z": round(home.z, 2), "t": round(home.t, 4),
           "r": round(home.r, 4), "g": round(home.g, 4)}
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout:
        arm.send(cmd)
        arm.send({"T": 105})
        time.sleep(0.15)
        fb = arm.latest(1051)
        if fb is None:
            continue
        d = math.dist((float(fb["x"]), float(fb["y"]), float(fb["z"])),
                      (home.x, home.y, home.z))
        last = d
        if d <= tol:
            return True, d
    log(f"回位超时：离起始位姿还有 {last:.1f}mm（阈值 {tol:.1f}）", "warn")
    return False, last if last is not None else 999.0


# --------------------------------------------------------------- 单趟试验

def run_trial(arm, home, cfg_kw, tag, args, log, droop_path=None,
              preflight=False, save_csv=True):
    cfg = ReachConfig(**cfg_kw)
    cfg.preflight = preflight
    rc = HorizontalReach(arm, home, cfg, JOINT_LIMITS, model=_MODEL[0],
                         on_event=lambda m, l="info": log(f"    [{l}] {m}"))
    n_droop = 0
    if droop_path and os.path.exists(droop_path):
        n_droop = rc.load_droop(droop_path)

    t0 = time.time()
    rc.start()
    while rc.is_running():
        if time.time() - t0 > args.trial_timeout:
            log("    试验超时，急停", "warn")
            rc.abort()
            break
        time.sleep(0.15)
    rc.join(6)
    el = time.time() - t0

    tool = (K.Tool(cfg.tool_along, cfg.tool_perp)
            if (cfg.tool_along or cfg.tool_perp) else None)
    rep = M.analyse(rc.samples, rc.z_ref, home.theta, cycle=cfg.cycles,
                    model=_MODEL[0], tool=tool, tit0=rc.pitch_ref)
    # rc.reached 是**刹停触发那一刻**的实测行程，它含着一整个 v·τ 的跟踪滞后，
    # 所以关掉速度前馈时会显得"少走了 2mm"。真正的终点精度要看停留段结束时
    # 的位置 —— 舵机在刹停+停留期间会把滞后追平。
    dwell = [s["s_raw"] for s in rc.samples if s["phase"] == "停留"]
    rec = {
        "tag": tag, "t_wall": el, "phase": rc.phase, "stop_reason": rc.stop_reason,
        "reached": rc.reached, "reached_cmd": rc.reached_cmd,
        "reached_settled": (dwell[-1] if dwell else rc.reached),
        "stroke_mm": cfg.stroke_mm, "profile": cfg.profile,
        "fb_rate": rc.fb_rate, "final_rate": rc.final_rate,
        "n_droop": n_droop, "worst_dz": rc.worst_dz, "main_start": rc.main_start,
        "cfg": {k: v for k, v in asdict(cfg).items()},
        "metrics": rep,
    }
    if save_csv:
        os.makedirs(os.path.join(OUT_DIR, "csv"), exist_ok=True)
        p = os.path.join(OUT_DIR, "csv", f"{tag}.csv")
        rc.to_csv(p)
        rec["csv"] = p
    return rec, rc


def append_result(rec):
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, RESULTS), "a", encoding="utf-8") as fp:
        fp.write(json.dumps(rec, ensure_ascii=False) + "\n")


def one_line(rec):
    m = rec["metrics"]
    if not m.get("ok"):
        return (f"    -> 无效: {m.get('why', '?')}  相位={rec['phase']}  "
                f"停止原因={rec['stop_reason']}")
    return (f"    -> 总抖动 {m['jitter']:.3f}mm "
            f"(dz {m['jit_dz']:.3f} / s {m['jit_s']:.3f})  "
            f"指令z粗糙 {m['jit_cmd_z']:.3f}  "
            f"中段|dz|max {m['dz_core']['max_abs']:.2f}  "
            f"行程 {rec['reached']:.1f}mm  {m['t_extend']:.1f}s  "
            f"反馈 {m['fb_hz']:.1f}Hz")


# --------------------------------------------------------------- 各阶段

def stage_warmup(arm, home, base, args, log):
    """在目标速度下学下垂曲线。学完存盘，之后所有试验都冻结着用同一条。"""
    path = args.droop_file
    cfg = dict(base)
    cfg.update(droop_learn=True, droop_ff=True, cycles=args.warmup_cycles,
               dwell_s=0.5, settle_s=3.0)
    log(f"\n=== warmup: {args.warmup_cycles} 轮学下垂曲线 @ {args.vel:.0f}mm/s ===")
    ensure_home(arm, home, log)
    time.sleep(args.rest_s)
    rec, rc = run_trial(arm, home, cfg, "warmup", args, log,
                        droop_path=path if args.reuse_droop else None,
                        preflight=True)
    n = rc.save_droop(path)
    tbl = rc.droop_table
    log(f"  下垂曲线 {n} 个分箱 -> {path}")
    if tbl:
        vals = [v for _, v in tbl]
        log(f"  曲线范围 {tbl[0][0]:.0f}~{tbl[-1][0]:.0f}mm，"
            f"补偿 {min(vals):+.1f}~{max(vals):+.1f}mm，"
            f"中位 {statistics.median(vals):+.1f}mm")
        # 逐箱跳变的大小直接决定这条通道能往指令里灌多少抖动
        jumps = [abs(vals[i + 1] - vals[i]) for i in range(len(vals) - 1)]
        if jumps:
            log(f"  逐箱跳变 中位 {statistics.median(jumps):.2f}mm  "
                f"最大 {max(jumps):.2f}mm   ← 这就是前馈通道的抖动源")
    rec["tag"] = "warmup"
    rec["stage"] = "warmup"
    append_result(rec)
    log(one_line(rec))
    return path


def run_group(arm, home, base, variants, args, log, stage, droop_path):
    """把一组 (名字, overrides) 各跑 repeats 遍。返回 {名字: [记录...]}"""
    out = {}
    fails = 0
    first = True
    for name, ov in variants:
        reps = []
        for i in range(args.repeats):
            tag = f"{stage}_{name}_r{i + 1}"
            log(f"\n--- {tag}  {ov} ---")
            ok, d = ensure_home(arm, home, log, tol=args.home_tol)
            time.sleep(args.rest_s)
            cfg = dict(base)
            cfg.update(ov)
            rec, _ = run_trial(arm, home, cfg, tag, args, log,
                               droop_path=droop_path, preflight=first)
            first = False
            rec["stage"] = stage
            rec["variant"] = name
            rec["overrides"] = ov
            rec["home_gap_mm"] = d
            append_result(rec)
            log(one_line(rec))
            reps.append(rec)
            if rec["phase"] == PHASE_ABORT or not rec["metrics"].get("ok"):
                fails += 1
                if fails >= args.max_fails:
                    raise SystemExit(f"连续/累计 {fails} 趟无效，停下来查原因")
            else:
                fails = 0
        out[name] = reps
    return out


def rank(groups, key="jitter"):
    """按 `key` 的中位数排名。跑不完 / 没走到位的直接判无效。

    `key="tit_err_max"` 就是按"姿态离初始设定角度最远偏了多少"排 ——
    调俯仰那一路时用这个，因为用户的核心要求是姿态恒定，不是 z 平直。
    """
    rows = []
    for name, reps in groups.items():
        s = M.summarize([r["metrics"] for r in reps])
        if not s.get("n_ok"):
            rows.append((float("inf"), name, s, reps))
            continue
        # 没走到终点 95% 的不算成功——抖动小是因为压根没伸出去。
        # 用停留段结束时的位置，不用刹停瞬间的：后者含 v·τ 的跟踪滞后，
        # 会把"关掉速度前馈"误判成"没走到位"。
        want = statistics.median(r["stroke_mm"] for r in reps)
        got = statistics.median(r.get("reached_settled", r["reached"]) for r in reps)
        s["reach_frac"] = got / want if want > 0 else 0.0
        key_v = s.get(key, s["jitter"])
        key = key_v if s["reach_frac"] >= 0.95 else float("inf")
        rows.append((key, name, s, reps))
    rows.sort(key=lambda r: r[0])
    return rows


def print_rank(rows, log, title):
    log(f"\n{'=' * 96}\n{title}\n{'=' * 96}")
    log(f"{'#':>2} {'方案':<20} {'总抖动':>8} {'±sd':>6} {'dz抖':>6} {'s抖':>6} "
        f"{'指令z':>6} {'|dz|max':>8} {'姿态|Δ|':>8} {'姿态抖':>7} {'尾|dz|':>7} "
        f"{'行程%':>6} {'耗时s':>6} {'n':>3}")
    for i, (key, name, s, reps) in enumerate(rows, 1):
        if not s.get("n_ok"):
            log(f"{i:>2} {name:<20}  全部无效 ({s.get('n', 0)} 趟)")
            continue
        flag = "" if key != float("inf") else "  ← 没走到位，不计入排名"
        log(f"{i:>2} {name:<20} {s['jitter']:8.3f} {s['jitter_sd']:6.3f} "
            f"{s['jit_dz']:6.3f} {s['jit_s']:6.3f} {s['jit_cmd_z']:6.3f} "
            f"{s['dz_max']:8.2f} {s.get('tit_err_max', 0):8.3f} "
            f"{s.get('jit_tit_deg', 0):7.4f} {s.get('dz_tail_max', 0):7.2f} "
            f"{100 * s.get('reach_frac', 0):6.1f} "
            f"{s['t_extend']:6.2f} {s['n_ok']:>3}{flag}")


# --------------------------------------------------------------- 报告

def stage_report(log, stage=None):
    path = os.path.join(OUT_DIR, RESULTS)
    if not os.path.exists(path):
        log("还没有结果")
        return
    recs = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    by_stage = {}
    for r in recs:
        by_stage.setdefault(r.get("stage", "?"), []).append(r)
    for st, rs in by_stage.items():
        if stage and st != stage:
            continue
        groups = {}
        for r in rs:
            groups.setdefault(r.get("variant", r["tag"]), []).append(r)
        print_rank(rank(groups), log, f"阶段 {st}   共 {len(rs)} 趟")
        # 把每个方案的停止原因也列出来：抖动再小，停止原因不对也是白跑
        for name, reps in groups.items():
            reasons = {}
            for r in reps:
                reasons[r["stop_reason"]] = reasons.get(r["stop_reason"], 0) + 1
            log(f"    {name:<18} " + "; ".join(f"{k} ×{v}" for k, v in reasons.items()))


# --------------------------------------------------------------- main

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default=None)
    p.add_argument("--sim", action="store_true", help="用 sim_arm 干跑，验证流程")
    p.add_argument("--stage", default="plan",
                   choices=("plan", "warmup", "round1", "round2", "custom",
                            "all", "report"))
    p.add_argument("--grid", default=None,
                   help='--stage custom 用的方案表：JSON [["名字",{覆盖项}], ...]')
    p.add_argument("--stage-name", default="custom", help="custom 阶段在报告里的名字")
    p.add_argument("--yes", action="store_true", help="确认可以让机械臂动起来")
    p.add_argument("--vel", type=float, default=50.0)
    p.add_argument("--rate", type=float, default=25.0)
    p.add_argument("--fb-div", type=int, default=2)
    p.add_argument("--frac", type=float, default=0.70, help="取几何极限的多少作为终点")
    p.add_argument("--limit-frac", type=float, default=0.95, help="关节可用行程比例")
    p.add_argument("--travel-cap", type=float, default=280.0, help="行程硬上限 mm")
    p.add_argument("--leadin", type=float, default=25.0)
    p.add_argument("--goto", default=None, metavar="R,Z,TIT",
                   help="先慢速挪到这个起始姿态（半径mm,高度mm,末端倾角deg）")
    p.add_argument("--goto-base", type=float, default=None,
                   help="同时把底座转到这个角度（度）。不给就保持当前朝向")
    p.add_argument("--goto-vel", type=float, default=25.0)
    p.add_argument("--tit-note-deg", type=float, default=15.0,
                   help="起始末端倾角离 0 超过这个就提示一句。只提示不拦 —— "
                        "末端朝下是正常工况（比如装了 90° 转接座）")
    p.add_argument("--repeats", type=int, default=1)
    p.add_argument("--warmup-cycles", type=int, default=3)
    p.add_argument("--droop-file", default="data/droop_tune.json")
    p.add_argument("--reuse-droop", action="store_true", help="warmup 从已有曲线接着学")
    p.add_argument("--profile", default=None, help="round2 用哪个方法（默认读 round1 结果）")
    p.add_argument("--carry", default="", help="round2 的公共叠加项，JSON")
    p.add_argument("--axis", default="joint",
                   choices=("joint", "radial", "x"),
                   help="joint=关节空间直驱（推荐）")
    p.add_argument("--rank-by", default="jitter",
                   choices=("jitter", "tit_err_max", "jit_dz", "dz_max"),
                   help="按哪个指标排名。调姿态保持时用 tit_err_max")
    p.add_argument("--tool-along", type=float, default=0.0)
    p.add_argument("--tool-perp", type=float, default=0.0)
    p.add_argument("--rest-s", type=float, default=2.5, help="每趟之前静置多久")
    p.add_argument("--home-tol", type=float, default=1.5,
                   help="每趟开始前必须回到起始位姿的 mm 容差")
    p.add_argument("--trial-timeout", type=float, default=120.0)
    p.add_argument("--max-fails", type=int, default=3)
    p.add_argument("--link-secs", type=float, default=3.0)
    p.add_argument("--log", default=None)
    args = p.parse_args()

    os.makedirs(OUT_DIR, exist_ok=True)
    logf = open(args.log or os.path.join(OUT_DIR, "autotune.log"), "a",
                encoding="utf-8")

    def log(msg, level=""):
        line = msg if not level else f"[{level}] {msg}"
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    log(f"\n\n########## {time.strftime('%Y-%m-%d %H:%M:%S')}  stage={args.stage} "
        f"vel={args.vel} repeats={args.repeats} ##########")

    if args.stage == "report":
        stage_report(log)
        return 0

    if args.sim:
        import roarm_m3
        import sim_arm
        roarm_m3.serial.Serial = sim_arm.SimArmSerial

    arm = RoArmM3(args.port or ("SIM" if args.sim else None))
    log(f"已连接 {arm.port}")

    def on_sigint(*_):
        log("\n!! Ctrl+C：停止调参", "warn")
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sigint)

    try:
        home, model, rep, stroke, hz = make_plan(arm, args, log)
        base = base_config(args, stroke)

        if args.stage == "plan":
            log("\n计划：")
            log(f"  终点 {stroke:.1f}mm   速度 {args.vel:.0f}mm/s   "
                f"控制 {args.rate:.0f}Hz   反馈 {args.rate / args.fb_div:.1f}Hz")
            log(f"  round1: {len(ROUND1)} 个方法 × {args.repeats} 遍")
            log(f"  round2: {len(round2_grid('scurve', True))} 组参数 × "
                f"{args.repeats} 遍")
            log("  加 --yes 才会真的动机械臂")
            return 0

        if not args.yes:
            log("没有 --yes，不动机械臂。", "warn")
            return 2

        droop_path = args.droop_file
        if args.stage in ("warmup", "all"):
            droop_path = stage_warmup(arm, home, base, args, log)
        if not os.path.exists(droop_path):
            log(f"下垂曲线 {droop_path} 不存在，先跑 --stage warmup", "warn")
            return 2

        if args.stage == "custom":
            with open(args.grid, encoding="utf-8") as fp:
                grid = [(n, ov) for n, ov in json.load(fp)]
            carry = json.loads(args.carry) if args.carry else {}
            b = dict(base)
            b.update(carry)
            log(f"\n{'=' * 96}\n=== {args.stage_name}: {len(grid)} 组 × "
                f"{args.repeats} 遍   公共项 {carry}\n{'=' * 96}")
            groups = run_group(arm, home, b, grid, args, log,
                               args.stage_name, droop_path)
            print_rank(rank(groups, args.rank_by), log,
                       f"{args.stage_name} 排名（按 {args.rank_by}）")
            return 0

        best_profile = args.profile
        if args.stage in ("round1", "all"):
            log(f"\n{'=' * 96}\n=== round1: 四种轨迹算法各一套参数 ===\n{'=' * 96}")
            groups = run_group(arm, home, base, ROUND1, args, log,
                               "round1", droop_path)
            rows = rank(groups)
            print_rank(rows, log, "round1 排名（按中段总抖动）")
            valid = [r for r in rows if r[0] != float("inf")]
            if not valid:
                log("round1 全部无效，停下来查原因", "warn")
                return 1
            best_profile = valid[0][1]
            log(f"\n>>> 选定方法: {best_profile}")

        if args.stage in ("round2", "all"):
            if not best_profile:
                log("round2 需要 --profile，或者先跑 round1", "warn")
                return 2
            carry = json.loads(args.carry) if args.carry else {}
            b2 = dict(base)
            prof_ov = dict(next(ov for n, ov in ROUND1 if n == best_profile))
            b2.update(prof_ov)
            b2.update(carry)
            uses_jerk = best_profile in ("scurve", "ruckig")
            grid = round2_grid(best_profile, uses_jerk)
            log(f"\n{'=' * 96}\n=== round2: {best_profile}，{len(grid)} 组参数 × "
                f"{args.repeats} 遍 ===\n{'=' * 96}")
            log(f"公共叠加项: {carry}")
            groups = run_group(arm, home, b2, grid, args, log, "round2", droop_path)
            print_rank(rank(groups), log, f"round2 排名（{best_profile}）")

        log("\n全部结束。py autotune.py --stage report 可以再看一遍。")
        return 0
    except KeyboardInterrupt:
        log("已中断", "warn")
        return 130
    finally:
        try:
            arm.close()
        except Exception:
            pass
        logf.close()


if __name__ == "__main__":
    sys.exit(main())
