# -*- coding: utf-8 -*-
"""
"抖动"到底怎么量 —— 调参的目标函数就在这里。

三个坑，不避开的话四种算法根本分不出高低：

1. **不能用滤过的信号**。采样里的 `s_meas / dz / lat_meas` 都过了 EMA，
   而 `ema_alpha` 本身是待调参数。拿滤后信号当指标，调参器只要把 EMA
   调狠一点分数就变好，末端实际抖不抖它不管。所以这里全部从**原始反馈**
   （`x_meas / y_meas / z_meas / s_raw`）重算。

2. **不能对所有频率一视同仁**。舵机时间常数约 0.3s，相当于 0.5Hz 的低通，
   末端物理上不可能在 6Hz 上抖 —— 那个频段看到的全是编码器量化噪声
   （4096 步/圈，半径 400mm 处一步就是 0.6mm，逐拍二阶差分的噪声底
   能到 0.7mm，比方法之间的真实差别还大）。所以指标是**带通 RMS**：
   用"短窗滑动平均减长窗滑动平均"取出 0.5~3Hz 这一段。
   慢漂移（直线度）被长窗减掉了 —— 它是另一个指标，不混在抖动里。

3. **不能用重复的反馈帧**。控制 25Hz、反馈 12.5Hz，同一帧会被连续两拍读到。
   拿重复帧做差分会得到一串 0 和一串跳变，纯属伪信号。只取 `fb_fresh=1` 的行。

窗口也有讲究：只统计**正式前伸段的中段**。起步整定段本来就允许微调来释放
静摩擦，靠近极限的那一截也明确允许抖 —— 都不该进目标函数。
"""

import math

import numpy as np
from scipy.signal import savgol_filter

CORE_LEAD_MM = 8.0        # 正式段开头跳过多少 mm（轨迹还在加速）
CORE_HI_FRAC = 0.85       # 只统计到本趟行程的这个比例，之后算"靠近极限"
SMOOTH_FAST = 3           # 短窗（帧）：压掉编码器量化噪声，≈ 上限 3Hz
DETREND_WIN = 25          # 去趋势窗（帧，≈2s）：减掉慢漂移，≈ 下限 0.5Hz
MIN_CORE_FRAMES = 24      # 少于这么多新帧就不给结论


def _movavg(x, w):
    """居中滑动平均，边缘用能取到的部分（不补零，避免边缘假抖动）。"""
    n = len(x)
    if w <= 1 or n == 0:
        return list(x)
    half = w // 2
    cum = [0.0]
    for v in x:
        cum.append(cum[-1] + v)
    out = []
    for i in range(n):
        a = max(0, i - half)
        b = min(n, i + half + 1)
        out.append((cum[b] - cum[a]) / (b - a))
    return out


def bandpass(x, w_fast=SMOOTH_FAST, w_slow=DETREND_WIN):
    """带通：去掉局部二次趋势，再把量化噪声那一段低通掉。

    去趋势用**局部二次拟合**（Savitzky-Golay）而不是滑动平均，这一点是必须的：
    前伸有加减速段，滑动平均对二次项不为零，长窗越长偏差越大 ——
    50mm/s、100mm/s² 那一档实测能凭空造出十几毫米的"抖动"，
    把真实的零点几毫米完全埋掉。局部二次拟合对匀速和匀加速都精确为零，
    留下的才是真抖动。
    """
    n = len(x)
    a = np.asarray(x, dtype=float)
    w = min(w_slow if w_slow % 2 else w_slow + 1, n if n % 2 else n - 1)
    if w >= 5:
        trend = savgol_filter(a, window_length=w, polyorder=2, mode="interp")
    else:
        trend = np.asarray(_movavg(x, w_slow))
    return _movavg((a - trend).tolist(), w_fast)


def _rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else 0.0


def _stat(x):
    if not x:
        return {"mean": 0.0, "std": 0.0, "pp": 0.0, "max_abs": 0.0}
    n = len(x)
    mean = sum(x) / n
    return {"mean": mean,
            "std": math.sqrt(sum((v - mean) ** 2 for v in x) / n),
            "pp": max(x) - min(x),
            "max_abs": max(abs(v) for v in x)}


def core_window(rows, lead_mm=CORE_LEAD_MM, hi_frac=CORE_HI_FRAC):
    """从正式前伸段里切出"要求平直"的中段。

    返回 (core_rows, info)。行程上界取本趟指令走到的最远处 × hi_frac：
    靠近极限那一截明确允许抖，不进目标函数。
    """
    if not rows:
        return [], {}
    s0 = min(r["s_raw"] for r in rows[:3])
    s_end = max(r["s_cmd"] for r in rows)
    stroke = max(1.0, s_end - s0)
    lo = s0 + min(lead_mm, 0.25 * stroke)
    hi = s0 + hi_frac * stroke
    core = [r for r in rows if lo <= r["s_raw"] <= hi]
    return core, {"s_lo": lo, "s_hi": hi, "s_start": s0, "s_end": s_end,
                  "stroke": stroke}


class Tool_like:
    """只带 along/perp 两个字段的轻量工具偏置，避免 metrics 依赖 kinematics。"""

    __slots__ = ("along", "perp")

    def __init__(self, along, perp):
        self.along, self.perp = along, perp


def tip_height(model, tool, z_flange, tit):
    """法兰高度 + 姿态 -> 工具尖端的高度。

    姿态一变，工具尖端就绕法兰摆一下，摆动量 = 力臂 × 角度变化。所以**杆尖的
    高度误差比法兰的大**，差的就是这一项。挂了长杆之后只看法兰的 dz 会系统性
    低估实际的直线度 —— 实测俯仰抖动 0.082°，perp=250mm 时杆尖多出 0.36mm。
    """
    if model is None or tool is None or (tool.along == 0.0 and tool.perp == 0.0):
        return z_flange
    return z_flange + model.tool_offset(tit, tool)[1]


def analyse(samples, home_z, theta0=None, phase="前伸", cycle=None, pass_no=None,
            model=None, tool=None, tit0=None):
    """把一趟运动的采样算成一组指标。

    `samples` 就是 HorizontalReach.samples（或读回来的 CSV 行，值已转 float）。

    给了 `model` + `tool` 就额外报一组**杆尖**指标（`jit_tip` / `dz_tip_core`）：
    法兰的数字会低估杆尖的高度误差，见 `tip_height`。
    """
    rows = [s for s in samples
            if s["phase"] == phase
            and (cycle is None or s.get("cycle", 1) == cycle)]
    # 两阶段模式下探测趟和正式趟都叫"前伸"，混在一起统计毫无意义
    # （速度都不一样）。不指定就只看最后一趟。
    if rows:
        want = pass_no if pass_no is not None else max(r.get("pass_no", 1) for r in rows)
        rows = [r for r in rows if r.get("pass_no", 1) == want]
    out = {"n_extend": len(rows), "ok": False, "why": "", "pass_no": pass_no}
    if len(rows) < 5:
        out["why"] = f"正式段只有 {len(rows)} 拍"
        return out

    fresh = [r for r in rows if int(r.get("fb_fresh", 1))]
    core_all, info = core_window(rows)
    out.update({k: round(v, 2) for k, v in info.items()})
    core = [r for r in core_all if int(r.get("fb_fresh", 1))]
    out["n_core"] = len(core)
    out["n_core_all"] = len(core_all)
    if len(core) < MIN_CORE_FRAMES:
        out["why"] = f"中段只有 {len(core)} 个新反馈帧（要 {MIN_CORE_FRAMES}）"
        return out

    # 高度信号：关节空间控制的是**腕心高度** zw_meas（参考 rc.z_ref）。
    # 采样里还留着固件报的 z_meas（那个幻影夹爪尖），两者差一个 L3 量级的
    # 常数（~172mm），混用统计直接废。
    # `zw_meas` 缺失 = 笛卡尔时代的老 CSV，退回 z_meas，这样历史数据还能离线复算。
    jm = "zw_meas" in core[0]
    zkey = "zw_meas" if jm else "z_meas"
    # 全部从原始反馈重算，绕开 EMA
    dz = [r[zkey] - home_z for r in core]
    # 侧向没有可测的量：base 是直接下发的关节角，不经过逆解。
    # 老 CSV 里有 lat_meas 的话照旧算，方便回看历史数据。
    if jm or theta0 is None:
        lat = [0.0] * len(core)
    else:
        ct, cs = math.cos(theta0), math.sin(theta0)
        lat = [-r["x_meas"] * cs + r["y_meas"] * ct for r in core]
    s_r = [r["s_raw"] for r in core]

    jit_dz = _rms(bandpass(dz))
    jit_lat = _rms(bandpass(lat))
    jit_s = _rms(bandpass(s_r))
    # 总抖动：三个方向的带通 RMS 合成，就是末端在中段的实际抖动幅度
    jitter = math.sqrt(jit_dz ** 2 + jit_lat ** 2 + jit_s ** 2)

    # 指令侧的粗糙度：无噪声，方法之间的区分度比实测高得多，用来交叉验证
    jit_cmd_s = _rms(bandpass([r["s_out"] for r in core]))
    jit_cmd_z = _rms(bandpass([r["z_cmd"] for r in core]))

    ts = [r["t"] for r in core]
    dts = sorted(ts[i + 1] - ts[i] for i in range(len(ts) - 1))
    fb_dt = dts[len(dts) // 2] if dts else 0.0
    t_ext = rows[-1]["t"] - rows[0]["t"]
    v_mean = (info["s_end"] - info["s_start"]) / t_ext if t_ext > 0 else 0.0

    out.update({
        "ok": True,
        "jitter": jitter, "jit_dz": jit_dz, "jit_lat": jit_lat, "jit_s": jit_s,
        "jit_cmd_s": jit_cmd_s, "jit_cmd_z": jit_cmd_z,
        # 直线度（慢漂移），是另一件事，单独报
        "dz_core": _stat(dz),
        "dz_all": _stat([r[zkey] - home_z for r in fresh]),
        # 靠近极限那一截：用户明确允许它抖、也不要求微调，所以不进目标函数，
        # 但要单独报出来 —— 不然"冻结修正"的代价就看不见了
        "dz_tail": _stat([r[zkey] - home_z for r in fresh
                          if r["s_raw"] > info["s_hi"]]),
        "jit_tail": _rms(bandpass([r[zkey] - home_z for r in fresh
                                   if r["s_raw"] > info["s_hi"]]))
        if sum(1 for r in fresh if r["s_raw"] > info["s_hi"]) >= 8 else 0.0,
        "lat_core": _stat(lat),
        "corr_z_range": _stat([r["corr_z"] for r in core]),
        "jit_tit_deg": math.degrees(_rms(bandpass([r["tit_meas"] for r in core]))),
        "t_extend": t_ext, "v_mean": v_mean, "fb_dt": fb_dt,
        "fb_hz": (1.0 / fb_dt if fb_dt > 0 else 0.0),
        # 抖动按平均速度归一：慢的算法天然抖得少，比较时要看得见这一点
        "jit_per_vmean": jitter / v_mean if v_mean > 1e-6 else float("inf"),
    })

    # ---- 姿态保持：用户的核心要求，做成一等指标 ----
    # 参考角用控制器实际锁的那个（home.t），不是"回位时量到的 tit" —— 两者能差
    # 0.5°，用错了会把一个工作正常的闭环误判成失效（踩过）。
    if tit0 is not None:
        # 关节模式下参考量是 Σ=qs+qe+qw，采样里对应 sigma_meas；
        # 笛卡尔模式下是 tit。两者差 90°，用错了误差会直接偏 90°。
        akey = "sigma_meas" if "sigma_meas" in core[0] else "tit_meas"
        te = [math.degrees(r[akey] - tit0) for r in core]
        out.update({
            "tit_err_core": _stat(te),
            "tit_err_all": _stat([math.degrees(r[akey] - tit0) for r in fresh]),
        })

    # ---- 挂了工具就再报一组**杆尖**指标 ----
    # 法兰的 dz 会低估杆尖的高度误差：姿态一动，杆尖就绕法兰摆 力臂×角度。
    # 这一组才是用户实际关心的直线度。
    if model is not None and tool is not None and (tool.along or tool.perp):
        # 工具偏置是相对**幻影点**（固件那个不存在的夹爪尖）定义的，
        # 而关节模式的高度基准是**腕心**，两者差一个 L3。所以关节模式下要把
        # 偏置的 along 加上 L3 换算到腕心坐标系，否则算出来会差一百多毫米。
        eff = (Tool_like(tool.along + model.L3, tool.perp) if jm else tool)
        zbase = (lambda r: r["zw_meas"]) if jm else (lambda r: r["z_meas"])
        t0 = core[0]["tit_meas"]
        z0_tip = tip_height(model, eff, home_z, t0)
        dz_tip = [tip_height(model, eff, zbase(r), r["tit_meas"]) - z0_tip
                  for r in core]
        jit_tip_dz = _rms(bandpass(dz_tip))
        out.update({
            "jit_tip": math.sqrt(jit_tip_dz ** 2 + jit_lat ** 2 + jit_s ** 2),
            "jit_tip_dz": jit_tip_dz,
            "dz_tip_core": _stat(dz_tip),
            # 杆尖比法兰差多少倍 —— 一眼看出力臂放大了多少
            "tip_over_flange": jit_tip_dz / jit_dz if jit_dz > 1e-9 else 0.0,
            "tool_along": tool.along, "tool_perp": tool.perp,
        })
    return out


def summarize(reports):
    """把同一组参数的若干次重复归纳成一行：中位数 + 离散度。"""
    good = [r for r in reports if r.get("ok")]
    if not good:
        return {"n": 0, "n_ok": 0}

    def med(key, f=lambda r, k: r[k]):
        # 历史 results.jsonl 里可能没有后来才加的字段，缺了就当 0 —— 报告要能
        # 重放整个文件，不能因为早期几十趟少一列就整个崩掉。
        v = []
        for r in good:
            try:
                v.append(f(r, key))
            except (KeyError, TypeError):
                v.append(0.0)
        v.sort()
        n = len(v)
        return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])

    def spread(key):
        v = [r.get(key, 0.0) for r in good]
        m = sum(v) / len(v)
        return math.sqrt(sum((a - m) ** 2 for a in v) / len(v))

    return {
        "n": len(reports), "n_ok": len(good),
        "jitter": med("jitter"), "jitter_sd": spread("jitter"),
        "jit_dz": med("jit_dz"), "jit_lat": med("jit_lat"), "jit_s": med("jit_s"),
        "jit_cmd_s": med("jit_cmd_s"), "jit_cmd_z": med("jit_cmd_z"),
        "jit_per_vmean": med("jit_per_vmean"),
        "dz_max": med("dz_core", lambda r, k: r[k]["max_abs"]),
        "dz_pp": med("dz_core", lambda r, k: r[k]["pp"]),
        "dz_tail_max": med("dz_tail", lambda r, k: r[k]["max_abs"]),
        "jit_tail": med("jit_tail"),
        # 姿态保持：max_abs 是"离初始设定角度最远偏了多少"
        "tit_err_max": med("tit_err_core", lambda r, k: r[k]["max_abs"]),
        "tit_err_pp": med("tit_err_core", lambda r, k: r[k]["pp"]),
        "jit_tit_deg": med("jit_tit_deg"),
        "t_extend": med("t_extend"), "v_mean": med("v_mean"),
        "fb_hz": med("fb_hz"), "n_core": med("n_core"),
    }


def load_csv(path):
    """读回 reach CSV，数值列转 float（给离线复算用）。"""
    import csv
    rows = []
    with open(path, encoding="utf-8-sig") as fp:
        for r in csv.DictReader(fp):
            o = {}
            for k, v in r.items():
                try:
                    o[k] = float(v)
                except (TypeError, ValueError):
                    o[k] = v
            rows.append(o)
    return rows
