# -*- coding: utf-8 -*-
"""
把 tune/csv/*.csv 按"抖动是从哪条通道进来的"拆开。

排名表只告诉你哪套参数好，这个脚本告诉你**为什么**好 —— 下一轮该往哪里调。
每一列都是同一个中段窗口上的 0.5~3Hz 带通 RMS（mm）：

    z_ff     下垂前馈通道贡献的指令抖动
    PI       闭环通道（corr_z - z_ff）贡献的指令抖动
    corr_z   两者合起来，也就是实际加到指令 z 上的抖动
    z_meas   末端高度的实测抖动 —— corr_z 基本决定它
    s_out    前伸方向的指令抖动（轨迹算法 + 速度前馈）
    s_meas   前伸方向的实测抖动

    py tune_analyse.py                  # tune/csv 下全部
    py tune_analyse.py tune/csv/round1_*.csv
"""

import glob
import math
import statistics
import sys

import metrics as M


def one(path):
    rows = M.load_csv(path)
    ext = [r for r in rows if r["phase"] == "前伸"]
    if not ext:
        return None
    cyc = max(r["cycle"] for r in ext)
    ext = [r for r in ext if r["cycle"] == cyc]
    p = max(r["pass_no"] for r in ext)
    ext = [r for r in ext if r["pass_no"] == p]
    core, info = M.core_window(ext)
    core = [r for r in core if r["fb_fresh"]]
    if len(core) < M.MIN_CORE_FRAMES:
        return None

    def bp(vals):
        return M._rms(M.bandpass(vals))

    th0 = statistics.median(r["theta_meas"] - math.radians(r["base_dev_deg"])
                            for r in rows)
    ct, cs = math.cos(th0), math.sin(th0)
    hz = statistics.median(r["z_meas"] - r["dz"] for r in rows)
    return {
        "name": path.replace("\\", "/").split("/")[-1][:-4],
        "n": len(core),
        "z_ff": bp([r["z_ff"] for r in core]),
        "PI": bp([r["corr_z"] - r["z_ff"] for r in core]),
        "corr_z": bp([r["corr_z"] for r in core]),
        "z_meas": bp([r["z_meas"] for r in core]),
        "s_out": bp([r["s_out"] for r in core]),
        "s_meas": bp([r["s_raw"] for r in core]),
        "lat": bp([-r["x_meas"] * cs + r["y_meas"] * ct for r in core]),
        "dz_max": max(abs(r["z_meas"] - hz) for r in core),
        "dz_mean": statistics.fmean(r["z_meas"] - hz for r in core),
        "corr_z_mean": statistics.fmean(r["corr_z"] for r in core),
        "t": ext[-1]["t"] - ext[0]["t"],
        "win": f"{info['s_lo']:.0f}~{info['s_hi']:.0f}",
    }


def main(argv):
    files = argv or sorted(glob.glob("tune/csv/*.csv"))
    rows = [r for r in (one(f) for f in files) if r]
    if not rows:
        print("没有可用的 CSV")
        return 1
    hdr = ("z_ff", "PI", "corr_z", "z_meas", "s_out", "s_meas", "lat")
    print(f"{'run':<34}" + "".join(f"{h:>8}" for h in hdr)
          + f"{'dz均值':>8}{'|dz|max':>8}{'corrz均':>8}{'耗时s':>7}{'n':>5} 窗口")
    for r in rows:
        print(f"{r['name']:<34}" + "".join(f"{r[h]:8.3f}" for h in hdr)
              + f"{r['dz_mean']:8.2f}{r['dz_max']:8.2f}{r['corr_z_mean']:8.2f}"
              + f"{r['t']:7.2f}{r['n']:5d} {r['win']}")
    print("\n单位 mm，均为中段 0.5~3Hz 带通 RMS（dz均值/|dz|max/corrz均 是原值不是带通）")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
