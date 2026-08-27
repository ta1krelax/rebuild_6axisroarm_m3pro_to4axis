# -*- coding: utf-8 -*-
"""
连杆模型：从固件反馈标定出来的正解 / 逆解，用来在**开跑之前**算出
"这个起始姿态下，保持末端水平最多还能往前伸多少"。

为什么需要它：`--travel` 一直是人拍的数字，拍大了就靠运行时的限位/塌陷判据
去撞极限，拍小了根本没伸到位。用户设定起始角度之后，可用行程其实是被
关节行程和连杆长度唯一确定的，可以直接算出来。

模型是"底座回转 + 竖直平面内三连杆"：

    base 转 θ 决定前伸方向（水平前伸时全程不变）
    肩 / 肘 / 腕 在这个竖直平面里决定 (半径 r, 高度 z) 和末端倾角

    a1 = s1·q_shoulder + c1          第一节相对水平面的倾角
    a2 = a1 + s2·q_elbow  + c2
    a3 = a2 + s3·q_wrist  + c3
    r = L1·cos a1 + L2·cos a2 + L3·cos a3
    z = z_base + L1·sin a1 + L2·sin a2 + L3·sin a3
    末端倾角 pitch = a3

连杆长度**不是查手册来的**（手册值对不上固件报的 xyz），而是用真机跑出来的
CSV 做最小二乘标定：固件同时报关节角和 xyz，等式两边都有，直接解。
见 `calibrate_from_csv()`。
"""

import csv
import math
from dataclasses import dataclass, asdict

import numpy as np


@dataclass
class Tool:
    """挂在法兰上的工具（夹具 + 长杆之类），偏置写在**法兰坐标系**里。

    `along` 沿第三节方向（就是把 L3 接长），`perp` 垂直于它（逆时针 90°）。
    实测姿态：法兰竖直朝下、杆水平朝前时，杆几乎全是 `perp`。

    为什么必须和 `LinkModel` 分开：`LinkModel` 描述的是**固件算什么**——
    `T:1041` 的 x/y/z 指的是法兰点，固件逆解就按这个点算。工具偏置是**我们**
    额外知道的信息，只影响"杆尖在哪"和"可用行程从哪算起"，不能混进模型，
    否则下发的坐标就对不上固件了。

    姿态恒定时这个偏置是个常向量，所以**杆尖的位移严格等于法兰的位移** ——
    行程不会因为挂了工具而变。变的是两件事：

    1. 同样的杆尖位置，法兰半径可以小很多（臂收着）→ 关节力矩小、
       而且抖动的量化噪声底和半径成正比，也跟着小。
    2. 但姿态角的抖动会被放大成杆尖的**高度**抖动，力臂是**杆尖相对法兰的
       水平偏移**（俯仰绕水平轴转，所以是水平力臂决定竖直位移）。
       见 `tilt_lever_z()`：法兰水平时起作用的是 `along`，法兰竖直时才是 `perp`。
       一句话：**工具尖端在水平方向离法兰多远，姿态抖动就被放大多少。**
       工具朝下（尖端在法兰正下方）不放大；工具水平朝前 250mm，
       力臂就是 250mm，换装法躲不掉。实测 tit 抖动 0.082°(1.43mrad)，
       250mm 力臂 → 多出 0.36mm 高度抖动，比法兰自身的 0.25mm 还大。
    """
    along: float = 0.0
    perp: float = 0.0
    name: str = ""

    @property
    def length(self):
        return math.hypot(self.along, self.perp)

    def describe(self):
        return (f"工具{'（' + self.name + '）' if self.name else ''}"
                f" along={self.along:.1f}mm perp={self.perp:.1f}mm "
                f"（合 {self.length:.1f}mm）")


NO_TOOL = Tool()


@dataclass
class LinkModel:
    L1: float = 237.0          # 肩 -> 肘
    L2: float = 316.0          # 肘 -> 腕
    L3: float = 0.0            # 腕 -> 末端参考点
    z_base: float = 130.0      # 肩关节离原点的高度
    c1: float = math.pi / 2    # 角度约定（标定出来的）
    c2: float = 0.0
    c3: float = 0.0
    s1: float = -1.0
    s2: float = -1.0
    s3: float = -1.0
    # 反馈里的 tit（末端绝对倾角，也就是 T:1041 的 t 参数）和第三节方向角 a3
    # 之间是一条精确的直线：a3 = alpha·tit + beta。实测 alpha = -1。
    # 为什么不直接用 a3：位置链拟合出来的 a3 含一个几何偏置（实测 -4.56°），
    # 而"末端水平"说的是 tit = 0，两者差这个偏置。混用会让目标姿态偏几度。
    tit_alpha: float = -1.0
    tit_beta: float = 0.0
    elbow_up: bool = True      # 实机在用的逆解分支（标定时自动判出来）
    rms: float = 0.0           # 标定残差 (mm)，大于几毫米就别信这个模型
    tit_rms_deg: float = 0.0
    n_fit: int = 0

    # ---------------------------------------------------------------- 正解

    def angles(self, qs, qe, qw):
        a1 = self.s1 * qs + self.c1
        a2 = a1 + self.s2 * qe + self.c2
        a3 = a2 + self.s3 * qw + self.c3
        return a1, a2, a3

    def fk_plane(self, qs, qe, qw):
        """竖直平面内的正解 -> (半径 r, 高度 z, 末端倾角 pitch)"""
        a1, a2, a3 = self.angles(qs, qe, qw)
        r = self.L1 * math.cos(a1) + self.L2 * math.cos(a2) + self.L3 * math.cos(a3)
        z = self.z_base + self.L1 * math.sin(a1) + self.L2 * math.sin(a2) \
            + self.L3 * math.sin(a3)
        return r, z, a3

    def fk(self, qb, qs, qe, qw):
        r, z, a3 = self.fk_plane(qs, qe, qw)
        return r * math.cos(qb), r * math.sin(qb), z, self.tit_of(a3)

    # ------------------------------------------------------------ 工具偏置

    def tool_offset(self, tit, tool):
        """工具偏置在（半径, 高度）平面里的分量。姿态恒定时它就是个常向量。"""
        if tool is None or (tool.along == 0.0 and tool.perp == 0.0):
            return 0.0, 0.0
        a3 = self.a3_of(tit)
        c, s = math.cos(a3), math.sin(a3)
        return tool.along * c - tool.perp * s, tool.along * s + tool.perp * c

    def tip_plane(self, qs, qe, qw, tool=NO_TOOL):
        """竖直平面内工具尖端的位置 -> (r_tip, z_tip, tit)。"""
        r, z, a3 = self.fk_plane(qs, qe, qw)
        tit = self.tit_of(a3)
        dr, dz = self.tool_offset(tit, tool)
        return r + dr, z + dz, tit

    def tip(self, qb, qs, qe, qw, tool=NO_TOOL):
        r, z, tit = self.tip_plane(qs, qe, qw, tool)
        return r * math.cos(qb), r * math.sin(qb), z, tit

    def flange_for_tip(self, r_tip, z_tip, tit, tool=NO_TOOL):
        """想把工具尖端放到 (r_tip, z_tip) 且姿态为 tit，法兰该在哪。"""
        dr, dz = self.tool_offset(tit, tool)
        return r_tip - dr, z_tip - dz

    # -------------------------------------------------- 腕心（关节空间用）

    def wrist_center(self, qs, qe):
        """腕心在竖直平面里的位置 -> (rw, zw)。

        **这是关节空间水平前伸的规划参考点。** 它只依赖 L1/L2 和肩肘两个角，
        完全不涉及 L3、不涉及工具、更不涉及固件报的 xyz。

        为什么可以随便挑参考点：姿态恒定（`q_s+q_e+q_w` 不变）时，末端那一整
        套刚体只是**平移**，法兰、工具尖、固件那个幻影夹爪尖走的位移完全一样。
        所以挑一个最干净的来规划就行 —— 腕心就是最干净的那个，
        它把"幻影夹爪尖跑到底座轴心附近"那类麻烦一次性去掉。
        """
        a1 = self.s1 * qs + self.c1
        a2 = a1 + self.s2 * qe + self.c2
        return (self.L1 * math.cos(a1) + self.L2 * math.cos(a2),
                self.z_base + self.L1 * math.sin(a1) + self.L2 * math.sin(a2))

    def ik_wrist_center(self, rw, zw, elbow_up=None):
        """腕心逆解 -> (q_shoulder, q_elbow)。够不着返回 None。

        标准两连杆逆解，没有第三节参与，所以不受末端姿态影响。
        """
        if elbow_up is None:
            elbow_up = self.elbow_up
        dz = zw - self.z_base
        d2 = rw * rw + dz * dz
        d = math.sqrt(d2)
        if d > self.L1 + self.L2 or d < abs(self.L1 - self.L2) or d < 1e-9:
            return None
        cos_alpha = (d2 + self.L1 * self.L1 - self.L2 * self.L2) / (2.0 * d * self.L1)
        alpha = math.acos(max(-1.0, min(1.0, cos_alpha)))
        beta = math.atan2(dz, rw)
        a1 = beta + alpha if elbow_up else beta - alpha
        ex = rw - self.L1 * math.cos(a1)
        ey = dz - self.L1 * math.sin(a1)
        a2 = math.atan2(ey, ex)
        return (a1 - self.c1) / self.s1, (a2 - a1 - self.c2) / self.s2

    def joints_for_reach(self, rw, zw, sigma, elbow_up=None):
        """关节空间水平前伸的核心映射。

        给定腕心目标 (rw, zw) 和要保持的姿态 `sigma = q_s+q_e+q_w`，
        唯一确定三个关节角。够不着返回 None。
        """
        sol = self.ik_wrist_center(rw, zw, elbow_up)
        if sol is None:
            return None
        qs, qe = sol
        return qs, qe, sigma - qs - qe

    def tit_of(self, a3):
        """第三节方向角 -> 反馈里的 tit（末端绝对倾角）。"""
        return (a3 - self.tit_beta) / self.tit_alpha

    def a3_of(self, tit):
        """tit -> 第三节方向角。"""
        return self.tit_alpha * tit + self.tit_beta

    # ---------------------------------------------------------------- 逆解

    def ik_plane(self, r, z, tit, elbow_up=None):
        """给定 (半径 r, 高度 z, 末端倾角 tit) 反解 (q_shoulder, q_elbow, q_wrist)。

        三连杆 + 指定末端倾角是唯一确定的：先把 L3 沿第三节方向减掉得到腕心，
        剩下就是标准的两连杆逆解。够不着时返回 None。
        """
        if elbow_up is None:
            elbow_up = self.elbow_up
        pitch = self.a3_of(tit)
        rw = r - self.L3 * math.cos(pitch)
        zw = z - self.z_base - self.L3 * math.sin(pitch)
        d2 = rw * rw + zw * zw
        d = math.sqrt(d2)
        if d > self.L1 + self.L2 or d < abs(self.L1 - self.L2) or d < 1e-9:
            return None
        # a1 = 到腕心的方向角 ± 肩部张角
        cos_alpha = (d2 + self.L1 * self.L1 - self.L2 * self.L2) / (2.0 * d * self.L1)
        alpha = math.acos(max(-1.0, min(1.0, cos_alpha)))
        beta = math.atan2(zw, rw)
        a1 = beta + alpha if elbow_up else beta - alpha
        # 第二节由腕心相对肘的方向确定
        ex = rw - self.L1 * math.cos(a1)
        ey = zw - self.L1 * math.sin(a1)
        a2 = math.atan2(ey, ex)
        a3 = pitch
        qs = (a1 - self.c1) / self.s1
        qe = (a2 - a1 - self.c2) / self.s2
        qw = (a3 - a2 - self.c3) / self.s3
        return qs, qe, qw

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        keep = {f: d[f] for f in cls.__dataclass_fields__ if f in d}
        return cls(**keep)

    def describe(self):
        g = math.degrees
        return (f"L1={self.L1:.1f} L2={self.L2:.1f} L3={self.L3:.1f} "
                f"z_base={self.z_base:.1f}  "
                f"符号=({self.s1:+.0f},{self.s2:+.0f},{self.s3:+.0f}) "
                f"偏置=({g(self.c1):.2f}°,{g(self.c2):.2f}°,{g(self.c3):.2f}°)\n"
                f"    a3 = {self.tit_alpha:+.4f}·tit {g(self.tit_beta):+.3f}°   "
                f"逆解分支={'肘上' if self.elbow_up else '肘下'}\n"
                f"    位置残差 RMS={self.rms:.4f}mm   倾角残差 "
                f"{self.tit_rms_deg:.4f}°   (n={self.n_fit})")


# ------------------------------------------------------------------ 标定

def _solve_lengths(qs, qe, qw, r_obs, z_obs, c1, c2, c3, s1, s2, s3):
    """角度约定固定时，(L1,L2,L3,z_base) 对观测是线性的，直接最小二乘。"""
    a1 = s1 * qs + c1
    a2 = a1 + s2 * qe + c2
    a3 = a2 + s3 * qw + c3
    n = len(qs)
    A = np.zeros((2 * n, 4))
    b = np.zeros(2 * n)
    A[:n, 0], A[:n, 1], A[:n, 2] = np.cos(a1), np.cos(a2), np.cos(a3)
    b[:n] = r_obs
    A[n:, 0], A[n:, 1], A[n:, 2] = np.sin(a1), np.sin(a2), np.sin(a3)
    A[n:, 3] = 1.0
    b[n:] = z_obs
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = A @ sol - b
    return sol, float(np.sqrt(np.mean(res * res)))


def calibrate(qb, qs, qe, qw, x, y, z, tit=None, verbose=False):
    """用真机数据标定连杆模型。返回 LinkModel。

    角度偏置 (c1,c2,c3) 用坐标下降搜，长度用闭式最小二乘解（内层解析，
    所以外层只有三个自由度，秒级收敛）。符号组合只有 8 种，全试一遍取最优。

    给了 tit 就再拟合 a3 与 tit 的直线关系，并自动判出实机在用哪个逆解分支。
    """
    qs, qe, qw = map(np.asarray, (qs, qe, qw))
    r_obs = np.hypot(np.asarray(x), np.asarray(y))
    z_obs = np.asarray(z)

    best = None
    for s1 in (-1.0, 1.0):
        for s2 in (-1.0, 1.0):
            for s3 in (-1.0, 1.0):
                c = [math.pi / 2, 0.0, 0.0]
                _, rms = _solve_lengths(qs, qe, qw, r_obs, z_obs, *c, s1, s2, s3)
                step = math.radians(30.0)
                while step > math.radians(0.002):
                    improved = False
                    for i in range(3):
                        for d in (+step, -step):
                            trial = list(c)
                            trial[i] += d
                            _, r2 = _solve_lengths(qs, qe, qw, r_obs, z_obs,
                                                   *trial, s1, s2, s3)
                            if r2 < rms - 1e-9:
                                c, rms, improved = trial, r2, True
                                break
                    if not improved:
                        step *= 0.5
                sol, rms = _solve_lengths(qs, qe, qw, r_obs, z_obs, *c, s1, s2, s3)
                if verbose:
                    print(f"  符号=({s1:+.0f},{s2:+.0f},{s3:+.0f}) 残差={rms:8.3f}mm "
                          f"L={sol[0]:7.1f},{sol[1]:7.1f},{sol[2]:7.1f} "
                          f"z0={sol[3]:7.1f}")
                if best is None or rms < best[0]:
                    best = (rms, sol, c, (s1, s2, s3))

    rms, sol, c, s = best
    m = LinkModel(L1=float(sol[0]), L2=float(sol[1]), L3=float(sol[2]),
                  z_base=float(sol[3]), c1=c[0], c2=c[1], c3=c[2],
                  s1=s[0], s2=s[1], s3=s[2], rms=rms, n_fit=len(qs))

    if tit is not None:
        # a3 = alpha·tit + beta，实测是一条精确的直线（残差 0.0000°）
        tit = np.asarray(tit)
        a3 = m.s1 * qs + m.s2 * qe + m.s3 * qw + (m.c1 + m.c2 + m.c3)
        A = np.stack([tit, np.ones_like(tit)], axis=1)
        (alpha, beta), *_ = np.linalg.lstsq(A, a3, rcond=None)
        m.tit_alpha, m.tit_beta = float(alpha), float(beta)
        m.tit_rms_deg = float(math.degrees(np.sqrt(np.mean((A @ [alpha, beta] - a3) ** 2))))
        # 逆解有肘上/肘下两支，实机只走其中一支。拿标定数据反解一遍，
        # 看哪一支能还原出实测的肩关节角，就是它。
        score = {}
        for up in (True, False):
            e = []
            for i in range(0, len(qs), max(1, len(qs) // 200)):
                r_i, z_i, _ = m.fk_plane(qs[i], qe[i], qw[i])
                sol_i = m.ik_plane(r_i, z_i, tit[i], elbow_up=up)
                if sol_i is None:
                    e.append(math.pi)
                else:
                    e.append(abs(sol_i[0] - qs[i]) + abs(sol_i[1] - qe[i]))
            score[up] = float(np.mean(e))
        m.elbow_up = score[True] <= score[False]
        if verbose:
            print(f"  逆解分支残差: 肘上 {math.degrees(score[True]):.4f}°  "
                  f"肘下 {math.degrees(score[False]):.4f}°  -> "
                  f"{'肘上' if m.elbow_up else '肘下'}")
    return m


def calibrate_from_csv(paths, stride=7, verbose=False):
    """从跑测 CSV 标定。列名按 data/README.md 的约定。"""
    if isinstance(paths, str):
        paths = [paths]
    keys = ("base", "shoulder", "elbow", "wrist",
            "x_meas", "y_meas", "z_meas", "tit_meas")
    cols = {k: [] for k in keys}
    for path in paths:
        with open(path, encoding="utf-8-sig") as fp:
            rows = list(csv.DictReader(fp))[::max(1, stride)]
        for r in rows:
            try:
                vals = {k: float(r[k]) for k in keys}
            except (KeyError, ValueError, TypeError):
                continue
            for k, v in vals.items():
                cols[k].append(v)
    if len(cols["base"]) < 50:
        raise ValueError(f"可用样本只有 {len(cols['base'])} 条，标定不可信")
    return calibrate(cols["base"], cols["shoulder"], cols["elbow"], cols["wrist"],
                     cols["x_meas"], cols["y_meas"], cols["z_meas"],
                     tit=cols["tit_meas"], verbose=verbose)


# ------------------------------------------------------- 水平前伸可用行程

def max_horizontal_reach(model, r0, z0, tit0, bands, limit=600.0,
                         tol=0.05, elbow_up=None):
    """保持高度 z0、末端倾角 tit0 不变，半径最多能从 r0 涨到多少。

    `bands` = {"shoulder": (lo,hi), "elbow": (lo,hi), "wrist": (lo,hi)}，
    已经按 joint_limit_frac 缩过的可用区间（弧度）。

    返回 (最大行程 mm, 卡住的原因)。可行性关于半径单调，所以二分就够。
    """
    def feasible(s):
        sol = model.ik_plane(r0 + s, z0, tit0, elbow_up)
        if sol is None:
            return False, "逆解够不着（连杆已伸直）"
        for name, q in zip(("shoulder", "elbow", "wrist"), sol):
            lo, hi = bands[name]
            if not (lo <= q <= hi):
                return False, (f"{name} 出界（{math.degrees(q):.1f}°，可用 "
                               f"{math.degrees(lo):.1f}°~{math.degrees(hi):.1f}°）")
        return True, ""

    ok0, why0 = feasible(0.0)
    if not ok0:
        return 0.0, f"起始姿态本身就不可行：{why0}"
    ok_hi, why_hi = feasible(limit)
    if ok_hi:
        return limit, f"到搜索上限 {limit:.0f}mm 仍可行"
    lo, hi, why = 0.0, limit, why_hi
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        ok, w = feasible(mid)
        if ok:
            lo = mid
        else:
            hi, why = mid, w
    return lo, why


# 抖动预测用的两个经验系数，都是真机量出来的（data/run_v4_3cycles.csv，
# 中段 0.5~3Hz 带通 RMS，50mm/s）。见 FINDINGS 的"抖动的最终去处"和
# "杆长把姿态抖动放大成杆尖位移"两节。
JIT_PER_RADIUS = 0.254 / 308.0      # mm 抖动 / mm 法兰半径（编码器量化 ∝ 半径）
JIT_PER_TILT = 1.4308e-3            # mm 抖动 / mm 水平力臂（tit 抖 0.082°=1.43mrad）


def tilt_lever_z(model, tit, tool=NO_TOOL):
    """姿态抖动被放大成杆尖**高度**抖动的力臂 (mm)。

    俯仰是绕**水平轴**转的，所以转 Δθ 时，杆尖的竖直位移 = 水平力臂 × Δθ。
    这个力臂就是**杆尖相对法兰的水平偏移**，不是"垂直于法兰轴的偏移"：

        z_tip = z_flange + along·sin(a3) + perp·cos(a3)
        d z_tip / d tit = −(along·cos a3 − perp·sin a3)     （因为 a3 = −tit + 常数）
                        = −(工具尖端相对法兰的水平偏移)

    所以哪一个分量起放大作用**取决于姿态**：法兰水平时（a3≈0）是 `along`，
    法兰竖直时（a3≈±90°）才是 `perp`。

    一句话记法：**工具尖端在水平方向离法兰多远，姿态抖动就被放大多少。**
    工具朝下（尖端在法兰正下方）力臂≈0，完全不放大；
    工具水平朝前 250mm，力臂就是 250mm，怎么装都躲不掉。

    这一条是拿真机数据精确投影验出来的（同一份 v4 采样，把测量点从法兰挪到
    杆尖）：`along=250` 放大 2.38 倍，`perp=250` 只放大 1.05 倍 ——
    因为那次跑测 tit≈-0.7°，法兰几乎水平。
    """
    if tool is None or (tool.along == 0.0 and tool.perp == 0.0):
        return 0.0
    a3 = model.a3_of(tit)
    return abs(tool.along * math.cos(a3) - tool.perp * math.sin(a3))


def predict_tip_jitter(model, tit, r_flange_mid, tool=NO_TOOL):
    """预测工具尖端在中段的抖动 (mm)，以及它是由谁主导的。

    两条通道互相独立，所以按平方和合成：

        法兰自身  = JIT_PER_RADIUS · 法兰半径     （编码器量化 ∝ 半径）
        姿态放大  = JIT_PER_TILT   · 水平力臂     （tit 抖动 × 水平力臂）

    **这是个外推的经验模型，不是实测。** 用来给起始姿态排序、说明取舍方向，
    绝对值要靠真机复核（真机上就用 `metrics.analyse(..., model=, tool=)`，
    那个是精确投影，不是外推）。
    """
    fl = JIT_PER_RADIUS * abs(r_flange_mid)
    lev = tilt_lever_z(model, tit, tool)
    tp = JIT_PER_TILT * lev
    return {"total": math.hypot(fl, tp), "flange": fl, "tilt": tp, "lever": lev,
            "dominant": "姿态放大" if tp > 1.3 * fl else
                        ("法兰位移" if fl > 1.3 * tp else "两者相当")}


def suggest_start_pose(model, want_stroke, tool=NO_TOOL, bands=None,
                       tit_range=(-100.0, 100.0), tit_step=5.0,
                       z_range=(20.0, 260.0), z_step=10.0,
                       frac=0.70, margin_deg=8.0, min_radius=80.0):
    """扫一遍起始姿态，按"预测的杆尖抖动"从小到大排。

    约束：几何可用行程 ≥ want_stroke / frac（也就是 frac 之后仍然够走），
    起点和终点的关节角都要离限位至少 margin_deg。

    排序目标是抖动，因为负载那一头由 `tool.perp` 决定、和姿态基本无关：
    杆尖的水平距离一定，重力力矩就定了。**能选的是"这段距离由臂出还是由杆出"**，
    而这两者对抖动的代价不一样（每毫米 8.25e-4 vs 1.43e-3 mm），
    对负载的代价也不一样（碳杆比臂身轻得多）。所以这个函数只回答抖动那一半，
    负载那一半要你自己按杆的实际重量权衡。
    """
    if bands is None:
        bands = {"shoulder": (-1.57, 1.57), "elbow": (0.0, 3.14),
                 "wrist": (-1.57, 1.57)}
    need_geom = want_stroke / max(1e-6, frac)
    mrad = math.radians(margin_deg)
    out = []
    tit = tit_range[0]
    while tit <= tit_range[1] + 1e-9:
        z = z_range[0]
        while z <= z_range[1] + 1e-9:
            # 法兰半径从小往大找：半径越小抖动越小，所以取"刚好够走"的那个
            best = None
            # 下限必须和 check_start_pose 的 min_radius 一致，否则推荐出来的
            # 姿态会被开跑前的校验拒掉。
            r_f = float(min_radius)
            while r_f <= 500.0:
                s_geom, why = max_horizontal_reach(model, r_f, z, math.radians(tit),
                                                  bands)
                if s_geom >= need_geom:
                    ok_all = True
                    for s in (0.0, want_stroke):
                        sol = model.ik_plane(r_f + s, z, math.radians(tit))
                        if sol is None:
                            ok_all = False
                            break
                        for name, q in zip(("shoulder", "elbow", "wrist"), sol):
                            lo, hi = bands[name]
                            if not (lo + mrad <= q <= hi - mrad):
                                ok_all = False
                                break
                        if not ok_all:
                            break
                    if ok_all:
                        best = (r_f, s_geom)
                        break
                r_f += 5.0
            if best:
                r_f, s_geom = best
                r_mid = r_f + 0.5 * want_stroke
                jit = predict_tip_jitter(model, math.radians(tit), r_mid, tool)
                sol0 = model.ik_plane(r_f, z, math.radians(tit))
                dr, dz = model.tool_offset(math.radians(tit), tool)
                out.append({
                    "tit_deg": tit, "z_flange": z, "r_flange": r_f,
                    "r_flange_mid": r_mid,
                    "r_tip": r_f + dr, "z_tip": z + dz,
                    "s_geom": s_geom, "stroke": want_stroke,
                    "jit": jit["total"], "jit_flange": jit["flange"],
                    "jit_tilt": jit["tilt"], "lever": jit["lever"],
                    "dominant": jit["dominant"],
                    "q0_deg": [round(math.degrees(v), 1) for v in sol0],
                })
            z += z_step
        tit += tit_step
    out.sort(key=lambda d: d["jit"])
    return out


def max_reach_joint(model, qs0, qe0, qw0, bands, limit=600.0, tol=0.05,
                    elbow_up=None):
    """关节空间的可用行程：腕心沿水平线能往外走多远。

    约束就两条 —— 姿态 `q_s+q_e+q_w` 恒定、腕心高度恒定。**没有任何笛卡尔判据**：
    不查半径、不查 atan2 方向、不查偏离平面，因为那些都是拿固件那个幻影夹爪尖
    的坐标算的，在"手臂折回来"的姿态下会误判（实测过：物理上完全能跑的姿态，
    幻影点却落在底座轴心 0.8mm 处、方向差 180°）。

    返回 (最大行程 mm, 卡住的原因)。
    """
    sigma = qs0 + qe0 + qw0
    rw0, zw0 = model.wrist_center(qs0, qe0)

    def feasible(s):
        sol = model.joints_for_reach(rw0 + s, zw0, sigma, elbow_up)
        if sol is None:
            return False, "腕心够不着（两连杆已伸直）"
        for name, q in zip(("shoulder", "elbow", "wrist"), sol):
            lo, hi = bands[name]
            if not (lo <= q <= hi):
                return False, (f"{name} 出界（{math.degrees(q):.1f}°，可用 "
                               f"{math.degrees(lo):.1f}°~{math.degrees(hi):.1f}°）")
        return True, ""

    ok0, why0 = feasible(0.0)
    if not ok0:
        return 0.0, f"起始姿态本身就不可行：{why0}"
    ok_hi, why_hi = feasible(limit)
    if ok_hi:
        return limit, f"到搜索上限 {limit:.0f}mm 仍可行"
    lo, hi, why = 0.0, limit, why_hi
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        ok, w = feasible(mid)
        if ok:
            lo = mid
        else:
            hi, why = mid, w
    return lo, why


def reach_report_joint(model, qs0, qe0, qw0, bands, frac=0.70, limit=600.0):
    """关节空间版的行程报告。给 GUI / CLI 打印用。"""
    s_max, why = max_reach_joint(model, qs0, qe0, qw0, bands, limit)
    sigma = qs0 + qe0 + qw0
    rw0, zw0 = model.wrist_center(qs0, qe0)
    out = {"s_geom": s_max, "limiter": why, "frac": frac,
           "s_target": s_max * frac, "rw0": rw0, "zw0": zw0,
           "sigma_deg": math.degrees(sigma),
           "tit0_deg": math.degrees(model.tit_of(
               model.s1 * qs0 + model.s2 * qe0 + model.s3 * qw0
               + model.c1 + model.c2 + model.c3)),
           "model_rms": model.rms}
    for tag, s in (("q0", 0.0), ("q_geom", s_max), ("q_target", s_max * frac)):
        sol = model.joints_for_reach(rw0 + s, zw0, sigma)
        out[tag + "_deg"] = ([round(math.degrees(v), 2) for v in sol]
                             if sol else None)
    return out


def reach_report(model, r0, z0, tit0, bands, frac=0.70, limit=600.0):
    s_max, why = max_horizontal_reach(model, r0, z0, tit0, bands, limit)
    out = {
        "s_geom": s_max, "limiter": why, "frac": frac, "s_target": s_max * frac,
        "r0": r0, "z0": z0, "tit0_deg": math.degrees(tit0),
        "model_rms": model.rms,
    }
    # 顺手把两个端点的关节角报出来，方便肉眼核对"是不是真的伸出去了"
    for tag, s in (("q0", 0.0), ("q_geom", s_max), ("q_target", s_max * frac)):
        sol = model.ik_plane(r0 + s, z0, tit0)
        out[tag + "_deg"] = ([round(math.degrees(v), 2) for v in sol]
                             if sol else None)
    return out


def check_start_pose(model, home, tit_note_deg=15.0, min_radius=80.0,
                     dir_tol_deg=5.0):
    """开跑前校验起始姿态。返回 (拒绝理由列表, 提示列表)。

    **"水平前伸"要求的不是 `tit=0`，而是"高度 z 恒定 + 姿态恒定"。**
    姿态恒定就是 `q_shoulder + q_elbow + q_wrist` 全程不变（因为
    `tit = q_s + q_e + q_w − 90°`），控制器靠全程下发同一个 `t = tit0` 做到这一点，
    对**任何** `tit0` 都成立。所以末端朝下（比如装了 90° 转接座，`tit0` 是个大负数）
    是完全正常的工况，**不拦**。wrist 是负数同样正常。

    真正必须拦的只有两条几何问题：

    1. **末端不能在底座轴心附近。** 前伸方向取的是 `atan2(y,x)`，末端离轴心
       只有十几毫米时这个角极其敏感，同一个位姿原样下发都会让固件逆解跳到
       另一个解上（实测跳 23mm）。
    2. **`atan2(y,x)` 必须和 base 关节角一致。** 手臂折回来的时候，沿底座方向
       的半径是**负数** —— 末端跑到底座朝向的反侧去了。这时 `HomePose.radius`
       用的 `hypot(x,y)` 是正的，看不出问题，但 `atan2(y,x)` 和 base 关节角会
       差 180°。照这个方向"前伸"，固件逆解会把底座转 180° 而不是往前伸。
       **这一条最危险**，实测过一次：base -90°、末端 (0, +17, -24)、
       atan2 = +90°，"前伸 185mm"实际是一个 180° 大回转。

    `tit` 离 0 比较远时只给一条**提示**（不拦）：装了转接座就是这样，
    但如果你以为末端是水平的，那就是 wrist 摆错了，提示里会把该改的值算出来。
    """
    d = math.degrees
    probs = []
    notes = []
    r_xy = math.hypot(home.x, home.y)
    if r_xy < min_radius:
        probs.append(
            f"末端离底座轴心只有 {r_xy:.1f}mm（要求 ≥{min_radius:.0f}mm）。"
            f"这么近的时候前伸方向 atan2(y,x) 极不稳定，先把手臂伸出来一些")
    qb = float(home.joints.get("base", 0.0))
    th = math.atan2(home.y, home.x)
    gap = abs((d(th) - d(qb) + 180.0) % 360.0 - 180.0)
    if gap > dir_tol_deg:
        r_signed = model.fk_plane(home.joints["shoulder"], home.joints["elbow"],
                                  home.joints["wrist"])[0]
        probs.append(
            f"前伸方向 atan2(y,x)={d(th):+.1f}° 和 base 关节角 {d(qb):+.1f}° "
            f"差了 {gap:.0f}°（沿底座方向的半径是 {r_signed:+.1f}mm）。"
            f"手臂折到了底座朝向的反侧，照这个方向前伸会让底座转 {gap:.0f}° "
            f"而不是往前伸 —— 危险，拒绝执行")
    tit = float(home.tit)
    if abs(d(tit)) > tit_note_deg:
        qw_level = d(math.pi / 2 - home.joints["shoulder"] - home.joints["elbow"])
        notes.append(
            f"末端倾角 tit={d(tit):+.1f}°，全程会锁在这个值上 —— 这正是「姿态恒定」，"
            f"装了转接座就该是这样，不用管。"
            f"但如果你以为末端是水平的，那是 wrist 摆错了 —— "
            f"tit = shoulder + elbow + wrist − 90°，wrist 要 {qw_level:+.1f}° "
            f"才让 tit=0")
    return probs, notes


def check_start_pose_joint(model, home, bands, min_stroke=20.0):
    """关节模式的起始姿态校验。**不查任何笛卡尔量。**

    笛卡尔那一套（`check_start_pose`）查的是"末端离底座轴心多远""atan2(y,x)
    和 base 差多少"，而那些用的都是固件那个幻影夹爪尖的坐标。手臂折回来时
    它会落到轴心附近甚至反侧，于是物理上完全能跑的姿态被否掉 —— 真机上
    实测过：幻影点离轴心 0.7mm、方向差 180°，而那个姿态有 287mm 可用行程。

    关节模式下这些问题根本不存在：base 是直接下发的关节角，没有逆解歧义；
    前伸方向就是"腕心半径变大"，和 atan2 无关。所以只剩两条真问题：
    关节角在不在可用区间里，以及还剩不剩得下行程。
    """
    j = home.joints
    probs, notes = [], []
    for name in ("shoulder", "elbow", "wrist"):
        lo, hi = bands[name]
        q = j[name]
        if not (lo <= q <= hi):
            probs.append(f"{name} 已经在可用区间外（{math.degrees(q):.1f}°，可用 "
                         f"{math.degrees(lo):.1f}°~{math.degrees(hi):.1f}°）")
    if not probs:
        s_max, why = max_reach_joint(model, j["shoulder"], j["elbow"], j["wrist"],
                                     bands)
        if s_max < min_stroke:
            probs.append(f"这个姿态只剩 {s_max:.1f}mm 可用行程"
                         f"（要求 ≥{min_stroke:.0f}mm）：{why}")
    sigma = j["shoulder"] + j["elbow"] + j["wrist"]
    notes.append(f"姿态 Σ = q_s+q_e+q_w = {math.degrees(sigma):.2f}°"
                 f"（tit = Σ−90° = {math.degrees(sigma) - 90:.2f}°），全程锁住不变")
    return probs, notes


def bands_from_limits(joint_limits, frac):
    """把 {name:(lo,hi)} 按 frac 向中心缩，得到可用区间。"""
    out = {}
    for name, (lo, hi) in joint_limits.items():
        mid, half = (lo + hi) / 2.0, (hi - lo) / 2.0
        out[name] = (mid - half * frac, mid + half * frac)
    return out


if __name__ == "__main__":
    import argparse
    import glob
    import json

    ap = argparse.ArgumentParser(description="从跑测 CSV 标定连杆模型")
    ap.add_argument("csv", nargs="*", default=None)
    ap.add_argument("--stride", type=int, default=7)
    ap.add_argument("--out", default="data/link_model.json")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    files = a.csv or sorted(glob.glob("data/run_*.csv"))
    print(f"标定用 {len(files)} 个文件: {', '.join(files)}")
    m = calibrate_from_csv(files, stride=a.stride, verbose=a.verbose)
    print("\n" + m.describe())
    with open(a.out, "w", encoding="utf-8") as fp:
        json.dump(m.to_dict(), fp, ensure_ascii=False, indent=1)
    print(f"-> {a.out}")
