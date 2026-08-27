# 实测数据

RoArm-M3 Pro 真机跑出来的采样，用来复核结论或者做离线分析。
全部是 4 轴构型（roll + 夹爪已拆），底座朝向约 -86°，起始半径约 200mm。

| 文件 | 说明 |
|---|---|
| `run_v1_baseline.csv` | V1 闭环补偿。纯 PI，无前馈。跟踪误差均值 17.6mm |
| `run_v2_velocity_ff.csv` | V2 加速度前馈。跟踪误差降到 2.3mm |
| `run_v3_two_stage.csv` | V3 两阶段探测 + 下垂前馈 |
| `run_final_3cycles.csv` | **最终状态**：固件补丁后，50mm/s、25Hz、连续 3 轮往复 |
| `droop_curve_50mms.json` | 50mm/s 下学到的下垂曲线（V3 时期）。**换速度不要复用**，见 FINDINGS |
| `run_tube_fixed.csv` | **当前状态**：挂 150mm 工具杆、"臂收着杆伸出去"的姿态（tit≈+95°、法兰半径 95mm），30mm/s、终点 130mm、连续 3 轮。修掉抗饱和回归**之后**的数据 |
| `run_tube_pose.csv` | 同上，但是修抗饱和**之前**的。留着是因为它是"前伸比回缩抖"那条发现的证据（前伸段 83~95% 的拍贴着抗饱和阈值，指令粗糙度 0.043 vs 返回的 0.000） |
| `droop_tube_pose.json` | 上面那个姿态下 30mm/s 学到的下垂曲线 |
| `droop_tune.json` | round1/round2 整个调参campaign 冻结着用的那条曲线（旧姿态、50mm/s）。是那批结果的出处 |
| `run_v4_3cycles.csv` | **v4 预设验证**：50mm/s、终点=几何极限70%(231.9mm)、连续 3 轮、下垂曲线从零开始学。中段总抖动 0.299/0.278/0.278mm（**逐轮不再恶化**），中段\|dz\|max 2.49/1.45/1.79mm |
| `droop_v4_50mms.json` | 上面那次跑出来的下垂曲线 |
| `link_model.json` | 标定出来的连杆模型（`py kinematics.py` 生成）。位置残差 RMS 0.0016mm |

> 前三组是在**固件补丁之前**跑的（链路只有 4.3Hz），所以它们之间可以横向比较算法，
> 但绝对数值不能和 `run_final_3cycles.csv` 比 —— 后者的链路是 23Hz。
>
> `run_final_3cycles.csv` 和 `run_v4_3cycles.csv` 是可比的（链路都在 12.5Hz 反馈 /
> 25Hz 控制），差别就是控制参数。前者行程 258mm（一直伸到压不住），后者 232mm
> （几何极限的 70%），所以直线度也别直接对比绝对值。

调参过程的全部原始采样在 `tune/csv/`（不入 git），共 60+ 趟；
排名和每趟的配置在 `tune/results.jsonl`，`py autotune.py --stage report` 可以重放。

## 抖动指标怎么算

别自己写二阶差分，用 `metrics.py`：

```python
import metrics as M, math, statistics as st
rows = M.load_csv("data/run_v4_3cycles.csv")
th0 = st.median(r["theta_meas"] - math.radians(r["base_dev_deg"]) for r in rows)
hz  = st.median(r["z_meas"] - r["dz"] for r in rows)
rep = M.analyse(rows, hz, th0, cycle=2)          # 第 2 轮
print(rep["jitter"], rep["jit_dz"], rep["jit_cmd_z"])
```

三个必须遵守的点（都踩过）：**只用 `fb_fresh=1` 的行**、**从原始反馈重算**
（不要用过了 EMA 的 `dz`/`s_meas`）、**去趋势用局部二次拟合**
（滑动平均对加减速段不为零，能凭空造出十几毫米的假抖动）。

## 列的含义

一行是一个控制周期。

**轨迹与位置**

| 列 | 含义 |
|---|---|
| `t` | 相对开始的秒数 |
| `phase` | 阶段：起步整定 / 前伸 / 刹停 / 停留 / 返回 / 回位稳定 |
| `pass_no` | 两阶段模式下 1=探测 2=正式 |
| `cycle` | 连续往复的第几轮 |
| `s_cmd` | 轨迹生成器给出的行程指令 (mm) |
| `s_out` | 实际发出去的行程（含速度前馈和闭环修正） |
| `s_meas` | 实测行程（沿前伸方向的投影，已滤波） |
| `v_cmd` / `a_cmd` | 指令速度 / 加速度 |
| `v_meas` | 实测速度（只在有新反馈帧时更新） |

**直线度相关（本项目的核心指标）**

| 列 | 含义 |
|---|---|
| `dz` | 末端相对记录平面的高度偏差 (mm)，**这是直线度指标** |
| `z_ff` | 下垂曲线前馈量 |
| `corr_z` | z 方向总修正量（前馈 + PI） |
| `lat_meas` | 到前伸射线的垂直距离（侧向偏差） |
| `base_dev_deg` | base 角相对记录值的偏差 |
| `theta_meas` | 末端方位角 |
| `pitch_meas` / `tit_meas` | 末端俯仰 |

**诊断用**

| 列 | 含义 |
|---|---|
| `err` | `s_cmd - s_meas`，跟踪误差 |
| `lead` | 指令超前实测多少 |
| `tau_est` | 在线辨识出的伺服滞后 (秒) |
| `cruising` / `stalled` / `sat_ticks` | 堵转判据的中间量 |
| `fb_fresh` | 这一拍是不是拿到了新反馈帧 |
| `dz_rate` / `z_ticks` | z 塌陷保护的中间量 |
| `load_peak` / `load_ticks` | 在机四轴里最大的 \|负载\| / 连续超阈值的新反馈帧数（碰撞判据） |
| `frozen` / `corr_live` | 是否已进入"靠近极限不微调"区间 / 这一拍闭环有没有更新 |
| `base` `shoulder` `elbow` `wrist` | 关节角 (弧度) |
| `load_*` | 各关节负载 |

## 快速上手

```python
import csv
rows = list(csv.DictReader(open("run_final_3cycles.csv", encoding="utf-8-sig")))
main = [r for r in rows if r["phase"] == "前伸"]          # 只看正式段
dz = [float(r["dz"]) for r in main]
print(f"最大偏离 {max(abs(v) for v in dz):.2f} mm")
```

注意编码是 `utf-8-sig`（带 BOM，方便 Excel 直接打开）。
