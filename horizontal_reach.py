# -*- coding: utf-8 -*-
"""
水平前伸控制器（关节空间直驱）。

**只有关节空间一种模式。** 笛卡尔那一套已经删掉了 —— 固件报的 x/y/z 指的是
出厂构型那个已经拆掉的夹爪尖（在物理法兰再往外 112mm），手臂折回来的时候
它会落到底座轴心附近甚至反侧，害得那些基于末端 xyz 的判据把**物理上完全
能跑**的姿态否掉。详见 docs/FINDINGS.md。

运动是怎么定义的：

    约束   qb ≡ qb0                    底座关节角直接下发，全程不变
           qs + qe + qw ≡ Σ0           姿态恒定（"朝向不变"就是这一条）
    自由度 腕心沿水平线前伸 s
           (rw0+s, zw0) --两连杆逆解--> (qs, qe)，  qw = Σ0 − qs − qe
    输出   T:102 关节角（spd=0 acc=0，不让固件再插值）

为什么参考点取腕心：姿态恒定时末端那一整套刚体只是**平移**，法兰、工具尖、
固件那个幻影点走的位移完全一样，所以挑哪个点规划都等价。腕心只依赖 L1/L2
和肩肘两个角，不碰 L3、不碰工具、更不碰固件的 xyz —— 最干净。

流程：
  1. 手动把机械臂摆到想要的起始姿态（四个关节随便摆），点"记录初始位置"。
  2. 点"开始前伸"：腕心沿水平线匀速前伸，姿态和底座角全程锁死。
  3. 触发任一停止判据就平滑刹停，在最远点停留，然后原路返回。

停止判据（全部在关节空间）：
  · 肩/肘/腕任一关节到达其行程的 95%（比例可调）
  · 预测性刹车：按关节角速度预判会不会冲出可用区间
  · 堵转（指令还在推、实测速度掉下来）—— 逆解够不着了
  · 任一关节负载超过阈值 -> 碰撞，就地停 + 沿原路退回
  · base 关节被带跑 / 姿态 Σ 守不住
  · 腕心高度塌陷超过硬限
  · 走满设定的行程

抖动抑制：
  · 反馈先过 EMA 低通再参与判据和闭环
  · 闭环修正带死区和限幅，见 ReachConfig 里各字段的注释
  · 轨迹由 trajectory.py 生成，速度/加速度/jerk 全程受限
"""

import math
import threading
import time
from dataclasses import dataclass, field, fields, asdict

from trajectory import EMA, PI, clamp, deadband, make_profile

# 关节在反馈里的字段名
FB_KEY = {"base": "b", "shoulder": "s", "elbow": "e", "wrist": "t", "roll": "r", "hand": "g"}
LOAD_KEY = {"base": "tB", "shoulder": "tS", "elbow": "tE",
            "wrist": "tT", "roll": "tR", "hand": "tG"}
# 扭矩开关位。读不到的舵机这一位是 0，它的负载字段就是垃圾值（见 FINDINGS），
# 碰撞检测必须跳过，否则拆掉的 roll/夹爪会一直误报。
TORQ_KEY = {"base": "torswitchB", "shoulder": "torswitchS", "elbow": "torswitchE",
            "wrist": "torswitchT", "roll": "torswitchR", "hand": "torswitchG"}
# 参与限位判据的四个轴（就是用户调水平时会动的那四个）
GUARD_JOINTS = ("base", "shoulder", "elbow", "wrist")

PHASE_READY = "准备"
PHASE_LEADIN = "起步整定"
PHASE_EXTEND = "前伸"
PHASE_BRAKE = "刹停"
PHASE_DWELL = "停留"
PHASE_RETURN = "返回"
PHASE_SETTLE = "回位稳定"
PHASE_COLLIDE = "碰撞停止"
PHASE_RETRACE = "沿原路退回"
PHASE_DONE = "完成"
PHASE_ABORT = "已急停"


@dataclass
class ReachConfig:
    # 轨迹
    profile: str = "scurve"
    # 10Hz 而不是 25Hz：舵机本身的时间常数约 0.3s，相当于 0.5Hz 的低通，
    # 指令再快也被滤掉；而固件每条 T:1041 都要跑逆解 + 写总线，喂太快只会积压。
    # 拆掉过舵机的话固件还要等缺失 ID 的总线超时，吞吐会进一步降到 8~10Hz。
    rate_hz: float = 10.0
    rate_floor: float = 4.0         # 自适应降速的下限
    stale_warn_s: float = 1.5       # 多久没有新反馈就认为固件在积压
    max_vel: float = 40.0           # mm/s
    max_acc: float = 80.0           # mm/s^2
    max_jerk: float = 400.0         # mm/s^3
    # 限位与安全
    max_travel: float = 200.0       # mm，安全行程上限（硬兜底，不是运动终点）
    # 这一趟实际要走多远。0 = 就走到 max_travel。
    # 分开两个量是因为它们的角色不一样：终点由 kinematics 按起始姿态算出来
    # （几何极限 × 一个用户给的比例），max_travel 只是"再怎么样也不许超过"。
    # 合成一个的话终点永远等于上限，控制器就走不到"点到点、到位即停"那条
    # 干净的路径，只能靠"走满上限"这个停止判据触发刹停，末端还要多冲一截。
    stroke_mm: float = 0.0
    joint_limit_frac: float = 0.95  # 关节可用行程比例
    # 预测性刹车：按关节当前角速度 × 刹车时间预判会不会冲出可用区间，
    # 提前开始刹停。关掉的话就是撞到边界才刹，刹停过程中还会往外走一截。
    lookahead_brake: bool = True
    lookahead_scale: float = 1.0    # 预判时间的放大系数，越大越保守
    # "够不着"的判据用堵转检测：指令还在往前推，实测速度却掉下来了。
    # 不能用"指令-实测"的位置差，因为那里面本来就含有正比于速度的测量滞后
    # （舵机响应 + EMA 滤波 + 反馈延迟），速度一高就会误判。
    stall_frac: float = 0.30        # 实测速度低于指令速度的这个比例即视为堵住
    track_err_limit: float = 40.0   # mm，位置差的兜底阈值（仅在关掉抗饱和时用）
    track_err_ticks: int = 8        # 连续多少拍才判定
    # ---- 碰撞检测 ----
    # 判据就是"任一关节负载超过阈值"。阈值怎么定：这台机器正常运动时
    # （data/run_v4_3cycles.csv，50mm/s，各阶段各关节 |load| 的实测）
    #        起步整定   前伸    返回    正常峰值
    #   肩      51      63     127      127
    #   肘     127     135      91      135
    #   腕     103      75      67      103
    #   底座      0       0       0        0     ← 这台机器 base 根本不报负载
    # 所以正常峰值是 135，默认阈值取 300（≈2.2 倍余量）。
    # 旧默认 800 是正常峰值的 6 倍，等于这个判据从来没生效过。
    #
    # **base 恒为 0 意味着底座方向的碰撞检测不到。** 只有肩/肘/腕能报。
    # 另外只信 torswitch=1 的关节 —— 不在总线上的舵机（这台机器拆了 roll 和
    # 夹爪）负载字段是垃圾值，见 FINDINGS。
    load_limit: int = 300           # 用户设定的负载阈值
    use_load_limit: bool = True     # 关掉就完全不做碰撞检测
    collide_ticks: int = 2          # 连续多少个**新反馈帧**超阈值才判定（去抖）
    # 撞上之后的动作：先就地停住 -> 停一下 -> 沿原路退回起点
    # 停的时候要下发"末端**实测**位置往回 backoff"，不能下发轨迹的刹停点：
    # v4 关掉了速度前馈，指令本来就领先实测约 v·τ≈16mm，照着指令停等于
    # 再往障碍物里怼 16mm。
    collide_backoff_mm: float = 3.0
    collide_hold_s: float = 0.4     # 判定后先原地保持多久（等停稳、等负载回落）
    retrace_vel: float = 30.0       # 沿原路退回的速度 mm/s
    collide_stuck_s: float = 2.0    # 退了这么久负载还下不来就急停并保持
    trail_bin: float = 2.0          # 记录来路的行程分辨率 mm
    # 反馈与闭环
    fb_divisor: int = 3             # 每几拍请求一次反馈（固件反馈约 4Hz 封顶）
    ema_alpha: float = 0.35
    lock_axes: bool = True          # 闭环锁定腕心高度
    lock_pitch: bool = True         # 闭环锁定姿态 Σ
    base_tol_deg: float = 3.0       # base 关节偏离设定值超过这个就判定异常并刹停
    # 关节模式专用：三轴之和（= 姿态）允许偏离多少。这是"朝向不变"这条要求的
    # 兜底判据，取代了笛卡尔模式下的"偏离平面 / 侧向偏离"。
    sigma_tol_deg: float = 5.0
    drive_closed_loop: bool = False  # 前伸方向也做闭环修正
    kp: float = 0.25
    ki: float = 1.0                 # 积分项（1/s），用来消除 z 方向的稳态下垂
    deadband_mm: float = 0.4        # 直线度要求高，死区要小；太小又会来回微调
    corr_limit: float = 30.0        # mm，修正量限幅（下垂能到 20mm+，给够余量）
    # 速度前馈：舵机跟随有 ~0.3s 的滞后，稳态跟踪误差 = v·τ（60mm/s 时约 19mm）。
    # 把 v·τ 加到指令上，实测位置就能贴住轨迹。τ 可以在线辨识，也可以手动给。
    lag_ff: float = 0.0             # 手动 τ（秒）；lag_ff_auto 为真时作为初值
    lag_ff_auto: bool = False       # 在线辨识 τ
    lag_ff_max: float = 0.6         # τ 的上限，防止辨识跑飞
    settle_s: float = 0.0           # 返回后再保持这么久，等 z 也回到位
    # ---- 起步整定 ----
    # 手臂从静止起步时，静摩擦一释放末端会先掉十几到二十几毫米，再被闭环拉回。
    # 这段瞬态压不干净，也没必要压：先慢速走一小段把它引发出来，等 z 回到公差内，
    # 再开始正式前伸。正式段才是要求绝对平直的那一段，统计也只算这一段。
    leadin_mm: float = 25.0         # 整定段走多远（0 = 关闭）
    leadin_vel: float = 15.0        # 整定段速度 mm/s
    leadin_settle_s: float = 3.0    # 等 z 回位的最长时间
    # ---- 直线度 ----
    # z_tol 是"质量要求"：末端在整条直线上允许偏离多少，起步瞬态也算在内。
    # 可用行程 = 能把 |dz| 压在 z_tol 之内的最远点，而不是"塌下去之前"。
    # z_hard 是硬保护，真掉下去了就刹停。
    z_tol: float = 2.0              # mm，直线度公差
    z_hard: float = 15.0            # mm，超过就判定塌陷并刹停
    use_z_guard: bool = True
    z_guard_grace_s: float = 0.6    # 只跳过最开始几拍的测量噪声
    z_guard_min_s: float = 5.0
    z_guard_ticks: int = 4
    # ---- 下垂曲线在线学习 ----
    # 记录每个行程处"真正需要的 z 补偿" = corr_z - dz。
    # 注意不是 corr_z：corr_z 是当前给出的补偿，两者差的正是还没补上的那部分。
    # 一开始动起来时手臂会因为静摩擦释放突然下沉 ~25mm，这条曲线就是用来前馈掉它的。
    droop_ff: bool = True
    droop_learn: bool = True        # 每一趟都继续修正曲线（连续运行会越跑越准）
    droop_bin: float = 5.0          # mm，曲线的行程分辨率
    droop_lr: float = 0.35          # 学习率
    # ---- 下垂前馈的平顺化（实测：中段抖动主要就是这条通道造出来的）----
    # 把 run_final_3cycles 离线分解一遍（0.5~3Hz 带通 RMS，单位 mm）：
    #        z_ff 通道   PI 通道   实测 dz 抖动
    #   1 轮   0.75      0.28        1.19
    #   2 轮   1.05      0.46        1.63
    #   3 轮   1.69      0.58        2.17
    # 抖动**逐轮变差**，而且七成来自 z_ff。原因是这条通道有两处放大噪声：
    #   1) 按**实测**行程 s_meas 查表，而 s_meas 带编码器量化噪声
    #   2) 5mm 分箱 + lr=0.35 的在线更新让表本身是锯齿状的，越学越细碎
    # 对策：查表改用平滑的指令行程；表本身降阶。FINDINGS 已经量到"真正需要的
    # 补偿从 s=18mm 起就稳定在 24~26mm"，所以降成常数/直线并不损失信息。
    droop_src: str = "meas"         # "meas"=按实测行程查表（旧行为）"cmd"=按指令行程
    droop_fit: str = "table"        # "table"=原样插值  "const"=拟合常数  "linear"=拟合直线
    droop_smooth: int = 0           # >1 时先对分箱做这么宽的滑动平均再用
    droop_fit_min_mm: float = 15.0  # 拟合只用行程大于这个值的分箱（起步几箱不可信）
    # ---- 修正通道的平顺化 ----
    # 反馈 12.5Hz、控制 25Hz，同一帧会被连续两拍读到。PI 每拍都更新的话，
    # 同一个误差被积分两次，等于把 ki 悄悄翻倍，还把阶梯状的量化噪声直接
    # 喂进指令。pi_on_fresh 让闭环只在真的有新数据时动，其余拍保持上一次的值。
    pi_on_fresh: bool = False
    corr_slew: float = 0.0          # mm/拍，修正量斜率限幅（0=关闭）——直接给指令抖动设上限
    # 用户明确说"靠近极限的范围内允许抖动，而且不需要微调"。走过本趟行程的
    # 这个比例之后就冻结修正量，不再追着噪声动。0 = 不冻结。
    corr_freeze_frac: float = 0.0
    # **冻结只作用于 z（高度）那一路，姿态默认不冻。**
    # 那条"不微调"的要求针对的是高度抖动；姿态是用户的核心要求，而且
    # 姿态误差恰好在行程末端最大（负载力臂最长）—— 实测 run_joint_only：
    # 冻结生效那一刻 sigma_err 0.05° -> 0.30°，冻结之后就再也没修回来，
    # 刹停和停留期间一直挂着那个偏差。挂长杆/玻璃管时这个偏差会被杆长放大。
    # 想复现老行为把它设成 True。
    freeze_pitch: bool = False
    # ---- 俯仰（姿态保持）单独一套参数 ----
    # 用户的核心要求是"前伸全程保持初始设定的角度不变"。原来这一路的死区和限幅
    # 是**硬编码**的（0.3° / 0.15rad），而且 kp/ki 跟 z 那一路共用，调不了。
    #
    # 实测（data/run_v4_3cycles.csv，按控制器实际用的 home.t 为参考）：
    #   前伸段稳态误差 −0.20°，corr_t 已经积到 −1.0°，说明积分在正常工作；
    #   误差中位 0.264°，而死区是 0.3° —— **59% 的帧落在死区内，闭环完全不动**。
    #   带通（高频）只有 0.082° ≈ 1 个编码器步，那是硬件底，压不动。
    # 也就是说：**姿态保持的精度上限就是这个死区**，它是唯一的瓶颈。
    #
    # 缩小死区能直接换来精度，但别缩到一步以下：z 那一路踩过这个坑 ——
    # 死区 0.4mm（≈0.85 个末端步长）比 1.2mm（≈2.5 步）**更抖**，
    # 因为指令在半步上游走会让舵机在两个整数位置之间来回跳。
    # 编码器一步 = 0.0879°，所以 2 步 ≈ 0.18° 大概是甜点，待实测。
    # 姿态修正的限幅是个**限制器**：真需要的补偿超过它就补不满，剩下的误差
    # 直接留在末端姿态上，而且是静悄悄的。挂了工具（长杆/玻璃管）之后需要的
    # 补偿会明显变大 —— 实测空载 30mm/s 就要 0.5~0.9°，挂管更多。
    # 控制器会统计"贴着限幅"的拍数，收尾时超过 10% 就报警告。
    pitch_kp: float = 0.0            # 0 = 跟 kp 相同
    pitch_ki: float = 0.0            # 0 = 跟 ki 相同
    pitch_deadband_deg: float = 0.3  # = 3.4 个编码器步
    pitch_corr_limit_deg: float = 8.6
    # 姿态这一路自己的低通（0 = 沿用 ema_alpha）。
    # 喂给 PI 的是三个关节角之和，量化噪声是单个关节的三倍（一步 0.0879°，
    # 加起来能到 0.15°）。限幅一放开，这条环就从"常年饱和"变成"真在跟"，
    # 噪声顺着环进指令、再被杆长放大 —— 所以它需要比高度那一路更重的低通。
    pitch_ema: float = 0.0
    # 姿态修正每拍最多动多少度（0 = 不限）。
    # **实测这条是反效果**：环里已经有积分，再加斜率限幅就是加滞后，
    # 结果是欠阻尼 + 过冲（仿真里指令抖动反而涨了 4 倍）。留着只为可复现那个反例。
    pitch_slew_deg: float = 0.0
    # 姿态前馈：每 100mm 行程开环补多少度（0 = 不用）。
    #
    # 末端下垂是**斜坡型**扰动（力臂随行程变长），而带积分的 PI 追斜坡必然留
    # 残差，残差在死区外面，积分就每拍都在动 —— 这正是"放开限幅之后开始抖"的
    # 根源。前馈把这条斜坡开环补掉，闭环只修残差、误差落进死区、积分停住，
    # 于是又准又静。前馈用的是**指令行程**，光滑、不带量化噪声。
    #
    # **符号跟着 corr_t**：这台机器上重力把姿态压低，需要的补偿是**负的**，
    # 所以前馈也填负数（填正号会和闭环对着干，实测姿态误差反而更大）。
    # 标定：按默认档跑一趟，看 corr_t 在满行程处收敛到多少度，除以行程/100mm。
    # 例：210mm 处收敛到 −1.8° -> 填 −0.86。填完再跑，corr_t 应该基本贴着 0。
    # 换工具（换管子/加配重）要重标；空载填 0 就行。
    pitch_ff_deg_per_100mm: float = 0.0
    # ---- 挂载工具（夹具 + 长杆之类）----
    # 偏置写在法兰坐标系里：along 沿第三节方向，perp 垂直于它。
    # **这两个数不进控制回路。** 固件的 T:1041 要的是法兰坐标，而姿态恒定时
    # 工具偏置是个常向量，所以杆尖的位移严格等于法兰的位移 —— 轨迹一个字都不用改。
    # 它们只影响两件事：
    #   1) 报告和统计要按**杆尖**算。法兰的 dz 会低估杆尖的高度误差，
    #      差的就是"俯仰角误差 × perp 力臂"。实测俯仰抖动 0.082°，
    #      perp=250mm 时杆尖多出 0.36mm 的高度抖动，比法兰自己的 0.25mm 还大。
    #   2) 起始姿态怎么选。同样的杆尖位置，法兰半径可以小很多（臂收着），
    #      而抖动的量化噪声底 ∝ 法兰半径。见 kinematics.suggest_start_pose。
    tool_along: float = 0.0
    tool_perp: float = 0.0
    # ---- 连续往复 ----
    cycles: int = 1                 # 前伸-停留-返回 循环多少次
    cycle_pause_s: float = 0.5      # 每个循环之间的间隔
    # ---- 两阶段 ----
    probe_first: bool = False
    probe_vel: float = 25.0         # 探测阶段速度 mm/s
    probe_margin: float = 0.98      # 正式阶段取"安全极限"的这个比例
    # 抗指令饱和：够不着时不让指令位置一路跑到前面去。
    #
    # **阈值必须明显大于"正常"的跟踪滞后，否则它会一直触发。** 踩过一次：
    # v4 把速度前馈关掉之后（lag_ff=0，为了降抖动），正常滞后从 1~2mm 涨到
    # ~12mm，而阈值正好是 max(12, v×0.35)=12mm —— 结果前伸段 83~95% 的拍
    # 都在触发，每拍都把带量化噪声的 s_meas 抄进轨迹指令。表现就是
    # **前伸明显比回缩抖**（回缩这段代码不生效）：指令粗糙度 0.043 vs 0.000mm。
    #
    # 正常滞后 ≈ v·τ（τ≈0.31s）再加 EMA 的滞后，所以阈值按 v×0.8 给，
    # 大约是正常滞后的两倍余量。"够不着"本来也不该靠这个判据 ——
    # 那是堵转检测（比速度）的活，见 FINDINGS。
    anti_windup: bool = True
    windup_limit: float = 25.0      # mm，指令允许超前实测的基础量
    lag_allow_s: float = 0.80       # 再额外允许这么多秒的速度滞后（v*该值）
    # 真触发时也不要"snap 到实测位置"——那等于把测量噪声灌进指令。
    # 改成限速往回拉：每秒最多拉 resync_rate_scale × max_vel。
    # 真堵转时超前量以 max_vel 的速度增长，所以 3 倍足够追上。0 = 旧的 snap 行为。
    resync_rate_scale: float = 3.0
    preflight: bool = True          # 开跑前先做一次"原地不动"的空指令自检
    preflight_tilt_tol: float = 5.0  # 度，空指令后允许的关节角变化
    # 时序
    dwell_s: float = 2.0
    return_home: bool = True


# 三档预设。都建立在"沿底座朝向、base 角不变"之上，逐档叠加补偿手段。
# 数值来自 RoArm-M3 Pro 实测（底座 -87.5°，起始半径约 200mm）。
# v1~v3 的实测数字是**笛卡尔模式时代**测的。那套控制通路已经删掉了，
# 现在这三档也会以关节空间运行，所以它们的数字不再对应 —— 留着是为了能复现
# "只开某一层补偿"的消融对照，不是为了复现当年的绝对值。
PRESETS = {
    "v1": {
        "_desc": "闭环补偿：锁定轴用 PI（带抗饱和积分）而不是纯 P。"
                 "纯 P 对重力这种恒定偏置只能补掉 kp/(1+kp)，kp=0.25 时仅 20%",
        "lock_axes": True, "lock_pitch": True,
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 0.4,
        "lag_ff_auto": False, "lag_ff": 0.0,
        "droop_ff": False, "droop_learn": True,
        "probe_first": False, "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "settle_s": 3.0, "cycles": 1,
    },
    "v2": {
        "_desc": "在 V1 上加速度前馈：在线辨识伺服滞后 τ（实测约 310ms），"
                 "把 v·τ 补进指令，跟踪误差从十几毫米降到一两毫米",
        "lock_axes": True, "lock_pitch": True,
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 0.4,
        "lag_ff_auto": True, "lag_ff": 0.30,
        "droop_ff": False, "droop_learn": True,
        "probe_first": False, "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "settle_s": 3.0, "cycles": 1,
    },
    "v3": {
        "_desc": "在 V2 上加下垂前馈：在线学习每个行程处真正需要的 z 补偿并前馈掉，"
                 "消掉起步那 25mm 的静摩擦释放下沉；两阶段探出直线度还在公差内的可用行程；"
                 "支持连续往复，曲线每轮继续修正",
        "lock_axes": True, "lock_pitch": True,
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 0.4,
        "lag_ff_auto": True, "lag_ff": 0.30,
        "droop_ff": True, "droop_learn": True, "droop_lr": 0.35,
        "probe_first": True, "probe_vel": 60.0, "probe_margin": 0.98,
        "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "settle_s": 3.0, "cycles": 1,
    },
    "v4": {
        "_desc": "以\"中段不抖\"为目标调出来的一档。终点由 kinematics 按起始姿态算"
                 "（几何极限×比例），不再探测；下垂前馈降阶成直线、速度前馈关掉、"
                 "闭环放软，靠近极限不再微调。真机 4 组×5 遍：中段总抖动 0.313mm"
                 "（原 0.547），指令 z 粗糙度 0.021（原 0.273），中段 |dz|max 1.97mm",
        # 关节空间直驱：PC 端自己算逆解发 T:102，完全不走固件的笛卡尔通路。
        # 这样 base 是直接下发的关节角（没有逆解歧义，也不需要侧向闭环），
        # 姿态就是 qs+qe+qw 恒定；而且那些拿固件幻影夹爪尖坐标算的判据
        # （半径太小 / atan2 方向差 180°）全部作废 —— 它们会把物理上完全能跑
        # 的"手臂折回来"姿态否掉。
        "profile": "ruckig", "max_acc": 100.0, "max_jerk": 400.0,
        "rate_hz": 25.0, "fb_divisor": 2,
        "lock_axes": True, "lock_pitch": True,
        # 闭环放软：死区 1.2mm 而不是 0.4。死区小的时候 corr_z 会在半个编码器
        # 步长上来回微调，舵机跟着在两个整数位置之间跳，实测反而更抖。
        "kp": 0.25, "ki": 1.6, "corr_limit": 45.0, "deadband_mm": 1.2,
        "ema_alpha": 0.20,
        # 速度前馈关掉。s_out = s_cmd + v·τ 会把逐拍重规划的速度纹波乘 τ 搬进
        # 位置指令，实测 s 方向抖动 0.409 -> 0.114mm（τ=0/0.15/0.25 单调变差）。
        # 代价只是匀速段落后 v·τ≈15mm，而这是纯时间平移：刹停+停留期间舵机
        # 会追平，终点精度不受影响（实测停留末 229.3mm vs 指令 228.8mm）。
        "lag_ff_auto": False, "lag_ff": 0.0,
        # 下垂前馈降阶成一条直线。学到的 5mm 分箱表是锯齿状的（逐箱跳变最大
        # 3.16mm），直接当前馈用就是中段抖动的主要来源。降阶之后逐 5mm 只跳
        # 0.1mm，指令 z 粗糙度 0.271 -> 0.065。降阶在**应用侧**做，存盘仍存原始
        # 曲线，所以在线学习照常继续，而且不再自我放大。
        "droop_ff": True, "droop_learn": True, "droop_src": "cmd",
        "droop_fit": "linear", "droop_lr": 0.35,
        # 靠近极限不再微调（用户明确允许这一段抖）。实测尾段 |dz| 从 3.26 降到
        # 1.47mm —— 不微调反而更好，因为那一段 PI 是在追一个它压不住的下垂。
        "corr_freeze_frac": 0.85,
        # 俯仰（姿态保持）：死区 0.18° = 2 个编码器步，ki 加倍。
        # 真机 6 组×5 遍实测（tune 的 pitch 阶段，按姿态误差排名）：
        # 死区 0.30°(基准) -> 姿态|Δ|max 0.527°；0.18° -> 0.439°；0.09°/0 -> 0.352°。
        # 到 0.352°（4 个编码器步）就到底了，再缩死区没用。
        # 选 0.18°+ki加倍 而不是 0.09°：同样的 0.352° 最大误差，但姿态抖动更低
        # （0.0430° vs 0.0512°）、杆尖 |dz|max 更低（1.22 vs 1.37mm）、方差只有一半。
        "pitch_deadband_deg": 0.18, "pitch_ki": 3.2, "pitch_kp": 0.0,
        # 碰撞检测：阈值 300（实测正常峰值 135），连续 2 个新反馈帧超阈值就判定，
        # 就地停 + 回退 3mm，然后 30mm/s 沿原路退回起点。
        "use_load_limit": True, "load_limit": 300, "collide_ticks": 2,
        "collide_backoff_mm": 3.0, "collide_hold_s": 0.4, "retrace_vel": 30.0,
        # 这两个是试过之后否掉的，写在这里防止有人再走一遍
        "pi_on_fresh": False, "corr_slew": 0.0,
        "probe_first": False,       # 终点由几何算出来，不用探
        "use_z_guard": True, "z_hard": 15.0, "z_tol": 2.0,
        "leadin_mm": 25.0, "leadin_vel": 15.0, "leadin_settle_s": 3.0,
        "settle_s": 3.0, "dwell_s": 0.5, "cycles": 1,
    },
    # v5 = 真机上手调出来的那一套，**原样封装**，不是又一层算法。
    # 算法通路和 v4 完全一样（关节空间直驱、终点按几何算、速度前馈基本关掉），
    # 差别只在数值。之所以单独立一档而不是让人每次去界面上抄：这套参数是
    # 在这台机器上一次次试出来的，抄错一个就白试了。reach_method.py 默认用它。
    #
    # 相对 v4 改了什么、为什么（改回去之前请先在真机上重测）：
    #   max_vel     50 -> 80     跑得更快，任务需要
    #   ema_alpha   0.20 -> 1.00 **关掉反馈低通**。EMA 的滞后本身也进闭环，
    #                            α=1 就是直接用原始反馈；代价是量化噪声不再被
    #                            滤掉，靠死区 1.2mm 和 90% 冻结去挡
    #   ki          1.6 -> 1.5   略软
    #   corr_limit  45 -> 45.5   基本没动
    #   lag_ff      0 -> 0.02    留一点点速度前馈：80mm/s 时只领先 1.6mm，
    #                            远小于抗饱和阈值（25 + 80×0.8 = 89mm），不会
    #                            触发"每拍把实测抄进指令"那个回归
    #   pitch_kp    0(=同 kp) -> 0.05   姿态那一路单独放软
    #   pitch_ki    3.2 -> 2.6
    #   pitch_corr_limit_deg 8.6 -> 1.0 姿态修正量最多 1°。这一条是**限制器**：
    #                            真需要超过 1° 的补偿时会补不满，届时看采样里的
    #                            sigma_err_deg 是不是长期贴着 1° 的边
    #   corr_freeze_frac 0.85 -> 0.90   再晚一点才冻结
    #   collide_ticks 2 -> 3, collide_backoff 3.0 -> 2.5
    #   dwell_s     0.5 -> 1.0, max_travel 300 -> 310, probe_margin 0.98 -> 0.99
    #   droop_learn True -> False, droop_fit linear -> table
    #
    # **下垂前馈这一档实际上是空转的**，除非先载入一条曲线：droop_learn 关掉
    # 之后没人往表里写，表是空的，`_droop_ready` 就一直是 False，droop_ff 勾着
    # 也不起作用（GUI 上没有载入曲线的按钮，所以界面跑就是这个状态）。
    # 想真用起来：reach_method 里给 droop_file（例如 data/droop_v4_50mms.json），
    # 或者把 droop_learn 打开让它自己学。曲线是按速度学的，50mm/s 学的那条
    # 直接拿到 80mm/s 用不对口径 —— 要用就重学一条。
    "v5": {
        "_desc": "现场手调档：算法同 V4，数值是在这台真机上调出来的一套（80mm/s、"
                 "反馈不做低通、姿态修正限幅 1°、过 90% 行程冻结修正）。"
                 "reach_method.py 默认用它",
        "profile": "ruckig", "rate_hz": 25.0, "fb_divisor": 2,
        "max_vel": 80.0, "max_acc": 100.0, "max_jerk": 400.0,
        "max_travel": 310.0,
        "lock_axes": True, "lock_pitch": True,
        "drive_closed_loop": False, "anti_windup": True,
        "kp": 0.25, "ki": 1.5, "deadband_mm": 1.2, "corr_limit": 45.5,
        "ema_alpha": 1.0,
        "lag_ff": 0.02, "lag_ff_auto": False,
        "pitch_deadband_deg": 0.18, "pitch_kp": 0.05, "pitch_ki": 2.6,
        "pitch_corr_limit_deg": 1.0,
        "pi_on_fresh": False, "corr_slew": 0.0, "corr_freeze_frac": 0.90,
        "leadin_mm": 25.0, "leadin_vel": 15.0, "leadin_settle_s": 3.0,
        "probe_first": False, "probe_vel": 60.0, "probe_margin": 0.99,
        "droop_ff": True, "droop_learn": False,
        "droop_src": "cmd", "droop_fit": "table",
        "use_load_limit": True, "load_limit": 300, "collide_ticks": 3,
        "collide_backoff_mm": 2.5, "collide_hold_s": 0.4, "retrace_vel": 30.0,
        "use_z_guard": True, "z_tol": 2.0, "z_hard": 15.0,
        "settle_s": 3.0, "dwell_s": 1.0, "cycles": 1,
    },
    # ---------------------------------------------------------------- v6
    # 挂了工具（长杆 / 玻璃管）之后的档。算法和数值都跟 V5 一样，只改两处，
    # 都是"末端姿态"这一路的：
    #
    #   pitch_corr_limit_deg 1.0 -> 4.0
    #       V5 的 1.0° 是**空载**手调出来的。姿态修正要补的是重力把手臂压下去
    #       的那一份，力臂随行程变长、还要再乘上工具的重量 —— 实测空载
    #       30mm/s、行程 200mm 就已经要 0.5~0.9°（data/run_joint_only.csv），
    #       挂 120mm 短杆的两趟要 0.5~0.77°（run_tube_*.csv）。
    #       80mm/s、210mm、再挂一根玻璃管，1.0° 必然补不满：补不满的部分
    #       原样留在末端姿态上，就是"走到最远点杆子翘一点"。
    #       放到 4° 是留余量，不是让它真去用 4° —— 采样里的 pitch_sat 会告诉你
    #       实际贴没贴边。
    #
    #   freeze_pitch 保持 False（ReachConfig 的新默认）
    #       corr_freeze_frac=0.90 只冻高度那一路。姿态在行程末端误差最大，
    #       冻掉它等于把残差挂到停留结束。
    #
    # 其余（速度、闭环、下垂、碰撞、整定）和 V5 逐字段一致。
    "v6": {
        "_desc": "长杆/玻璃管档：V5 的数值 + 姿态那一路两处 —— 修正限幅 1°→4°"
                 "（治上翘：1° 挂管补不满），死区 0.18°→0.30°（治抖：限幅放开后"
                 "这条环不再饱和，量化噪声会顺着它进指令，死区是唯一有效的静音"
                 "旋钮）。抖动优先于上翘。要把残差也压掉就标一次俯仰前馈",
        "profile": "ruckig", "rate_hz": 25.0, "fb_divisor": 2,
        "max_vel": 80.0, "max_acc": 100.0, "max_jerk": 400.0,
        "max_travel": 310.0,
        "lock_axes": True, "lock_pitch": True,
        "drive_closed_loop": False, "anti_windup": True,
        "kp": 0.25, "ki": 1.5, "deadband_mm": 1.2, "corr_limit": 45.5,
        "ema_alpha": 1.0,
        "lag_ff": 0.02, "lag_ff_auto": False,
        # 姿态这一路和 V5 的区别，只有两处，都是量出来的：
        #
        #   pitch_corr_limit_deg 1.0 -> 4.0    治"上翘"。1° 是空载调的，挂玻璃管
        #                                      补不满，补不满的部分就成了末端残差。
        #   pitch_deadband_deg   0.18 -> 0.30  治"抖"。限幅一放开，这条环就从
        #                                      "常年饱和（输出被钉死，噪声传不过去）"
        #                                      变成"真在跟"，量化噪声顺着环进指令。
        #                                      死区是这里唯一有效的静音旋钮：
        #                                      仿真里指令抖动 41.8 -> 17.4 µm(RMS,
        #                                      杆尖折算)，代价是姿态 |Δ|max 从
        #                                      0.439° 涨到 0.527°（真机 tune 实测）。
        #                                      用户明确"抖动优先于上翘"，所以取 0.30。
        #
        # 试过、实测更差、别再走一遍的三条（字段留着，默认关）：
        #   pitch_ema=0.2      给环加低通 = 加滞后，欠阻尼，指令抖动 41.8 -> 87 µm
        #   pitch_slew_deg     每拍限幅同样是加滞后，还会过冲（-2.2° vs 需要 -1.5°）
        #   降 pitch_ki / 去掉 pitch_kp
        #                      更抖：增益低了收不进死区，积分就一直在走
        #                      （ki 2.6 -> 1.2 时 30 -> 91 µm；kp 归零 30 -> 47 µm）
        #
        # 想把残差也压掉又不牺牲安静：标一次 `pitch_ff_deg_per_100mm`（见它的注释），
        # 把随行程增长的那一份开环补掉，闭环只修残差 —— 那才是治斜坡扰动的正解。
        "pitch_deadband_deg": 0.30, "pitch_kp": 0.05, "pitch_ki": 2.6,
        "pitch_corr_limit_deg": 4.0,
        "pi_on_fresh": False, "corr_slew": 0.0, "corr_freeze_frac": 0.90,
        "leadin_mm": 25.0, "leadin_vel": 15.0, "leadin_settle_s": 3.0,
        "probe_first": False, "probe_vel": 60.0, "probe_margin": 0.99,
        "droop_ff": True, "droop_learn": False,
        "droop_src": "cmd", "droop_fit": "table",
        "use_load_limit": True, "load_limit": 300, "collide_ticks": 3,
        "collide_backoff_mm": 2.5, "collide_hold_s": 0.4, "retrace_vel": 30.0,
        "use_z_guard": True, "z_tol": 2.0, "z_hard": 15.0,
        "dwell_s": 1.0, "settle_s": 3.0, "cycles": 1,
    },
}


def apply_preset(cfg, name):
    """把预设写进已有的 ReachConfig（不覆盖速度/行程这类由用户决定的项）。"""
    valid = {f.name for f in fields(ReachConfig)}
    for k, v in PRESETS[name].items():
        if k.startswith("_"):
            continue
        if k not in valid:
            raise KeyError(f"预设 {name} 里的 {k!r} 不是 ReachConfig 的字段")
        setattr(cfg, k, v)
    return cfg


@dataclass
class HomePose:
    x: float
    y: float
    z: float
    t: float                        # 下发给 T:1041 的末端俯仰
    r: float
    g: float
    tit: float = 0.0                # 反馈里的 tit（末端绝对倾角）
    t_field: float = 0.0            # 反馈里的 t（腕关节角）
    joints: dict = field(default_factory=dict)   # 弧度

    @property
    def radius(self):
        return math.hypot(self.x, self.y)

    @property
    def theta(self):
        return math.atan2(self.y, self.x)

    @classmethod
    def from_feedback(cls, fb, pitch_source="tit"):
        """`pitch_source` 已废弃（关节模式不看这个字段），留着只为兼容旧调用。"""
        tit = float(fb.get("tit", 0.0))
        t_field = float(fb.get("t", 0.0))
        return cls(x=float(fb["x"]), y=float(fb["y"]), z=float(fb["z"]),
                   t=tit, r=float(fb.get("r", 0.0)), g=float(fb.get("g", 3.14)),
                   tit=tit, t_field=t_field,
                   joints={k: float(fb.get(v, 0.0)) for k, v in FB_KEY.items()})

    def describe(self):
        d = 180.0 / math.pi
        js = "  ".join(f"{k[:2]}:{self.joints.get(k, 0.0) * d:.1f}°" for k in GUARD_JOINTS)
        gap = abs(self.tit - self.t_field) * d
        warn = "   ← 两者差得多，注意俯仰字段选择" if gap > 10 else ""
        return (f"xyz=({self.x:.1f}, {self.y:.1f}, {self.z:.1f}) mm\n"
                f"    末端倾角 tit={self.tit * d:.2f}°   腕关节 t={self.t_field * d:.2f}°{warn}\n"
                f"    {js}")


def limit_band(lo, hi, frac):
    """把 [lo,hi] 按中心缩到 frac 比例，返回可用区间。"""
    mid, half = (lo + hi) / 2.0, (hi - lo) / 2.0
    return mid - half * frac, mid + half * frac


class HorizontalReach:
    """在后台线程里跑水平前伸。所有回调都从该线程调用，GUI 侧请自行转到主线程。"""

    def __init__(self, arm, home, cfg, joint_limits, on_event=None, on_sample=None,
                 on_phase=None, model=None, dwell_gate=None):
        self.arm = arm
        self.home = home
        self.cfg = cfg
        self.joint_limits = joint_limits          # {"base": (lo, hi), ...} 弧度
        # 关节空间直驱是唯一的模式，必须有连杆模型才能自己算逆解。
        self.model = model
        if model is None:
            raise ValueError("HorizontalReach 需要 kinematics.LinkModel（关节空间直驱）")
        if True:
            j = home.joints
            self.q_base0 = j["base"]
            # 姿态 = 三轴之和。全程锁住它就是"朝向不变"。
            self.sigma0 = j["shoulder"] + j["elbow"] + j["wrist"]
            # 规划参考点取腕心：只依赖 L1/L2 和肩肘两个角，
            # 不碰 L3、不碰工具、更不碰固件的 xyz。姿态恒定时末端整体平移，
            # 所以拿哪个点规划都一样，腕心最干净。
            self.rw0, self.zw0 = model.wrist_center(j["shoulder"], j["elbow"])
            self.z_ref, self.pitch_ref = self.zw0, self.sigma0
        self.on_event = on_event or (lambda msg, level="info": None)
        self.on_sample = on_sample or (lambda s: None)
        self.on_phase = on_phase or (lambda p: None)
        # 停留时长的外部判据（温度耦合就是靠它）。签名：
        #     dwell_gate(已停留秒数) -> (停够了没有, 一行状态文字)
        # 给了它就由它说了算，`cfg.dwell_s` 不再决定何时结束停留。
        # 停留期间闭环照常跑（末端仍然钉在最远点、姿态和高度照压），
        # 变的只是"什么时候算停够了"。
        self.dwell_gate = dwell_gate

        self._abort = threading.Event()
        self._stop_req = threading.Event()
        self._thread = None
        self.phase = PHASE_READY
        self.stop_reason = ""
        self.reached = 0.0            # 实测前伸了多少 mm（以这个为准）
        self.reached_cmd = 0.0        # 指令位置走了多少 mm
        self.samples = []
        self.pass_no = 1              # 两阶段模式下：1=探测，2=正式
        self.cycle = 1                # 连续往复的第几个循环
        self.probe_limit = 0.0        # 探测阶段"第一次压不住"的位置 mm
        self.probe_safe = 0.0         # 探测阶段直线度还在公差内的最远位置 mm
        self.worst_dz = 0.0           # 正式前伸段的最大偏离（直线度）
        self.main_start = 0.0         # 正式前伸段从哪个行程开始
        self._pending_target = 0.0    # 整定结束后要去的正式终点
        self._pending_vel = 0.0
        self.fb_rate = 0.0            # 实测到的反馈帧率
        self.final_rate = cfg.rate_hz  # 自适应之后的控制频率
        self._droop_bins = {}         # {行程分箱: 需要的 z 补偿 mm}
        self._droop_ready = False     # 曲线是否已经可用于前馈
        self._last_joints = None      # 关节模式：上一拍发出去的关节角
        self._corr_hold = {}          # 上一拍实际用的修正量（斜率限幅/冻结要用）
        self.corr_frozen = False      # 是否已经进入"靠近极限、不再微调"的区间
        # 姿态修正贴着限幅的拍数 / 前伸段总拍数。贴得多 = pitch_corr_limit_deg
        # 给小了，末端姿态会有补不满的残差（挂长杆时尤其明显）。
        self.pitch_sat_ticks = 0
        self.pitch_ticks = 0
        self._corr_t_at_far = 0.0     # 到最远点那一刻的姿态补偿（用来算前馈建议值）
        # corr_slew 的单位是"末端 mm/拍"。z/y 本来就是 mm，θ 和俯仰是弧度，
        # 要按 1/半径 折算成同一个物理量，否则同一个数字对不同轴意义完全不同。
        self._slew_scale = {}
        # 来路面包屑：[(行程, corr_z, corr_th, corr_t)]，按行程单调递增。
        # 撞上之后就照着它倒着走回去 —— 这条路刚刚走过，是已知没有障碍的。
        self._trail = []
        self.collision = None         # 撞上了就是一个描述 dict

    # ------------------------------------------------------------ 对外接口

    def start(self):
        if self.is_running():
            return False
        self._abort.clear()
        self._stop_req.clear()
        self.samples = []
        self.stop_reason = ""
        self.reached = self.reached_cmd = 0.0
        self.pass_no = 1
        self.cycle = 1
        self.probe_limit = self.probe_safe = 0.0
        self.worst_dz = self.main_start = 0.0
        self._corr_hold = {}
        self.corr_frozen = False
        self.pitch_sat_ticks = self.pitch_ticks = 0
        self._corr_t_at_far = 0.0
        self._last_joints = None
        self._trail = []
        self.collision = None
        # 下垂曲线跨次运行保留：连续往复时越跑越准，重新 start() 不该丢掉
        self._thread = threading.Thread(target=self._run, name="reach", daemon=True)
        self._thread.start()
        return True

    def request_stop(self):
        """正常停止：平滑刹停 -> 停留 -> 返回。"""
        self._stop_req.set()

    def abort(self):
        """急停：立刻停止下发轨迹，发 T:123 停止并原地保持。"""
        self._abort.set()

    def is_running(self):
        return self._thread is not None and self._thread.is_alive()

    def join(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)

    # ------------------------------------------------------------ 内部实现

    def _set_phase(self, p):
        self.phase = p
        self.on_phase(p)

    def _emergency(self):
        """急停动作：停掉连续运动，并把末端钉在当前测量位置。"""
        try:
            for m in (0, 1):
                for axis in range(1, 7):
                    self.arm.send({"T": 123, "m": m, "axis": axis, "cmd": 0, "spd": 0})
            fb = self.arm.latest(1051)
            if fb:
                # 关节模式：用实测关节角原地钉住。走 T:102 而不是 T:1041 ——
                # 后者要过固件逆解，急停这种时刻不该再引入一次逆解的不确定性。
                self.arm.send({
                    "T": 102,
                    "base": round(float(fb.get(FB_KEY["base"], 0.0)), 5),
                    "shoulder": round(float(fb.get(FB_KEY["shoulder"], 0.0)), 5),
                    "elbow": round(float(fb.get(FB_KEY["elbow"], 0.0)), 5),
                    "wrist": round(float(fb.get(FB_KEY["wrist"], 0.0)), 5),
                    "roll": round(float(fb.get("r", self.home.r)), 4),
                    "hand": round(float(fb.get("g", self.home.g)), 4),
                    "spd": 0, "acc": 0})
            elif fb:
                self.arm.send({"T": 1041, "x": round(float(fb["x"]), 2),
                               "y": round(float(fb["y"]), 2), "z": round(float(fb["z"]), 2),
                               "t": round(float(fb.get("t", self.home.t)), 4),
                               "r": round(float(fb.get("r", self.home.r)), 4),
                               "g": round(float(fb.get("g", self.home.g)), 4)})
        except Exception as exc:
            self.on_event(f"急停指令发送失败: {exc}", "error")

    def _send_pose(self, s_out, corr, with_feedback=False):
        """关节空间直驱：自己算逆解，发 T:102。

        约束就两条 —— base 恒定、`qs+qe+qw` 恒定；剩下一个自由度用来把腕心
        沿水平线推出去。闭环的两路修正分别加在"腕心高度"和"姿态"上。

        逆解够不着时**保持上一拍的关节角**，不外推：够不着说明已经到极限了，
        这时候硬算会把角度甩到别处去。
        """
        h = self.home
        rw = self.rw0 + s_out
        zw = self.zw0 + corr.get("z", 0.0)
        sigma = self.sigma0 + corr.get("t", 0.0)
        sol = self.model.joints_for_reach(rw, zw, sigma)
        if sol is None:
            sol = self._last_joints
            if sol is None:
                j = h.joints
                sol = (j["shoulder"], j["elbow"], j["wrist"])
        # 硬钳位：直接发关节角，逆解万一出问题就是不可预期的运动，必须兜底。
        # 钳到**全量程**而不是 joint_limit_frac 那个可用区间 —— 后者是"该停了"
        # 的判据，由 _check_limits 平滑刹停处理；这里只拦真正越界的值。
        qs, qe, qw = (clamp(v, *self.joint_limits[n])
                      for v, n in zip(sol, ("shoulder", "elbow", "wrist")))
        self._last_joints = (qs, qe, qw)
        move = {"T": 102, "base": round(self.q_base0, 5),
                "shoulder": round(qs, 5), "elbow": round(qe, 5),
                "wrist": round(qw, 5),
                "roll": round(h.r, 4), "hand": round(h.g, 4),
                # spd=0 / acc=0 = 不让固件再插值。轨迹是 PC 端生成的，
                # 固件那一层再限速会和我们的轨迹打架。
                "spd": 0, "acc": 0}
        if with_feedback:
            self.arm.send_many([move, {"T": 105}])
        else:
            self.arm.send(move)
        # 返回值沿用笛卡尔那套的形状，方便采样记录复用
        return rw, 0.0, zw, sigma

    def _preflight_joint(self):
        """关节模式的空指令自检：把当前关节角原样发回去，关节不该动。

        比笛卡尔那套简单也直接得多 —— 那边要猜"俯仰字段选对没有"，
        这边根本没有字段歧义，`T:102` 就是关节角本身。这里查的是别的：
        下发通道通不通、有没有哪个关节被固件改写。
        """
        fb0 = self.arm.latest(1051)
        if fb0 is None:
            return False, "拿不到反馈，无法自检"
        q0 = {n: float(fb0.get(FB_KEY[n], 0.0)) for n in GUARD_JOINTS}
        self._send_pose(0.0, {})
        for _ in range(8):
            if self._abort.is_set():
                return False, "已取消"
            self.arm.send({"T": 105})
            time.sleep(0.06)
        fb1 = self.arm.latest(1051)
        d = 180.0 / math.pi
        moved = {n: abs(float(fb1.get(FB_KEY[n], 0.0)) - q0[n]) * d
                 for n in GUARD_JOINTS}
        worst = max(moved, key=moved.get)
        if moved[worst] > self.cfg.preflight_tilt_tol:
            return False, (f"自检未通过：下发当前关节角后 {worst} 动了 "
                           f"{moved[worst]:.2f}°（阈值 "
                           f"{self.cfg.preflight_tilt_tol:.0f}°）。"
                           f"可能是机械臂还没停稳，也可能是关节被固件改写了。")
        self.on_event("自检通过：下发当前关节角后最大变化 "
                      f"{moved[worst]:.3f}°（{worst}）", "ok")
        return True, ""

    def _rebuild(self, prof, dt, vel):
        """按新的控制周期重建轨迹生成器，保留当前位置/速度/加速度。

        dt 是生成器的内部参数，直接改会让限速失真，必须重建。
        """
        p = make_profile(self.cfg.profile, dt, vel, self.cfg.max_acc, self.cfg.max_jerk)
        p.reset(prof.pos, prof.vel, prof.acc)
        return p

    def _begin_stroke(self, prof, dt, vel, main_target, s_now):
        """开始新的一趟：有整定段就先进整定段，没有就直接进正式前伸。

        返回 (新的轨迹生成器, 本阶段的目标行程)。
        """
        cfg = self.cfg
        if cfg.leadin_mm > 0:
            p = make_profile(cfg.profile, dt, cfg.leadin_vel, cfg.max_acc, cfg.max_jerk)
            p.reset(s_now)
            self._pending_target = main_target
            self._pending_vel = vel
            self._set_phase(PHASE_LEADIN)
            return p, cfg.leadin_mm
        p = make_profile(cfg.profile, dt, vel, cfg.max_acc, cfg.max_jerk)
        p.reset(s_now)
        self.main_start = s_now
        self._set_phase(PHASE_EXTEND)
        return p, main_target

    def _joint_state(self, fb):
        """关节模式下的全部测量量，**只从关节角来**，不碰固件的 xyz。

        返回 (前伸行程 s, 腕心高度 zw, 姿态 sigma)。
        """
        qs = float(fb.get(FB_KEY["shoulder"], 0.0))
        qe = float(fb.get(FB_KEY["elbow"], 0.0))
        qw = float(fb.get(FB_KEY["wrist"], 0.0))
        rw, zw = self.model.wrist_center(qs, qe)
        return rw - self.rw0, zw, qs + qe + qw

    def _measure_s(self, fb):
        return self._joint_state(fb)[0]

    @property
    def droop_table(self):
        """按行程排序的下垂曲线 [(mm, 需要的补偿 mm)]。学到什么样就是什么样。"""
        return [(b * self.cfg.droop_bin, v) for b, v in sorted(self._droop_bins.items())]

    def droop_applied(self):
        """真正用于前馈的曲线：按 `droop_fit` / `droop_smooth` 降阶之后的版本。

        学到的原始分箱是锯齿状的（5mm 一箱、lr=0.35 在线更新），直接当前馈用
        会把锯齿印到指令 z 上 —— 实测这是中段抖动的主要来源。这里在**应用侧**
        降阶：存盘仍然存原始曲线，所以学习过程不受影响，也不会自我强化。
        """
        cfg = self.cfg
        tbl = self.droop_table
        if not tbl:
            return tbl
        mode = cfg.droop_fit
        if mode in ("const", "linear"):
            pts = [(s, v) for s, v in tbl if s >= cfg.droop_fit_min_mm] or tbl
            if mode == "const" or len(pts) < 3:
                c = sum(v for _, v in pts) / len(pts)
                # 常数模型：两个端点就够表达一条水平线
                return [(tbl[0][0], c), (tbl[-1][0], c)]
            n = len(pts)
            sx = sum(s for s, _ in pts)
            sy = sum(v for _, v in pts)
            sxx = sum(s * s for s, _ in pts)
            sxy = sum(s * v for s, v in pts)
            den = n * sxx - sx * sx
            if abs(den) < 1e-9:
                c = sy / n
                return [(tbl[0][0], c), (tbl[-1][0], c)]
            k = (n * sxy - sx * sy) / den
            b = (sy - k * sx) / n
            s0, s1 = tbl[0][0], tbl[-1][0]
            return [(s0, b + k * s0), (s1, b + k * s1)]
        w = int(cfg.droop_smooth)
        if w > 1 and len(tbl) >= 3:
            vals = [v for _, v in tbl]
            half = w // 2
            sm = []
            for i in range(len(vals)):
                a, b = max(0, i - half), min(len(vals), i + half + 1)
                sm.append(sum(vals[a:b]) / (b - a))
            return [(s, v) for (s, _), v in zip(tbl, sm)]
        return tbl

    def save_droop(self, path):
        """把学到的下垂曲线存下来，下次可以直接载入，省掉第一趟的摸索。"""
        import json
        with open(path, "w", encoding="utf-8") as fp:
            # speed 必须存：下垂量跟速度有关，换个速度用同一条曲线会补偏。
            json.dump({"bin": self.cfg.droop_bin, "vel": self.cfg.max_vel,
                       "table": self.droop_table}, fp, ensure_ascii=False, indent=1)
        return len(self._droop_bins)

    def load_droop(self, path):
        import json
        with open(path, encoding="utf-8") as fp:
            d = json.load(fp)
        bin_ = float(d.get("bin", self.cfg.droop_bin))
        lim = self.cfg.corr_limit
        vel0 = d.get("vel")
        if vel0 and abs(vel0 - self.cfg.max_vel) > 0.2 * max(vel0, self.cfg.max_vel):
            self.on_event(
                f"这条下垂曲线是在 {vel0:.0f}mm/s 下学的，现在要跑 "
                f"{self.cfg.max_vel:.0f}mm/s。下垂量跟速度有关，直接套用会补偏，"
                f"建议删掉曲线文件重新学一遍。", "warn")
        raw = {int(round(s / bin_)): float(v) for s, v in d["table"]}
        # 载入的曲线要过一遍安全检查：一条被污染的曲线会被当成前馈直接下发，
        # 末端可能被顶起几十毫米。超限的值裁掉并告警，而不是照单全收。
        bad = [b for b, v in raw.items() if abs(v) > lim]
        if bad:
            self.on_event(f"下垂曲线里有 {len(bad)} 个点超过修正限幅 {lim:.0f}mm，已裁剪。"
                          f"最大值 {max(abs(raw[b]) for b in bad):.1f}mm", "warn")
        self._droop_bins = {b: clamp(v, -lim, lim) for b, v in raw.items()}
        self.cfg.droop_bin = bin_
        self._droop_ready = bool(self._droop_bins)
        return len(self._droop_bins)

    @staticmethod
    def _interp(table, s):
        """在 (行程, 值) 表上线性插值，超出范围就取端点。"""
        if not table:
            return 0.0
        if s <= table[0][0]:
            return table[0][1]
        if s >= table[-1][0]:
            return table[-1][1]
        lo, hi = 0, len(table) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if table[mid][0] <= s:
                lo = mid
            else:
                hi = mid
        s0, v0 = table[lo]
        s1, v1 = table[hi]
        if s1 == s0:
            return v0
        return v0 + (v1 - v0) * (s - s0) / (s1 - s0)

    # ------------------------------------------------------------ 碰撞检测

    @property
    def trail(self):
        """来路：[(行程 mm, corr_z, corr_th, corr_t)]，按行程单调。"""
        return list(self._trail)

    def _trail_add(self, s, corr):
        """记一个面包屑。只在行程**前进**时记，所以这张表天然单调。

        为什么按行程分箱而不是按时间记：退回的时候我们要的是"走到这个位置时
        该给多少修正"，而不是"第几拍该给多少"。按行程索引就能用任意速度退回，
        路径还是同一条。
        """
        if self._trail and s <= self._trail[-1][0] + self.cfg.trail_bin:
            return
        self._trail.append((float(s), corr.get("z", 0.0),
                            corr.get("th", 0.0), corr.get("t", 0.0)))

    def _trail_at(self, s):
        """在来路上按行程插值出当时用的修正量。超出范围取端点。"""
        t = self._trail
        if not t:
            return {}
        if s <= t[0][0]:
            e = t[0]
        elif s >= t[-1][0]:
            e = t[-1]
        else:
            lo, hi = 0, len(t) - 1
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if t[mid][0] <= s:
                    lo = mid
                else:
                    hi = mid
            a, b = t[lo], t[hi]
            u = (s - a[0]) / (b[0] - a[0]) if b[0] != a[0] else 0.0
            e = (s,) + tuple(a[i] + (b[i] - a[i]) * u for i in (1, 2, 3))
        return {"z": e[1], "th": e[2], "t": e[3]}

    def _load_peak(self, fb):
        """返回 (最大负载的关节, 负载值)，只看在总线上的四个轴。

        跳过 torswitch=0 的关节：不在机的舵机负载字段是垃圾值，
        这台机器拆了 roll 和夹爪，不跳过就会一直误报。
        """
        worst, name = 0.0, ""
        for j in GUARD_JOINTS:
            if int(fb.get(TORQ_KEY[j], 1) or 0) == 0:
                continue
            v = fb.get(LOAD_KEY[j])
            if isinstance(v, (int, float)) and abs(v) > worst:
                worst, name = abs(float(v)), j
        return name, worst

    def _check_limits(self, fb, s_cmd, s_meas, sat_ticks, lead, rates=None, t_brake=0.0,
                      dz=0.0, dz_rate=0.0, z_trip=False):
        """返回停止原因，没到极限就返回 None。

        rates 是各关节的角速度（rad/s），t_brake 是当前速度下刹停需要的时间。
        有这两个就能预判"再走 t_brake 秒会不会冲出可用区间"，提前刹车。
        """
        cfg = self.cfg
        d = 180.0 / math.pi
        rates = rates or {}

        for name in GUARD_JOINTS:
            lo, hi = self.joint_limits[name]
            lo_b, hi_b = limit_band(lo, hi, cfg.joint_limit_frac)
            a = float(fb.get(FB_KEY[name], 0.0))
            if a <= lo_b or a >= hi_b:
                return (f"{name} 到达 {cfg.joint_limit_frac * 100:.0f}% 限位"
                        f"（{a * d:.1f}°，可用区间 {lo_b * d:.1f}°~{hi_b * d:.1f}°）")
            if cfg.lookahead_brake and t_brake > 0:
                pred = a + rates.get(name, 0.0) * t_brake * cfg.lookahead_scale
                if pred <= lo_b or pred >= hi_b:
                    return (f"{name} 预计 {t_brake:.2f}s 后冲出 "
                            f"{cfg.joint_limit_frac * 100:.0f}% 限位"
                            f"（当前 {a * d:.1f}°，预测 {pred * d:.1f}°，"
                            f"边界 {lo_b * d:.1f}°~{hi_b * d:.1f}°），提前刹车")

        # z 硬保护：按当前下垂速率预判刹停结束时会掉到哪里。
        # 判定条件由调用方（主循环）攒够连续拍数后才传 z_trip=True 进来。
        if cfg.use_z_guard and z_trip:
            dz_pred = dz + dz_rate * t_brake * cfg.lookahead_scale
            return (f"末端偏离直线 {dz:.1f}mm（预计 {dz_pred:.1f}mm），"
                    f"超过硬限 {cfg.z_hard:.0f}mm，已经压不住了")

        # 堵转判据：指令还在推，实测速度却掉到指令速度的 stall_frac 以下。
        # 用速度而不是位置差，是因为位置差里含有正比于速度的测量滞后。
        if sat_ticks >= cfg.track_err_ticks:
            return (f"末端不再前进（实测速度掉到指令的 {cfg.stall_frac * 100:.0f}% 以下，"
                    f"持续 {sat_ticks} 拍，超前 {lead:.1f}mm），逆解已经够不着了")

        # 负载超限**不在这里处理**。这个函数的返回值会走"平滑刹停"那条路，
        # 而刹停是继续往前走一段再停 —— 撞上东西的时候这正好是最不该做的事。
        # 碰撞有自己的通路：就地停 -> 沿原路退回，见主循环里的碰撞检测。
        # （这里原来还多返回了一个未定义的 err_ticks，真触发就是 NameError。）

        if True:
            # **没有任何笛卡尔判据**。
            # 侧向不用查 —— base 是直接下发的关节角，不经过逆解，没有歧义；
            # "偏离平面"也不用查 —— 高度由 z 硬保护那一路管，而且是从关节角
            # 算的腕心高度，不是固件的 xyz。
            # 剩下要查的只有两条关节空间的量：base 有没有被别的东西带跑，
            # 以及姿态（三轴之和）有没有守住。
            dqb = abs(float(fb.get(FB_KEY["base"], 0.0)) - self.q_base0) * d
            if dqb > cfg.base_tol_deg:
                return (f"base 关节偏离设定值 {dqb:.2f}°"
                        f"（超过 {cfg.base_tol_deg:.1f}°）")
            _, _, sig = self._joint_state(fb)
            dsig = abs(sig - self.sigma0) * d
            if dsig > cfg.sigma_tol_deg:
                return (f"姿态跑偏：三轴之和偏离设定值 {dsig:.2f}°"
                        f"（超过 {cfg.sigma_tol_deg:.1f}°），朝向已经守不住了")

        if s_cmd >= cfg.max_travel - 0.5 or s_meas >= cfg.max_travel:
            return f"走满设定的最大行程 {cfg.max_travel:.0f}mm"

        return None

    def _run(self):
        cfg = self.cfg
        dt = 1.0 / max(1.0, cfg.rate_hz)
        # 这一趟的终点（由起始姿态的几何极限算出来）和安全上限是两个量，
        # stroke_mm 没给就退回旧行为"一直走到上限为止"。
        main_travel = cfg.stroke_mm if cfg.stroke_mm > 0 else cfg.max_travel
        try:
            prof = make_profile(cfg.profile, dt, cfg.max_vel, cfg.max_acc, cfg.max_jerk)
        except Exception as exc:
            self.on_event(f"轨迹算法初始化失败: {exc}", "error")
            self._set_phase(PHASE_ABORT)
            return
        if cfg.probe_first:
            # 探测阶段先用低速跑，学到极限和下垂曲线之后再换回全速
            prof = make_profile(cfg.profile, dt, cfg.probe_vel,
                                cfg.max_acc, cfg.max_jerk)
        prof.reset(0.0)

        f_s = EMA(cfg.ema_alpha)
        f_z = EMA(cfg.ema_alpha)
        f_tit = EMA(cfg.ema_alpha)
        # 姿态闭环的**输入**单独滤一遍：判据和统计仍然用 pitch_meas（不加料），
        # 这样"安全判据看到的"和"闭环看到的"分得开。
        f_pitch_in = EMA(cfg.pitch_ema or cfg.ema_alpha)

        # 只在新反馈帧上更新时，两次更新之间隔了 fb_divisor 拍，ki 的"每秒"
        # 含义要按真实间隔算，否则积分速度会差这个倍数。
        dt_pi = dt * cfg.fb_divisor if cfg.pi_on_fresh else dt
        pi_z = PI(cfg.kp, cfg.ki, dt_pi, cfg.corr_limit, cfg.deadband_mm)
        pi_s = PI(cfg.kp, cfg.ki, dt, cfg.corr_limit, cfg.deadband_mm)
        # 俯仰的误差和输出都是弧度。死区/限幅/增益都可单独设（0 = 跟 z 那路相同）。
        pitch_limit = math.radians(cfg.pitch_corr_limit_deg)
        pi_pitch = PI(cfg.pitch_kp or cfg.kp, cfg.pitch_ki or cfg.ki, dt_pi,
                      pitch_limit, math.radians(cfg.pitch_deadband_deg))

        if cfg.preflight:
            ok, msg = self._preflight_joint()
            if not ok:
                self.on_event(msg, "error")
                self.stop_reason = msg
                self._set_phase(PHASE_ABORT)
                return

        if cfg.probe_first:
            self.on_event(f"【第1趟·探测】低速 {cfg.probe_vel:.0f}mm/s 找可用极限，"
                          f"同时记录下垂曲线", "info")
        else:
            self.on_event(f"开始前伸（关节空间直驱）："
                          f"算法={cfg.profile}  {cfg.max_vel:.0f}mm/s  "
                          f"{cfg.rate_hz:.0f}Hz  终点 {main_travel:.1f}mm"
                          f"（安全上限 {cfg.max_travel:.0f}mm）", "info")
        if cfg.leadin_mm > 0:
            self.on_event(f"起步整定：慢速走 {cfg.leadin_mm:.0f}mm 释放静摩擦，"
                          f"等末端回到 ±{cfg.z_tol:.1f}mm 再开始正式前伸", "info")
        prof, target_s = self._begin_stroke(
            prof, dt, cfg.probe_vel if cfg.probe_first else cfg.max_vel,
            main_travel, 0.0)

        sat_ticks = 0
        dwell_until = 0.0
        dwell_t0 = 0.0
        dwell_note = ""
        dwell_done = False
        last_dwell_sample = 0.0
        t_start = time.time()
        tick = 0
        # 关节角速度估计（差分 + EMA，反馈有噪声，不滤会误触发预测刹车）
        f_rate = {n: EMA(0.3) for n in GUARD_JOINTS}
        f_vmeas = EMA(0.25)
        f_vcmd = EMA(0.25)          # 与 f_vmeas 同参数，保证两者滞后一致
        prev_ang = None
        prev_t = None
        prev_s = None
        prev_s_t = 0.0
        prev_fb = None
        v_meas = 0.0
        rate_now = cfg.rate_hz
        fresh_count = 0
        last_fresh_t = time.perf_counter()
        prev_s_out = None
        tau_est = cfg.lag_ff
        f_tau = EMA(0.10, init=cfg.lag_ff or None)   # τ 变化慢，滤重一点
        settle_until = 0.0
        prev_dz = prev_dz_t = None
        dz_rate = 0.0
        f_dzrate = EMA(0.12)          # 下垂速率变化慢，滤重一点压掉微分噪声
        z_ticks = 0
        extend_t0 = time.perf_counter()
        motion = 0.0                 # 运动强度 0~1，用来给下垂前馈渐入渐出
        z_ff = 0.0                   # 下垂前馈量；非更新拍沿用上一拍的值
        leadin_until = 0.0
        main_vel = cfg.max_vel
        load_ticks = 0               # 负载连续超阈值的新反馈帧数
        resync_ticks = 0             # 抗饱和触发了多少拍（正常应该接近 0）
        collide_until = 0.0          # 碰撞后原地保持到什么时候
        retrace_t0 = 0.0             # 开始沿原路退回的时刻
        retrace_settle = 0.0         # 退回指令到位后再等手臂跟上的截止时刻

        next_tick = time.perf_counter()
        while not self._abort.is_set():
            tick += 1
            fb_due = tick % max(1, cfg.fb_divisor) == 0

            fb = self.arm.latest(1051)
            if fb is None:
                try:
                    self.arm.send({"T": 105})
                except Exception as exc:
                    self.on_event(f"串口发送失败: {exc}", "error")
                    break
                time.sleep(dt)
                next_tick = time.perf_counter()
                continue

            # 全部从关节角算：行程 = 腕心半径的变化，高度 = 腕心高度，
                # 姿态 = 三轴之和。固件报的 x/y/z 一个都不用。
            s_meas_raw, zw_raw, sigma_raw = self._joint_state(fb)
            s_meas = f_s.update(s_meas_raw)
            z_meas = f_z.update(zw_raw)
            pitch_meas = f_tit.update(sigma_raw)
            z_ref, pitch_ref = self.z_ref, self.pitch_ref

            # ---- 关节角速度估计 ----
            now = time.perf_counter()
            ang = {n: float(fb.get(FB_KEY[n], 0.0)) for n in GUARD_JOINTS}
            rates = {}
            if prev_ang is not None and prev_t is not None and now > prev_t:
                span = now - prev_t
                for n in GUARD_JOINTS:
                    rates[n] = f_rate[n].update((ang[n] - prev_ang[n]) / span)
            else:
                for n in GUARD_JOINTS:
                    rates[n] = 0.0
            prev_ang, prev_t = ang, now
            # 当前速度下平滑刹停要多久
            t_brake = abs(prof.vel) / cfg.max_acc if cfg.max_acc > 0 else 0.0
            if cfg.max_jerk:
                t_brake += cfg.max_acc / cfg.max_jerk

            # ---- 高度下垂及其变化率 ----
            dz = z_meas - z_ref
            if prev_dz is not None and prev_dz_t is not None and now > prev_dz_t:
                dz_rate = f_dzrate.update((dz - prev_dz) / (now - prev_dz_t))
            prev_dz, prev_dz_t = dz, now

            # z 塌陷判定：过了起步瞬态、走出了最小行程，才开始数连续超限拍数。
            # 预测项要限幅：z 反馈有噪声，微分出来偶尔会有上百 mm/s 的假尖峰，
            # 不限的话预测值能到几十毫米，光凭预测就把运动掐了。
            # 所以纯预测不能单独触发，必须实际下垂也已经过半。
            dz_pred = dz + clamp(dz_rate * t_brake * cfg.lookahead_scale,
                                 -2 * cfg.z_hard, 2 * cfg.z_hard)
            z_armed = (self.phase == PHASE_EXTEND
                       and now - extend_t0 > cfg.z_guard_grace_s
                       and s_meas > cfg.z_guard_min_s)
            z_hit = (abs(dz) > cfg.z_hard
                     or (abs(dz) > 0.5 * cfg.z_hard and abs(dz_pred) > cfg.z_hard))
            if z_armed and z_hit:
                z_ticks += 1
            else:
                z_ticks = 0
            z_trip = z_ticks >= cfg.z_guard_ticks
            # 探测阶段记下"直线度还在公差内"的最远点，这就是可用行程。
            if (self.pass_no == 1 and self.phase == PHASE_EXTEND
                    and abs(dz) <= cfg.z_tol):
                self.probe_safe = max(self.probe_safe, s_meas)
            if self.phase == PHASE_EXTEND:
                self.worst_dz = max(self.worst_dz, abs(dz))

            # ---- 堵转检测 ----
            lead = prof.pos - s_meas
            # 反馈帧比控制周期慢，同一帧会被连续几拍读到。拿重复帧算速度会
            # 得到 0 或者除以极小时间差得到几千 mm/s，两者都会毒化堵转判据。
            # latest() 在新帧到来前返回同一个 dict 对象，用对象身份判新旧最省事。
            fresh = fb is not prev_fb
            prev_fb = fb
            if fresh:
                fresh_count += 1
                last_fresh_t = now
                if prev_s is not None and now - prev_s_t > 0.25 * dt:
                    v_meas = f_vmeas.update((s_meas - prev_s) / (now - prev_s_t))
                prev_s, prev_s_t = s_meas, now
            elif now - last_fresh_t > cfg.stale_warn_s and rate_now > cfg.rate_floor:
                # 反馈迟迟不来 = 固件在积压。主动降速，别把队列越堆越深。
                # （拆过舵机的话固件每条指令都要等总线超时，吞吐会明显下降。）
                rate_now = max(cfg.rate_floor, rate_now * 0.6)
                dt = 1.0 / rate_now
                prof = self._rebuild(prof, dt, prof.max_vel)
                last_fresh_t = now
                self.on_event(f"反馈超过 {cfg.stale_warn_s:.1f}s 没更新，固件跟不上，"
                              f"控制频率降到 {rate_now:.1f}Hz", "warn")
            v_cmd_now = abs(prof.vel)
            # 指令速度过同一个滤波器（匹配滤波），这样两者滞后相同，可以直接比。
            v_cmd_f = abs(f_vcmd.update(prof.vel))
            moving = v_cmd_now > max(2.0, 0.10 * cfg.max_vel)
            # 只在匀速段判定：加减速阶段实测速度必然落后于指令，会误判成堵转。
            cruising = moving and abs(prof.acc) < 0.20 * cfg.max_acc
            stalled = cruising and abs(v_meas) < cfg.stall_frac * v_cmd_f
            if not cfg.anti_windup:
                stalled = stalled or (moving and lead > cfg.track_err_limit)
            if self.phase == PHASE_EXTEND and stalled:
                sat_ticks += 1
            else:
                sat_ticks = 0

            # ---- 碰撞检测 ----
            # 判据：任一在机关节的负载连续 collide_ticks 个**新反馈帧**超过阈值。
            # 只数新帧：反馈比控制慢，重复帧会让 2 帧的去抖变成 1 帧，等于没去抖。
            load_name, load_now = self._load_peak(fb)
            if cfg.use_load_limit and fresh:
                if load_now > cfg.load_limit:
                    load_ticks += 1
                else:
                    load_ticks = 0
            hit = (cfg.use_load_limit and load_ticks >= cfg.collide_ticks
                   and self.phase in (PHASE_LEADIN, PHASE_EXTEND, PHASE_BRAKE))
            # 回程 / 停留时撞上就只能就地停住：这时候"沿原路退回"的方向
            # 就是刚才撞过来的方向，退回去等于再撞一次。
            if (cfg.use_load_limit and load_ticks >= cfg.collide_ticks
                    and self.phase in (PHASE_DWELL, PHASE_RETURN, PHASE_SETTLE)):
                self.collision = {
                    "joint": load_name, "load": load_now, "limit": cfg.load_limit,
                    "phase": self.phase, "s_meas": s_meas, "s_cmd": prof.pos,
                    "s_hold": s_meas, "t": time.time() - t_start,
                }
                self.stop_reason = (f"碰撞（{self.phase}阶段）：{load_name} 负载 "
                                    f"{load_now:.0f} 超过阈值 {cfg.load_limit}，"
                                    f"在行程 {s_meas:.1f}mm 处")
                self.on_event(self.stop_reason, "error")
                self.on_event("回程途中碰撞，沿原路退回会再撞一次，"
                              "只做就地停住并保持扭矩", "warn")
                self._abort.set()
                break
            if hit:
                # 立刻钉在**实测**位置往回一点。不能用 prof.stop_target()：
                # 那是"再往前走一段再停"，而且指令本来就领先实测 v·τ≈16mm
                # （v4 关掉了速度前馈），照指令停等于再往障碍物里怼 16mm。
                s_hold = max(0.0, s_meas - cfg.collide_backoff_mm)
                # 撞上也算"走到了这里"，调用方要能知道走了多远
                self.reached, self.reached_cmd = s_meas, prof.pos
                self.collision = {
                    "joint": load_name, "load": load_now,
                    "limit": cfg.load_limit, "phase": self.phase,
                    "s_meas": s_meas, "s_cmd": prof.pos, "s_hold": s_hold,
                    "t": time.time() - t_start,
                }
                self.stop_reason = (f"碰撞：{load_name} 负载 {load_now:.0f} 超过阈值 "
                                    f"{cfg.load_limit}（连续 {load_ticks} 帧），"
                                    f"在行程 {s_meas:.1f}mm 处")
                self.on_event(self.stop_reason, "error")
                self.on_event(f"就地停住（{prof.pos:.1f} -> {s_hold:.1f}mm，"
                              f"回退 {cfg.collide_backoff_mm:.1f}mm），"
                              f"保持 {cfg.collide_hold_s:.1f}s 后沿原路退回", "warn")
                prof = make_profile(cfg.profile, dt, cfg.retrace_vel,
                                    cfg.max_acc, cfg.max_jerk)
                prof.reset(s_hold)
                target_s = s_hold
                collide_until = time.time() + cfg.collide_hold_s
                retrace_t0 = 0.0
                load_ticks = 0
                self._set_phase(PHASE_COLLIDE)

            # ---- 状态机 ----
            if self.phase == PHASE_COLLIDE:
                # 原地保持，等运动停下来、负载回落，再开始退
                target_s = prof.pos
                if time.time() >= collide_until:
                    n_trail = len(self._trail)
                    self.on_event(f"开始沿原路退回起点：来路 {n_trail} 个记录点，"
                                  f"{cfg.retrace_vel:.0f}mm/s（开环重放来路的修正量，"
                                  f"闭环不参与）", "info")
                    target_s = 0.0
                    retrace_t0 = time.perf_counter()
                    self._set_phase(PHASE_RETRACE)

            elif self.phase == PHASE_RETRACE:
                target_s = 0.0
                # 退的过程中负载还压不下来 = 真卡住了，别硬拽
                if (cfg.use_load_limit and load_now > cfg.load_limit
                        and retrace_t0 and
                        time.perf_counter() - retrace_t0 > cfg.collide_stuck_s):
                    self.on_event(
                        f"已经退了 {cfg.collide_stuck_s:.1f}s，{load_name} 负载仍有 "
                        f"{load_now:.0f}（阈值 {cfg.load_limit}），判定卡住，"
                        f"停止并原地保持扭矩", "error")
                    self.stop_reason += "；退回时仍然卡住"
                    self._abort.set()
                    break
                if prof.at_rest(0.0, pos_tol=0.8, vel_tol=1.5):
                    # 指令到 0 不等于手臂到 0：舵机滞后 τ≈0.31s，30mm/s 下还差
                    # 约 9mm。跟正常回程一样要多保持一会，等它真的走回来，
                    # 不然停下来时手臂还悬在外面十毫米。
                    if retrace_settle == 0.0:
                        retrace_settle = time.time() + max(1.0, cfg.settle_s)
                    home_ok = abs(s_meas) < 2.0
                    if home_ok or time.time() >= retrace_settle:
                        self.on_event(f"已退回起点：实测行程 {s_meas:.2f}mm，"
                                      f"z 偏差 {dz:+.2f}mm"
                                      + ("" if home_ok else "（等待超时）")
                                      + "。碰撞后不再继续后续轮次。",
                                      "ok" if home_ok else "warn")
                        self._set_phase(PHASE_COLLIDE)
                        break

            elif self.phase == PHASE_LEADIN:
                if self._stop_req.is_set() or self._abort.is_set():
                    target_s = prof.stop_target()
                    self.stop_reason = "整定阶段被用户停止"
                    self._set_phase(PHASE_BRAKE)
                elif prof.at_rest(target_s, pos_tol=0.8, vel_tol=1.0):
                    settled = abs(dz) <= cfg.z_tol
                    if leadin_until == 0.0:
                        leadin_until = time.time() + cfg.leadin_settle_s
                    if settled or time.time() >= leadin_until:
                        self.on_event(
                            f"整定完成：末端偏离 {dz:+.2f}mm"
                            + ("" if settled else f"（{cfg.leadin_settle_s:.0f}s 超时）")
                            + f"，从 {s_meas:.1f}mm 开始正式前伸", "ok" if settled else "warn")
                        resume_at = prof.pos
                        prof = make_profile(cfg.profile, dt, self._pending_vel,
                                            cfg.max_acc, cfg.max_jerk)
                        prof.reset(resume_at)
                        target_s = self._pending_target
                        self.main_start = s_meas
                        extend_t0 = time.perf_counter()
                        leadin_until = 0.0
                        z_ticks = sat_ticks = 0
                        self._set_phase(PHASE_EXTEND)

            elif self.phase == PHASE_EXTEND:
                if self._stop_req.is_set():
                    self.stop_reason = "用户手动停止"
                    target_s = prof.stop_target()
                    self.on_event(f"{self.stop_reason} -> 刹停", "warn")
                    self._set_phase(PHASE_BRAKE)
                else:
                    fixed_target = target_s < cfg.max_travel - 1.0
                    if fixed_target and prof.at_rest(target_s, pos_tol=0.8, vel_tol=1.5):
                        # 终点已知的点到点运动，到位就收
                        self.stop_reason = f"到达预定终点 {target_s:.1f}mm"
                        self.on_event(self.stop_reason, "ok")
                        self._set_phase(PHASE_BRAKE)
                        reason = None
                    else:
                        reason = self._check_limits(fb, prof.pos, s_meas, sat_ticks, lead,
                                                    rates, t_brake, dz, dz_rate, z_trip)
                    if reason:
                        self.stop_reason = reason
                        target_s = prof.stop_target()
                        self.on_event(f"触发停止判据：{reason}", "warn")
                        self.on_event(f"刹停中，预计再走 {target_s - prof.pos:.1f}mm", "info")
                        self._set_phase(PHASE_BRAKE)

            elif self.phase == PHASE_BRAKE:
                if prof.at_rest(target_s, pos_tol=0.5, vel_tol=1.5):
                    self.reached_cmd = prof.pos
                    self.reached = s_meas
                    self.on_event(f"已停在最远点：实测前伸 {self.reached:.1f}mm"
                                  f"（指令 {self.reached_cmd:.1f}mm）", "ok")
                    if cfg.probe_first and self.pass_no == 1:
                        self.probe_limit = s_meas
                        if self.probe_safe <= 0:
                            self.probe_safe = s_meas
                        self.on_event(
                            f"【第1趟·探测】压不住的位置 {self.probe_limit:.1f}mm，"
                            f"还压得住的最远点 {self.probe_safe:.1f}mm，"
                            f"下垂曲线 {len(self.droop_table)} 个点，先回原位", "ok")
                        target_s = 0.0
                        self._set_phase(PHASE_RETURN)
                    elif cfg.dwell_s > 0 or self.dwell_gate is not None:
                        dwell_t0 = time.time()
                        dwell_until = dwell_t0 + cfg.dwell_s
                        self.on_event(
                            "停留：等外部判据（温度耦合）" if self.dwell_gate
                            else f"停留 {cfg.dwell_s:.1f}s", "info")
                        self._set_phase(PHASE_DWELL)
                    elif cfg.return_home:
                        target_s = 0.0
                        self._set_phase(PHASE_RETURN)
                    else:
                        settle_until = time.time() + cfg.settle_s
                        self._set_phase(PHASE_SETTLE)

            elif self.phase == PHASE_DWELL:
                target_s = prof.pos          # 保持不动，闭环继续压抖动
                self._corr_t_at_far = corr.get("t", self._corr_t_at_far)
                if self.dwell_gate is not None:
                    # 判据自己炸了不能把手臂晾在最远点：当成"停够了"收工，
                    # 让它照常返回，出错的事由调用方去报。
                    try:
                        dwell_done, note = self.dwell_gate(time.time() - dwell_t0)
                    except Exception as exc:            # noqa: BLE001
                        dwell_done, note = True, f"停留判据出错：{exc}"
                    if note and note != dwell_note:
                        dwell_note = note
                        self.on_event("停留 " + note, "info")
                else:
                    dwell_done = time.time() >= dwell_until
                if dwell_done:
                    if cfg.return_home:
                        self.on_event("开始返回初始位置", "info")
                        target_s = 0.0
                        self._set_phase(PHASE_RETURN)
                    else:
                        settle_until = time.time() + cfg.settle_s
                        self._set_phase(PHASE_SETTLE)

            elif self.phase == PHASE_RETURN:
                if prof.at_rest(0.0, pos_tol=0.5, vel_tol=1.5):
                    if cfg.probe_first and self.pass_no == 1:
                        # 探测结束，换成全速轨迹，终点已知 -> 变成标准的点到点运动
                        self.pass_no = 2
                        pi_z.reset()      # 前馈接手稳态，积分器必须清零，否则重复补偿
                        pi_pitch.reset()
                        leadin_until = 0.0
                        main_vel = cfg.max_vel
                        sat_ticks = z_ticks = 0
                        self._droop_ready = bool(self._droop_bins)
                        extend_t0 = time.perf_counter()   # 第二趟的瞬态窗口重新开始
                        self.on_event(
                            f"【第2趟·正式】终点 {self.probe_safe * cfg.probe_margin:.1f}mm"
                            f"（直线度公差内的最远点 {self.probe_safe:.1f}"
                            f" × {cfg.probe_margin:.2f}），{cfg.max_vel:.0f}mm/s"
                            + ("，下垂曲线前馈已启用" if cfg.droop_ff and self.droop_table
                               else ""), "info")
                        prof, target_s = self._begin_stroke(
                            prof, dt, cfg.max_vel,
                            self.probe_safe * cfg.probe_margin, s_meas)
                    else:
                        # 一律走 SETTLE，循环/收尾的判断集中在那一处
                        settle_until = time.time() + cfg.settle_s
                        self._set_phase(PHASE_SETTLE)

            elif self.phase == PHASE_SETTLE:
                # 停止下发之后机械臂就停在最后一条指令上。如果这时 z 的补偿还没
                # 退完，末端会比出发时低一截，跑几轮就越来越低。这里多保持一会，
                # 让闭环把 z 和行程都收回去再收工。
                target_s = 0.0
                ok = abs(z_meas - z_ref) < 1.5 and abs(s_meas) < 2.0
                if ok or time.time() >= settle_until:
                    self.on_event(f"回位稳定结束：行程偏差 {s_meas:.2f}mm，"
                                  f"z 偏差 {z_meas - z_ref:.2f}mm"
                                  + ("" if ok else "（超时）"), "ok" if ok else "warn")
                    if self.cycle < cfg.cycles:
                        self.on_event(
                            f"—— 第 {self.cycle} 轮完成（最大偏离 {self.worst_dz:.2f}mm），"
                            f"开始第 {self.cycle + 1}/{cfg.cycles} 轮 ——", "ok")
                        self.cycle += 1
                        self.worst_dz = 0.0
                        self._droop_ready = bool(self._droop_bins)
                        pi_z.reset()
                        pi_pitch.reset()
                        sat_ticks = z_ticks = 0
                        if cfg.cycle_pause_s > 0:
                            time.sleep(cfg.cycle_pause_s)
                        extend_t0 = time.perf_counter()
                        leadin_until = 0.0
                        # 每轮都重新整定：回到原位停住之后静摩擦又回来了
                        main_t = (self.probe_safe * cfg.probe_margin
                                  if cfg.probe_first and self.probe_safe > 0
                                  else main_travel)
                        prof, target_s = self._begin_stroke(
                            prof, dt, cfg.max_vel, main_t, s_meas)
                    else:
                        self._set_phase(PHASE_DONE)
                        break

            # ---- 抗指令饱和 ----
            # 机械臂够不着时，指令位置会一路跑到前面去（越跑越超前），
            # 结果就是"报告前伸了 250mm 其实只走了 200mm"，而且返程开头会空走一段。
            # 这里发现超前太多就把指令拽回来（速度保留，不影响平滑性）。
            if cfg.anti_windup and self.phase in (PHASE_EXTEND, PHASE_BRAKE):
                # 允许量要随速度放大：舵机响应和滤波带来的滞后本来就正比于速度，
                # 用固定阈值会在高速段把正常的滞后当成饱和给钳掉。
                lag_allow = max(cfg.windup_limit, v_cmd_now * cfg.lag_allow_s)
                if lead > lag_allow:
                    want = s_meas + lag_allow
                    if cfg.resync_rate_scale > 0:
                        # 限速往回拉，而不是 snap 到实测值：snap 会把 s_meas 的
                        # 量化噪声逐拍抄进指令（这就是"前伸比回缩抖"的来源）。
                        step_back = cfg.resync_rate_scale * cfg.max_vel * dt
                        want = max(want, prof.pos - step_back)
                    prof.resync(want)
                    resync_ticks += 1
                    if self.phase == PHASE_BRAKE:
                        target_s = min(target_s, prof.pos)

            # ---- 轨迹推进 ----
            s_cmd, v_cmd, a_cmd = prof.step(target_s)

            # ---- 闭环修正 ----
            # 这一段是"中段抖动"的主战场：corr 每拍都会加到下发的 z / θ 上，
            # 所以 corr 自己抖多少，末端就跟着抖多少（实测两者带通 RMS 几乎相等）。
            # 三道闸门按顺序作用：只在有新数据时更新 -> 靠近极限就冻结 -> 斜率限幅。
            corr = {}
            hold = self._corr_hold
            if self.phase in (PHASE_COLLIDE, PHASE_RETRACE):
                # 撞上之后不再让闭环参与：它会顶着障碍物越修越用力。
                # 修正量直接从来路上按行程重放 —— 这条路刚刚走过，是已知安全的。
                # 来路是空的（还没走出第一个分箱就撞了）就退化成保持当前修正量。
                corr = self._trail_at(max(0.0, s_cmd)) or {
                    k: v for k, v in hold.items() if k in ("z", "y", "th", "t")}
                if not cfg.lock_pitch:
                    corr.pop("t", None)
                if not cfg.lock_axes:
                    corr.pop("z", None)
                frozen = True
                live = False
                self.corr_frozen = True
            else:
                # 用户明确说"靠近极限的范围内允许抖动，而且不需要微调"：
                # 走过本趟行程的 corr_freeze_frac 之后就把修正量钉住，不再追噪声。
                span = max(1.0, target_s - self.main_start)
                frozen = (cfg.corr_freeze_frac > 0 and self.phase == PHASE_EXTEND
                          and (s_cmd - self.main_start) >= cfg.corr_freeze_frac * span)
                if frozen and not self.corr_frozen:
                    self.on_event(f"行程已过 {cfg.corr_freeze_frac * 100:.0f}%"
                                  f"（{s_cmd:.0f}/{target_s:.0f}mm），进入不微调区间", "info")
                self.corr_frozen = frozen
                # 反馈比控制慢，重复帧上再更新一次闭环等于把同一个误差算两遍
                live = ((fresh or not cfg.pi_on_fresh) and not frozen)

                def _slew(key, value):
                    """斜率限幅。只用在**闭环**输出上，不限前馈。

                    前馈是光滑的开环量（降阶之后逐 5mm 只跳 0.1mm），我们要它精确
                    跟上：起步时它要在 0.5s 内从 0 涨到 7mm，限幅一挡就跟不上，
                    中段开头会留一个几毫米的系统性偏差。噪声在闭环那一半，限那一半就够。
                    """
                    prev = hold.get(key)
                    if prev is not None and cfg.corr_slew > 0:
                        step = cfg.corr_slew * self._slew_scale.get(key, 1.0)
                        value = prev + clamp(value - prev, -step, step)
                    hold[key] = value
                    return value

                if cfg.lock_axes:
                    # PI 而不是纯 P：重力下垂是个恒定偏置，纯 P 只能补掉 kp/(1+kp)。
                    # 第二趟还会叠加探测阶段学到的下垂前馈，PI 只需要修残差。
                    # 需要的补偿在"运动中"和"静止"是两回事：静摩擦在停住时又把手臂
                    # 撑住了。所以前馈按速度渐入渐出，停留时不会把末端顶上去。
                    motion = clamp(abs(v_cmd) / max(1.0, 0.25 * min(main_vel, cfg.max_vel)),
                                   0.0, 1.0)
                    if live:
                        z_ff = 0.0
                        if cfg.droop_ff and self._droop_ready:
                            # 查表用哪个行程很关键：s_meas 带量化噪声，噪声乘上锯齿状
                            # 的表就变成指令抖动；s_cmd 是轨迹生成器给的，光滑。
                            s_ff = s_cmd if cfg.droop_src == "cmd" else s_meas
                            z_ff = self._interp(self.droop_applied(),
                                                max(0.0, s_ff)) * motion
                        pi_out = _slew("z_pi", pi_z.update(z_ref - z_meas))
                        hold["z"] = corr["z"] = clamp(z_ff + pi_out,
                                                      -cfg.corr_limit, cfg.corr_limit)
                    else:
                        corr["z"] = hold.get("z", 0.0)
                # base 不需要闭环：它是直接下发的关节角，没有逆解歧义。
                if cfg.lock_pitch:
                    # 姿态默认**不跟着冻结**：那条"不微调"的要求是冲高度去的，
                    # 而姿态误差偏偏在行程末端最大。冻掉它等于把末端姿态的残差
                    # 一直挂到停留结束（挂长杆时会被杆长放大成肉眼可见的翘）。
                    live_t = (fresh or not cfg.pi_on_fresh) and (
                        not frozen or not cfg.freeze_pitch)
                    # 前馈：随行程线性增长的那一份，开环补掉（光滑，不带噪声）。
                    # 注意**不按速度渐入渐出**（和 z 的 droop_ff 不同）：
                    # 重力不会因为停下来就消失，姿态那一份补偿在停留期间也得在。
                    t_ff = (math.radians(cfg.pitch_ff_deg_per_100mm)
                            * max(0.0, s_cmd) / 100.0)
                    if live_t:
                        pitch_in = f_pitch_in.update(sigma_raw)
                        raw_t = t_ff + pi_pitch.update(pitch_ref - pitch_in)
                        if cfg.pitch_slew_deg > 0:
                            # 专用限幅（度/拍）。比共用的 corr_slew 直观：
                            # 那个的单位是"末端 mm/拍"，还要按半径折算。
                            prev = hold.get("t", 0.0)
                            step = math.radians(cfg.pitch_slew_deg)
                            raw_t = prev + clamp(raw_t - prev, -step, step)
                            hold["t"] = corr["t"] = clamp(raw_t, -pitch_limit,
                                                          pitch_limit)
                        else:
                            self._slew_scale["t"] = 1.0 / max(
                                50.0, self.home.radius + max(0.0, s_meas))
                            corr["t"] = clamp(_slew("t", raw_t), -pitch_limit,
                                              pitch_limit)
                    else:
                        corr["t"] = hold.get("t", 0.0)
                    if self.phase in (PHASE_EXTEND, PHASE_BRAKE, PHASE_DWELL):
                        self.pitch_ticks += 1
                        if abs(corr["t"]) >= 0.98 * pitch_limit:
                            self.pitch_sat_ticks += 1

            # ---- 在线学习下垂曲线 ----
            # 记的是"这个位置真正需要多少 z 补偿" = 当前给的补偿 - 还差的那部分：
            #     dz = corr_z - droop   =>   droop = corr_z - dz
            # 直接记 corr_z 是不对的（少记了残余误差 -dz），起步那几十毫米就是这么漏掉的。
            # 整定段也要学 —— 静摩擦释放那一下正是需要前馈掉的部分。
            # 只在"接近满速"时学，而且直接记原值、不按 motion 归一化：
            # 归一化（除以 motion）在加减速段会把值放大，下一趟在同一位置
            # 以 motion=1 应用就成了双倍补偿，末端会被顶上去几十毫米。
            # 应用时乘 motion 做渐入渐出，学习时就只取 motion≈1 的样本，两边才自洽。
            # 只在新反馈帧上学：反馈比控制慢，重复帧会让同一个样本被计入多次，
            # 相当于把学习率悄悄乘上 fb_divisor（和堵转判据踩的是同一个坑）。
            if (cfg.droop_learn and cfg.lock_axes and fresh
                    and self.phase in (PHASE_EXTEND, PHASE_LEADIN)
                    and s_meas > -5.0 and motion > 0.9):
                need = corr.get("z", 0.0) - dz
                b = int(max(0.0, s_meas) / cfg.droop_bin)
                old = self._droop_bins.get(b)
                self._droop_bins[b] = (need if old is None
                                       else old + cfg.droop_lr * (need - old))

            # ---- 速度前馈（滞后补偿）----
            # τ 从"上一拍实际发出去的指令"和实测位置的差反推：
            #   s_meas ≈ s_out(t-τ) ≈ s_out - v·τ  =>  τ = (s_out_prev - s_meas)/v
            # 用 s_out 而不是 s_cmd 很关键：用 s_cmd 的话前馈一起效误差就变小，
            # 辨识出的 τ 跟着变小，前馈又退回去，会自己荡起来。
            # 这个式子对前伸和返回都成立：两边同时变号，商仍然是正的 τ
            if (cfg.lag_ff_auto and fresh and prev_s_out is not None
                    and cruising and v_cmd_now > 0.5 * cfg.max_vel):
                tau_est = f_tau.update(
                    clamp((prev_s_out - s_meas) / v_cmd, 0.0, cfg.lag_ff_max))

            if self.phase in (PHASE_COLLIDE, PHASE_RETRACE):
                # 退回时不加速度前馈：指令必须严格落在来路上，不能因为前馈
                # 又跑到轨迹前面（撞的方向）去。宁可跟随慢一点。
                s_out = s_cmd
            else:
                s_out = s_cmd + v_cmd * (tau_est if cfg.lag_ff_auto else cfg.lag_ff)
                if cfg.drive_closed_loop:
                    s_out += pi_s.update(s_cmd - s_meas)
            # 兜底：无论轨迹生成器出什么问题，绝不把末端指到行程之外
            s_out = clamp(s_out, -0.2 * cfg.max_travel, cfg.max_travel * 1.05 + 20.0)
            # 撞上之后绝不允许指令再越过判定时那个位置
            if self.collision:
                s_out = min(s_out, self.collision["s_hold"])

            try:
                rw_cmd, _, zw_cmd, sig_cmd = self._send_pose(s_out, corr, fb_due)
            except Exception as exc:
                self.on_event(f"串口发送失败: {exc}", "error")
                break
            prev_s_out = s_out
            # 记面包屑：只在往外走的阶段记，退回时不要把退回的轨迹也记进去
            if self.phase in (PHASE_LEADIN, PHASE_EXTEND):
                self._trail_add(s_out, corr)

            sample = {
                "t": time.time() - t_start, "phase": self.phase,
                "s_cmd": s_cmd, "s_meas": s_meas, "s_raw": s_meas_raw,
                "v_cmd": v_cmd, "a_cmd": a_cmd,
                # 指令侧全是关节空间的量；固件报的 x/y/z 只作记录，不参与控制
                "rw_cmd": rw_cmd, "zw_cmd": zw_cmd, "sigma_cmd": sig_cmd,
                "x_meas": float(fb["x"]), "y_meas": float(fb["y"]),
                "z_meas": float(fb["z"]), "tit_meas": float(fb.get("tit", 0.0)),
                # 指标模块认的名字：z_cmd/t_cmd 就是我们真正在控的那两个量
                "z_cmd": zw_cmd, "t_cmd": sig_cmd,
                "pitch_meas": pitch_meas,
                "corr_z": corr.get("z", 0.0),
                # corr_t 以前没记，分析姿态保持时只能从 t_cmd 反推 home.t，很别扭
                "corr_t": corr.get("t", 0.0),
                "tit_err_deg": (float(fb.get("tit", 0.0)) - self.home.t) * 180 / math.pi,
                # base 是直接下发的关节角，偏差就是"实测关节角 - 设定值"
                "base_dev_deg": (float(fb.get(FB_KEY["base"], 0.0))
                                 - self.q_base0) * 180 / math.pi,
                "err": s_cmd - s_meas, "v_meas": v_meas, "sat_ticks": sat_ticks,
                "v_cmd_f": v_cmd_f, "lead": lead, "cruising": int(cruising),
                "stalled": int(stalled), "fb_fresh": int(fresh),
                "s_out": s_out, "tau_est": tau_est or 0.0, "pass_no": self.pass_no,
                "cycle": self.cycle, "z_ff": z_ff if cfg.lock_axes else 0.0,
                "dz": dz, "dz_rate": dz_rate, "z_ticks": z_ticks,
                # 关节模式的量：腕心高度、姿态（三轴和）、姿态偏差。
                # 笛卡尔模式下 z_meas 已经是固件的 z，这两个字段留着方便统一分析。
                "zw_meas": z_meas, "sigma_meas": pitch_meas,
                "sigma_err_deg": (pitch_meas - pitch_ref) * 180 / math.pi,
                "frozen": int(frozen), "corr_live": int(live),
                "pitch_sat": int(abs(corr.get("t", 0.0)) >= 0.98 * pitch_limit),
                "t_ff": t_ff if cfg.lock_pitch else 0.0,
                "load_peak": load_now, "load_ticks": load_ticks,
                # 抗饱和触发计数。正常运行应该几乎不涨；一直涨说明阈值定低了，
                # 指令会被实测噪声污染（前伸比回缩抖就是这么来的）。
                "resync_ticks": resync_ticks,
            }
            for name in GUARD_JOINTS:
                sample[name] = float(fb.get(FB_KEY[name], 0.0))
                sample["load_" + name] = fb.get(LOAD_KEY[name], 0)
            # 温度耦合的停留能到几个小时，25Hz 全记会把内存吃光（5h ≈ 45 万条），
            # 所以这一段抽稀到 1Hz —— 停留段末端本来就不动，没有信息量。
            if (self.dwell_gate is not None and self.phase == PHASE_DWELL
                    and time.time() - last_dwell_sample < 1.0):
                pass
            else:
                last_dwell_sample = time.time()
                self.samples.append(sample)
                self.on_sample(sample)

            # ---- 节拍 ----
            # 用绝对时刻排程，而不是"dt 减去本拍耗时"。后者遇到一次阻塞就会让
            # 下一拍 sleep 算成负数立刻再发一条，实际发送速率翻倍、串口被打满、
            # 指令在固件里排队——表现就是机械臂"愣住两秒再猛地跟上"。
            # max(..., now) 表示落后了就放弃补发，不追帧。
            next_tick = max(next_tick + dt, time.perf_counter())
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)

        span = time.time() - t_start
        self.fb_rate = fresh_count / span if span > 0 else 0.0
        self.final_rate = rate_now
        if self.fb_rate < 2.0:
            self.on_event(f"注意：实际反馈只有 {self.fb_rate:.1f} Hz，闭环带宽很低。"
                          f"如果拆过总线舵机，固件每条指令都要等缺失 ID 超时。", "warn")

        # 前馈建议值：本趟末端补了多少度，除以行程 -> 就是那条直线的斜率。
        # 填进 pitch_ff_deg_per_100mm 之后，随行程增长的那一份走开环（光滑、
        # 不带量化噪声），闭环只修残差、误差落进死区、积分停住 —— 又准又静。
        # 仿真里（斜坡扰动 + 编码器量化）：指令抖动 25.3 -> 1.0 µm(RMS，杆尖折算)，
        # 停留残差 0.518° -> 0.150°；前馈标偏 ±20% 仍然远好于不用。
        if (cfg.lock_pitch and not cfg.pitch_ff_deg_per_100mm
                and self.reached > 30.0 and abs(self._corr_t_at_far) > 0.3 * math.pi / 180):
            sug = self._corr_t_at_far * 180 / math.pi / (self.reached / 100.0)
            self.on_event(
                f"姿态前馈建议值 {sug:+.2f} °/100mm"
                f"（本趟末端补偿 {self._corr_t_at_far * 180 / math.pi:+.2f}°，"
                f"行程 {self.reached:.0f}mm）。填到「运动调整 -> 姿态保持 -> 俯仰前馈」"
                f"里，抖动和末端残差会一起降 —— 换工具要重标。", "info")

        # 姿态修正贴着限幅 = 补不满，末端姿态会留残差。这条必须说出来：
        # 挂长杆/玻璃管之后需要的补偿比空载大得多，静悄悄地补不满，
        # 表现就是"到了末端杆子翘起来一点点"，而采样里其实一直写着饱和。
        if self.pitch_ticks and self.pitch_sat_ticks / self.pitch_ticks > 0.10:
            frac = 100.0 * self.pitch_sat_ticks / self.pitch_ticks
            self.on_event(
                f"姿态修正有 {frac:.0f}% 的拍贴着限幅 "
                f"±{self.cfg.pitch_corr_limit_deg:.1f}°（{self.pitch_sat_ticks}"
                f"/{self.pitch_ticks} 拍）：补不满，末端姿态会留残差。"
                f"挂了工具就把 pitch_corr_limit_deg 放大（长杆档 v6 给的是 4°）。",
                "warn")

        if self._abort.is_set():
            self._emergency()
            self.stop_reason = self.stop_reason or "急停"
            self.on_event("急停：已停止运动并原地保持", "error")
            self._set_phase(PHASE_ABORT)
        elif self.phase == PHASE_COLLIDE:
            # 撞过了就停在碰撞态，不要盖成"完成" —— 调用方要能区分
            # "正常跑完"和"撞了之后退回来了"。
            pass
        elif self.phase != PHASE_DONE:
            self._set_phase(PHASE_DONE)

    # ------------------------------------------------------------ 结果统计

    def jitter_stats(self, phase=None, pass_no=None):
        """统计抖动：锁定轴的偏差峰峰值和标准差，用来横向比较不同算法。

        两阶段模式下传 pass_no=2 只看正式那一趟。
        """
        rows = [s for s in self.samples
                if (phase is None or s["phase"] == phase)
                and (pass_no is None or s.get("pass_no", 1) == pass_no)]
        if len(rows) < 3:
            return {}

        def stat(vals):
            n = len(vals)
            mean = sum(vals) / n
            var = sum((v - mean) ** 2 for v in vals) / n
            return {"pp": max(vals) - min(vals), "std": math.sqrt(var), "mean": mean}

        return {
            # 高度信号要选对：关节模式下采样里的 z_meas 仍是固件报的 z（留着
            # 给工具投影用），而我们控制的是**腕心高度** zw_meas，参考是 zw0。
            # 混用的话两者差一个 L3 量级的常数（实测 -172mm），统计全废。
            "z": stat([s["zw_meas"] - self.z_ref for s in rows]),
            "tit": stat([(s["pitch_meas"] - self.pitch_ref) * 180 / math.pi
                         for s in rows]),
            "err": stat([s["err"] for s in rows]),
            "base": stat([s.get("base_dev_deg", 0.0) for s in rows]),
            # 侧向没有可测的量：base 是直接下发的关节角，不经过逆解
            "n": len(rows),
        }

    def to_csv(self, path):
        import csv
        if not self.samples:
            return 0
        keys = list(self.samples[0].keys())
        with open(path, "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.DictWriter(fp, fieldnames=keys)
            w.writeheader()
            w.writerows(self.samples)
        return len(self.samples)


def config_summary(cfg):
    return ", ".join(f"{k}={v}" for k, v in asdict(cfg).items())
