# -*- coding: utf-8 -*-
"""
界面文字的中英切换。

用法就一个函数：

    from i18n import t
    tk.Label(text=t("温度监测"))
    self.log(t("已导出 {n} 条 -> {p}").format(n=12, p=path))

**中文原文就是 key**，英文放在 `EN` 里。查不到就原样返回中文 —— 所以漏翻一句
只是那一句还是中文，不会报错、更不会显示成 `missing.key.42` 那种东西。

带变量的句子用 `{名字}` 占位再 `.format(...)`，别用 f-string 直接拼 ——
f-string 在 `t()` 拿到之前就已经拼好了，查不到 key。

`t()` 会把查不到的中文记进 `MISSES`，`dump_misses()` 能倒出来，
补翻译的时候照着填就行（test_i18n.py 就是拿这个卡住漏翻的）。

存盘的东西一律不翻：块的种类、动作、时间单位这些进 JSON 的字段永远是原值，
翻译只发生在**显示**的那一刻。换语言不会改变任何已经存下来的流程。
"""

import re

LANG = "zh"
MISSES = set()
_LISTENERS = []

# 有中文字符就认为是"需要翻译的原文"，用来统计漏翻
_CJK = re.compile(r"[一-鿿]")


def set_lang(lang):
    """切到 "zh" 或 "en"，并通知所有登记过的回调（界面拿它重建）。"""
    global LANG
    lang = "en" if str(lang).lower().startswith("en") else "zh"
    if lang == LANG:
        return False
    LANG = lang
    for fn in list(_LISTENERS):
        try:
            fn(LANG)
        except Exception:                               # noqa: BLE001
            pass
    return True


def lang():
    return LANG


def on_change(fn):
    _LISTENERS.append(fn)
    return fn


def t(s, **kw):
    """翻译一句。给了关键字参数就顺手 format。"""
    if s is None:
        return s
    out = s
    if LANG == "en":
        out = EN.get(s)
        if out is None:
            out = s
            if _CJK.search(s):
                MISSES.add(s)
    return out.format(**kw) if kw else out


def dump_misses():
    """列出英文模式下查不到翻译的原文（补词条用）。"""
    return sorted(MISSES)


def clear_misses():
    MISSES.clear()


# --------------------------------------------------------------------- 词条
# 按界面区域分块，方便对照着补。左边永远是中文原文（也是代码里写的那一份）。

EN = {
    # ---- 菜单栏 ----
    "文件": "File",
    "机械臂": "Arm",
    "运动调整": "Motion",
    "热电偶": "Thermocouple",
    "摄像头": "Camera",
    "视图": "View",
    "语言": "Language",
    "帮助": "Help",

    # ---- 运行区 ----
    "▶  运行  (F5)": "▶  Run  (F5)",
    "空跑": "Dry run",
    "暂停": "Pause",
    "继续": "Resume",
    "停止": "Stop",
    "■  急停  (Esc)": "■  E-STOP  (Esc)",
    "清除运行状态": "Clear states",

    # ---- 指令块 ----
    "指令块": "Blocks",
    "位置": "Position",
    "水平前伸": "Reach",
    "等待": "Wait",
    "循环": "Loop",
    "温度记录": "Temp log",
    "延时摄影": "Timelapse",
    "四个关节 -> 指定角度": "four joints -> given angles",
    "沿水平线前伸 / 停留 / 返回": "extend / dwell / return",
    "原地等待（保持扭矩）": "hold still (torque on)",
    "回到某一步再跑几遍": "jump back and repeat",
    "开 / 停 温度记录": "start / stop temperature log",
    "开 / 停 延时摄影": "start / stop timelapse",
    "轨道（不动机械臂，只开关记录）":
        "Tracks (no arm motion, only start/stop logging)",
    "拖块到画布，拖到两块中间＝插进那一步；右键块改参数。":
        "Drag a block onto the canvas. Drop it between two blocks to insert it "
        "there. Right-click a block to edit it.",

    # ---- 块里的文字 ----
    "开始": "Start",
    "终止": "Stop",
    "原地不动（保持扭矩）": "hold still (torque on)",
    "从当前位置开始": "from current pose",
    "等停稳": "wait until settled",
    "不等停稳": "no settle wait",
    "等停稳  再停 {s}s": "settle + hold {s}s",
    "不等停稳  再停 {s}s": "no settle wait + hold {s}s",
    "停 {v} {u}": "hold {v} {u}",
    "到位停留 {v} {u}": "dwell {v} {u}",
    "到温后停 {v} {u}": "after temp: hold {v} {u}",
    "到温后到位停留 {v} {u}": "after temp: dwell {v} {u}",
    "= {s} 秒": "= {s} s",
    "回到 第 {i} 步": "back to step {i}",
    "回到 （未指定）": "back to (not set)",
    "循环 {n} 次": "loop {n}×",
    "循环 {n} 次（不回跳，直接往下）": "loop {n}× (no jump, straight on)",
    "判据带 {lo}~{hi}℃": "band {lo}~{hi}℃",
    "耦合 {t}℃ ±{tol}℃": "gate {t}℃ ±{tol}℃",
    "耦合 {t}℃ ±{tol}%": "gate {t}℃ ±{tol}%",
    "开始温度记录": "start temp log",
    "暂停温度记录": "pause temp log",
    "终止温度记录": "stop temp log",
    "开始延时摄影": "start timelapse",
    "暂停延时摄影": "pause timelapse",
    "终止延时摄影": "stop timelapse",
    "秒": "s",
    "分钟": "min",
    "小时": "h",

    # ---- 状态徽标 ----
    "运行中": "running",
    "已完成": "done",
    "出错": "error",
    "跳过": "skipped",
    "就绪": "Ready",

    # ---- 左栏机械臂参数 ----
    "机械臂当前参数": "Arm now",
    "底座": "base",
    "肩": "shoulder",
    "肘": "elbow",
    "腕": "wrist",
    "Σ 姿态": "Σ pose",
    "tit 倾角": "tit tilt",
    "负载 / 母线": "load / bus",
    "末端 xyz  --": "TCP xyz  --",
    "末端 xyz  {x}, {y}, {z}": "TCP xyz  {x}, {y}, {z}",

    # ---- 温度面板 ----
    "温度监测": "Temperature",
    "未连接": "not connected",
    "无数据": "no data",
    "未打开": "not opened",
    "▶ 开始记录": "▶ Record",
    "▶ 继续": "▶ Resume",
    "■ 终止": "■ Stop",
    "导出…": "Export…",
    "未开始记录": "not recording",
    "● 记录中  {n} 点  {d}": "● recording  {n} pts  {d}",
    "暂停中  {n} 点": "paused  {n} pts",
    "■ 已终止  {n} 点  {d}  可导出": "■ stopped  {n} pts  {d}  ready to export",
    "点 ▶ 开始记录 画温度曲线": "press ▶ Record to plot",
    "{n} 点  {lo}~{hi}℃": "{n} pts  {lo}~{hi}℃",
    "目标 {t}℃": "target {t}℃",

    # ---- 摄像头面板 ----
    "摄像头 / 延时摄影": "Camera / Timelapse",
    "目录": "Folder",
    "未开始拍摄": "not shooting",
    "● 拍摄中  {n} 张  {d}": "● shooting  {n} shots  {d}",
    "● 拍摄中  {n} 张  {d}  下一张 {nx}s": "● shooting  {n} shots  {d}  next in {nx}s",
    "暂停中  {n} 张": "paused  {n} shots",
    "■ 已终止  {n} 张  {d}": "■ stopped  {n} shots  {d}",
    "摄像头没打开（「摄像头」菜单）": "camera not opened (Camera menu)",
    "没有画面…": "no frame…",
    "画面停了 {s}s": "frame stalled {s}s",
    "没装 Pillow，画不了预览": "Pillow missing, cannot draw preview",
}

# ---- 第二批词条（照着英文模式下的漏翻清单补的）----
EN.update({
    '确定': 'OK',
    '取消': 'Cancel',
    '知道了': 'Got it',
    '帮助…': 'Help…',
    '刷新': 'Refresh',
    '连接': 'Connect',
    '断开': 'Disconnect',
    '打开': 'Open',
    '关闭': 'Close',
    '选…': 'Browse…',
    '不限': 'no limit',
    '全部': 'All files',
    '参数': 'Parameters',
    '设备': 'Device',
    '编号': 'Index',
    '串口': 'Serial port',
    '日志': 'Log',
    '急停': 'E-stop',
    '小': 'S',
    '中': 'M',
    '大': 'L',
    '特大': 'XL',
    '指令序列面板': 'Sequence Panel',
    '第 {i} 步  {name}': 'step {i}  {name}',
    '第 {i} 步 {name}': 'step {i} {name}',
    '回到': 'Back to',
    '新建': 'New',
    '保存': 'Save',
    '打开…': 'Open…',
    '另存为…': 'Save as…',
    '导入并追加…': 'Import & append…',
    '导出流程说明…': 'Export description…',
    '导出上次运行采样…': 'Export last run samples…',
    '打开流程': 'Open sequence',
    '保存流程': 'Save sequence',
    '导入并追加': 'Import & append',
    '流程文件': 'Sequence files',
    '导出流程说明': 'Export description',
    '导出采样': 'Export samples',
    '打不开': 'Cannot open',
    '没有采样': 'No samples',
    '上一次运行里没有前伸块的采样数据。': 'The last run had no reach samples.',
    '流程有改动': 'Unsaved changes',
    '还没保存，确定要丢掉吗？': 'Discard unsaved changes?',
    '已读入 {p}（{n} 步）': 'loaded {p} ({n} steps)',
    '已保存 -> {p}': 'saved -> {p}',
    '已追加 {n} 步 <- {p}': 'appended {n} steps <- {p}',
    '已导出流程说明 -> {p}': 'description exported -> {p}',
    '已导出 {n} 条采样 -> {p}': 'exported {n} samples -> {p}',
    '手动控制': 'Manual control',
    '松扭矩（手动摆姿势）': 'Torque off (pose by hand)',
    '开扭矩': 'Torque on',
    '回固件初始位姿 T:100': 'Firmware home pose T:100',
    '全部停止 T:123': 'Stop all T:123',
    '扭矩': 'Torque',
    '机械臂会动': 'The arm will move',
    '回固件初始位姿（T:100），确定？': 'Go to firmware home pose (T:100)?',
    '已发送全部停止 T:123': 'sent stop-all T:123',
    '没有串口': 'No serial port',
    '先选一个串口。': 'Pick a serial port first.',
    '连接失败': 'Connection failed',
    '连接失败：{e}': 'connect failed: {e}',
    '已连接 {p}': 'connected {p}',
    '已断开': 'disconnected',
    '发现 {n} 个串口': 'found {n} serial ports',
    '未连接，指令没发出去': 'not connected, command not sent',
    '发送失败：{e}': 'send failed: {e}',
    '整段流程共用（前伸 + 位置移动 + 安全）': 'Shared by the whole sequence (reach + moves + safety)',
    '打开完整设置…': 'Open full settings…',
    '常改的三个': 'Most-used three',
    '前伸速度 mm/s': 'Reach speed mm/s',
    '前伸比例（几何×）': 'Reach fraction (geom ×)',
    '位置角速度 °/s': 'Joint speed °/s',
    '位置移动也做负载保护': 'Load guard on moves too',
    '运动参数已更新（整段流程共用）': 'motion settings updated (shared)',
    '算法档位': 'Preset',
    '终点自动算 = 几何可用行程 ×': 'Auto end point = geometric stroke ×',
    '手工终点': 'Manual end point',
    '下垂曲线': 'Droop curve',
    '选下垂曲线': 'Pick droop curve',
    '位置移动': 'Joint moves',
    '角速度': 'Speed',
    '到位后再停': 'Hold after arrival',
    '等停稳超时': 'Settle timeout',
    '轮询反馈等停稳': 'Poll feedback until settled',
    '移动中做负载保护': 'Load guard while moving',
    '恢复为该档预设': 'Reset to preset',
    '运动': 'Motion',
    '时序': 'Timing',
    '闭环': 'Closed loop',
    '姿态保持': 'Pose hold',
    '安全': 'Safety',
    '速度': 'Speed',
    '加速度': 'Accel',
    '加加速度': 'Jerk',
    '控制频率': 'Control rate',
    '行程上限': 'Travel cap',
    '末端停留': 'End dwell',
    '回位稳定': 'Return settle',
    '往复次数': 'Cycles',
    '起步整定段': 'Lead-in',
    '整定速度': 'Lead-in speed',
    '死区': 'Deadband',
    '修正限幅': 'Corr. limit',
    '冻结比例': 'Freeze fraction',
    '俯仰死区': 'Pitch deadband',
    '俯仰 kp': 'Pitch kp',
    '俯仰 ki': 'Pitch ki',
    '俯仰限幅': 'Pitch limit',
    '俯仰前馈': 'Pitch feed-fwd',
    '直线度公差': 'Straightness tol',
    '硬保护': 'Hard guard',
    '碰撞负载阈值': 'Collision load',
    '连续新帧数': 'Frames in a row',
    '工具偏置 沿轴': 'Tool offset along',
    '工具偏置 垂直': 'Tool offset perp',
    '采样间隔': 'Sampling',
    '数码管刷新 s': 'Display refresh s',
    '曲线记录 s': 'Chart interval s',
    '导出温度记录…': 'Export temperature log…',
    '清空温度记录': 'Clear temperature log',
    '运行到温度判据时自动开始记录': 'Auto-record at temperature gates',
    '显示温度面板': 'Show temperature panel',
    '最近一行: ': 'last line: ',
    '年龄': 'age',
    '坏行': 'bad',
    '已收': 'rx',
    '热电偶：发现 {n} 个可用串口': 'thermocouple: {n} ports available',
    '（机械臂占着 {p}）': ' (arm holds {p})',
    '热电偶连接失败': 'Thermocouple connection failed',
    '热电偶连接失败：{e}': 'thermocouple connect failed: {e}',
    '提示：打开串口会复位 ESP32，板子自己的毫秒计时从头开始；曲线用的是电脑时钟，不受影响。': 'note: opening the port resets the ESP32, so its own millisecond counter restarts; the chart uses the PC clock and is unaffected.',
    '没连热电偶': 'Thermocouple not connected',
    '先在「热电偶」菜单里连接。': 'Connect it from the Thermocouple menu first.',
    '重新开始记录': 'Restart recording',
    '已经记了 {n} 条，重新开始会清掉它们。要不要先导出？（选否 = 直接重新开始）': '{n} points already recorded; restarting clears them. Export first? (No = restart anyway)',
    '温度记录：继续': 'temperature log: resumed',
    '温度记录：开始（每 {s}s 一条）': 'temperature log: started (every {s}s)',
    '温度记录：': 'temperature log: ',
    '温度记录：终止，共 {n} 条（{d}）。数据留着，可以导出。': 'temperature log: stopped, {n} points ({d}). Data kept for export.',
    '温度记录：跑到温度判据，自动继续记录': 'temperature log: auto-resumed at the temperature gate',
    '温度记录：跑到温度判据，自动开始记录（每 {s}s 一条）': 'temperature log: auto-started at the temperature gate (every {s}s)',
    '清空': 'Clear',
    '要丢掉已经记的 {n} 条数据吗？': 'Discard {n} recorded points?',
    '没有数据': 'No data',
    '还没有记录到温度。': 'No temperature recorded yet.',
    '导出温度记录': 'Export temperature log',
    '导出失败': 'Export failed',
    '已导出 {n} 条温度记录 -> {p}': 'exported {n} temperature points -> {p}',
    '继续记录': 'resumed',
    '每 {s}s 一条': 'every {s}s',
    '已记 {n} 条': '{n} points so far',
    '共 {n} 条，可导出': '{n} points, ready to export',
    '用合成画面（没接摄像头时试流程）': 'Use synthetic frames (no camera attached)',
    '储存位置': 'Save to',
    '拍摄间隔 s': 'Shot interval s',
    '总时长 s（0=不限）': 'Total duration s (0 = no limit)',
    '运行到摄影块时自动开始': 'Auto-start at timelapse blocks',
    '显示摄像头预览': 'Show camera preview',
    '打开输出目录': 'Open output folder',
    '打不开摄像头': 'Cannot open camera',
    '摄像头打开失败：{e}': 'camera open failed: {e}',
    '延时摄影存到哪儿': 'Timelapse output folder',
    '打不开目录': 'Cannot open folder',
    '没开摄像头': 'Camera not opened',
    '先在「摄像头」菜单里打开。': 'Open it from the Camera menu first.',
    '延时摄影：继续': 'timelapse: resumed',
    '延时摄影：开始，{info}  ->  {dir}': 'timelapse: started, {info}  ->  {dir}',
    '延时摄影：': 'timelapse: ',
    '延时摄影：终止，共 {n} 张': 'timelapse: stopped, {n} shots',
    '，索引表 {p}': ', index {p}',
    '延时摄影：跑到摄影块，自动开始': 'timelapse: auto-started at the timelapse block',
    '继续拍': 'resumed',
    '已拍 {n} 张': '{n} shots so far',
    '共 {n} 张': '{n} shots',
    '无画面': 'no frame',
    '界面字号': 'UI font size',
    '一键整理': 'Tidy up',
    '按画布位置重排顺序': 'Reorder by canvas position',
    '回到左上': 'Scroll to top-left',
    '网格吸附': 'Snap to grid',
    '拖动后按落点排顺序': 'Reorder on drop',
    '块内显示参数摘要': 'Show summary in blocks',
    '已按执行顺序重新排版': 'laid out in execution order',
    '已按画布位置重排执行顺序': 'execution order taken from canvas positions',
    '界面语言已切换': 'UI language switched',
    '界面字号：{k}': 'UI font size: {k}',
    '编辑参数…': 'Edit…',
    '加备注…': 'Add note…',
    '上移': 'Move up',
    '下移': 'Move down',
    '复制': 'Duplicate',
    '删除': 'Delete',
    '在这里添加': 'Add here',
    '加备注': 'Add note',
    '给这一步写句话（画在块上）': 'A note to draw on this block',
    '作为第 {i} 步（循环）的回跳目标': 'Make target of loop at step {i}',
    '添加 {name}（第 {i} 步）': 'added {name} (step {i})',
    '已删除 {name}': 'deleted {name}',
    '第 {i} 步（{name}）参数已更新': 'step {i} ({name}) updated',
    '{name} 按落点变成第 {i} 步，后面的步骤编号自动顺延': '{name} dropped into step {i}; later steps shift down',
    '面板就绪。左边拖一个块到画布上开始；右键块可以改参数。': 'Ready. Drag a block from the left onto the canvas; right-click to edit.',
    '起始位置（关节角度，度）': 'Start pose (joint angles, deg)',
    '底座 base': 'base',
    '肩 shoulder': 'shoulder',
    '肘 elbow': 'elbow',
    '腕 wrist': 'wrist',
    '取当前反馈': 'Use current feedback',
    '没有反馈': 'No feedback',
    '还没连上机械臂，或者还没收到反馈。': 'Not connected, or no feedback yet.',
    '预览': 'Preview',
    '没连机械臂': 'Arm not connected',
    '先连上串口。': 'Connect first.',
    '是否预览？（机械臂会按这些角度真实移动过去）': 'Preview? (the arm really moves to these angles)',
    '参数不对': 'Invalid parameter',
    '等待时间': 'Wait time',
    '时间单位不对': 'Bad time unit',
    '时间不能是负数': 'Time cannot be negative',
    '循环次数': 'Loop count',
    '先选一个回跳目标': 'Pick a jump-back target first',
    '循环次数不能是负数': 'Loop count cannot be negative',
    '不循环，直接往下': 'no loop, straight on',
    '这一段总共做 {n} 次': 'that segment runs {n}×',
    '先摆到下面这个起始位置再前伸': 'Move to this start pose before reaching',
    '到位停留': 'Dwell at the far end',
    '伸到最远点后停': 'After reaching the far end, hold',
    '取当前位置': 'Use current pose',
    '预览终点': 'Preview end point',
    '终点预览': 'End point preview',
    '这个姿态不能用': 'This pose will not work',
    '算不了': 'Cannot compute',
    '先连上机械臂，把它摆到起始姿态。': 'Connect the arm and put it in the start pose.',
    '温度耦合（热电偶判据）': 'Temperature gate (thermocouple)',
    '耦合温度': 'Couple to temperature',
    '目标温度': 'Target',
    '容差 ±': 'Tolerance ±',
    '判据带 {lo} ~ {hi}℃': 'band {lo} ~ {hi}℃',
    '比传感器一步（{s}℃）还窄': 'narrower than one sensor step ({s}℃)',
    '当前 {t}℃（差 {d}℃）': 'now {t}℃ ({d}℃ away)',
    '热电偶还没连上': 'thermocouple not connected yet',
    '沿趋势冲过判据带也继续计时': 'Keep timing on overshoot along the trend',
    '反方向跌出判据带': 'If it falls out the other way',
    '暂停计时，回到带里接着算': 'pause, resume inside the band',
    '从头重新计时': 'restart timing',
    '不管，照样计时': 'ignore, keep timing',
    '到温超时': 'Reach timeout',
    '趋势窗口': 'Trend window',
    '目标温度超出 K 型热电偶量程': 'Target is outside the K-type range',
    '温度容差必须大于 0': 'Tolerance must be greater than 0',
    '等到温再开始算上面这段时间': 'wait for temperature, then count the time above',
    '到位先等到温，再算上面这段': 'at the far end wait for temperature, then hold',
    '等待到温 {cur} {ar}{rate}℃/min -> {aim}℃': 'waiting for {aim}℃ — now {cur} {ar}{rate}℃/min',
    '跌出判据带（暂停计时）{cur}  已计 {held}': 'out of band (timing paused) {cur}  held {held}',
    '温度判据完成（共计 {held}）': 'temperature gate done (held {held})',
    '温度判据失败：{why}': 'temperature gate failed: {why}',
    '计时中 {held} / {total}  {cur} {ar}': 'timing {held} / {total}  {cur} {ar}',
    '  过冲 +{d}℃': '  overshoot +{d}℃',
    '  下一张 {s}s': '  next in {s}s',
    '已经在运行了': 'already running',
    '提醒：': 'note: ',
    '流程还不能跑': 'Sequence not runnable',
    '没连机械臂，改成空跑（只走控制流，不下发任何指令）': 'no arm connected — running dry (control flow only, nothing is sent)',
    '缺连杆模型': 'Link model missing',
    '前伸块需要它算逆解和终点。': 'Reach blocks need it for IK and the end point.',
    '无法开始': 'Cannot start',
    '延时摄影这条链路还没准备好：': 'The timelapse chain is not ready:',
    '跑完才发现一张照片都没拍，这一趟实验就白做了。': 'Finding out afterwards that nothing was captured wastes the whole run.',
    '温度这条链路还没准备好：': 'The temperature chain is not ready:',
    '温度判据不允许盲等 —— 读不到温度就不知道到没到温，继续跑只会让机械臂在错误的温度下动作。': 'A temperature gate must never wait blind: without a reading there is no way to know whether the target was reached, and the arm would move at the wrong temperature.',
    '无法开始：': 'cannot start: ',
    '机械臂会真的动': 'The arm will really move',
    '即将执行 {n} 步。运行中随时可以按 Esc 急停（停下并原地保持扭矩）。': 'About to run {n} steps. Press Esc any time for an emergency stop (stops and holds torque).',
    '注意：跑到温度判据时会自动开始记录，已经记的 {n} 条会被清掉（想留就先导出）。': 'Note: recording auto-starts at the temperature gate, which clears the {n} points already recorded (export them first if you need them).',
    '开始？': 'Start?',
    '空跑中…': 'dry run…',
    '运行中…': 'running…',
    '开始空跑': 'dry run started',
    '开始运行': 'run started',
    '继续运行': 'resumed',
    '已暂停（当前动作跑完就停住等）': 'paused (stops after the current action)',
    '已请求停止（跑完当前这一步就收工）': 'stop requested (finishes this step first)',
    '急停！当场停住并原地保持扭矩': 'E-STOP — stopped on the spot, torque held',
    '结束：{why}（执行 {n} 步）': 'finished: {why} ({n} steps)',
    '还在运行': 'Still running',
    '流程还在跑，确定要退出吗？（会先急停并保持扭矩）': 'The sequence is still running. Quit? (it will e-stop and hold torque)',
    '整段流程共用一套运动参数': 'One motion profile for the whole sequence',
    '水平前伸': 'Horizontal reach',
    '下垂曲线 ': 'Droop curve',
    '接的是什么': 'What is connected',
    '数码管和曲线': 'Readout and chart',
    '播放器三个键': 'The three transport keys',
    '导出': 'Export',
    '温度耦合（判据）': 'Temperature gate',
    '两条安全线': 'Two safety rules',
    '要装什么': 'What to install',
    '延时摄影': 'Timelapse',
    '开跑前自检': 'Pre-run check',
    '空跑': 'Dry run',
    '块摆在哪儿 = 它是第几步': 'Where a block sits = which step it is',
    '轨道块': 'Track blocks',
    '速度、加速度、闭环、姿态保持、安全限位这些，整段流程用同一套；块里只写「去哪儿」和「停多久」。以前每个块各存一份，改一次要挨个块改，还容易漏掉一个。': 'Speed, acceleration, closed loop, pose hold and the safety limits are shared by the whole sequence; a block only says where to go and how long to stay. Keeping a copy per block meant editing every block by hand — and missing one.',
    '算法档位默认 V5（在这台真机上手调出来的一档：80mm/s、反馈不做低通、姿态修正限幅 1°、过 90% 行程冻结修正）。终点默认「自动算」= 按起始姿态算出的几何可用行程 × 比例，不用人拍一个数。': 'The preset defaults to V5, tuned on this machine: 80mm/s, no low-pass on feedback, pose correction clamped at 1°, corrections frozen past 90% of the stroke. The end point defaults to auto = geometric stroke × fraction, computed from the start pose instead of guessed.',
    '位置块和前伸前的摆位都用这里的角速度，PC 端插值下发，速度可预期，运行中按停止/急停会停在中途那一帧。「移动中做负载保护」打开后，移动过程按 5Hz 看负载，超阈值（和前伸共用）就停下并原地保持扭矩。': 'Position blocks and the approach before a reach use this joint speed. The PC interpolates and streams the setpoints, so the speed is predictable and stop/e-stop leave the arm on the frame it was at. With the load guard on, loads are checked at 5Hz during the move; over the threshold (shared with reach) it stops and holds torque.',
    'V5 默认不在线学习下垂曲线，所以只有在这里载入一条 data/droop_*.json 时下垂前馈才真起作用。曲线是按速度学的，换速度要重学。': 'V5 does not learn the droop curve online, so droop feed-forward only does something when a data/droop_*.json is loaded here. A curve belongs to the speed it was learned at — change the speed and it must be relearned.',
    'ESP32 + MRC167A（K 型热电偶），串口 115200，每行 <上电毫秒>,<摄氏度>，20Hz，分辨率 0.25℃。打开串口会复位那块板子，它自己的毫秒计时会从头开始；曲线用的是电脑时钟，不受影响。': 'ESP32 + MRC167A (K-type). 115200 baud, one line per sample: <ms since boot>,<celsius>, 20Hz, 0.25℃ resolution. Opening the port resets the board, so its millisecond counter restarts; the chart uses the PC clock and is unaffected.',
    '数码管按「数码管刷新」的间隔显示最新读数，右边是升降温速率。曲线只在按下「开始记录」之后才画，按「曲线记录」的间隔取点，x/y 轴随数据自动缩放。数码管这一路不留历史，不占内存。': 'The seven-segment readout shows the latest sample at the display refresh interval, with the heating/cooling rate beside it. The chart is only drawn after Record is pressed, sampling at the chart interval, with both axes auto-scaled. The readout keeps no history and no memory.',
    '开始 = 新开一段（会清掉上一段没导出的数据，先导出再开始）；暂停 = 不记但不收摊，继续时接着往下记，暂停那段在图上是一条水平线；终止 = 收摊，数据留着等导出。': 'Start = a new session (it clears the previous, unexported data — export first). Pause = stop sampling without closing the session; the paused stretch shows as a flat line. Stop = close the session; the data stays for export.',
    '默认 .xlsx，列是：绝对时间（年-月-日 时:分:秒）/ 相对时间(s) / 温度(℃) / 相对时间(h:mm:ss)。相对时间从按下「开始记录」那一刻算起。选 .csv 就写 CSV（UTF-8 BOM，Excel 直接能开）。': 'Defaults to .xlsx with columns: absolute time (Y-M-D H:M:S) / relative time (s) / temperature (℃) / relative time (h:mm:ss). Relative time starts when Record was pressed. Choosing .csv writes CSV (UTF-8 BOM, opens directly in Excel).',
    '等待块和前伸块的停留可以挂温度判据：等到温度达标再开始计时。进入判据按趋势给 —— 升温时到「目标-容差」就算到，降温时到「目标+容差」就算到；计时开始后沿着来的方向冲出判据带（升温过冲到950℃）不打断计时，反方向跌出去才按设定处理（默认暂停计时，回到带里接着累加）。': 'Wait blocks and the dwell of reach blocks can be gated on temperature: the clock only starts once the target is reached. Entry follows the trend — while heating, target−tolerance counts as reached; while cooling, target+tolerance does. Once timing has started, overshooting the band in the direction you came from (heating past 950℃) does not interrupt it; falling out the other way is handled by the setting (default: pause and resume inside the band).',
    '① 读不到温度就不计时，连续 60s 读不到直接判失败并停下整段流程，绝不拿旧读数接着算。② 流程里用了温度判据、这条链路没准备好（没连、没有读数、间隔没设、没在记录）就不让开跑。': '1) No reading, no timing. After 60s without data the step fails and the whole sequence stops — a stale reading is never used. 2) If a sequence uses a temperature gate and the chain is not ready (not connected, no readings, interval unset, not recording), it will not start at all.',
    '取流用 opencv-python（pip install opencv-python）。没装也不影响面板启动，预览区会写清楚缺什么。没接摄像头时可以勾「用合成画面」，先把带延时摄影块的流程整条跑通。': "Capture needs opencv-python (pip install opencv-python). Without it the panel still starts and the preview area says what is missing. With no camera attached, tick 'synthetic frames' to exercise a sequence that contains timelapse blocks.",
    '播放器三个键和温度记录一样。每次「开始」都新建一个带时间戳的子目录，不会覆盖上一次；照片存 JPEG，另写一张 index.csv（绝对时间 / 相对时间 / 文件名），和温度导出同一套口径，两边能按相对时间对齐。': 'The transport keys work like the temperature log. Every Start creates a timestamped sub-folder, so nothing is overwritten; frames are saved as JPEG plus an index.csv (absolute time / relative time / file name) using the same convention as the temperature export, so the two line up.',
    '储存位置、拍摄间隔、总时长（0 = 不限）都在这个菜单里，整段流程共用。总时长到了会自己收工。': 'Output folder, shot interval and total duration (0 = no limit) live in this menu and are shared by the whole sequence. It stops itself when the duration is up.',
    '流程里有「延时摄影」块时，摄像头没开 / 没有画面 / 间隔没设 / 存储位置写不了，都会弹「无法开始」—— 跑完才发现一张没拍，这一趟实验就白做了。': "When a sequence contains a timelapse block, a closed camera, a dead preview, an unset interval or an unwritable folder all raise 'Cannot start' — discovering afterwards that nothing was captured wastes the whole run.",
    '机械臂和热电偶板在这台机器上都是 CP210x，看描述分不出来，所以不猜：两个都列出来让你选，只是把已经连上的那个从另一个列表里排掉。': 'On this machine the arm and the thermocouple board are both CP210x and cannot be told apart by description, so nothing is guessed: both are listed, with the already-connected one removed from the other list.',
    '松扭矩是给手动摆姿势用的。注意 T:210 松扭矩会先把手臂开到初始位姿再松开，不是原地松手。停止和急停都是「停下并原地保持扭矩」，不松扭矩 —— 松了手臂会塌。': "Torque-off is for posing the arm by hand. Note that T:210 first drives the arm to its home pose and only then releases — it does not let go where it stands. Stop and e-stop both mean 'halt and hold torque': releasing torque would let the arm collapse.",
    '顶栏的急停（或 Esc）随时可以按：当场停住、原地保持。碰撞退回时如果 2s 内负载还压不下来，会判定卡住并急停，这时候需要人介入，别直接重跑。': 'The e-stop in the top bar (or Esc) can be pressed at any time: it halts on the spot and holds. During a collision retreat, if the load does not drop within 2s the move is judged stuck and e-stopped — that needs a human, do not just run it again.',
    '存成 JSON：步骤、每步的参数、画布位置，以及整段共用的运动参数，全都在里面。换台电脑打开就是同一套动作。': 'Saved as JSON: the steps, their parameters, the canvas layout and the shared motion profile. Open it on another machine and it is the same routine.',
    '「流程说明」是给人看的纯文本，可以贴进实验记录；「上次运行采样」是前伸块的逐拍采样 CSV，用来事后分析抖动。': "'Description' is plain text for humans, ready to paste into a lab notebook. 'Last run samples' is the per-tick CSV from the reach blocks, for analysing jitter afterwards.",
    '不碰机械臂，只走一遍控制流（时间按比例压缩），用来验证顺序、循环遍数和「记录有没有在该开的时候开」。': 'Touches no hardware and just walks the control flow (with time compressed), to check the order, the loop counts and whether logging starts where it should.',
    '把一个块拖到另外两个块中间，它就变成中间那一步，后面的编号自动顺延（只动被拖的那一个）。不想要这个行为就关掉「拖动后按落点排顺序」，那时顺序只由右键的上移/下移和「按画布位置重排顺序」决定。': "Drop a block between two others and it becomes that step; later steps shift down (only the dragged block moves). Turn off 'Reorder on drop' if you would rather set the order only with Move up/down and 'Reorder by canvas position'.",
    '温度记录和延时摄影不动机械臂，排在主链右边一道，用虚线挂到主链上，主流程的箭头会跳过它们。': 'Temperature log and timelapse blocks do not move the arm. They sit in a lane to the right of the main chain, tied to it with a dashed line, and the main arrows skip over them.',
    '高分屏上如果觉得字小，把字号调大一档；界面会重建一次，流程和连接都不受影响。': 'On a high-DPI screen, bump the font size one step up; the UI is rebuilt once and neither the sequence nor the connections are affected.',
})
