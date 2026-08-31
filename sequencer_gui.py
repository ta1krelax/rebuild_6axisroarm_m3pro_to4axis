# -*- coding: utf-8 -*-
"""
RoArm-M3 指令序列面板 —— 拖框框编程的动作编排界面。

    py sequencer_gui.py

左边是指令块，拖到中间画布上就成为流程的一步；块与块之间的箭头、以及实际的
执行顺序，都由"步骤顺序"这一件事决定，界面只是把它画出来：

    位置      把四个关节摆到指定角度
    水平前伸  在起始位置上跑一趟水平前伸（运动参数是整段共用的）
    等待      原地停住等指定时间（保持扭矩），可挂温度判据
    循环      回到指定的某一步，这一段总共跑 n 遍
    温度记录 / 延时摄影   轨道块：不动机械臂，只在这一刻开关记录

界面上的三条约定：

  · **块里只写"在哪儿"和"多久"**（左右两列）。速度、闭环、安全这些整段共用，
    在「运动调整」菜单里改 —— 每个块各存一份的话，改一次要挨个块改。
  · **说明文字都在各菜单的「帮助」里**，对话框里只留控件。
  · **运行区常显**（尤其急停），折叠菜单浮在它下面，不会把它顶掉。

执行逻辑全在 sequence.py（不带界面，可以自动测）；这个文件只负责画和交互。
真机安全的那几条约定也在那边：停止/急停都是"停下并保持扭矩"，不松扭矩。

界面文字走 i18n.t()，可以在「视图」菜单里整体切换中/英。
"""

import json
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from serial.tools import list_ports

import camera as CAM
import i18n
import sequence as SQ
import thermocouple as TC
from i18n import t
from reach_method import ReachMethod, load_link_model
from horizontal_reach import PRESETS
from roarm_m3 import RoArmError, RoArmM3

# ------------------------------------------------------------------ 视觉

BG = "#0d1117"          # 画布
PANEL = "#151b24"       # 面板
PANEL2 = "#1c2431"      # 控件 / 块底色
LINE = "#2a3546"        # 分隔线 / 块描边
TXT = "#dbe4f0"
MUTED = "#7f8da4"
ACCENT = "#2fd4c6"      # 主强调色（青）
ACCENT2 = "#7c6cff"     # 循环（紫）
OK = "#3ddc84"
WARN = "#ffb454"
ERR = "#ff5f6d"
HI = "#f0f7ff"          # 高亮数值
LED_ON = "#35f0c0"      # 数码管亮段
LED_OFF = "#12251f"     # 灭段（留一点余辉，像真的 LED）
LED_BG = "#050b0a"

KIND_COLOR = {SQ.KIND_POSE: "#4aa8ff", SQ.KIND_REACH: ACCENT,
              SQ.KIND_WAIT: WARN, SQ.KIND_LOOP: ACCENT2,
              SQ.KIND_RECORD: "#ff8fb1", SQ.KIND_SHOT: "#ffd166"}
KIND_HINT = {SQ.KIND_POSE: "四个关节 -> 指定角度",
             SQ.KIND_REACH: "沿水平线前伸 / 停留 / 返回",
             SQ.KIND_WAIT: "原地等待（保持扭矩）",
             SQ.KIND_LOOP: "回到某一步再跑几遍",
             SQ.KIND_RECORD: "开 / 停 温度记录",
             SQ.KIND_SHOT: "开 / 停 延时摄影"}
STATE_COLOR = {SQ.ST_RUN: ACCENT, SQ.ST_DONE: OK, SQ.ST_ERR: ERR, SQ.ST_SKIP: MUTED}
STATE_BADGE = {SQ.ST_RUN: "运行中", SQ.ST_DONE: "已完成",
               SQ.ST_ERR: "出错", SQ.ST_SKIP: "跳过"}

# 左栏"机械臂当前参数"里逐行显示的关节
LIVE_AXES = (("base", "底座"), ("shoulder", "肩"),
             ("elbow", "肘"), ("wrist", "腕"))

# ---- 字体与尺寸：跟着屏幕 DPI 和"界面字号"走，不写死 ----
# 高分屏上两件事要一起做：
#   1) 先声明 DPI 感知，让 Windows 别拿位图硬拉伸（那样字是糊的）
#   2) 字号交给 Tk 的 point 缩放，像素尺寸（块宽、行高）自己乘 SCALE
# 只做其中一件都不行：只缩字会撑破块，只缩块字又太小。
UI_FAMILY = "Microsoft YaHei UI"
MONO_FAMILY = "Consolas"
SCALE = 1.0             # 屏幕 DPI / 96
FONT_SCALE = 1.0        # 用户在「视图」里选的界面字号
FONT_STEPS = {"小": 0.9, "中": 1.0, "大": 1.15, "特大": 1.3}

UI_FONT = (UI_FAMILY, 9)
UI_BOLD = (UI_FAMILY, 9, "bold")
UI_MENU = (UI_FAMILY, 10)               # 顶行菜单
UI_BIG = (UI_FAMILY, 10, "bold")        # 运行区的大按钮
MONO = (MONO_FAMILY, 9)
SMALL = (UI_FAMILY, 8)
SMALL_MONO = (MONO_FAMILY, 8)
LIVE_FONT = (MONO_FAMILY, 12, "bold")   # 左栏那几个关节角，加粗高亮

BLOCK_W = 320           # 主链块：左边位置、右边时间，两列
TRACK_W = 190           # 轨道块（记录 / 摄影）窄一些
TRACK_X = 430           # 轨道块摆在主链右边这一道上
HEAD_H = 26
LINE_H = 15
PAD = 8
GRID = 10
GRID_L = 10             # 吸附网格（逻辑单位）
LEFT_W = 232            # 左栏宽
DOCK_W = 372            # 右栏宽
_BASE_METRICS = dict(BLOCK_W=320, TRACK_W=190, TRACK_X=430, HEAD_H=26,
                     LINE_H=15, PAD=8, GRID=10, LEFT_W=232, DOCK_W=372)
_BASE_FONTS = dict(UI_FONT=9, UI_BOLD=9, UI_MENU=10, UI_BIG=10, MONO=9,
                   SMALL=8, SMALL_MONO=8, LIVE_FONT=12)

POLL_MS = 150           # 空闲时的反馈轮询周期
_DPI_DONE = False


def enable_hidpi():
    """Windows 上先声明 DPI 感知，再让 Tk 按真实 DPI 排版。

    不声明的话，150% 缩放下系统会把整个窗口位图放大 —— 尺寸对，但字是糊的。
    必须在建第一个 Tk 窗口之前调用。
    """
    global _DPI_DONE
    if _DPI_DONE or os.name != "nt":
        _DPI_DONE = True
        return
    _DPI_DONE = True
    try:
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(2)   # per-monitor v2
        except Exception:                                    # noqa: BLE001
            ctypes.windll.user32.SetProcessDPIAware()
    except Exception:                                        # noqa: BLE001
        pass


def _apply_metrics():
    """按 SCALE × FONT_SCALE 重算字号和画布尺寸。"""
    g = globals()
    k = SCALE * FONT_SCALE
    for name, px in _BASE_METRICS.items():
        g[name] = max(8, int(round(px * k)))
    for name, pt in _BASE_FONTS.items():
        size = max(7, int(round(pt * FONT_SCALE)))
        fam = MONO_FAMILY if name in ("MONO", "SMALL_MONO", "LIVE_FONT") else UI_FAMILY
        bold = name in ("UI_BOLD", "UI_BIG", "LIVE_FONT")
        g[name] = (fam, size, "bold") if bold else (fam, size)


def setup_scaling(root):
    """按屏幕 DPI 定 SCALE，并把 Tk 的 point 缩放调对。"""
    global SCALE
    try:
        dpi = float(root.winfo_fpixels("1i"))
    except Exception:                                        # noqa: BLE001
        dpi = 96.0
    SCALE = max(1.0, dpi / 96.0)
    try:
        root.tk.call("tk", "scaling", dpi / 72.0)
    except Exception:                                        # noqa: BLE001
        pass
    _apply_metrics()
    return SCALE


def set_font_scale(k):
    global FONT_SCALE
    FONT_SCALE = float(k)
    _apply_metrics()


# 帮助文档：每个折叠菜单一份。以前这些话散在各个对话框里，把参数挤得看不见，
# 现在集中放这儿 —— 对话框只留控件，要看说明点菜单里的"帮助"。
HELP = {
    "运动调整": [
        ("整段流程共用一套运动参数",
         "速度、加速度、闭环、姿态保持、安全限位这些，整段流程用同一套；"
         "块里只写「去哪儿」和「停多久」。以前每个块各存一份，改一次要挨个块改，"
         "还容易漏掉一个。"),
        ("水平前伸",
         "算法档位默认 V5（在这台真机上手调出来的一档：80mm/s、反馈不做低通、"
         "姿态修正限幅 1°、过 90% 行程冻结修正）。终点默认「自动算」= "
         "按起始姿态算出的几何可用行程 × 比例，不用人拍一个数。"),
        ("位置移动",
         "位置块和前伸前的摆位都用这里的角速度，PC 端插值下发，速度可预期，"
         "运行中按停止/急停会停在中途那一帧。「移动中做负载保护」打开后，"
         "移动过程按 5Hz 看负载，超阈值（和前伸共用）就停下并原地保持扭矩。"),
        ("下垂曲线",
         "V5 默认不在线学习下垂曲线，所以只有在这里载入一条 data/droop_*.json "
         "时下垂前馈才真起作用。曲线是按速度学的，换速度要重学。"),
    ],
    "热电偶": [
        ("接的是什么",
         "ESP32 + MRC167A（K 型热电偶），串口 115200，每行 <上电毫秒>,<摄氏度>，"
         "20Hz，分辨率 0.25℃。打开串口会复位那块板子，它自己的毫秒计时会从头"
         "开始；曲线用的是电脑时钟，不受影响。"),
        ("数码管和曲线",
         "数码管按「数码管刷新」的间隔显示最新读数，右边是升降温速率。"
         "曲线只在按下「开始记录」之后才画，按「曲线记录」的间隔取点，"
         "x/y 轴随数据自动缩放。数码管这一路不留历史，不占内存。"),
        ("播放器三个键",
         "开始 = 新开一段（会清掉上一段没导出的数据，先导出再开始）；"
         "暂停 = 不记但不收摊，继续时接着往下记，暂停那段在图上是一条水平线；"
         "终止 = 收摊，数据留着等导出。"),
        ("导出",
         "默认 .xlsx，列是：绝对时间（年-月-日 时:分:秒）/ 相对时间(s) / 温度(℃) "
         "/ 相对时间(h:mm:ss)。相对时间从按下「开始记录」那一刻算起。"
         "选 .csv 就写 CSV（UTF-8 BOM，Excel 直接能开）。"),
        ("温度耦合（判据）",
         "等待块和前伸块的停留可以挂温度判据：等到温度达标再开始计时。"
         "进入判据按趋势给 —— 升温时到「目标-容差」就算到，降温时到"
         "「目标+容差」就算到；计时开始后沿着来的方向冲出判据带（升温过冲到"
         "950℃）不打断计时，反方向跌出去才按设定处理（默认暂停计时，"
         "回到带里接着累加）。"),
        ("两条安全线",
         "① 读不到温度就不计时，连续 60s 读不到直接判失败并停下整段流程，"
         "绝不拿旧读数接着算。② 流程里用了温度判据、这条链路没准备好"
         "（没连、没有读数、间隔没设、没在记录）就不让开跑。"),
    ],
    "摄像头": [
        ("要装什么",
         "取流用 opencv-python（pip install opencv-python）。没装也不影响面板"
         "启动，预览区会写清楚缺什么。没接摄像头时可以勾「用合成画面」，"
         "先把带延时摄影块的流程整条跑通。"),
        ("延时摄影",
         "播放器三个键和温度记录一样。每次「开始」都新建一个带时间戳的子目录，"
         "不会覆盖上一次；照片存 JPEG，另写一张 index.csv（绝对时间 / 相对时间 / "
         "文件名），和温度导出同一套口径，两边能按相对时间对齐。"),
        ("参数",
         "储存位置、拍摄间隔、总时长（0 = 不限）都在这个菜单里，整段流程共用。"
         "总时长到了会自己收工。"),
        ("开跑前自检",
         "流程里有「延时摄影」块时，摄像头没开 / 没有画面 / 间隔没设 / "
         "存储位置写不了，都会弹「无法开始」—— 跑完才发现一张没拍，"
         "这一趟实验就白做了。"),
    ],
    "机械臂": [
        ("连接",
         "机械臂和热电偶板在这台机器上都是 CP210x，看描述分不出来，所以不猜："
         "两个都列出来让你选，只是把已经连上的那个从另一个列表里排掉。"),
        ("扭矩",
         "松扭矩是给手动摆姿势用的。注意 T:210 松扭矩会先把手臂开到初始位姿"
         "再松开，不是原地松手。停止和急停都是「停下并原地保持扭矩」，"
         "不松扭矩 —— 松了手臂会塌。"),
        ("急停",
         "顶栏的急停（或 Esc）随时可以按：当场停住、原地保持。"
         "碰撞退回时如果 2s 内负载还压不下来，会判定卡住并急停，"
         "这时候需要人介入，别直接重跑。"),
    ],
    "文件": [
        ("流程文件",
         "存成 JSON：步骤、每步的参数、画布位置，以及整段共用的运动参数，"
         "全都在里面。换台电脑打开就是同一套动作。"),
        ("导出",
         "「流程说明」是给人看的纯文本，可以贴进实验记录；"
         "「上次运行采样」是前伸块的逐拍采样 CSV，用来事后分析抖动。"),
        ("空跑",
         "不碰机械臂，只走一遍控制流（时间按比例压缩），用来验证顺序、循环"
         "遍数和「记录有没有在该开的时候开」。"),
    ],
    "视图": [
        ("块摆在哪儿 = 它是第几步",
         "把一个块拖到另外两个块中间，它就变成中间那一步，后面的编号自动顺延"
         "（只动被拖的那一个）。不想要这个行为就关掉「拖动后按落点排顺序」，"
         "那时顺序只由右键的上移/下移和「按画布位置重排顺序」决定。"),
        ("轨道块",
         "温度记录和延时摄影不动机械臂，排在主链右边一道，用虚线挂到主链上，"
         "主流程的箭头会跳过它们。"),
        ("界面字号",
         "高分屏上如果觉得字小，把字号调大一档；界面会重建一次，"
         "流程和连接都不受影响。"),
    ],
}


def flat_button(parent, text, command, tone="ghost", width=None, big=False):
    """扁平按钮。ttk 在 Windows 上不给改按钮底色，这里直接用经典 tk.Button。

    `big=True` 用在运行区：按钮做大、字加粗，配合更宽的间距，防止误触
    （"停止"和"急停"挨着点错的代价是完全不一样的）。
    """
    colors = {"ghost": (PANEL2, TXT), "primary": (ACCENT, "#04211f"),
              "danger": (ERR, "#2a0a0d"), "warn": (WARN, "#2a1c04")}
    bg, fg = colors.get(tone, colors["ghost"])
    b = tk.Button(parent, text=text, command=command, bg=bg, fg=fg,
                  activebackground=LINE if tone == "ghost" else bg,
                  activeforeground=fg, relief=tk.FLAT, bd=0,
                  font=UI_BIG if big else UI_FONT,
                  padx=20 if big else 10, pady=9 if big else 4, cursor="hand2",
                  highlightthickness=0)
    if width:
        b.config(width=width)
    return b


def _spin(master, var, lo, hi, step, width=8):
    return ttk.Spinbox(master, from_=lo, to=hi, increment=step, textvariable=var,
                       width=width)


class SequencerApp(tk.Tk):
    # ------------------------------------------------------------ 构造

    def __init__(self, program=None):
        enable_hidpi()                  # 必须在建窗口之前
        super().__init__()
        setup_scaling(self)
        self.title("RoArm-M3 " + t("指令序列面板"))
        # 窗口尺寸按 SCALE 放大，但**不许超过屏幕** —— 1920x1080 的屏幕开
        # 150% 缩放时，1420×1.5 已经比屏幕还宽了
        w = min(int(1420 * SCALE), int(self.winfo_screenwidth() * 0.94))
        h = min(int(900 * SCALE), int(self.winfo_screenheight() * 0.90))
        self.geometry(f"{w}x{h}")
        self.minsize(min(int(1080 * SCALE), w), min(int(660 * SCALE), h))
        self.configure(bg=BG)

        self.program = program if program is not None else SQ.new_demo_program()
        self.selected = None            # 选中的块 id
        self.step_state = {}            # {块 id: 状态}
        self.step_info = {}             # {块 id: 附加信息，比如前伸的阶段}
        self.dirty = False

        self.arm = None
        self.fb = {}
        self.rx_q = queue.Queue()
        self.ui_q = queue.Queue()
        self.runner = None
        self._drag_kind = None          # 正从左侧拖出来的块类型
        self._drag_step = None          # 正在画布上拖动的块
        self._drag_off = (0, 0)
        self._ghost = None
        self._last_report = None
        self._log_lines = []

        # ---- 摄像头 / 延时摄影 ----
        self.camera = CAM.Camera(
            on_event=lambda m, lv="info": self.ui_q.put(("log", m, lv)))
        self.shots = CAM.Timelapse()
        self.cam_index = tk.IntVar(value=0)
        self.cam_res = tk.StringVar(value=CAM.DEFAULT_RES)
        self.cam_dir = tk.StringVar(value=self.shots.out_dir)
        self.cam_interval = tk.DoubleVar(value=self.shots.interval_s)
        self.cam_duration = tk.DoubleVar(value=0.0)
        self.cam_fake = tk.BooleanVar(value=False)
        self.auto_shot = tk.BooleanVar(value=True)
        self.show_cam = tk.BooleanVar(value=True)
        self._cam_img = None            # PhotoImage 要留个引用，不然会被回收

        # ---- 热电偶 ----
        self.thermo = TC.Thermocouple(
            on_event=lambda m, lv="info": self.ui_q.put(("log", m, lv)))
        self.recorder = TC.TempRecorder(interval_s=1.0)
        self.tc_port_var = tk.StringVar()
        self.tc_baud_var = tk.StringVar(value=str(TC.BAUDRATE))
        self._tc_port_map = {}
        self.tc_refresh_s = tk.DoubleVar(value=0.5)     # 数码管刷新
        self.tc_record_s = tk.DoubleVar(value=1.0)      # 曲线记录间隔
        self.show_temp = tk.BooleanVar(value=True)
        # 跑到温度判据那一步就自动开始记录：温度耦合的实验，曲线本来就是
        # 实验记录的一部分，靠人记得点一下不可靠（一趟保温 5 小时，忘了就没了）
        self.auto_record = tk.BooleanVar(value=True)
        self.gate_view = None           # 运行中的温度判据快照，画在曲线上
        self._chart_dirty = True

        # ---- 视图开关 ----
        self._quick_vars = {}           # 「运动调整」菜单里那几个快捷框
        self.guard_load = tk.BooleanVar(value=True)
        self._quick_busy = False
        self.snap = tk.BooleanVar(value=True)
        # 拖到两个块中间就插进去（编号跟着变）。这是"框框位置 = 程序顺序"这条
        # 直觉，默认开着；关掉就纯自由排版，顺序只由上移/下移和重排按钮决定。
        self.auto_order = tk.BooleanVar(value=True)
        self.show_summary = tk.BooleanVar(value=True)
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self._port_map = {}
        self.lang_var = tk.StringVar(value="English" if i18n.lang() == "en" else "中文")
        self.font_var = tk.StringVar(value="中")
        self._menu_bound = False

        self._build_all()

        self.refresh_ports()
        self.refresh_tc_ports()
        self._redraw()
        self.after(50, self._drain)
        self.after(POLL_MS, self._poll_feedback)
        self.after(300, self._temp_tick)
        self.after(400, self._cam_tick)
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.log(t("面板就绪。左边拖一个块到画布上开始；右键块可以改参数。"), "sys")

    def _build_all(self):
        self._apply_style()
        self._build_ribbon()
        self._build_body()
        self._build_status()
        self._bind_keys()
        self._motion_refresh()

    def rebuild_ui(self):
        """换语言或换字号之后把界面重搭一遍。

        流程、连接、正在跑的记录都不动 —— 只有控件是新的。日志区是控件的内容，
        重建时会清空，所以先留一份再补回去。
        """
        keep_log = list(self._log_lines[-40:])
        for w in list(self.winfo_children()):
            if isinstance(w, tk.Toplevel):
                continue
            w.destroy()
        for p in getattr(self, "_menus", {}).values():
            try:
                p.destroy()
            except tk.TclError:
                pass
        self._menus = {}
        self._open_menu = None
        self._quick_vars = {}
        self._build_all()
        self.refresh_ports()
        self.refresh_tc_ports()
        self._redraw()
        self._chart_dirty = True
        self._log_lines = []
        for text, tag in keep_log:
            self.log(text, tag)

    # ---- 语言 / 字号 / 帮助 ----

    def set_language(self, name=None):
        name = name or self.lang_var.get()
        want = "en" if str(name).lower().startswith(("en", "英")) else "zh"
        if not i18n.set_lang(want):
            return
        self.lang_var.set("English" if want == "en" else "中文")
        self.rebuild_ui()
        self.log(t("界面语言已切换"), "sys")

    def set_ui_font(self, name=None):
        key = name or self.font_var.get()
        if key not in FONT_STEPS:
            return
        self.font_var.set(key)
        set_font_scale(FONT_STEPS[key])
        self.rebuild_ui()
        self.log(t("界面字号：{k}").format(k=t(key)), "sys")

    def show_help(self, topic):
        HelpDialog(self, topic)

    def _apply_style(self):
        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure(".", background=PANEL, foreground=TXT, fieldbackground=PANEL2,
                     bordercolor=LINE, lightcolor=PANEL, darkcolor=PANEL,
                     font=UI_FONT)
        st.configure("TFrame", background=PANEL)
        st.configure("TLabel", background=PANEL, foreground=TXT, font=UI_FONT)
        st.configure("Muted.TLabel", background=PANEL, foreground=MUTED, font=SMALL)
        st.configure("TLabelframe", background=PANEL, bordercolor=LINE)
        st.configure("TLabelframe.Label", background=PANEL, foreground=ACCENT,
                     font=UI_BOLD)
        st.configure("TCheckbutton", background=PANEL, foreground=TXT, font=UI_FONT)
        st.map("TCheckbutton", background=[("active", PANEL)],
               foreground=[("active", ACCENT)])
        st.configure("TRadiobutton", background=PANEL, foreground=TXT, font=UI_FONT)
        st.map("TRadiobutton", background=[("active", PANEL)],
               foreground=[("active", ACCENT)])
        st.configure("Menu.TCheckbutton", background=PANEL2, foreground=TXT,
                     font=UI_FONT)
        st.map("Menu.TCheckbutton", background=[("active", PANEL2)],
               foreground=[("active", ACCENT)])
        st.configure("Menu.TRadiobutton", background=PANEL2, foreground=TXT,
                     font=UI_FONT)
        st.map("Menu.TRadiobutton", background=[("active", PANEL2)],
               foreground=[("active", ACCENT)])
        st.configure("TEntry", fieldbackground=PANEL2, foreground=TXT,
                     insertcolor=TXT, bordercolor=LINE)
        st.configure("TCombobox", fieldbackground=PANEL2, background=PANEL2,
                     foreground=TXT, arrowcolor=ACCENT, bordercolor=LINE)
        self.option_add("*TCombobox*Listbox.background", PANEL2)
        self.option_add("*TCombobox*Listbox.foreground", TXT)
        self.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
        self.option_add("*TCombobox*Listbox.selectForeground", "#04211f")
        st.configure("TNotebook", background=PANEL, bordercolor=LINE)
        st.configure("TNotebook.Tab", background=PANEL2, foreground=MUTED,
                     padding=(10, 4), font=UI_FONT)
        st.map("TNotebook.Tab", background=[("selected", PANEL)],
               foreground=[("selected", ACCENT)])
        # ---- 滑块（滚动条）：默认那套带两个箭头按钮、颜色也跳。
        # 换成一条细槽 + 一个滑块，鼠标经过变强调色，和整体扁平风格一致。
        for orient in ("Vertical", "Horizontal"):
            try:
                st.layout(f"Thin.{orient}.TScrollbar", [
                    (f"{orient}.Scrollbar.trough", {
                        "sticky": "ns" if orient == "Vertical" else "ew",
                        "children": [(f"{orient}.Scrollbar.thumb",
                                      {"expand": "1", "sticky": "nswe"})]})])
            except tk.TclError:
                pass
            # 注意 clam 里滚动条的**厚度**是 arrowsize 定的（哪怕布局里已经没有
            # 箭头元素）。写成 0 会让整条缩成 1px，看不见也拖不动 —— 踩过。
            st.configure(f"Thin.{orient}.TScrollbar", background="#33415a",
                         troughcolor=PANEL, bordercolor=PANEL,
                         lightcolor="#33415a", darkcolor="#33415a",
                         arrowsize=int(11 * SCALE), width=int(11 * SCALE),
                         relief=tk.FLAT)
            st.map(f"Thin.{orient}.TScrollbar",
                   background=[("pressed", ACCENT), ("active", "#4a5b78")],
                   lightcolor=[("pressed", ACCENT), ("active", "#4a5b78")],
                   darkcolor=[("pressed", ACCENT), ("active", "#4a5b78")])
        # 数值框：聚焦时描边变强调色，比默认那圈灰边好认
        st.configure("TSpinbox", padding=(4, 2), arrowsize=int(11 * SCALE),
                     fieldbackground=PANEL2, foreground=TXT, arrowcolor=ACCENT,
                     bordercolor=LINE)
        st.map("TSpinbox", bordercolor=[("focus", ACCENT)],
               lightcolor=[("focus", PANEL2)], darkcolor=[("focus", PANEL2)])
        st.map("TEntry", bordercolor=[("focus", ACCENT)])

    # ------------------------------------------------------------ 顶栏

    def _build_ribbon(self):
        """顶栏两行：上面菜单条（纯文字），下面运行区（常显）。

        运行区尤其是急停不能被别的菜单顶掉或盖住 —— 需要按急停的时候不该先去
        找菜单在哪一页。折叠菜单是 place() 浮在画布上的，不参与布局。
        """
        bar = tk.Frame(self, bg=PANEL)
        bar.pack(side=tk.TOP, fill=tk.X)
        self._ribbon_bar = bar

        head = tk.Frame(bar, bg=PANEL)
        head.pack(fill=tk.X)
        self._tab_btns = {}
        self._open_menu = None
        for name in ("文件", "机械臂", "运动调整", "热电偶", "摄像头", "视图"):
            b = tk.Label(head, text=t(name), bg=PANEL, fg=TXT, font=UI_MENU,
                         padx=14, pady=6, cursor="hand2")
            b.pack(side=tk.LEFT)
            b.bind("<Button-1>", lambda e, n=name: self._toggle_menu(n))
            b.bind("<Enter>", lambda e, n=name: self._tab_hover(n, True))
            b.bind("<Leave>", lambda e, n=name: self._tab_hover(n, False))
            self._tab_btns[name] = b
        self.conn_lbl = tk.Label(head, text="● " + t("未连接"), bg=PANEL, fg=MUTED,
                                 font=UI_FONT, padx=14)
        self.conn_lbl.pack(side=tk.RIGHT)
        tk.Frame(bar, bg=LINE, height=1).pack(fill=tk.X)

        runbar = tk.Frame(bar, bg=PANEL, pady=7)
        runbar.pack(fill=tk.X)
        self._grp_run(runbar)
        tk.Frame(bar, bg=LINE, height=1).pack(fill=tk.X)

        self._menus = {}
        for name, builder in (("文件", self._grp_file), ("机械臂", self._grp_arm),
                              ("运动调整", self._grp_motion),
                              ("热电偶", self._grp_thermo),
                              ("摄像头", self._grp_camera),
                              ("视图", self._grp_view)):
            p = tk.Frame(self, bg=PANEL2, highlightbackground=LINE,
                         highlightcolor=LINE, highlightthickness=1, padx=6, pady=6)
            builder(p)
            self._menus[name] = p
        if not self._menu_bound:
            self._menu_bound = True
            self.bind_all("<Button-1>", self._maybe_close_menu, add="+")

    def _tab_hover(self, name, on):
        if self._open_menu == name:
            return
        self._tab_btns[name].config(fg=ACCENT if on else TXT,
                                    bg=PANEL2 if on else PANEL)

    def _toggle_menu(self, name):
        if self._open_menu == name:
            self._close_menu()
            return
        self._close_menu()
        b = self._tab_btns[name]
        p = self._menus[name]
        x = b.winfo_rootx() - self.winfo_rootx()
        y = self._ribbon_bar.winfo_height()
        p.place(x=max(2, x), y=y)
        p.lift()
        self._open_menu = name
        b.config(fg=ACCENT, bg=PANEL2)

    def _close_menu(self):
        for n, p in self._menus.items():
            p.place_forget()
            self._tab_btns[n].config(fg=TXT, bg=PANEL)
        self._open_menu = None

    def _maybe_close_menu(self, event):
        """点到菜单和它的标题之外就收起来（下拉菜单该有的行为）。"""
        if not self._open_menu:
            return
        w = event.widget
        # 下拉框弹出的列表、对话框都在别的 toplevel 上，点它们不该收起菜单
        try:
            if w.winfo_toplevel() is not self:
                return
        except (AttributeError, tk.TclError):
            return
        keep = (self._menus[self._open_menu], self._tab_btns[self._open_menu])
        while w is not None:
            if w in keep:
                return
            w = getattr(w, "master", None)
        self._close_menu()

    def _menu_button(self, parent, text, cmd, tone="ghost"):
        """竖排菜单里的一项：整条宽、左对齐，点完自动收起菜单。"""
        b = flat_button(parent, text, lambda: (self._close_menu(), cmd()), tone)
        b.config(anchor="w", justify="left", width=22)
        b.pack(fill=tk.X, pady=1)
        return b

    @staticmethod
    def _menu_sep(parent, text=""):
        if text:
            tk.Label(parent, text=text, bg=PANEL2, fg=MUTED, font=SMALL,
                     anchor="w").pack(fill=tk.X, pady=(6, 1))
        else:
            tk.Frame(parent, bg=LINE, height=1).pack(fill=tk.X, pady=5)

    # ---- 各个折叠菜单 ----

    def _grp_file(self, g):
        for text, cmd, tone in (
                ("新建", self.file_new, "ghost"),
                ("打开…", self.file_open, "ghost"),
                ("保存", self.file_save, "primary"),
                ("另存为…", lambda: self.file_save(as_new=True), "ghost")):
            self._menu_button(g, t(text), cmd, tone)
        self._menu_sep(g)
        for text, cmd in (("导入并追加…", self.file_import),
                          ("导出流程说明…", self.file_export_text),
                          ("导出上次运行采样…", self.file_export_csv)):
            self._menu_button(g, t(text), cmd)
        self._menu_sep(g)
        self._menu_button(g, t("帮助…"), lambda: self.show_help("文件"))
        self.file_lbl = tk.Label(g, text="", bg=PANEL2, fg=MUTED, font=SMALL,
                                 anchor="w", wraplength=200, justify="left")
        self.file_lbl.pack(fill=tk.X, pady=(6, 0))

    def _grp_arm(self, g):
        self._menu_sep(g, t("串口"))
        self.port_cb = ttk.Combobox(g, textvariable=self.port_var, width=32,
                                    state="readonly")
        self.port_cb.pack(fill=tk.X, pady=1)
        row = tk.Frame(g, bg=PANEL2)
        row.pack(fill=tk.X, pady=2)
        flat_button(row, t("刷新"), self.refresh_ports).pack(side=tk.LEFT)
        ttk.Combobox(row, textvariable=self.baud_var, width=8, state="readonly",
                     values=("115200", "921600", "57600")).pack(side=tk.LEFT, padx=4)
        self.conn_btn = flat_button(row, t("连接"), self.toggle_connect, "primary")
        self.conn_btn.pack(side=tk.RIGHT)
        self._menu_sep(g, t("手动控制"))
        for text, cmd, tone in (
                ("松扭矩（手动摆姿势）", lambda: self._tx({"T": 210, "cmd": 0}), "warn"),
                ("开扭矩", lambda: self._tx({"T": 210, "cmd": 1}), "ghost"),
                ("回固件初始位姿 T:100", self.arm_move_init, "ghost"),
                ("全部停止 T:123", self.arm_stop_all, "ghost")):
            self._menu_button(g, t(text), cmd, tone)
        self._menu_sep(g)
        self._menu_button(g, t("帮助…"), lambda: self.show_help("机械臂"))

    def _grp_motion(self, g):
        """整段流程共用的运动参数。块里不再各存一份 —— 套用一套数据。"""
        self._menu_sep(g, t("整段流程共用（前伸 + 位置移动 + 安全）"))
        self.motion_lbl = tk.Label(g, text="", bg=PANEL2, fg=TXT, font=SMALL,
                                   anchor="w", justify="left", wraplength=250)
        self.motion_lbl.pack(fill=tk.X, pady=(0, 4))
        self._menu_button(g, t("打开完整设置…"), self.edit_motion, "primary")
        self._menu_sep(g, t("常改的三个"))
        for label, key, lo, hi, step in (
                ("前伸速度 mm/s", "max_vel", 1.0, 300.0, 5.0),
                ("前伸比例（几何×）", "stroke_frac", 0.1, 1.0, 0.05),
                ("位置角速度 °/s", "joint_speed_deg_s", 1.0, 120.0, 1.0)):
            row = tk.Frame(g, bg=PANEL2)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=t(label), bg=PANEL2, fg=TXT, font=SMALL,
                     anchor="w").pack(side=tk.LEFT)
            v = tk.DoubleVar(value=self._motion_quick_get(key))
            self._quick_vars[key] = v
            _spin(row, v, lo, hi, step, 7).pack(side=tk.RIGHT)
            v.trace_add("write", lambda *a, k=key: self._motion_quick_set(k))
        ttk.Checkbutton(g, text=t("位置移动也做负载保护"),
                        variable=self.guard_load, command=self._motion_guard_set,
                        style="Menu.TCheckbutton").pack(fill=tk.X, pady=(4, 0))
        self._menu_sep(g)
        self._menu_button(g, t("帮助…"), lambda: self.show_help("运动调整"))

    def _grp_thermo(self, g):
        """热电偶：连接、刷新/记录间隔、导出。曲线和数码管在右边那一栏。"""
        self._menu_sep(g, t("串口"))
        self.tc_port_cb = ttk.Combobox(g, textvariable=self.tc_port_var, width=32,
                                       state="readonly")
        self.tc_port_cb.pack(fill=tk.X, pady=1)
        row = tk.Frame(g, bg=PANEL2)
        row.pack(fill=tk.X, pady=2)
        flat_button(row, t("刷新"), self.refresh_tc_ports).pack(side=tk.LEFT)
        ttk.Combobox(row, textvariable=self.tc_baud_var, width=8, state="readonly",
                     values=("115200", "9600", "921600")).pack(side=tk.LEFT, padx=4)
        self.tc_conn_btn = flat_button(
            row, t("断开") if self.thermo.is_open else t("连接"),
            self.toggle_thermo, "primary")
        self.tc_conn_btn.pack(side=tk.RIGHT)

        self._menu_sep(g, t("采样间隔"))
        for label, var, lo, hi, step in (
                ("数码管刷新 s", self.tc_refresh_s, 0.1, 10.0, 0.1),
                ("曲线记录 s", self.tc_record_s, 0.2, 3600.0, 0.5)):
            r = tk.Frame(g, bg=PANEL2)
            r.pack(fill=tk.X, pady=1)
            tk.Label(r, text=t(label), bg=PANEL2, fg=TXT, font=SMALL,
                     anchor="w").pack(side=tk.LEFT)
            _spin(r, var, lo, hi, step, 7).pack(side=tk.RIGHT)
        # 记录间隔改了要马上生效，不然得重新开始记录才认
        self.tc_record_s.trace_add("write", lambda *a: self._set_record_interval())

        self._menu_sep(g)
        for text, cmd, tone in (("导出温度记录…", self.temp_export, "primary"),
                                ("清空温度记录", self.temp_clear, "ghost")):
            self._menu_button(g, t(text), cmd, tone)
        ttk.Checkbutton(g, text=t("运行到温度判据时自动开始记录"),
                        variable=self.auto_record,
                        style="Menu.TCheckbutton").pack(fill=tk.X, pady=1)
        ttk.Checkbutton(g, text=t("显示温度面板"), variable=self.show_temp,
                        command=self._toggle_temp_dock,
                        style="Menu.TCheckbutton").pack(fill=tk.X, pady=1)
        self._menu_button(g, t("帮助…"), lambda: self.show_help("热电偶"))
        self.tc_raw_lbl = tk.Label(g, text="", bg=PANEL2, fg=MUTED, font=SMALL_MONO,
                                   anchor="w", wraplength=230, justify="left")
        self.tc_raw_lbl.pack(fill=tk.X, pady=(6, 0))

    def _grp_camera(self, g):
        """摄像头 + 延时摄影的参数。预览在右上角。"""
        self._menu_sep(g, t("设备"))
        row = tk.Frame(g, bg=PANEL2)
        row.pack(fill=tk.X, pady=1)
        tk.Label(row, text=t("编号"), bg=PANEL2, fg=TXT, font=SMALL).pack(side=tk.LEFT)
        _spin(row, self.cam_index, 0, 8, 1, 5).pack(side=tk.LEFT, padx=4)
        ttk.Combobox(row, textvariable=self.cam_res, width=10, state="readonly",
                     values=CAM.RESOLUTIONS).pack(side=tk.LEFT, padx=4)
        self.cam_conn_btn = flat_button(
            row, t("关闭") if self.camera.is_open else t("打开"),
            self.toggle_camera, "primary")
        self.cam_conn_btn.pack(side=tk.RIGHT)
        ttk.Checkbutton(g, text=t("用合成画面（没接摄像头时试流程）"),
                        variable=self.cam_fake,
                        style="Menu.TCheckbutton").pack(fill=tk.X, pady=1)

        self._menu_sep(g, t("延时摄影"))
        row = tk.Frame(g, bg=PANEL2)
        row.pack(fill=tk.X, pady=1)
        tk.Label(row, text=t("储存位置"), bg=PANEL2, fg=TXT,
                 font=SMALL).pack(side=tk.LEFT)
        flat_button(row, t("选…"), self.pick_shot_dir).pack(side=tk.RIGHT)
        self.cam_dir_lbl = tk.Label(g, textvariable=self.cam_dir, bg=PANEL2,
                                    fg=MUTED, font=SMALL_MONO, anchor="w",
                                    wraplength=250, justify="left")
        self.cam_dir_lbl.pack(fill=tk.X)
        for label, var, lo, hi, step in (
                ("拍摄间隔 s", self.cam_interval, 0.2, 3600.0, 1.0),
                ("总时长 s（0=不限）", self.cam_duration, 0.0, 864000.0, 60.0)):
            row = tk.Frame(g, bg=PANEL2)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=t(label), bg=PANEL2, fg=TXT, font=SMALL,
                     anchor="w").pack(side=tk.LEFT)
            _spin(row, var, lo, hi, step, 8).pack(side=tk.RIGHT)
        self.cam_interval.trace_add("write", lambda *a: self._sync_shot_params())
        self.cam_duration.trace_add("write", lambda *a: self._sync_shot_params())
        self.cam_dir.trace_add("write", lambda *a: self._sync_shot_params())
        ttk.Checkbutton(g, text=t("运行到摄影块时自动开始"), variable=self.auto_shot,
                        style="Menu.TCheckbutton").pack(fill=tk.X, pady=1)
        ttk.Checkbutton(g, text=t("显示摄像头预览"), variable=self.show_cam,
                        command=self._toggle_cam_pane,
                        style="Menu.TCheckbutton").pack(fill=tk.X, pady=1)
        self._menu_button(g, t("打开输出目录"), self.open_shot_dir)
        self._menu_button(g, t("帮助…"), lambda: self.show_help("摄像头"))

    def _grp_run(self, g):
        """运行区：单独一行、常显。急停永远在同一个位置，不藏在任何菜单里。

        按钮之间留的空是有意的：**"停止"和"急停"点错的代价完全不一样**
        （前者跑完当前这步才收工，后者当场停住），所以急停单独隔开一段。
        """
        self.run_btn = flat_button(g, t("▶  运行  (F5)"), self.run_program,
                                   "primary", big=True)
        self.run_btn.pack(side=tk.LEFT, padx=(12, 10))
        flat_button(g, t("空跑"), lambda: self.run_program(dry=True), big=True
                    ).pack(side=tk.LEFT, padx=10)
        self.pause_btn = flat_button(g, t("暂停"), self.toggle_pause, big=True)
        self.pause_btn.pack(side=tk.LEFT, padx=10)
        flat_button(g, t("停止"), self.stop_program, "warn", big=True).pack(
            side=tk.LEFT, padx=10)
        tk.Frame(g, bg=LINE, width=1).pack(side=tk.LEFT, fill=tk.Y, padx=22, pady=2)
        flat_button(g, t("■  急停  (Esc)"), self.estop, "danger", big=True).pack(
            side=tk.LEFT, padx=4)
        flat_button(g, t("清除运行状态"), self.clear_states).pack(side=tk.RIGHT,
                                                                  padx=14)

    def _grp_view(self, g):
        self._menu_sep(g, t("语言"))
        row = tk.Frame(g, bg=PANEL2)
        row.pack(fill=tk.X, pady=1)
        for name in ("中文", "English"):
            ttk.Radiobutton(row, text=name, value=name, variable=self.lang_var,
                            command=lambda nm=name: self.set_language(nm),
                            style="Menu.TRadiobutton").pack(side=tk.LEFT,
                                                            padx=(0, 10))
        self._menu_sep(g, t("界面字号"))
        row = tk.Frame(g, bg=PANEL2)
        row.pack(fill=tk.X, pady=1)
        for name in FONT_STEPS:
            ttk.Radiobutton(row, text=t(name), value=name, variable=self.font_var,
                            command=lambda nm=name: self.set_ui_font(nm),
                            style="Menu.TRadiobutton").pack(side=tk.LEFT, padx=(0, 8))
        self._menu_sep(g)
        for text, cmd, tone in (("一键整理", self.tidy, "primary"),
                                ("按画布位置重排顺序", self.reorder_by_pos, "ghost"),
                                ("回到左上", lambda: (self.canvas.xview_moveto(0),
                                                      self.canvas.yview_moveto(0)),
                                 "ghost")):
            self._menu_button(g, t(text), cmd, tone)
        self._menu_sep(g)
        for label, var, cmd in (("网格吸附", self.snap, None),
                                ("拖动后按落点排顺序", self.auto_order, None),
                                ("块内显示参数摘要", self.show_summary, self._redraw)):
            ttk.Checkbutton(g, text=t(label), variable=var, command=cmd,
                            style="Menu.TCheckbutton").pack(fill=tk.X, pady=1)
        self._menu_sep(g)
        self._menu_button(g, t("帮助…"), lambda: self.show_help("视图"))

    # ------------------------------------------------------------ 主体

    def _build_body(self):
        body = tk.Frame(self, bg=BG)
        body.pack(fill=tk.BOTH, expand=True)

        # ---- 左：指令块 + 机械臂当前参数 ----
        left = tk.Frame(body, bg=PANEL, width=LEFT_W)
        left.pack(side=tk.LEFT, fill=tk.Y)
        left.pack_propagate(False)
        tk.Label(left, text=t("指令块"), bg=PANEL, fg=ACCENT, font=UI_BOLD,
                 anchor="w", padx=12, pady=8).pack(fill=tk.X)
        for kind in SQ.MOTION_KINDS:
            self._palette_card(left, kind)
        tk.Label(left, text=t("轨道（不动机械臂，只开关记录）"), bg=PANEL, fg=MUTED,
                 font=SMALL, anchor="w", padx=12).pack(fill=tk.X, pady=(6, 2))
        for kind in SQ.TRACK_KINDS:
            self._palette_card(left, kind)
        # 参数面板钉在左栏底部，中间留给提示文字 —— 窗口再矮也不会把它挤掉
        self._build_live(left)
        tk.Frame(left, bg=LINE, height=1).pack(side=tk.BOTTOM, fill=tk.X, pady=8)
        tk.Frame(left, bg=LINE, height=1).pack(fill=tk.X, pady=8)
        tk.Label(left, text=t("拖块到画布，拖到两块中间＝插进那一步；右键块改参数。"),
                 bg=PANEL, fg=MUTED, font=SMALL, justify="left", anchor="nw",
                 padx=12, wraplength=LEFT_W - 28).pack(fill=tk.BOTH, expand=True)

        # ---- 右：摄像头 + 温度 ----
        self._build_right_dock(body)

        # ---- 中：画布 ----
        mid = tk.Frame(body, bg=BG)
        mid.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(mid, bg=BG, highlightthickness=0)
        vs = ttk.Scrollbar(mid, orient=tk.VERTICAL, command=self.canvas.yview,
                           style="Thin.Vertical.TScrollbar")
        hs = ttk.Scrollbar(mid, orient=tk.HORIZONTAL, command=self.canvas.xview,
                           style="Thin.Horizontal.TScrollbar")
        self.canvas.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
        vs.pack(side=tk.RIGHT, fill=tk.Y)
        hs.pack(side=tk.BOTTOM, fill=tk.X)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.canvas.bind("<Button-1>", self._on_canvas_press)
        self.canvas.bind("<B1-Motion>", self._on_canvas_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_canvas_release)
        self.canvas.bind("<Double-Button-1>", self._on_canvas_double)
        self.canvas.bind("<Button-3>", self._on_canvas_right)
        self.canvas.bind("<MouseWheel>",
                         lambda e: self.canvas.yview_scroll(-e.delta // 120, "units"))
        self.canvas.bind("<Shift-MouseWheel>",
                         lambda e: self.canvas.xview_scroll(-e.delta // 120, "units"))
        self.canvas.bind("<Configure>", lambda e: self._redraw())

    def _palette_card(self, parent, kind):
        # 六个块要挤进左栏，卡片压紧一点
        col = KIND_COLOR[kind]
        card = tk.Frame(parent, bg=PANEL2, cursor="hand2")
        card.pack(fill=tk.X, padx=10, pady=2)
        tk.Frame(card, bg=col, width=4).pack(side=tk.LEFT, fill=tk.Y)
        inner = tk.Frame(card, bg=PANEL2, padx=8, pady=3)
        inner.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        a = tk.Label(inner, text=t(SQ.KIND_LABEL[kind]), bg=PANEL2, fg=col,
                     font=UI_BOLD, anchor="w")
        a.pack(fill=tk.X)
        h = tk.Label(inner, text=t(KIND_HINT[kind]), bg=PANEL2, fg=MUTED, font=SMALL,
                     anchor="w", wraplength=LEFT_W - 50, justify="left")
        h.pack(fill=tk.X)
        for w in (card, inner, a, h):
            w.bind("<ButtonPress-1>", lambda e, k=kind: self._palette_press(k))
            w.bind("<B1-Motion>", self._palette_motion)
            w.bind("<ButtonRelease-1>", self._palette_release)
            w.bind("<Double-Button-1>", lambda e, k=kind: self._append(k))

    # ---- 左栏：机械臂当前参数 ----

    def _build_live(self, parent):
        """左栏下方的"机械臂当前参数"，加粗高亮，随反馈刷新。

        放在这里而不是底部状态栏：编流程的时候眼睛在左边和画布上，
        底部那一行离得远、字又小，想查当前角度得扫一遍窗口。
        """
        box = tk.Frame(parent, bg=PANEL2)
        box.pack(side=tk.BOTTOM, fill=tk.X, padx=10, pady=(0, 10))
        tk.Frame(box, bg=ACCENT, width=4).pack(side=tk.LEFT, fill=tk.Y)
        inner = tk.Frame(box, bg=PANEL2, padx=8, pady=8)
        inner.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        head = tk.Frame(inner, bg=PANEL2)
        head.pack(fill=tk.X, pady=(0, 4))
        tk.Label(head, text=t("机械臂当前参数"), bg=PANEL2, fg=ACCENT, font=UI_BOLD,
                 anchor="w").pack(side=tk.LEFT)
        self.live_dot = tk.Label(head, text="●", bg=PANEL2, fg=MUTED, font=SMALL)
        self.live_dot.pack(side=tk.RIGHT)

        self.live = {}
        for key, label in LIVE_AXES:
            row = tk.Frame(inner, bg=PANEL2)
            row.pack(fill=tk.X)
            tk.Label(row, text=t(label), bg=PANEL2, fg=MUTED, font=SMALL, width=5,
                     anchor="w").pack(side=tk.LEFT)
            v = tk.Label(row, text="--", bg=PANEL2, fg=HI, font=LIVE_FONT,
                         anchor="e", width=9)
            v.pack(side=tk.RIGHT)
            self.live[key] = v
        tk.Frame(inner, bg=LINE, height=1).pack(fill=tk.X, pady=5)
        for key, label in (("sigma", "Σ 姿态"), ("tit", "tit 倾角"),
                           ("load", "负载 / 母线")):
            row = tk.Frame(inner, bg=PANEL2)
            row.pack(fill=tk.X)
            tk.Label(row, text=t(label), bg=PANEL2, fg=MUTED, font=SMALL,
                     anchor="w").pack(side=tk.LEFT)
            v = tk.Label(row, text="--", bg=PANEL2, fg=TXT, font=SMALL_MONO,
                         anchor="e")
            v.pack(side=tk.RIGHT)
            self.live[key] = v
        self.live_xyz = tk.Label(inner, text=t("末端 xyz  --"), bg=PANEL2, fg=MUTED,
                                 font=SMALL_MONO, anchor="w")
        self.live_xyz.pack(fill=tk.X, pady=(5, 0))
        self._live_offline()

    def _live_offline(self):
        self.live_dot.config(fg=MUTED)
        for v in self.live.values():
            v.config(text="--")
        self.live_xyz.config(text=t("末端 xyz  --"))

    def _update_live(self, fb):
        """按一帧 T:1051 刷新左栏的参数。字段名见 roarm_m3.feedback 的注释。"""
        self.live_dot.config(fg=OK)
        for key, _ in LIVE_AXES:
            self.live[key].config(
                text=f"{float(fb.get(SQ.FB_KEY[key], 0.0)) * SQ.DEG:+.2f}°")
        sig = sum(float(fb.get(SQ.FB_KEY[k], 0.0))
                  for k in ("shoulder", "elbow", "wrist")) * SQ.DEG
        self.live["sigma"].config(text=f"{sig:+.2f}°")
        # tit = qs+qe+qw-90°，"姿态恒定"就是这个数不变（见 AGENTS.md）
        self.live["tit"].config(text=f"{sig - 90.0:+.2f}°")
        # base 的负载字段在这台机器上恒为 0，峰值只看肩/肘/腕
        peak = max((abs(float(fb.get(k, 0.0))) for k in ("tS", "tE", "tT")),
                   default=0.0)
        self.live["load"].config(
            text=f"{peak:.0f}  /  {float(fb.get('v', 0)) / 100.0:.1f}V",
            fg=WARN if peak > 200 else TXT)
        self.live_xyz.config(text=t("末端 xyz  {x}, {y}, {z}").format(
            x=f"{float(fb.get('x', 0)):.0f}", y=f"{float(fb.get('y', 0)):.0f}",
            z=f"{float(fb.get('z', 0)):.0f}"))

    def _fb_joints_deg(self):
        return {a: float(self.fb.get(SQ.FB_KEY[a], 0.0)) * SQ.DEG for a in SQ.AXES}

    # ------------------------------------------------------ 右栏（摄像头+温度）

    def _build_right_dock(self, body):
        """右栏：上半摄像头预览，下半温度监测，中间的分隔条可以拖。

        为什么单独占一栏而不是塞进底部日志区：曲线和画面要一直看着，
        而日志是滚动的，一有事件就被顶走。
        """
        outer = tk.Frame(body, bg=PANEL, width=DOCK_W)
        outer.pack(side=tk.RIGHT, fill=tk.Y)
        outer.pack_propagate(False)
        self.right_dock = outer
        pane = tk.PanedWindow(outer, orient=tk.VERTICAL, bg=LINE, bd=0,
                              sashwidth=6, sashrelief=tk.FLAT, showhandle=False)
        pane.pack(fill=tk.BOTH, expand=True)
        self.right_pane = pane
        self._build_cam_pane(pane)
        self._build_temp_pane(pane)

    def _build_cam_pane(self, pane):
        f = tk.Frame(pane, bg=PANEL)
        pane.add(f, minsize=int(150 * SCALE), height=int(250 * SCALE),
                 stretch="always")
        self.cam_pane = f

        head = tk.Frame(f, bg=PANEL)
        head.pack(fill=tk.X, padx=12, pady=(8, 4))
        tk.Label(head, text=t("摄像头 / 延时摄影"), bg=PANEL, fg=ACCENT, font=UI_BOLD,
                 anchor="w").pack(side=tk.LEFT)
        self.cam_state_lbl = tk.Label(head, text="● " + t("未打开"), bg=PANEL,
                                      fg=MUTED, font=SMALL)
        self.cam_state_lbl.pack(side=tk.RIGHT)

        self.cam_view = tk.Canvas(f, bg="#05080c", height=int(170 * SCALE),
                                  highlightthickness=1, highlightbackground=LINE)
        self.cam_view.pack(fill=tk.BOTH, expand=True, padx=12)
        self.cam_view.bind("<Configure>", lambda e: self._draw_cam())

        bar = tk.Frame(f, bg=PANEL)
        bar.pack(fill=tk.X, padx=12, pady=(6, 0))
        self.shot_btn = flat_button(bar, "▶ " + t("开始"), self.shot_start, "primary")
        self.shot_btn.pack(side=tk.LEFT)
        flat_button(bar, t("暂停"), self.shot_pause).pack(side=tk.LEFT, padx=5)
        flat_button(bar, "■ " + t("终止"), self.shot_stop, "warn").pack(side=tk.LEFT)
        flat_button(bar, t("目录"), self.open_shot_dir).pack(side=tk.RIGHT)
        self.shot_lbl = tk.Label(f, text=t("未开始拍摄"), bg=PANEL, fg=MUTED,
                                 font=SMALL, anchor="w")
        self.shot_lbl.pack(fill=tk.X, padx=12, pady=(4, 8))

    def _build_temp_pane(self, pane):
        dock = tk.Frame(pane, bg=PANEL)
        pane.add(dock, minsize=int(240 * SCALE), stretch="always")
        self.temp_dock = dock

        head = tk.Frame(dock, bg=PANEL)
        head.pack(fill=tk.X, padx=12, pady=(8, 4))
        tk.Label(head, text=t("温度监测"), bg=PANEL, fg=ACCENT, font=UI_BOLD,
                 anchor="w").pack(side=tk.LEFT)
        self.tc_state_lbl = tk.Label(head, text="● " + t("未连接"), bg=PANEL,
                                     fg=MUTED, font=SMALL)
        self.tc_state_lbl.pack(side=tk.RIGHT)

        # ---- 模拟数码管 ----
        self.led = tk.Canvas(dock, bg=LED_BG, height=int(104 * SCALE),
                             highlightthickness=1, highlightbackground=LINE)
        self.led.pack(fill=tk.X, padx=12)
        self.led.bind("<Configure>", lambda e: self._draw_led())
        self.tc_info_lbl = tk.Label(dock, text="", bg=PANEL, fg=MUTED,
                                    font=SMALL_MONO, anchor="w")
        self.tc_info_lbl.pack(fill=tk.X, padx=12, pady=(3, 6))

        # ---- 播放器那三个键 ----
        bar = tk.Frame(dock, bg=PANEL)
        bar.pack(fill=tk.X, padx=12)
        self.rec_btn = flat_button(bar, t("▶ 开始记录"), self.temp_record_start,
                                   "primary")
        self.rec_btn.pack(side=tk.LEFT)
        self.rec_pause_btn = flat_button(bar, t("暂停"), self.temp_record_pause)
        self.rec_pause_btn.pack(side=tk.LEFT, padx=5)
        flat_button(bar, t("■ 终止"), self.temp_record_stop, "warn").pack(side=tk.LEFT)
        flat_button(bar, t("导出…"), self.temp_export).pack(side=tk.RIGHT)
        self.rec_lbl = tk.Label(dock, text=t("未开始记录"), bg=PANEL, fg=MUTED,
                                font=SMALL, anchor="w")
        self.rec_lbl.pack(fill=tk.X, padx=12, pady=(4, 6))

        # ---- 曲线 ----
        self.chart = tk.Canvas(dock, bg=BG, highlightthickness=1,
                               highlightbackground=LINE)
        self.chart.pack(fill=tk.BOTH, expand=True, padx=12, pady=(0, 12))
        self.chart.bind("<Configure>", lambda e: self._draw_chart())

    def _toggle_cam_pane(self):
        if self.show_cam.get():
            self.right_pane.add(self.cam_pane, before=self.temp_dock,
                                minsize=int(150 * SCALE), height=int(250 * SCALE),
                                stretch="always")
            self._draw_cam()
        else:
            self.right_pane.forget(self.cam_pane)

    def _toggle_temp_dock(self):
        if self.show_temp.get():
            self.right_pane.add(self.temp_dock, minsize=int(240 * SCALE),
                                stretch="always")
            self._draw_led()
            self._draw_chart()
        else:
            self.right_pane.forget(self.temp_dock)

    # ---- 数码管 ----

    # 七段：a上 b右上 c右下 d下 e左下 f左上 g中
    SEG = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc",
           "5": "afgcd", "6": "afgedc", "7": "abc", "8": "abcdefg",
           "9": "abcdfg", "-": "g", " ": ""}

    def _seg_digit(self, cv, x, y, w, h, ch):
        """画一个七段数码管字符。灭段不画成全黑，留一点余辉，像真的 LED。"""
        on = self.SEG.get(ch, "")
        s = max(3.0, h * 0.11)              # 段宽
        m = s * 0.5
        x2, y2, ym = x + w, y + h, y + h / 2.0
        polys = {
            "a": [(x + m, y), (x2 - m, y), (x2 - s, y + s), (x + s, y + s)],
            "b": [(x2, y + m), (x2, ym - m * 0.6), (x2 - s, ym - m), (x2 - s, y + s)],
            "c": [(x2, ym + m * 0.6), (x2, y2 - m), (x2 - s, y2 - s), (x2 - s, ym + m)],
            "d": [(x + m, y2), (x2 - m, y2), (x2 - s, y2 - s), (x + s, y2 - s)],
            "e": [(x, ym + m * 0.6), (x + s, ym + m), (x + s, y2 - s), (x, y2 - m)],
            "f": [(x, y + m), (x + s, y + s), (x + s, ym - m), (x, ym - m * 0.6)],
            "g": [(x + m, ym), (x + s, ym - m * 0.7), (x2 - s, ym - m * 0.7),
                  (x2 - m, ym), (x2 - s, ym + m * 0.7), (x + s, ym + m * 0.7)],
        }
        for name, pts in polys.items():
            cv.create_polygon(pts, fill=LED_ON if name in on else LED_OFF,
                              outline="")

    def _draw_led(self):
        cv = getattr(self, "led", None)
        if cv is None:
            return
        cv.delete("all")
        w = cv.winfo_width() or int(348 * SCALE)
        h = cv.winfo_height() or int(104 * SCALE)
        temp, age = (self.thermo.read() if self.thermo.is_open
                     else (None, float("inf")))
        live = temp is not None and age < 5.0
        txt = "---.-" if not live else (f"{temp:.0f}" if abs(temp) >= 1000
                                        else f"{temp:.1f}")
        cells = [c for c in txt if c != "."]
        dot_after = (len([c for c in txt[:txt.index(".")] if c != "."]) - 1
                     if "." in txt else -1)
        n = max(5, len(cells))
        pad = n - len(cells)
        cells = [" "] * pad + cells
        dot_after += pad
        gap = 8 * SCALE
        cw = min(46.0 * SCALE, (w - 124 * SCALE - gap * (n - 1)) / n)
        chh = min(h - 26 * SCALE, cw * 1.85)
        x0, y0 = 14 * SCALE, (h - chh) / 2.0
        for i, c in enumerate(cells):
            x = x0 + i * (cw + gap)
            self._seg_digit(cv, x, y0, cw, chh, c)
            if i == dot_after:
                r = max(2.5, cw * 0.09)
                cx, cy = x + cw + gap * 0.5, y0 + chh
                cv.create_oval(cx - r, cy - r, cx + r, cy + r,
                               fill=LED_ON if live else LED_OFF, outline="")
        cv.create_text(w - 62 * SCALE, h / 2 - 10, text="℃",
                       fill=LED_ON if live else LED_OFF,
                       font=(MONO_FAMILY, int(18 * FONT_SCALE), "bold"), anchor="w")
        rate = self.thermo.trend(60.0) * 60.0 if live else 0.0
        arrow = "▲" if rate > 0.5 else ("▼" if rate < -0.5 else "■")
        col = WARN if rate > 0.5 else (ACCENT2 if rate < -0.5 else MUTED)
        cv.create_text(w - 66 * SCALE, h / 2 + 16, text=f"{arrow}{abs(rate):.1f}/min",
                       fill=col, font=SMALL_MONO, anchor="w")

    # ---- 温度记录：播放器那三个键 ----

    def temp_record_start(self):
        if not self.thermo.is_open:
            messagebox.showwarning(t("没连热电偶"),
                                   t("先在「热电偶」菜单里连接。"), parent=self)
            return
        if self.recorder.state == TC.TempRecorder.ST_PAUSE:
            self.recorder.resume()
            self.log(t("温度记录：继续"), "sys")
        else:
            if self.recorder.count and not messagebox.askyesno(
                    t("重新开始记录"),
                    t("已经记了 {n} 条，重新开始会清掉它们。要不要先导出？"
                      "（选否 = 直接重新开始）").format(n=self.recorder.count),
                    parent=self):
                return
            self.recorder.interval_s = max(0.2, float(self.tc_record_s.get()))
            self.recorder.start()
            self.log(t("温度记录：开始（每 {s}s 一条）").format(
                s=f"{self.recorder.interval_s:g}"), "sys")
        self._update_rec_ui()

    def temp_record_pause(self):
        if self.recorder.state == TC.TempRecorder.ST_IDLE:
            return
        self.recorder.toggle_pause()
        paused = self.recorder.state == TC.TempRecorder.ST_PAUSE
        self.log(t("温度记录：") + (t("暂停") if paused else t("继续")), "sys")
        self._update_rec_ui()

    def temp_record_stop(self):
        if self.recorder.state == TC.TempRecorder.ST_IDLE:
            return
        self.recorder.stop()
        self.log(t("温度记录：终止，共 {n} 条（{d}）。数据留着，可以导出。").format(
            n=self.recorder.count, d=TC.hms(self.recorder.duration_s)), "sys")
        self._update_rec_ui()

    def temp_clear(self):
        if self.recorder.count and not messagebox.askyesno(
                t("清空"), t("要丢掉已经记的 {n} 条数据吗？").format(
                    n=self.recorder.count), parent=self):
            return
        self.recorder.clear()
        self._chart_dirty = True
        self._update_rec_ui()
        self._draw_chart()

    def temp_export(self):
        if not self.recorder.count:
            messagebox.showinfo(t("没有数据"), t("还没有记录到温度。"), parent=self)
            return
        path = filedialog.asksaveasfilename(
            title=t("导出温度记录"), defaultextension=".xlsx",
            initialfile=time.strftime("temp_%Y%m%d_%H%M%S.xlsx"),
            filetypes=[("Excel", "*.xlsx"), ("CSV", "*.csv")])
        if not path:
            return
        try:
            n = self.recorder.export(path)
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("导出失败"), str(exc), parent=self)
            return
        self.log(t("已导出 {n} 条温度记录 -> {p}").format(n=n, p=path), "sys")

    def _set_record_interval(self):
        try:
            self.recorder.interval_s = max(0.2, float(self.tc_record_s.get()))
        except (tk.TclError, ValueError):
            pass

    def _update_rec_ui(self):
        st = self.recorder.state
        self.rec_btn.config(text=t("▶ 继续") if st == TC.TempRecorder.ST_PAUSE
                            else t("▶ 开始记录"))
        if st == TC.TempRecorder.ST_REC:
            txt = t("● 记录中  {n} 点  {d}").format(
                n=self.recorder.count, d=TC.hms(self.recorder.duration_s))
            col = ERR
        elif st == TC.TempRecorder.ST_PAUSE:
            txt, col = t("暂停中  {n} 点").format(n=self.recorder.count), WARN
        elif self.recorder.count:
            txt = t("■ 已终止  {n} 点  {d}  可导出").format(
                n=self.recorder.count, d=TC.hms(self.recorder.duration_s))
            col = MUTED
        else:
            txt, col = t("未开始记录"), MUTED
        self.rec_lbl.config(text=txt, fg=col)

    def _auto_start_record(self):
        """流程跑到温度判据那一步时调一下：没在记就开始记。

        暂停中的按"继续"处理，不清数据；空闲中的开新的一段（旧数据在开跑前的
        确认框里已经提醒过会被清掉）。这条路径**不弹任何对话框** ——
        无人值守跑一夜不能卡在弹窗上。
        """
        if not self.auto_record.get() or not self.thermo.is_open:
            return
        st = self.recorder.state
        if st == TC.TempRecorder.ST_REC:
            return
        if st == TC.TempRecorder.ST_PAUSE:
            self.recorder.resume()
            self.log(t("温度记录：跑到温度判据，自动继续记录"), "sys")
        else:
            self.recorder.interval_s = max(0.2, float(self.tc_record_s.get()))
            self.recorder.start()
            self.log(t("温度记录：跑到温度判据，自动开始记录（每 {s}s 一条）").format(
                s=f"{self.recorder.interval_s:g}"), "sys")
        self._update_rec_ui()

    # ---- 温度曲线 ----

    def _draw_chart(self):
        """自动缩放的温度曲线。运行中还会把温度判据带画成一条阴影。"""
        cv = getattr(self, "chart", None)
        if cv is None:
            return
        cv.delete("all")
        W = cv.winfo_width() or int(348 * SCALE)
        H = cv.winfo_height() or int(260 * SCALE)
        rows = self.recorder.rows
        if not rows:
            cv.create_text(W / 2, H / 2, text=t("点 ▶ 开始记录 画温度曲线"),
                           fill=MUTED, font=SMALL)
            return
        x0, x1 = 46 * SCALE, max(56 * SCALE, W - 12 * SCALE)
        y0, y1 = 14 * SCALE, max(24 * SCALE, H - 26 * SCALE)
        tmax = max(rows[-1][1], 1e-6)
        temps = [r[2] for r in rows]
        lo, hi = min(temps), max(temps)
        g = self.gate_view
        if g:                       # 判据带也要在图里，不然看不出"到没到"
            lo, hi = min(lo, g["lo"]), max(hi, g["hi"])
        if hi - lo < 1.0:           # 温度平的时候别把 0.25℃ 的台阶放大成满屏锯齿
            mid = (hi + lo) / 2.0
            lo, hi = mid - 0.5, mid + 0.5
        pad = (hi - lo) * 0.08
        lo, hi = lo - pad, hi + pad

        def px(v):
            return x0 + (x1 - x0) * (v / tmax)

        def py(v):
            return y1 - (y1 - y0) * ((v - lo) / (hi - lo))

        # 量程窄的时候整数刻度会印出好几个一样的数字，按跨度选小数位
        span = hi - lo
        dec = 0 if span >= 20 else (1 if span >= 2 else 2)
        for i in range(5):
            v = lo + span * i / 4.0
            y = py(v)
            cv.create_line(x0, y, x1, y, fill=LINE)
            cv.create_text(x0 - 5, y, text=f"{v:.{dec}f}", fill=MUTED,
                           font=SMALL_MONO, anchor="e")
            tt = tmax * i / 4.0
            x = px(tt)
            cv.create_line(x, y0, x, y1, fill=LINE)
            # 两头的时间标签贴着边画，不然会被裁掉
            cv.create_text(x, y1 + 4, text=TC.hms(tt), fill=MUTED, font=SMALL_MONO,
                           anchor="nw" if i == 0 else ("ne" if i == 4 else "n"))
        if g:
            cv.create_rectangle(x0, py(g["hi"]), x1, py(g["lo"]),
                                fill="#15302a", outline="")
            cv.create_line(x0, py(g["target"]), x1, py(g["target"]),
                           fill=OK, dash=(4, 3))
            cv.create_text(x0 + 5, py(g["target"]) - 9,
                           text=t("目标 {t}℃").format(t=f"{g['target']:g}"),
                           fill=OK, font=SMALL_MONO, anchor="w")
        # 曲线本身按像素抽稀，几万个点也能实时重画
        step = max(1, len(rows) // max(1, int(x1 - x0) * 2))
        pts = []
        for r in rows[::step]:
            pts.extend((px(r[1]), py(r[2])))
        if len(pts) >= 4:
            cv.create_line(*pts, fill=ACCENT, width=2)
        cv.create_oval(px(rows[-1][1]) - 3, py(rows[-1][2]) - 3,
                       px(rows[-1][1]) + 3, py(rows[-1][2]) + 3,
                       fill=ACCENT, outline="")
        cv.create_text(x0 + 4, y0 - 12, anchor="nw", font=SMALL_MONO, fill=MUTED,
                       text=t("{n} 点  {lo}~{hi}℃").format(
                           n=len(rows), lo=f"{min(temps):.1f}", hi=f"{max(temps):.1f}"))

    def _temp_tick(self):
        """按刷新间隔更新数码管、喂记录器、重画曲线。"""
        try:
            if self.thermo.is_open:
                snap = self.thermo.snapshot()
                fresh = snap["temp"] is not None and snap["age"] < 5.0
                self.tc_state_lbl.config(
                    text=f"● {self.thermo.port}" if fresh else "● " + t("无数据"),
                    fg=OK if fresh else WARN)
                self.tc_info_lbl.config(
                    text=f"{snap['rate']:5.1f}Hz  {t('年龄')} "
                         f"{min(snap['age'], 99):4.1f}s  {t('坏行')} {snap['bad']}  "
                         f"{t('已收')} {snap['n']}")
                if getattr(self, "tc_raw_lbl", None) is not None:
                    self.tc_raw_lbl.config(
                        text=t("最近一行: ") + (self.thermo.last_raw or "—"))
                if self.recorder.tick(snap["temp"]):
                    self._chart_dirty = True
            else:
                self.tc_state_lbl.config(text="● " + t("未连接"), fg=MUTED)
            if self.show_temp.get():
                self._draw_led()
                self._update_rec_ui()
                if self._chart_dirty:
                    self._chart_dirty = False
                    self._draw_chart()
        finally:
            try:
                dt = min(float(self.tc_refresh_s.get()),
                         float(self.tc_record_s.get()))
            except (tk.TclError, ValueError):
                dt = 0.5
            self.after(max(50, int(dt * 1000)), self._temp_tick)

    def refresh_tc_ports(self):
        """列可用串口。机械臂占着的那个排掉，免得把手臂的口当成热电偶打开。"""
        busy = self.arm.port if (self.arm is not None and self.arm.is_open) else None
        items, self._tc_port_map = [], {}
        for dev, label in TC.find_thermo_ports(exclude=(busy,) if busy else ()):
            items.append(label)
            self._tc_port_map[label] = dev
        self.tc_port_cb["values"] = items
        if items and self.tc_port_var.get() not in items:
            self.tc_port_var.set(items[0])
        self.log(t("热电偶：发现 {n} 个可用串口").format(n=len(items))
                 + (t("（机械臂占着 {p}）").format(p=busy) if busy else ""), "sys")

    def toggle_thermo(self):
        if self.thermo.is_open:
            self.thermo.close()
            self.tc_conn_btn.config(text=t("连接"))
            self._draw_led()
            return
        label = self.tc_port_var.get()
        port = self._tc_port_map.get(label, label.split(" ")[0] if label else None)
        if not port:
            messagebox.showwarning(t("没有串口"), t("先选一个串口。"), parent=self)
            return
        try:
            self.thermo.connect(port, int(self.tc_baud_var.get()))
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("热电偶连接失败"), str(exc), parent=self)
            self.log(t("热电偶连接失败：{e}").format(e=exc), "err")
            return
        self.tc_conn_btn.config(text=t("断开"))
        self.log(t("提示：打开串口会复位 ESP32，板子自己的毫秒计时从头开始；"
                   "曲线用的是电脑时钟，不受影响。"), "sys")

    def _temp_source(self):
        """给执行引擎用的温度源：(温度℃, 数据年龄秒)。"""
        return self.thermo.read()

    def _temp_ready_problems(self):
        """开跑前的温度链路自检。返回一串"为什么不能开始"，空 = 可以跑。"""
        try:
            interval = float(self.tc_record_s.get())
        except (tk.TclError, ValueError):
            interval = None
        return TC.readiness_problems(
            self.thermo, self.recorder, self.program.needs_temp(),
            auto_record=bool(self.auto_record.get()), interval_s=interval)

    # ---------------------------------------------------------- 摄像头

    def toggle_camera(self):
        if self.camera.is_open:
            self.shots.stop()
            self.camera.close()
            self.cam_conn_btn.config(text=t("打开"))
            self._draw_cam()
            return
        try:
            self.camera.open(int(self.cam_index.get()), self.cam_res.get(),
                             backend="fake" if self.cam_fake.get() else None)
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("打不开摄像头"), str(exc), parent=self)
            self.log(t("摄像头打开失败：{e}").format(e=exc), "err")
            return
        self.cam_conn_btn.config(text=t("关闭"))

    def pick_shot_dir(self):
        path = filedialog.askdirectory(title=t("延时摄影存到哪儿"),
                                       initialdir=self.cam_dir.get() or ".")
        if path:
            self.cam_dir.set(path)

    def open_shot_dir(self):
        path = self.shots.session_dir or self.cam_dir.get()
        try:
            os.makedirs(path, exist_ok=True)
            os.startfile(path)                          # noqa: S606
        except Exception as exc:                        # noqa: BLE001
            messagebox.showinfo(t("打不开目录"), f"{path}\n{exc}", parent=self)

    def _sync_shot_params(self):
        try:
            self.shots.interval_s = max(0.2, float(self.cam_interval.get()))
            self.shots.duration_s = max(0.0, float(self.cam_duration.get()))
        except (tk.TclError, ValueError):
            pass
        self.shots.out_dir = self.cam_dir.get() or self.shots.out_dir

    def shot_start(self):
        if not self.camera.is_open:
            messagebox.showwarning(t("没开摄像头"), t("先在「摄像头」菜单里打开。"),
                                   parent=self)
            return
        if self.shots.state == CAM.Timelapse.ST_PAUSE:
            self.shots.resume()
            self.log(t("延时摄影：继续"), "sys")
        else:
            self._sync_shot_params()
            d = self.shots.start()
            self.log(t("延时摄影：开始，{info}  ->  {dir}").format(
                info=self.shots.describe(), dir=d), "sys")
        self._update_shot_ui()

    def shot_pause(self):
        if self.shots.state == CAM.Timelapse.ST_IDLE:
            return
        self.shots.toggle_pause()
        self.log(t("延时摄影：") + (t("暂停") if self.shots.state ==
                                   CAM.Timelapse.ST_PAUSE else t("继续")), "sys")
        self._update_shot_ui()

    def shot_stop(self):
        if self.shots.state == CAM.Timelapse.ST_IDLE:
            return
        idx = self.shots.stop()
        self.log(t("延时摄影：终止，共 {n} 张").format(n=self.shots.count)
                 + (t("，索引表 {p}").format(p=idx) if idx else ""), "sys")
        self._update_shot_ui()

    def _draw_cam(self):
        """画预览。没开摄像头 / 没装 opencv 就把原因写在画面里。"""
        cv = getattr(self, "cam_view", None)
        if cv is None:
            return
        cv.delete("all")
        W = max(1, cv.winfo_width())
        H = max(1, cv.winfo_height())
        frame, age = self.camera.latest()
        if frame is None:
            msg = (t("摄像头没打开（「摄像头」菜单）") if not self.camera.is_open
                   else t("没有画面…"))
            if self.camera.last_error:
                msg += "\n" + self.camera.last_error
            cv.create_text(W / 2, H / 2, text=msg, fill=MUTED, font=SMALL,
                           width=W - 24, justify="center")
            self._cam_img = None
            return
        try:
            from PIL import Image, ImageTk
        except ImportError:
            cv.create_text(W / 2, H / 2, text=t("没装 Pillow，画不了预览"),
                           fill=WARN, font=SMALL)
            return
        h, w = frame.shape[:2]
        k = min(W / w, H / h)
        im = Image.fromarray(frame).resize((max(1, int(w * k)), max(1, int(h * k))))
        self._cam_img = ImageTk.PhotoImage(im)
        cv.create_image(W / 2, H / 2, image=self._cam_img)
        if self.shots.state == CAM.Timelapse.ST_REC:
            cv.create_oval(14, 12, 24, 22, fill=ERR, outline="")
            cv.create_text(30, 17, anchor="w", text="REC", fill=ERR, font=SMALL_MONO)
        if age > 2.0:
            cv.create_text(W / 2, H - 12, text=t("画面停了 {s}s").format(s=f"{age:.0f}"),
                           fill=WARN, font=SMALL_MONO)

    def _update_shot_ui(self):
        st = self.shots.state
        self.shot_btn.config(text="▶ " + (t("继续") if st == CAM.Timelapse.ST_PAUSE
                                          else t("开始")))
        if st == CAM.Timelapse.ST_REC:
            nxt = self.shots.due_in()
            txt = t("● 拍摄中  {n} 张  {d}").format(
                n=self.shots.count, d=TC.hms(self.shots.elapsed_s))
            if nxt is not None:
                txt += t("  下一张 {s}s").format(s=f"{nxt:.0f}")
            col = ERR
        elif st == CAM.Timelapse.ST_PAUSE:
            txt, col = t("暂停中  {n} 张").format(n=self.shots.count), WARN
        elif self.shots.count:
            txt = t("■ 已终止  {n} 张  {d}").format(
                n=self.shots.count,
                d=os.path.basename(self.shots.session_dir or ""))
            col = MUTED
        else:
            txt, col = t("未开始拍摄"), MUTED
        self.shot_lbl.config(text=txt, fg=col)

    def _cam_tick(self):
        """摄像头这一路单独一个节拍：预览要 8fps 才不像幻灯片，
        而温度那边 0.5s 一次就够了 —— 合在一起只能迁就慢的那个。"""
        try:
            if self.camera.is_open:
                snap = self.camera.snapshot()
                ok = snap["age"] < 3.0
                shape = snap["shape"]
                self.cam_state_lbl.config(
                    text=(f"● {shape[1]}×{shape[0]}  {snap['fps']:.0f}fps"
                          if ok and shape else "● " + t("无画面")),
                    fg=OK if ok else WARN)
                frame, _ = self.camera.latest()
                self.shots.tick(frame)          # 到间隔了才真存
                if self.show_cam.get():
                    self._draw_cam()
            else:
                self.cam_state_lbl.config(text="● " + t("未打开"), fg=MUTED)
            if self.show_cam.get():
                self._update_shot_ui()
        finally:
            # 没开摄像头就懒一点，别白占主线程
            self.after(125 if self.camera.is_open else 600, self._cam_tick)

    def _cam_ready_problems(self):
        try:
            interval = float(self.cam_interval.get())
        except (tk.TclError, ValueError):
            interval = None
        self._sync_shot_params()
        return CAM.readiness_problems(
            self.camera, self.shots, self.program.needs_camera(),
            auto_start=bool(self.auto_shot.get()), interval_s=interval)

    # ---------------------------------------------------------- 运动参数

    def _motion_quick_get(self, key):
        mo = self.program.motion
        if key == "joint_speed_deg_s":
            return mo.joint_speed_deg_s
        if key == "stroke_frac":
            return mo.reach_method().stroke_frac
        return getattr(mo.config(), key)

    def _motion_quick_set(self, key):
        """菜单里那几个快捷框改完立刻写回流程的运动参数。"""
        if self._quick_busy:
            return
        try:
            val = float(self._quick_vars[key].get())
        except (tk.TclError, ValueError, KeyError):
            return
        mo = self.program.motion
        if key == "joint_speed_deg_s":
            mo.joint_speed_deg_s = max(1.0, val)
        elif key == "stroke_frac":
            m = mo.reach_method()
            m.stroke_frac = min(1.0, max(0.05, val))
            mo.method = m.to_dict()
        else:
            m = mo.reach_method()
            m.overrides = {**m.overrides, key: val}
            mo.method = m.to_dict()
        self.dirty = True
        self._motion_refresh()

    def _motion_guard_set(self):
        self.program.motion.guard_load = bool(self.guard_load.get())
        self.dirty = True
        self._motion_refresh()

    def _motion_refresh(self):
        """把运动参数刷到菜单里（换流程 / 打开文件 / 改完设置都要调）。"""
        mo = self.program.motion
        self._quick_busy = True
        try:
            for key, var in self._quick_vars.items():
                var.set(round(self._motion_quick_get(key), 3))
            self.guard_load.set(bool(mo.guard_load))
        finally:
            self._quick_busy = False
        if getattr(self, "motion_lbl", None) is not None:
            self.motion_lbl.config(text="\n".join(mo.summary()))
        if getattr(self, "canvas", None) is not None:
            self._redraw()      # 位置块的"再停 x s"写在块里，跟着一起变

    def edit_motion(self):
        dlg = MotionDialog(self, self.program.motion)
        if dlg.result is not None:
            self.program.motion = dlg.result
            self.dirty = True
            self._motion_refresh()
            self.log(t("运动参数已更新（整段流程共用）"), "sys")

    # ---------------------------------------------------------- 轨道块

    def _track_ctl(self, kind, action):
        """执行引擎跑到"温度记录 / 延时摄影"块时调这儿。

        引擎在工作线程里，Tk 不是线程安全的 —— 所以这里**只碰记录器本身**
        （纯 Python 对象），界面刷新交给定时器（主线程）。
        """
        if kind == SQ.KIND_RECORD:
            rec = self.recorder
            if action == "start":
                if rec.state == TC.TempRecorder.ST_PAUSE:
                    rec.resume()
                    return t("继续记录")
                rec.interval_s = max(0.2, float(self.tc_record_s.get()))
                rec.start()
                return t("每 {s}s 一条").format(s=f"{rec.interval_s:g}")
            if action == "pause":
                rec.pause()
                return t("已记 {n} 条").format(n=rec.count)
            rec.stop()
            return t("共 {n} 条，可导出").format(n=rec.count)
        if action == "start":
            if self.shots.state == CAM.Timelapse.ST_PAUSE:
                self.shots.resume()
                return t("继续拍")
            self._sync_shot_params()
            d = self.shots.start()
            return f"{self.shots.describe()} -> {d}"
        if action == "pause":
            self.shots.pause()
            return t("已拍 {n} 张").format(n=self.shots.count)
        idx = self.shots.stop()
        return t("共 {n} 张").format(n=self.shots.count) + (f"  {idx}" if idx else "")

    # ------------------------------------------------------------ 状态栏

    def _build_status(self):
        bar = tk.Frame(self, bg=PANEL)
        bar.pack(side=tk.BOTTOM, fill=tk.X)
        tk.Frame(bar, bg=LINE, height=1).pack(fill=tk.X)
        self.status_lbl = tk.Label(bar, text=t("就绪"), bg=PANEL, fg=TXT,
                                   font=UI_FONT, anchor="w", padx=12, pady=5)
        self.status_lbl.pack(side=tk.LEFT)
        self.log_toggle = tk.Label(bar, text="▾ " + t("日志"), bg=PANEL, fg=MUTED,
                                   font=SMALL, padx=12, cursor="hand2")
        self.log_toggle.pack(side=tk.RIGHT)
        self.log_toggle.bind("<Button-1>", lambda e: self._toggle_log())

        self.log_frame = tk.Frame(self, bg=BG, height=int(150 * SCALE))
        self.log_frame.pack(side=tk.BOTTOM, fill=tk.BOTH)
        self.txt = tk.Text(self.log_frame, bg=BG, fg=MUTED, font=SMALL_MONO,
                           height=8, wrap="none", relief=tk.FLAT,
                           insertbackground=TXT, highlightthickness=0)
        sb = ttk.Scrollbar(self.log_frame, command=self.txt.yview,
                           style="Thin.Vertical.TScrollbar")
        self.txt.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.txt.pack(fill=tk.BOTH, expand=True, padx=(8, 0))
        self.txt.tag_config("info", foreground=MUTED)
        self.txt.tag_config("sys", foreground=ACCENT)
        self.txt.tag_config("ok", foreground=OK)
        self.txt.tag_config("warn", foreground=WARN)
        self.txt.tag_config("err", foreground=ERR)
        self.txt.tag_config("error", foreground=ERR)

    def _toggle_log(self):
        if self.log_frame.winfo_ismapped():
            self.log_frame.pack_forget()
            self.log_toggle.config(text="▸ " + t("日志"))
        else:
            self.log_frame.pack(side=tk.BOTTOM, fill=tk.BOTH)
            self.log_toggle.config(text="▾ " + t("日志"))

    def _bind_keys(self):
        self.bind("<F5>", lambda e: self.run_program())
        self.bind("<Escape>", lambda e: self.estop())
        self.bind("<Control-s>", lambda e: self.file_save())
        self.bind("<Control-o>", lambda e: self.file_open())
        self.bind("<Control-n>", lambda e: self.file_new())
        self.bind("<Delete>", lambda e: self._delete_selected())

    # ------------------------------------------------------------ 日志 / 状态

    def log(self, text, level="info"):
        if threading.current_thread() is not threading.main_thread():
            self.ui_q.put(("log", text, level))
            return
        # 留一份在内存里：换语言 / 换字号要重建控件，日志区会被清掉
        self._log_lines.append((text, level))
        if len(self._log_lines) > 200:
            del self._log_lines[:100]
        self.txt.insert(tk.END, f"{time.strftime('%H:%M:%S')}  {text}\n", level)
        if int(self.txt.index("end-1c").split(".")[0]) > 600:
            self.txt.delete("1.0", "200.0")
        self.txt.see(tk.END)

    def set_status(self, text, color=TXT):
        self.status_lbl.config(text=text, fg=color)

    # ------------------------------------------------------------ 画布绘制

    def _block_cols(self, step):
        """(左列, 右列)。左边"在哪儿/干什么"，右边"多久"。"""
        if not self.show_summary.get():
            return [], []
        return self.program.summary_columns(step)

    @staticmethod
    def _lay():
        """画布像素 / 模型坐标。

        块的 x/y 存的是**逻辑单位**（96dpi 下就是像素），画的时候才乘这个系数。
        块的宽高是按 DPI 和字号缩放的，坐标要是不跟着缩放，高分屏上块就会互相
        压住 —— 默认流程里"温度记录"正好压在"位置"上，就是这么来的。
        存盘存的也是逻辑坐标，所以换台机器、换个字号打开，版式还是对的。
        """
        return SCALE * FONT_SCALE

    def _block_size(self, step):
        """块的像素尺寸（已经含 DPI / 字号缩放）。"""
        left, right = self._block_cols(step)
        rows = max(len(left), len(right), 1)
        w = TRACK_W if step.kind in SQ.TRACK_KINDS else BLOCK_W
        return w, HEAD_H + PAD + rows * LINE_H + PAD

    def _block_rect(self, step):
        w, h = self._block_size(step)
        k = self._lay()
        x, y = step.x * k, step.y * k
        return x, y, x + w, y + h

    @staticmethod
    def _round_rect(canvas, x1, y1, x2, y2, r=8, **kw):
        pts = [x1 + r, y1, x2 - r, y1, x2, y1, x2, y1 + r, x2, y2 - r, x2, y2,
               x2 - r, y2, x1 + r, y2, x1, y2, x1, y2 - r, x1, y1 + r, x1, y1]
        return canvas.create_polygon(pts, smooth=True, **kw)

    def _redraw(self):
        c = self.canvas
        c.delete("all")
        self._draw_edges()
        for i, step in enumerate(self.program.steps):
            self._draw_block(i, step)
        bbox = c.bbox("all")
        if bbox:
            c.configure(scrollregion=(min(0, bbox[0] - 40), min(0, bbox[1] - 40),
                                      bbox[2] + 300, bbox[3] + 200))

    def _draw_block(self, idx, step):
        c = self.canvas
        x1, y1, x2, y2 = self._block_rect(step)
        col = KIND_COLOR[step.kind]
        state = self.step_state.get(step.id, SQ.ST_IDLE)
        tag = f"b{step.id}"

        # 运行中在外面再套一圈，做成"发光边"的意思
        if state in STATE_COLOR:
            self._round_rect(c, x1 - 3, y1 - 3, x2 + 3, y2 + 3, 11, fill="",
                             outline=STATE_COLOR[state],
                             width=2 if state != SQ.ST_RUN else 3, tags=(tag,))
        outline = ACCENT if self.selected == step.id else LINE
        self._round_rect(c, x1, y1, x2, y2, 8, fill=PANEL2, outline=outline,
                         width=2 if self.selected == step.id else 1, tags=(tag,))
        c.create_rectangle(x1 + 1, y1 + 9, x1 + 4, y2 - 9, fill=col, outline="",
                           tags=(tag,))

        c.create_text(x1 + 14, y1 + HEAD_H / 2, anchor="w", text=f"{idx + 1:02d}",
                      fill=MUTED, font=MONO, tags=(tag,))
        c.create_text(x1 + 40, y1 + HEAD_H / 2, anchor="w",
                      text=t(SQ.KIND_LABEL[step.kind]), fill=col, font=UI_BOLD,
                      tags=(tag,))
        badge = t(STATE_BADGE[state]) if state in STATE_BADGE else ""
        info = self.step_info.get(step.id) or {}
        if state == SQ.ST_RUN and info.get("phase"):
            badge = info["phase"]
        if badge:
            c.create_text(x2 - 10, y1 + HEAD_H / 2, anchor="e", text=badge,
                          fill=STATE_COLOR.get(state, MUTED), font=SMALL, tags=(tag,))
        c.create_line(x1 + 8, y1 + HEAD_H, x2 - 8, y1 + HEAD_H, fill=LINE, tags=(tag,))

        # 左列 = 起始位置 / 干什么，右列 = 时间。中间一条淡分隔线。
        left, right = self._block_cols(step)
        split = x1 + (x2 - x1) * 0.52
        if right:
            c.create_line(split - 10, y1 + HEAD_H + 4, split - 10, y2 - 4,
                          fill=LINE, tags=(tag,))
        for i, line in enumerate(left):
            c.create_text(x1 + 14, y1 + HEAD_H + PAD + i * LINE_H + LINE_H / 2,
                          anchor="w", text=line, fill=MUTED, font=SMALL, tags=(tag,))
        for i, line in enumerate(right):
            c.create_text(split, y1 + HEAD_H + PAD + i * LINE_H + LINE_H / 2,
                          anchor="w", text=line, fill=TXT if i == 0 else MUTED,
                          font=SMALL, tags=(tag,))
        if step.note:
            c.create_text(x1 + 14, y2 - 2, anchor="w", text="« " + step.note,
                          fill=WARN, font=SMALL, tags=(tag,))

    def _anchors(self, a, b):
        """两个块之间从哪儿出、从哪儿进：谁在下面就走上下，横着摆就走左右。"""
        ax1, ay1, ax2, ay2 = self._block_rect(a)
        bx1, by1, bx2, by2 = self._block_rect(b)
        acx, acy = (ax1 + ax2) / 2, (ay1 + ay2) / 2
        bcx, bcy = (bx1 + bx2) / 2, (by1 + by2) / 2
        if abs(bcy - acy) >= abs(bcx - acx):
            if bcy >= acy:
                return (acx, ay2), (bcx, by1), "v"
            return (acx, ay1), (bcx, by2), "v"
        if bcx >= acx:
            return (ax2, acy), (bx1, bcy), "h"
        return (ax1, acy), (bx2, bcy), "h"

    def _draw_edges(self):
        """主链只连机械臂动作块；轨道块（记录/摄影）用一条虚线挂到主链上。

        像视频剪辑的第二条轨道：它们不改变机械臂走到哪儿，只是在流程的某一刻
        把记录打开或关上，所以不该挤在主流程的箭头链里。
        """
        c = self.canvas
        steps = self.program.steps
        chain = [x for x in steps if x.kind in SQ.MOTION_KINDS]
        for i in range(len(chain) - 1):
            (sx, sy), (ex, ey), how = self._anchors(chain[i], chain[i + 1])
            if how == "v":
                mid = (sy + ey) / 2
                pts = [sx, sy, sx, mid, ex, mid, ex, ey]
            else:
                mid = (sx + ex) / 2
                pts = [sx, sy, mid, sy, mid, ey, ex, ey]
            c.create_line(*pts, fill=ACCENT if self._edge_live(chain, i) else LINE,
                          width=2, smooth=True, arrow=tk.LAST,
                          arrowshape=(10, 12, 4), tags=("edge",))
        for i, x in enumerate(steps):
            if x.kind == SQ.KIND_LOOP:
                self._draw_loop_edge(i, x)
            elif x.kind in SQ.TRACK_KINDS:
                self._draw_track_edge(i, x)

    def _edge_live(self, chain, i):
        """刚跑完 i、正在跑 i+1 的那条边点亮，让人一眼看出程序走到哪儿。"""
        return (self.step_state.get(chain[i].id) == SQ.ST_DONE
                and self.step_state.get(chain[i + 1].id) == SQ.ST_RUN)

    def _draw_track_edge(self, idx, step):
        """轨道块 -> 主链的挂点：连到它前面最近的那个动作块（没有就连后面的）。"""
        steps = self.program.steps
        prev = next((x for x in reversed(steps[:idx]) if x.kind in SQ.MOTION_KINDS),
                    None)
        anchor = prev or next((x for x in steps[idx + 1:]
                               if x.kind in SQ.MOTION_KINDS), None)
        if anchor is None:
            return
        c = self.canvas
        ax1, ay1, ax2, ay2 = self._block_rect(anchor)
        tx1, ty1, tx2, ty2 = self._block_rect(step)
        sy = (ty1 + ty2) / 2
        live = self.step_state.get(step.id) in (SQ.ST_RUN, SQ.ST_DONE)
        col = KIND_COLOR[step.kind] if live else LINE
        ay = sy if ay1 <= sy <= ay2 else (ay1 + ay2) / 2
        if tx1 >= ax2:                       # 轨道在右边（常态）
            c.create_line(ax2, ay, tx1, sy, fill=col, width=1, dash=(3, 3),
                          arrow=tk.LAST, arrowshape=(7, 9, 3), tags=("edge",))
        else:
            c.create_line(tx2, sy, ax1, ay, fill=col, width=1, dash=(3, 3),
                          arrow=tk.LAST, arrowshape=(7, 9, 3), tags=("edge",))

    def _draw_loop_edge(self, idx, step):
        tid = step.params.get("target_id")
        target = self.program.by_id(tid) if tid is not None else None
        if target is None or target is step:
            return
        c = self.canvas
        lx1, ly1, lx2, ly2 = self._block_rect(step)
        tx1, ty1, tx2, ty2 = self._block_rect(target)
        # 从循环块的左侧中间伸出去，绕到目标块的左侧再指回去
        lane = min(lx1, tx1) - 34
        sy, ey = (ly1 + ly2) / 2, (ty1 + ty2) / 2
        c.create_line(lx1, sy, lane, sy, lane, ey, tx1, ey, fill=ACCENT2, width=2,
                      smooth=True, dash=(6, 4), arrow=tk.LAST,
                      arrowshape=(9, 11, 4), tags=("edge",))
        c.create_text(lane - 8, (sy + ey) / 2, anchor="e",
                      text=f"×{int(step.params.get('loops', 1))}",
                      fill=ACCENT2, font=SMALL, tags=("edge",))

    def _hit(self, x, y):
        for step in reversed(self.program.steps):
            x1, y1, x2, y2 = self._block_rect(step)
            if x1 <= x <= x2 and y1 <= y <= y2:
                return step
        return None

    # ------------------------------------------------------------ 交互

    def _cxy(self, event):
        return self.canvas.canvasx(event.x), self.canvas.canvasy(event.y)

    def _palette_press(self, kind):
        self._drag_kind = kind

    def _palette_motion(self, event):
        if self._drag_kind is None:
            return
        # 拖到画布上时给个跟随的虚框，让人知道会落在哪儿
        cx = event.x_root - self.canvas.winfo_rootx()
        cy = event.y_root - self.canvas.winfo_rooty()
        self.canvas.delete("ghost")
        if 0 <= cx <= self.canvas.winfo_width() and 0 <= cy <= self.canvas.winfo_height():
            x, y = self.canvas.canvasx(cx), self.canvas.canvasy(cy)
            w = TRACK_W if self._drag_kind in SQ.TRACK_KINDS else BLOCK_W
            self.canvas.create_rectangle(x, y, x + w, y + HEAD_H + PAD * 2 + LINE_H,
                                         outline=KIND_COLOR[self._drag_kind],
                                         dash=(4, 3), tags=("ghost",))

    def _palette_release(self, event):
        kind, self._drag_kind = self._drag_kind, None
        self.canvas.delete("ghost")
        if kind is None:
            return
        cx = event.x_root - self.canvas.winfo_rootx()
        cy = event.y_root - self.canvas.winfo_rooty()
        if not (0 <= cx <= self.canvas.winfo_width()
                and 0 <= cy <= self.canvas.winfo_height()):
            return
        x, y = self.canvas.canvasx(cx), self.canvas.canvasy(cy)
        self._add_at(kind, max(0, x), max(0, y))

    def _on_canvas_press(self, event):
        self._close_menu()
        self.canvas.focus_set()
        x, y = self._cxy(event)
        step = self._hit(x, y)
        self.selected = step.id if step else None
        self._drag_step = step
        if step:
            k = self._lay()
            self._drag_off = (x - step.x * k, y - step.y * k)
        self._redraw()

    def _on_canvas_drag(self, event):
        if self._drag_step is None:
            return
        x, y = self._cxy(event)
        k = self._lay()
        nx, ny = (x - self._drag_off[0]) / k, (y - self._drag_off[1]) / k
        if self.snap.get():
            nx, ny = round(nx / GRID_L) * GRID_L, round(ny / GRID_L) * GRID_L
        self._drag_step.x, self._drag_step.y = max(0, nx), max(0, ny)
        self.dirty = True
        self._redraw()

    def _on_canvas_release(self, event):
        step, self._drag_step = self._drag_step, None
        if step is None:
            return
        if self.auto_order.get():
            self._insert_at_drop(step)
        self._redraw()

    def _insert_at_drop(self, step):
        """按落点把这个块插进执行顺序（只动它一个，其余相对顺序不变）。"""
        idx = self.program.reinsert_by_position(step.id)
        if idx >= 0:
            self.log(t("{name} 按落点变成第 {i} 步，后面的步骤编号自动顺延").format(
                name=t(step.label), i=idx + 1), "sys")
            self.dirty = True
        return idx

    def _on_canvas_double(self, event):
        x, y = self._cxy(event)
        step = self._hit(x, y)
        if step:
            self.edit_step(step)

    def _on_canvas_right(self, event):
        x, y = self._cxy(event)
        step = self._hit(x, y)
        m = tk.Menu(self, tearoff=0, bg=PANEL2, fg=TXT, activebackground=ACCENT,
                    activeforeground="#04211f", bd=0, font=UI_FONT)
        if step:
            self.selected = step.id
            self._redraw()
            m.add_command(label=t("编辑参数…"), command=lambda: self.edit_step(step))
            m.add_command(label=t("加备注…"), command=lambda: self._note(step))
            m.add_separator()
            m.add_command(label=t("上移"), command=lambda: self._move(step, -1))
            m.add_command(label=t("下移"), command=lambda: self._move(step, +1))
            m.add_command(label=t("复制"), command=lambda: self._duplicate(step))
            m.add_command(label=t("删除"), command=lambda: self._delete(step))
            loops = [s for s in self.program.steps if s.kind == SQ.KIND_LOOP
                     and s.id != step.id]
            if loops:
                m.add_separator()
                for lp in loops:
                    i = self.program.index_of(lp.id)
                    m.add_command(
                        label=t("作为第 {i} 步（循环）的回跳目标").format(i=i + 1),
                        command=lambda l=lp, s=step: self._set_loop_target(l, s))
        else:
            add = tk.Menu(m, tearoff=0, bg=PANEL2, fg=TXT, activebackground=ACCENT,
                          activeforeground="#04211f", font=UI_FONT)
            for kind in SQ.KINDS:
                add.add_command(label=t(SQ.KIND_LABEL[kind]),
                                command=lambda k=kind, xx=x, yy=y: self._add_at(k, xx, yy))
            m.add_cascade(label=t("在这里添加"), menu=add)
            m.add_separator()
            m.add_command(label=t("一键整理"), command=self.tidy)
        try:
            m.tk_popup(event.x_root, event.y_root)
        finally:
            m.grab_release()

    # ---- 增删改 ----

    def _add_at(self, kind, x, y):
        """`x/y` 是**画布像素**（拖拽落点），存进模型前换成逻辑坐标。"""
        k = self._lay()
        x, y = x / k, y / k
        if self.snap.get():
            x, y = round(x / GRID_L) * GRID_L, round(y / GRID_L) * GRID_L
        step = self.program.add(kind, max(0, x), max(0, y))
        if kind == SQ.KIND_POSE and self.fb:
            step.params["joints_deg"] = self._fb_joints_deg()
        if kind == SQ.KIND_REACH and self.fb:
            step.params["joints_deg"] = self._fb_joints_deg()
        # 新块也按落点入队：拖到两个块中间就是插在中间那一步
        if self.auto_order.get():
            self.program.reinsert_by_position(step.id)
        if kind == SQ.KIND_LOOP:
            # 默认回跳到它前面最近的一个非循环块，省得每次都去选
            i = self.program.index_of(step.id)
            prev = [s for s in self.program.steps[:i]
                    if s.kind in SQ.MOTION_KINDS and s.kind != SQ.KIND_LOOP]
            if prev:
                step.params["target_id"] = prev[-1].id
        self.selected = step.id
        self.dirty = True
        self._redraw()
        self.log(t("添加 {name}（第 {i} 步）").format(
            name=t(step.label), i=self.program.index_of(step.id) + 1), "sys")
        return step

    def _append(self, kind):
        k = self._lay()
        y = max((s.y + self._block_size(s)[1] / k for s in self.program.steps),
                default=10) + 30
        x = SQ.TRACK_LANE_X if kind in SQ.TRACK_KINDS else SQ.MAIN_LANE_X
        self._add_at(kind, x * k, y * k)

    def _note(self, step):
        dlg = _TextDialog(self, t("加备注"), t("给这一步写句话（画在块上）"),
                          step.note)
        if dlg.result is not None:
            step.note = dlg.result
            self.dirty = True
            self._redraw()

    def _move(self, step, delta):
        if self.program.move(step.id, delta):
            self.dirty = True
            self._redraw()

    def _duplicate(self, step):
        new = self.program.duplicate(step.id)
        if new is not None:
            new.y += self._block_size(step)[1] + 20
            self.selected = new.id
            self.dirty = True
            self._redraw()

    def _delete(self, step):
        if self.program.remove(step.id):
            self.step_state.pop(step.id, None)
            self.selected = None
            self.dirty = True
            self._redraw()
            self.log(t("已删除 {name}").format(name=t(step.label)), "sys")

    def _delete_selected(self):
        if self.selected is not None:
            st = self.program.by_id(self.selected)
            if st is not None:
                self._delete(st)

    def _set_loop_target(self, loop, step):
        loop.params["target_id"] = step.id
        self.dirty = True
        self._redraw()

    def edit_step(self, step):
        if step.kind == SQ.KIND_POSE:
            dlg = PoseDialog(self, step)
        elif step.kind == SQ.KIND_REACH:
            dlg = ReachDialog(self, step)
        elif step.kind == SQ.KIND_WAIT:
            dlg = WaitDialog(self, step)
        elif step.kind == SQ.KIND_LOOP:
            dlg = LoopDialog(self, step)
        elif step.kind in SQ.TRACK_KINDS:
            dlg = TrackDialog(self, step)
        else:
            return
        if dlg.result:
            step.params.update(dlg.result)
            self.dirty = True
            self._redraw()
            self.log(t("第 {i} 步（{name}）参数已更新").format(
                i=self.program.index_of(step.id) + 1, name=t(step.label)), "sys")

    # ---- 排版 ----

    def tidy(self):
        """一键整理：按执行顺序码成一列；轨道块另起右边一条道。

        每个块占一行 —— 包括轨道块。这样"画布上从上到下"和"执行顺序"永远
        一致，拖动重排那条规则（按落点插队）才不会跟眼睛看到的打架。
        """
        k = self._lay()
        y = 30
        for s in self.program.steps:
            s.x = SQ.TRACK_LANE_X if s.kind in SQ.TRACK_KINDS else SQ.MAIN_LANE_X
            s.y = y
            y += self._block_size(s)[1] / k + 34
        self.dirty = True
        self._redraw()
        self.log(t("已按执行顺序重新排版"), "sys")

    def reorder_by_pos(self):
        self.program.reorder_by_position()
        self.dirty = True
        self._redraw()
        self.log(t("已按画布位置重排执行顺序"), "sys")

    def clear_states(self):
        self.step_state.clear()
        self.step_info.clear()
        self.gate_view = None
        self._redraw()
        self.set_status(t("就绪"))

    # ------------------------------------------------------------ 文件

    def _confirm_discard(self):
        if not self.dirty:
            return True
        return messagebox.askyesno(t("流程有改动"), t("还没保存，确定要丢掉吗？"))

    def file_new(self):
        if not self._confirm_discard():
            return
        self.program = SQ.Program()
        self.selected = None
        self.clear_states()
        self.dirty = False
        self.file_lbl.config(text="")
        self._motion_refresh()
        self._redraw()

    def file_open(self):
        if not self._confirm_discard():
            return
        path = filedialog.askopenfilename(
            title=t("打开流程"), filetypes=[(t("流程文件"), "*.json"),
                                            (t("全部"), "*.*")])
        if not path:
            return
        try:
            self.program = SQ.Program.load(path)
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("打不开"), str(exc))
            return
        self.selected = None
        self.clear_states()
        self.dirty = False
        self.file_lbl.config(text=os.path.basename(path))
        self._motion_refresh()
        self._redraw()
        self.log(t("已读入 {p}（{n} 步）").format(p=path, n=len(self.program.steps)),
                 "sys")

    def file_save(self, as_new=False):
        path = self.program.path
        if as_new or not path:
            path = filedialog.asksaveasfilename(
                title=t("保存流程"), defaultextension=".json",
                initialfile=(self.program.name or "sequence") + ".json",
                filetypes=[(t("流程文件"), "*.json")])
            if not path:
                return
        self.program.save(path)
        self.dirty = False
        self.file_lbl.config(text=os.path.basename(path))
        self.log(t("已保存 -> {p}").format(p=path), "sys")

    def file_import(self):
        path = filedialog.askopenfilename(
            title=t("导入并追加"), filetypes=[(t("流程文件"), "*.json"),
                                              (t("全部"), "*.*")])
        if not path:
            return
        try:
            other = SQ.Program.load(path)
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("打不开"), str(exc))
            return
        k = self._lay()
        y = max((s.y + self._block_size(s)[1] / k for s in self.program.steps),
                default=10) + 40
        remap = {}
        for s in other.steps:
            new = self.program.add(s.kind, s.x, s.y + y)
            new.params = json.loads(json.dumps(s.params))
            new.note = s.note
            remap[s.id] = new.id
        for s in self.program.steps:
            if s.kind == SQ.KIND_LOOP and s.params.get("target_id") in remap:
                s.params["target_id"] = remap[s.params["target_id"]]
        self.dirty = True
        self._redraw()
        self.log(t("已追加 {n} 步 <- {p}").format(n=len(other.steps), p=path), "sys")

    def file_export_text(self):
        path = filedialog.asksaveasfilename(
            title=t("导出流程说明"), defaultextension=".txt",
            filetypes=[("Text", "*.txt")])
        if not path:
            return
        with open(path, "w", encoding="utf-8") as fp:
            fp.write(self.program.to_text())
        self.log(t("已导出流程说明 -> {p}").format(p=path), "sys")

    def file_export_csv(self):
        rep = self._last_report or {}
        reaches = [r for r in rep.get("reaches", [])
                   if getattr(r, "controller", None) is not None]
        if not reaches:
            messagebox.showinfo(t("没有采样"), t("上一次运行里没有前伸块的采样数据。"))
            return
        path = filedialog.asksaveasfilename(
            title=t("导出采样"), defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not path:
            return
        total = 0
        for i, r in enumerate(reaches):
            p = path if len(reaches) == 1 else path.replace(".csv", f"_{i + 1}.csv")
            total += r.controller.to_csv(p)
        self.log(t("已导出 {n} 条采样 -> {p}").format(n=total, p=path), "sys")

    # ------------------------------------------------------------ 运行

    def run_program(self, dry=False):
        if self.runner is not None and self.runner.is_running():
            self.log(t("已经在运行了"), "warn")
            return
        errs, warns = self.program.validate()
        for w in warns:
            self.log(t("提醒：") + w, "warn")
        if errs:
            messagebox.showerror(t("流程还不能跑"), "\n".join(errs))
            return
        if not dry and not self.connected:
            self.log(t("没连机械臂，改成空跑（只走控制流，不下发任何指令）"), "warn")
        dry = dry or not self.connected
        model = None
        if not dry and any(s.kind == SQ.KIND_REACH for s in self.program.steps):
            try:
                model = load_link_model()
            except Exception as exc:                    # noqa: BLE001
                messagebox.showerror(t("缺连杆模型"),
                                     f"{exc}\n\n" + t("前伸块需要它算逆解和终点。"))
                return
        need_cam = self.program.needs_camera()
        if need_cam and not dry:
            probs = self._cam_ready_problems()
            if probs:
                messagebox.showerror(
                    t("无法开始"),
                    t("延时摄影这条链路还没准备好：") + "\n\n"
                    + "\n".join("· " + p.replace("**", "") for p in probs)
                    + "\n\n" + t("跑完才发现一张照片都没拍，这一趟实验就白做了。"))
                for p in probs:
                    self.log(t("无法开始：") + p.replace("**", ""), "error")
                return
        need = self.program.needs_temp()
        if need and not dry:
            probs = self._temp_ready_problems()
            if probs:
                messagebox.showerror(
                    t("无法开始"),
                    t("温度这条链路还没准备好：") + "\n\n"
                    + "\n".join("· " + p.replace("**", "") for p in probs)
                    + "\n\n" + t("温度判据不允许盲等 —— 读不到温度就不知道到没到温，"
                                 "继续跑只会让机械臂在错误的温度下动作。"))
                for p in probs:
                    self.log(t("无法开始：") + p.replace("**", ""), "error")
                return
        if not dry:
            extra = ""
            if (need and self.auto_record.get() and self.recorder.count
                    and self.recorder.state == TC.TempRecorder.ST_IDLE):
                extra = "\n\n" + t("注意：跑到温度判据时会自动开始记录，"
                                   "已经记的 {n} 条会被清掉（想留就先导出）。").format(
                    n=self.recorder.count)
            if not messagebox.askyesno(
                    t("机械臂会真的动"),
                    t("即将执行 {n} 步。运行中随时可以按 Esc 急停"
                      "（停下并原地保持扭矩）。").format(n=len(self.program.steps))
                    + extra + "\n\n" + t("开始？")):
                return
        self.clear_states()
        self.gate_view = None
        self.runner = SQ.SequenceRunner(
            self.program, arm=None if dry else self.arm, model=model,
            dry_run=dry, time_scale=0.15 if dry else 1.0,
            temp_source=self._temp_source, track_ctl=self._track_ctl,
            on_event=lambda m, lv="info": self.ui_q.put(("log", m, lv)),
            on_step=lambda sid, state, info=None: self.ui_q.put(
                ("step", sid, state, info)),
            on_done=lambda rep: self.ui_q.put(("done", rep)))
        if self.runner.start():
            self.run_btn.config(state=tk.DISABLED)
            self.set_status(t("空跑中…") if dry else t("运行中…"), ACCENT)
            self.log((t("开始空跑") if dry else t("开始运行"))
                     + f"：{self.program.name}（{len(self.program.steps)}）", "sys")

    def toggle_pause(self):
        if self.runner is None or not self.runner.is_running():
            return
        if self.runner.paused:
            self.runner.resume()
            self.pause_btn.config(text=t("暂停"))
            self.log(t("继续运行"), "sys")
        else:
            self.runner.pause()
            self.pause_btn.config(text=t("继续"))
            self.log(t("已暂停（当前动作跑完就停住等）"), "warn")

    def stop_program(self):
        if self.runner is not None and self.runner.is_running():
            self.runner.request_stop()
            self.log(t("已请求停止（跑完当前这一步就收工）"), "warn")

    def estop(self):
        if self.runner is not None and self.runner.is_running():
            self.runner.abort()
            self.log(t("急停！当场停住并原地保持扭矩"), "err")
        elif self.connected:
            self.arm_stop_all()

    def _on_run_done(self, report):
        self._last_report = report
        self.gate_view = None           # 判据带只在运行时画
        self._chart_dirty = True
        self.run_btn.config(state=tk.NORMAL)
        self.pause_btn.config(text=t("暂停"))
        bad = bool(report.get("errors"))
        self.set_status(t("结束：{why}（执行 {n} 步）").format(
            why=report.get("reason", ""), n=report.get("executed", 0)),
            ERR if bad else OK)
        for e in report.get("errors", []):
            self.log(e, "error")

    # ------------------------------------------------------------ 机械臂

    def refresh_ports(self):
        busy = self.thermo.port if self.thermo.is_open else None
        items, self._port_map = [], {}
        for p in list_ports.comports():
            if busy and p.device == busy:
                continue
            label = f"{p.device} - {p.description}"
            items.append(label)
            self._port_map[label] = p.device
        self.port_cb["values"] = items
        if items and self.port_var.get() not in items:
            pick = next((i for i in items
                         if any(k in i for k in ("CP210", "CH340", "Silicon"))),
                        items[0])
            self.port_var.set(pick)
        self.log(t("发现 {n} 个串口").format(n=len(items)), "sys")

    @property
    def connected(self):
        return self.arm is not None and self.arm.is_open

    def toggle_connect(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        label = self.port_var.get()
        port = self._port_map.get(label, label.split(" ")[0] if label else None)
        if not port:
            messagebox.showwarning(t("没有串口"), t("先选一个串口。"))
            return
        try:
            self.arm = RoArmM3(port, baudrate=int(self.baud_var.get()),
                               on_message=self.rx_q.put, connect=True)
        except Exception as exc:                        # noqa: BLE001
            self.arm = None
            messagebox.showerror(t("连接失败"), str(exc))
            self.log(t("连接失败：{e}").format(e=exc), "err")
            return
        self.conn_btn.config(text=t("断开"))
        self.conn_lbl.config(text=f"● {port}", fg=OK)
        self.log(t("已连接 {p}").format(p=port), "sys")
        self._tx({"T": 105})

    def disconnect(self):
        if self.runner is not None and self.runner.is_running():
            self.runner.abort()
            self.runner.join(1.5)
        try:
            if self.arm:
                self.arm.close()
        finally:
            self.arm = None
        self.conn_btn.config(text=t("连接"))
        self.conn_lbl.config(text="● " + t("未连接"), fg=MUTED)
        self.fb = {}
        self._live_offline()
        self.log(t("已断开"), "sys")

    def _tx(self, cmd):
        if not self.connected:
            self.log(t("未连接，指令没发出去"), "err")
            return False
        try:
            self.arm.send(cmd)
        except (RoArmError, OSError) as exc:
            self.log(t("发送失败：{e}").format(e=exc), "err")
            return False
        return True

    def arm_move_init(self):
        if messagebox.askyesno(t("机械臂会动"), t("回固件初始位姿（T:100），确定？")):
            self._tx({"T": 100})

    def arm_stop_all(self):
        for m in (0, 1):
            for axis in range(1, 7):
                self._tx({"T": 123, "m": m, "axis": axis, "cmd": 0, "spd": 0})
        self.log(t("已发送全部停止 T:123"), "warn")

    def _poll_feedback(self):
        busy = self.runner is not None and self.runner.is_running()
        if self.connected and not busy:
            self._tx({"T": 105})
        self.after(POLL_MS, self._poll_feedback)

    # ------------------------------------------------------------ 队列

    def _drain(self):
        try:
            while True:
                item = self.ui_q.get_nowait()
                if item[0] == "log":
                    self.log(item[1], item[2])
                elif item[0] == "step":
                    _, sid, state, info = item
                    self.step_state[sid] = state
                    if info:
                        self.step_info[sid] = info
                        # 温度判据的快照拿来在曲线上画判据带；
                        # 收到它就说明流程已经跑到温度耦合那一步了
                        if info.get("gate"):
                            self.gate_view = info["gate"]
                            self._chart_dirty = True
                            self._auto_start_record()
                    elif state != SQ.ST_RUN:
                        self.step_info.pop(sid, None)
                    if state == SQ.ST_RUN:
                        i = self.program.index_of(sid)
                        st = self.program.by_id(sid)
                        extra = f"  {info['phase']}" if info and info.get("phase") else ""
                        if st is not None:
                            self.set_status(t("第 {i} 步 {name}").format(
                                i=i + 1, name=t(st.label)) + extra, ACCENT)
                        if st is not None and st.kind == SQ.KIND_SHOT:
                            self._auto_start_shot()
                    self._redraw()
                elif item[0] == "done":
                    self._on_run_done(item[1])
        except queue.Empty:
            pass
        try:
            while True:
                msg = self.rx_q.get_nowait()
                if msg.get("T") == 1051:
                    self.fb = msg
                    self._update_live(msg)
        except queue.Empty:
            pass
        self.after(50, self._drain)

    def _auto_start_shot(self):
        """跑到「延时摄影」块时，如果它是"开始"以外的情况也保证在拍。"""
        if not self.auto_shot.get() or not self.camera.is_open:
            return
        if self.shots.state == CAM.Timelapse.ST_REC:
            return
        if self.shots.state == CAM.Timelapse.ST_PAUSE:
            self.shots.resume()
        else:
            self._sync_shot_params()
            self.shots.start()
        self.log(t("延时摄影：跑到摄影块，自动开始"), "sys")
        self._update_shot_ui()

    def _on_close(self):
        if self.runner is not None and self.runner.is_running():
            if not messagebox.askyesno(t("还在运行"),
                                       t("流程还在跑，确定要退出吗？"
                                         "（会先急停并保持扭矩）")):
                return
            self.runner.abort()
            self.runner.join(2)
        if not self._confirm_discard():
            return
        try:
            if self.arm:
                self.arm.close()
            self.thermo.close()
            # 延时摄影收个尾：索引表写掉，不然这一段的照片没有对照表
            self.shots.stop()
            self.camera.close()
        finally:
            self.destroy()


# ------------------------------------------------------------------ 参数对话框

class _Dialog(tk.Toplevel):
    """深色模态对话框的公共壳子。子类实现 body() 和 apply()。

    对话框里**只放控件**，说明文字都在各菜单的「帮助」里 ——
    以前那些解释把参数挤得看不见。
    """

    def __init__(self, app, title, width=None):
        super().__init__(app)
        self.app = app
        self.result = None
        self.title(title)
        self.configure(bg=PANEL)
        self.transient(app)
        self.resizable(False, False)
        wrap = ttk.Frame(self, padding=12)
        wrap.pack(fill=tk.BOTH, expand=True)
        self.body(wrap)
        btns = ttk.Frame(wrap)
        btns.pack(fill=tk.X, pady=(12, 0))
        self.extra_buttons(btns)
        flat_button(btns, t("确定"), self._ok, "primary", width=8).pack(
            side=tk.RIGHT, padx=4)
        flat_button(btns, t("取消"), self.destroy, width=8).pack(side=tk.RIGHT)
        self.bind("<Return>", lambda e: self._ok())
        self.bind("<Escape>", lambda e: self.destroy())
        self.update_idletasks()
        x = app.winfo_rootx() + (app.winfo_width() - self.winfo_width()) // 2
        y = app.winfo_rooty() + 90
        self.geometry(f"+{max(0, x)}+{max(0, y)}")
        self.grab_set()
        self.wait_window(self)

    def body(self, master):
        raise NotImplementedError

    def extra_buttons(self, bar):
        pass

    def apply(self):
        raise NotImplementedError

    def _ok(self):
        try:
            self.result = self.apply()
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("参数不对"), str(exc), parent=self)
            return
        self.destroy()


class _TextDialog(_Dialog):
    def __init__(self, app, title, hint, init=""):
        self._hint, self._init = hint, init
        super().__init__(app, title)

    def body(self, m):
        ttk.Label(m, text=self._hint, style="Muted.TLabel").pack(anchor="w")
        self.var = tk.StringVar(value=self._init)
        ttk.Entry(m, textvariable=self.var, width=48).pack(fill=tk.X, pady=6)

    def apply(self):
        return self.var.get().strip()


class _JointsFrame(ttk.LabelFrame):
    """四个关节角度 + "取当前反馈" 的一块。位置块和前伸块都用它。"""

    def __init__(self, master, app, joints_deg, title=None):
        super().__init__(master, text=title or t("起始位置（关节角度，度）"),
                         padding=8)
        self.app = app
        self.vars = {}
        lims = SQ.joint_limits_deg()
        for i, a in enumerate(SQ.AXES):
            lo, hi = lims[a]
            ttk.Label(self, text=t(SQ.AXIS_LABEL[a])).grid(row=i, column=0,
                                                           sticky="w", pady=2)
            v = tk.DoubleVar(value=round(float(joints_deg.get(a, 0.0)), 2))
            self.vars[a] = v
            _spin(self, v, lo, hi, 0.5, 10).grid(row=i, column=1, padx=6)
            ttk.Label(self, text=f"[{lo:.0f}, {hi:.0f}]",
                      style="Muted.TLabel").grid(row=i, column=2, sticky="w")
        flat_button(self, t("取当前反馈"), self._grab).grid(
            row=len(SQ.AXES), column=0, columnspan=3, sticky="w", pady=(6, 0))

    def _grab(self):
        if not self.app.fb:
            messagebox.showwarning(t("没有反馈"),
                                   t("还没连上机械臂，或者还没收到反馈。"),
                                   parent=self)
            return
        for a, v in self.vars.items():
            v.set(round(float(self.app.fb.get(SQ.FB_KEY[a], 0.0)) * SQ.DEG, 2))

    def get(self):
        return {a: float(v.get()) for a, v in self.vars.items()}


class _TempGateFrame(ttk.LabelFrame):
    """温度耦合的那一块。等待块和前伸块（停留）共用。

    勾上"耦合温度"才展开下面的参数 —— 不勾的时候界面保持原样。
    详细说明在「热电偶」菜单的帮助里。
    """

    DROP = {"pause": "暂停计时，回到带里接着算", "restart": "从头重新计时",
            "ignore": "不管，照样计时"}

    def __init__(self, master, app, spec, hold_hint=""):
        super().__init__(master, text=t("温度耦合（热电偶判据）"), padding=8)
        self.app = app
        self.spec = spec
        self.enabled = tk.BooleanVar(value=bool(spec.enabled))
        top = ttk.Frame(self)
        top.pack(fill=tk.X)
        ttk.Checkbutton(top, text=t("耦合温度"), variable=self.enabled,
                        command=self._toggle).pack(side=tk.LEFT)
        if hold_hint:
            ttk.Label(top, text=t(hold_hint), style="Muted.TLabel").pack(
                side=tk.LEFT, padx=8)
        self.box = ttk.Frame(self)

        r = ttk.Frame(self.box)
        r.pack(fill=tk.X, pady=(6, 2))
        ttk.Label(r, text=t("目标温度")).pack(side=tk.LEFT)
        self.target = tk.DoubleVar(value=float(spec.target_c))
        _spin(r, self.target, TC.T_MIN, TC.T_MAX, 5.0, 9).pack(side=tk.LEFT, padx=4)
        ttk.Label(r, text="℃    " + t("容差 ±")).pack(side=tk.LEFT)
        self.tol = tk.DoubleVar(value=float(spec.tol))
        _spin(r, self.tol, 0.0, 5000.0, 1.0, 7).pack(side=tk.LEFT, padx=4)
        self.tol_mode = tk.StringVar(value=spec.tol_mode)
        cb = ttk.Combobox(r, textvariable=self.tol_mode, width=7, state="readonly",
                          values=("abs", "percent"))
        cb.pack(side=tk.LEFT)
        cb.bind("<<ComboboxSelected>>", lambda e: self._hint())
        self.target.trace_add("write", lambda *a: self._hint())
        self.tol.trace_add("write", lambda *a: self._hint())
        self.band_lbl = ttk.Label(self.box, text="", style="Muted.TLabel")
        self.band_lbl.pack(anchor="w")

        self.overshoot = tk.BooleanVar(value=bool(spec.allow_overshoot))
        ttk.Checkbutton(self.box, variable=self.overshoot,
                        text=t("沿趋势冲过判据带也继续计时")).pack(anchor="w",
                                                                  pady=(4, 0))
        r2 = ttk.Frame(self.box)
        r2.pack(fill=tk.X, pady=2)
        ttk.Label(r2, text=t("反方向跌出判据带")).pack(side=tk.LEFT)
        self._drop_map = {t(v): k for k, v in self.DROP.items()}
        self.drop = tk.StringVar(value=t(self.DROP.get(spec.on_drop,
                                                       self.DROP["pause"])))
        ttk.Combobox(r2, textvariable=self.drop, width=26, state="readonly",
                     values=list(self._drop_map)).pack(side=tk.LEFT, padx=4)
        r3 = ttk.Frame(self.box)
        r3.pack(fill=tk.X, pady=2)
        ttk.Label(r3, text=t("到温超时")).pack(side=tk.LEFT)
        self.timeout = tk.DoubleVar(value=float(spec.timeout_s))
        _spin(r3, self.timeout, 0.0, 360000.0, 60.0, 9).pack(side=tk.LEFT, padx=4)
        ttk.Label(r3, text="s（0=" + t("不限") + "）    " + t("趋势窗口")).pack(
            side=tk.LEFT)
        self.window = tk.DoubleVar(value=float(spec.trend_window_s))
        _spin(r3, self.window, 10.0, 3600.0, 10.0, 7).pack(side=tk.LEFT, padx=4)
        ttk.Label(r3, text="s").pack(side=tk.LEFT)
        self.live_lbl = ttk.Label(self.box, text="", style="Muted.TLabel")
        self.live_lbl.pack(anchor="w", pady=(4, 0))
        self._toggle()
        self._hint()

    def _toggle(self):
        if self.enabled.get():
            self.box.pack(fill=tk.X)
        else:
            self.box.pack_forget()

    def _hint(self):
        try:
            spec = TC.GateSpec(target_c=float(self.target.get()),
                               tol=float(self.tol.get()),
                               tol_mode=self.tol_mode.get())
        except (tk.TclError, ValueError):
            return
        lo, hi = spec.band()
        txt = t("判据带 {lo} ~ {hi}℃").format(lo=f"{lo:.1f}", hi=f"{hi:.1f}")
        if spec.tol_c() < TC.SENSOR_STEP:
            txt += "   ⚠ " + t("比传感器一步（{s}℃）还窄").format(s=TC.SENSOR_STEP)
        self.band_lbl.config(text=txt)
        temp, age = self.app.thermo.read()
        if temp is not None and age < 5.0:
            self.live_lbl.config(text=t("当前 {t}℃（差 {d}℃）").format(
                t=f"{temp:.1f}", d=f"{temp - spec.target_c:+.1f}"))
        else:
            self.live_lbl.config(text=t("热电偶还没连上"))

    def get(self):
        spec = TC.GateSpec(enabled=bool(self.enabled.get()),
                           target_c=float(self.target.get()),
                           tol=float(self.tol.get()),
                           tol_mode=self.tol_mode.get(),
                           allow_overshoot=bool(self.overshoot.get()),
                           on_drop=self._drop_map.get(self.drop.get(), "pause"),
                           timeout_s=float(self.timeout.get()),
                           trend_window_s=float(self.window.get()))
        if spec.enabled:
            if not TC.valid_temp(spec.target_c):
                raise ValueError(t("目标温度超出 K 型热电偶量程"))
            if spec.tol_c() <= 0:
                raise ValueError(t("温度容差必须大于 0"))
        return spec.to_dict()


class HelpDialog(tk.Toplevel):
    """一个折叠菜单对应一份帮助。对话框里不再堆说明文字，都收到这儿。"""

    def __init__(self, app, topic):
        super().__init__(app)
        self.app = app
        self.title(t("帮助") + " - " + t(topic))
        self.configure(bg=PANEL)
        self.transient(app)
        wrap = tk.Frame(self, bg=PANEL, padx=14, pady=12)
        wrap.pack(fill=tk.BOTH, expand=True)
        tk.Label(wrap, text=t(topic), bg=PANEL, fg=ACCENT, font=UI_BIG,
                 anchor="w").pack(fill=tk.X)
        body = tk.Frame(wrap, bg=PANEL)
        body.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        width = int(520 * SCALE * FONT_SCALE)
        for title, para in HELP.get(topic, []):
            tk.Label(body, text="· " + t(title), bg=PANEL, fg=TXT, font=UI_BOLD,
                     anchor="w", justify="left").pack(fill=tk.X, pady=(8, 2))
            tk.Label(body, text=t(para), bg=PANEL, fg=MUTED, font=SMALL,
                     anchor="w", justify="left", wraplength=width).pack(fill=tk.X)
        flat_button(wrap, t("知道了"), self.destroy, "primary").pack(
            anchor="e", pady=(14, 0))
        self.bind("<Escape>", lambda e: self.destroy())
        self.update_idletasks()
        x = app.winfo_rootx() + (app.winfo_width() - self.winfo_width()) // 2
        self.geometry(f"+{max(0, x)}+{app.winfo_rooty() + 80}")


class PoseDialog(_Dialog):
    """位置块：只填"去哪儿"。速度、等停稳、负载保护都在「运动调整」里。"""

    def __init__(self, app, step):
        self.step = step
        super().__init__(app, t("位置") + f" · {app.program.index_of(step.id) + 1}")

    def body(self, m):
        self.jf = _JointsFrame(m, self.app, self.step.params.get("joints_deg", {}))
        self.jf.pack(fill=tk.X)

    def extra_buttons(self, bar):
        flat_button(bar, t("预览"), self._preview, "warn").pack(side=tk.LEFT)

    def _preview(self):
        """只走这一步，方便边摆边调。真机会动，所以要确认。"""
        if not self.app.connected:
            messagebox.showwarning(t("没连机械臂"), t("先连上串口。"), parent=self)
            return
        if not messagebox.askyesno(
                t("预览"), t("是否预览？（机械臂会按这些角度真实移动过去）"),
                parent=self):
            return
        one = SQ.Program([SQ.Step(1, SQ.KIND_POSE, {"joints_deg": self.jf.get()})],
                         motion=self.app.program.motion.to_dict())
        run = SQ.SequenceRunner(one, arm=self.app.arm,
                                on_event=lambda msg, lv="info": self.app.ui_q.put(
                                    ("log", msg, lv)))
        run.start()

    def apply(self):
        return {"joints_deg": self.jf.get()}


class TrackDialog(_Dialog):
    """温度记录 / 延时摄影块：只选一个动作。参数和说明都在对应的菜单里。"""

    def __init__(self, app, step):
        self.step = step
        super().__init__(app, t(step.label))

    def body(self, m):
        self.action = tk.StringVar(value=self.step.action())
        for act in SQ.ACTIONS:
            ttk.Radiobutton(m, text=t(SQ.ACTION_LABEL[act]), value=act,
                            variable=self.action).pack(anchor="w", pady=3)

    def apply(self):
        return {"action": self.action.get()}


class WaitDialog(_Dialog):
    def __init__(self, app, step):
        self.step = step
        super().__init__(app, t("等待") + f" · {app.program.index_of(step.id) + 1}")

    def body(self, m):
        val, unit = SQ.split_duration(float(self.step.params.get("seconds", 2.0)),
                                      self.step.params.get("unit"))
        row = ttk.Frame(m)
        row.pack(fill=tk.X)
        ttk.Label(row, text=t("等待时间")).pack(side=tk.LEFT)
        self.val = tk.DoubleVar(value=round(val, 4))
        _spin(row, self.val, 0, 100000, 0.5).pack(side=tk.LEFT, padx=6)
        self._unit_map = {t(u): u for u in SQ.TIME_UNITS}
        self.unit = tk.StringVar(value=t(unit))
        cb = ttk.Combobox(row, textvariable=self.unit, width=7, state="readonly",
                          values=list(self._unit_map))
        cb.pack(side=tk.LEFT)
        cb.bind("<<ComboboxSelected>>", lambda e: self._hint())
        self.val.trace_add("write", lambda *a: self._hint())
        self.hint = ttk.Label(m, text="", style="Muted.TLabel")
        self.hint.pack(anchor="w", pady=(4, 0))
        self.gate = _TempGateFrame(m, self.app, SQ.gate_spec(self.step),
                                   hold_hint="等到温再开始算上面这段时间")
        self.gate.pack(fill=tk.X, pady=(10, 0))
        self._hint()

    def _hint(self):
        try:
            sec = float(self.val.get()) * SQ.TIME_UNITS[
                self._unit_map.get(self.unit.get(), "秒")]
        except (tk.TclError, ValueError, KeyError):
            return
        self.hint.config(text=t("= {s} 秒").format(s=f"{sec:g}"))

    def apply(self):
        unit = self._unit_map.get(self.unit.get())
        if unit not in SQ.TIME_UNITS:
            raise ValueError(t("时间单位不对"))
        sec = float(self.val.get()) * SQ.TIME_UNITS[unit]
        if sec < 0:
            raise ValueError(t("时间不能是负数"))
        return {"seconds": sec, "unit": unit, "temp_gate": self.gate.get()}


class LoopDialog(_Dialog):
    def __init__(self, app, step):
        self.step = step
        super().__init__(app, t("循环") + f" · {app.program.index_of(step.id) + 1}")

    def body(self, m):
        prog = self.app.program
        self.choices = {}
        vals = []
        for i, s in enumerate(prog.steps):
            if s.id == self.step.id:
                continue
            label = t("第 {i} 步  {name}").format(i=i + 1, name=t(s.label))
            vals.append(label)
            self.choices[label] = s.id
        cur = self.step.params.get("target_id")
        cur_label = next((k for k, v in self.choices.items() if v == cur), "")

        row = ttk.Frame(m)
        row.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(row, text=t("回到")).pack(side=tk.LEFT)
        self.target = tk.StringVar(value=cur_label)
        ttk.Combobox(row, textvariable=self.target, values=vals, width=28,
                     state="readonly").pack(side=tk.LEFT, padx=6)

        row2 = ttk.Frame(m)
        row2.pack(fill=tk.X)
        ttk.Label(row2, text=t("循环次数")).pack(side=tk.LEFT)
        self.loops = tk.IntVar(value=int(self.step.params.get("loops", 2)))
        _spin(row2, self.loops, 0, 9999, 1).pack(side=tk.LEFT, padx=6)
        self.hint = ttk.Label(row2, text="", style="Muted.TLabel")
        self.hint.pack(side=tk.LEFT, padx=6)
        self.loops.trace_add("write", lambda *a: self._hint())
        self._hint()

    def _hint(self):
        try:
            k = int(self.loops.get())
        except (tk.TclError, ValueError):
            return
        self.hint.config(text=t("不循环，直接往下") if k <= 1
                         else t("这一段总共做 {n} 次").format(n=k))

    def apply(self):
        label = self.target.get()
        if label not in self.choices:
            raise ValueError(t("先选一个回跳目标"))
        k = int(self.loops.get())
        if k < 0:
            raise ValueError(t("循环次数不能是负数"))
        return {"target_id": self.choices[label], "loops": k}


class ReachDialog(_Dialog):
    """前伸块：只有"从哪儿开始"和"到位停多久（可耦合温度）"。

    运动参数（算法档位、速度、闭环、安全）是整段流程共用的，在菜单栏的
    「运动调整」里改。
    """

    def __init__(self, app, step):
        self.step = step
        super().__init__(app, t("水平前伸") + f" · {app.program.index_of(step.id) + 1}")

    def body(self, m):
        p = self.step.params
        self.use_pose = tk.BooleanVar(value=bool(p.get("use_start_pose", True)))
        ttk.Checkbutton(m, text=t("先摆到下面这个起始位置再前伸"),
                        variable=self.use_pose).pack(anchor="w", pady=(0, 6))
        self.jf = _JointsFrame(m, self.app, p.get("joints_deg", {}))
        self.jf.pack(fill=tk.X)

        box = ttk.LabelFrame(m, text=t("到位停留"), padding=8)
        box.pack(fill=tk.X, pady=(10, 0))
        val, unit = SQ.split_duration(self.step.dwell_s(), p.get("unit"))
        row = ttk.Frame(box)
        row.pack(fill=tk.X)
        ttk.Label(row, text=t("伸到最远点后停")).pack(side=tk.LEFT)
        self.val = tk.DoubleVar(value=round(val, 4))
        _spin(row, self.val, 0, 100000, 0.5).pack(side=tk.LEFT, padx=6)
        self._unit_map = {t(u): u for u in SQ.TIME_UNITS}
        self.unit = tk.StringVar(value=t(unit))
        ttk.Combobox(row, textvariable=self.unit, width=7, state="readonly",
                     values=list(self._unit_map)).pack(side=tk.LEFT)

        self.gate = _TempGateFrame(m, self.app, SQ.gate_spec(self.step),
                                   hold_hint="到位先等到温，再算上面这段")
        self.gate.pack(fill=tk.X, pady=(10, 0))

    def extra_buttons(self, bar):
        flat_button(bar, t("取当前位置"), self._grab).pack(side=tk.LEFT)
        flat_button(bar, t("预览终点"), self._preview).pack(side=tk.LEFT, padx=6)

    def _grab(self):
        self.jf._grab()

    def _preview(self):
        """按机械臂当前姿态算一次终点，不动机械臂。"""
        if not self.app.connected or not self.app.fb:
            messagebox.showwarning(t("没有反馈"),
                                   t("先连上机械臂，把它摆到起始姿态。"), parent=self)
            return
        try:
            import reach_method as RM
            method = self.app.program.motion.reach_method()
            home = RM.HomePose.from_feedback(self.app.fb)
            plan = RM.plan_stroke(home, method.config(), method)
        except Exception as exc:                        # noqa: BLE001
            messagebox.showerror(t("算不了"), str(exc), parent=self)
            return
        messagebox.showinfo(t("终点预览") if plan.ok else t("这个姿态不能用"),
                            plan.message, parent=self)

    def apply(self):
        unit = self._unit_map.get(self.unit.get())
        if unit not in SQ.TIME_UNITS:
            raise ValueError(t("时间单位不对"))
        sec = float(self.val.get()) * SQ.TIME_UNITS[unit]
        if sec < 0:
            raise ValueError(t("时间不能是负数"))
        return {"use_start_pose": bool(self.use_pose.get()),
                "joints_deg": self.jf.get(),
                "seconds": sec, "unit": unit,
                "temp_gate": self.gate.get()}


class MotionDialog(_Dialog):
    """整段流程共用的运动参数：前伸的一整套 + 位置移动 + 安全。

    显示的是"最终会用的值"（预设展开之后）。保存时只有和预设不同的才写进
    overrides —— 这样以后换预设，没动过的项会跟着新预设走，不会被一份旧数值
    悄悄钉死。
    """

    def __init__(self, app, motion):
        self.motion = SQ.MotionProfile.from_dict(motion.to_dict())
        super().__init__(app, t("运动调整"))

    def body(self, m):
        method = self.motion.reach_method()
        cfg = method.config()
        top = ttk.Frame(m)
        top.pack(fill=tk.X)

        left = ttk.Frame(top)
        left.pack(side=tk.LEFT, fill=tk.Y)
        box = ttk.LabelFrame(left, text=t("水平前伸"), padding=8)
        box.pack(fill=tk.X)
        prow = ttk.Frame(box)
        prow.pack(fill=tk.X, pady=2)
        ttk.Label(prow, text=t("算法档位")).pack(side=tk.LEFT)
        self.preset = tk.StringVar(value=method.preset)
        ttk.Combobox(prow, textvariable=self.preset, width=10, state="readonly",
                     values=sorted(PRESETS)).pack(side=tk.LEFT, padx=6)

        arow = ttk.Frame(box)
        arow.pack(fill=tk.X, pady=(6, 0))
        self.auto = tk.BooleanVar(value=bool(method.auto_stroke))
        ttk.Checkbutton(arow, text=t("终点自动算 = 几何可用行程 ×"),
                        variable=self.auto).pack(side=tk.LEFT)
        self.frac = tk.DoubleVar(value=float(method.stroke_frac))
        _spin(arow, self.frac, 0.1, 1.0, 0.05, 6).pack(side=tk.LEFT, padx=6)

        srow = ttk.Frame(box)
        srow.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(srow, text=t("手工终点")).pack(side=tk.LEFT)
        self.stroke = tk.DoubleVar(value=float(method.stroke_mm))
        _spin(srow, self.stroke, 0, 600, 5, 8).pack(side=tk.LEFT, padx=6)
        ttk.Label(srow, text="mm").pack(side=tk.LEFT)

        drow = ttk.Frame(box)
        drow.pack(fill=tk.X, pady=(6, 0))
        ttk.Label(drow, text=t("下垂曲线")).pack(side=tk.LEFT)
        self.droop = tk.StringVar(value=method.droop_file)
        ttk.Entry(drow, textvariable=self.droop, width=22).pack(side=tk.LEFT, padx=6)
        flat_button(drow, t("选…"), self._pick_droop).pack(side=tk.LEFT)

        pbox = ttk.LabelFrame(left, text=t("位置移动"), padding=8)
        pbox.pack(fill=tk.X, pady=(10, 0))
        self.jspeed = tk.DoubleVar(value=self.motion.joint_speed_deg_s)
        self.jsettle = tk.DoubleVar(value=self.motion.joint_settle_s)
        self.jtimeout = tk.DoubleVar(value=self.motion.settle_timeout_s)
        self.wait_settle = tk.BooleanVar(value=bool(self.motion.wait_settle))
        self.guard = tk.BooleanVar(value=bool(self.motion.guard_load))
        for i, (label, var, lo, hi, st, unit) in enumerate((
                ("角速度", self.jspeed, 1, 120, 1, "°/s"),
                ("到位后再停", self.jsettle, 0, 60, 0.5, "s"),
                ("等停稳超时", self.jtimeout, 1, 120, 1, "s"))):
            ttk.Label(pbox, text=t(label)).grid(row=i, column=0, sticky="w", pady=2)
            _spin(pbox, var, lo, hi, st).grid(row=i, column=1, padx=6)
            ttk.Label(pbox, text=unit, style="Muted.TLabel").grid(row=i, column=2,
                                                                  sticky="w")
        ttk.Checkbutton(pbox, text=t("轮询反馈等停稳"), variable=self.wait_settle
                        ).grid(row=3, column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Checkbutton(pbox, text=t("移动中做负载保护"), variable=self.guard
                        ).grid(row=4, column=0, columnspan=3, sticky="w")

        right = ttk.Frame(top)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(14, 0))
        nb = ttk.Notebook(right)
        nb.pack(fill=tk.BOTH, expand=True)
        self.vars = {}
        for group, items in SQ.REACH_EDIT_FIELDS:
            f = ttk.Frame(nb, padding=8)
            nb.add(f, text=t(group))
            for i, (key, label, unit, lo, hi, stp) in enumerate(items):
                ttk.Label(f, text=t(label)).grid(row=i, column=0, sticky="w", pady=2)
                v = tk.DoubleVar(value=float(getattr(cfg, key)))
                self.vars[key] = v
                _spin(f, v, lo, hi, stp).grid(row=i, column=1, padx=6)
                ttk.Label(f, text=unit, style="Muted.TLabel").grid(row=i, column=2,
                                                                   sticky="w")

    def _pick_droop(self):
        path = filedialog.askopenfilename(
            title=t("选下垂曲线"), initialdir="data",
            filetypes=[("JSON", "*.json"), (t("全部"), "*.*")], parent=self)
        if path:
            self.droop.set(path)

    def extra_buttons(self, bar):
        flat_button(bar, t("恢复为该档预设"), self._reset_to_preset).pack(side=tk.LEFT)
        flat_button(bar, t("帮助…"),
                    lambda: self.app.show_help("运动调整")).pack(side=tk.LEFT, padx=6)

    def _reset_to_preset(self):
        cfg = ReachMethod(preset=self.preset.get()).config()
        for key, var in self.vars.items():
            var.set(float(getattr(cfg, key)))

    def apply(self):
        base = ReachMethod(preset=self.preset.get()).config()
        ov = {}
        for key, var in self.vars.items():
            val = float(var.get())
            if key in SQ.REACH_INT_FIELDS:
                val = int(round(val))
            if abs(float(getattr(base, key)) - float(val)) > 1e-9:
                ov[key] = val
        method = ReachMethod(preset=self.preset.get(), auto_stroke=self.auto.get(),
                             stroke_frac=float(self.frac.get()),
                             stroke_mm=float(self.stroke.get()),
                             droop_file=self.droop.get().strip(), overrides=ov)
        return SQ.MotionProfile(
            method=method.to_dict(),
            joint_speed_deg_s=max(1.0, float(self.jspeed.get())),
            joint_settle_s=max(0.0, float(self.jsettle.get())),
            wait_settle=bool(self.wait_settle.get()),
            settle_timeout_s=max(1.0, float(self.jtimeout.get())),
            guard_load=bool(self.guard.get()))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--selftest" in argv:
        # 打包成 exe 之后拿这个冒烟测试：把界面搭起来、画一遍、退出。
        # 窗口模式下看不到 stdout，所以判据是**退出码**。
        app = SequencerApp()
        app.withdraw()
        app.update()
        app._redraw()
        app.update()
        n = len(app.program.steps)
        app.destroy()
        print(f"selftest ok: {n} steps")
        return 0
    app = SequencerApp()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
