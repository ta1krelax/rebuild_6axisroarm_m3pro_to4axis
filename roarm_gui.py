# -*- coding: utf-8 -*-
"""
RoArm-M3 / M3-Pro 本机 GUI 控制器（有线串口）

覆盖 Waveshare wiki 上全部可通过串口下发的 JSON 指令：
  运动控制 T:100/101/102/103/104/1041/106/121/122/123
  反馈     T:105 -> T:1051
  参数     T:108/109/112/114/210
  任务     T:220~231 / T:241 / T:242
  文件系统 T:200~208
  WiFi     T:401~408
  ESP-NOW  T:300~306
  系统     T:502 / T:604
另外提供 PC 端轨迹录制回放、实时位姿可视化和原始 JSON 控制台。

运行：
    py roarm_gui.py
"""

import json
import math
import queue
import threading
import time
from collections import deque

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from serial.tools import list_ports

from roarm_m3 import RoArmM3, Joint, JOINT_LIMITS_RAD, RoArmError
from horizontal_reach import (HorizontalReach, ReachConfig, HomePose,
                              GUARD_JOINTS, PHASE_READY, PHASE_COLLIDE,
                              PHASE_RETRACE, PRESETS)
from trajectory import profile_choices, RUCKIG_AVAILABLE

DEG = 180.0 / math.pi
# 界面上凡是对应 ReachConfig 字段的默认值，都从这里取，不要手抄。
# 手抄过一次：`windup_limit` 在 ReachConfig 改成 25 之后界面还是 12，
# 结果一打开 GUI 就把抗饱和那个回归带回来了。test_gui_reach.py 现在会查这一条。
_RC = ReachConfig()
POLL_MS = 100          # 反馈轮询周期
FOLLOW_MS = 60         # 滑块实时跟随的发送周期

# 关节 UI 定义：(枚举, 显示名, 反馈字段)
JOINT_UI = [
    (Joint.BASE,     "1 BASE 底座",   "b"),
    (Joint.SHOULDER, "2 SHOULDER 肩", "s"),
    (Joint.ELBOW,    "3 ELBOW 肘",    "e"),
    (Joint.WRIST,    "4 WRIST 腕俯仰", "t"),
    (Joint.ROLL,     "5 ROLL 腕翻转",  "r"),
    (Joint.HAND,     "6 HAND 夹爪",   "g"),
]
JOINT_KEY_122 = {Joint.BASE: "b", Joint.SHOULDER: "s", Joint.ELBOW: "e",
                 Joint.WRIST: "t", Joint.ROLL: "r", Joint.HAND: "h"}
JOINT_KEY_102 = {Joint.BASE: "base", Joint.SHOULDER: "shoulder", Joint.ELBOW: "elbow",
                 Joint.WRIST: "wrist", Joint.ROLL: "roll", Joint.HAND: "hand"}


# ----------------------------------------------------------------- 小部件

class SliderRow(ttk.Frame):
    """一行：标签 + 滑块 + 数值输入框 + 可选的 -/+ 点动按钮。"""

    def __init__(self, master, label, lo, hi, init=0.0, unit="", fmt="{:.1f}",
                 on_change=None, on_jog=None, length=230, label_width=14):
        super().__init__(master)
        self.lo, self.hi, self.fmt = lo, hi, fmt
        self.on_change = on_change
        self._silent = False

        ttk.Label(self, text=label, width=label_width, anchor="w").grid(row=0, column=0, sticky="w")

        if on_jog is not None:
            b = ttk.Button(self, text="-", width=2)
            b.grid(row=0, column=1, padx=(0, 2))
            b.bind("<ButtonPress-1>", lambda e: on_jog(-1))
            b.bind("<ButtonRelease-1>", lambda e: on_jog(0))

        self.var = tk.DoubleVar(value=init)
        self.scale = ttk.Scale(self, from_=lo, to=hi, variable=self.var,
                               orient=tk.HORIZONTAL, length=length, command=self._scale_moved)
        self.scale.grid(row=0, column=2, sticky="ew", padx=2)

        if on_jog is not None:
            b = ttk.Button(self, text="+", width=2)
            b.grid(row=0, column=3, padx=(2, 4))
            b.bind("<ButtonPress-1>", lambda e: on_jog(+1))
            b.bind("<ButtonRelease-1>", lambda e: on_jog(0))

        self.svar = tk.StringVar(value=fmt.format(init))
        self.entry = ttk.Entry(self, width=8, textvariable=self.svar, justify="right")
        self.entry.grid(row=0, column=4, padx=2)
        self.entry.bind("<Return>", self._entry_commit)
        self.entry.bind("<FocusOut>", self._entry_commit)

        ttk.Label(self, text=unit, width=4, anchor="w").grid(row=0, column=5)
        self.columnconfigure(2, weight=1)

    def _scale_moved(self, _=None):
        self.svar.set(self.fmt.format(self.var.get()))
        if self.on_change and not self._silent:
            self.on_change()

    def _entry_commit(self, _=None):
        try:
            v = float(self.svar.get())
        except ValueError:
            self.svar.set(self.fmt.format(self.var.get()))
            return
        v = max(self.lo, min(self.hi, v))
        self.var.set(v)
        self.svar.set(self.fmt.format(v))
        if self.on_change:
            self.on_change()

    def get(self):
        return float(self.var.get())

    def set(self, v, silent=True):
        self._silent = silent
        self.var.set(max(self.lo, min(self.hi, float(v))))
        self.svar.set(self.fmt.format(self.var.get()))
        self._silent = False


class ScrollFrame(ttk.Frame):
    """带竖向滚动条的容器。控件多的页签放进来，窗口小了也不会互相挤扁。

    往 .inner 里 pack/grid 内容。
    """

    def __init__(self, master):
        super().__init__(master)
        self.canvas = tk.Canvas(self, highlightthickness=0)
        vsb = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.inner.bind("<Configure>",
                        lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>",
                         lambda e: self.canvas.itemconfigure(self._win, width=e.width))
        self.canvas.bind("<Enter>", lambda e: self.canvas.bind_all("<MouseWheel>", self._wheel))
        self.canvas.bind("<Leave>", lambda e: self.canvas.unbind_all("<MouseWheel>"))

    def _wheel(self, e):
        self.canvas.yview_scroll(int(-e.delta / 120), "units")


def labeled_entry(master, label, default="", width=16, row=0, col=0, label_width=12):
    ttk.Label(master, text=label, width=label_width, anchor="w").grid(row=row, column=col, sticky="w", pady=2)
    var = tk.StringVar(value=default)
    ttk.Entry(master, textvariable=var, width=width).grid(row=row, column=col + 1, sticky="w", pady=2)
    return var


# -------------------------------------------------------------------- 主窗口

class RoArmGUI(tk.Tk):

    def __init__(self):
        super().__init__()
        self.title("RoArm-M3 / M3-Pro 控制器")
        self.geometry("1280x860")
        self.minsize(1100, 720)

        self.arm = None
        self.rx_q = queue.Queue()
        self.ui_q = queue.Queue()          # 工作线程 -> 主线程的日志
        self.fb = {}                       # 最近一次 T:1051 反馈
        self.trail = deque(maxlen=400)     # 末端轨迹
        self.log_paused = tk.BooleanVar(value=False)
        self.poll_on = tk.BooleanVar(value=True)
        self.follow_joints = tk.BooleanVar(value=False)
        self.follow_xyz = tk.BooleanVar(value=False)
        # 单点下发时在 PC 端做插值，避免"一步到位 = 全速冲过去"
        self.smooth_joints = tk.BooleanVar(value=True)
        self.smooth_xyz = tk.BooleanVar(value=True)
        self.auto_sync = tk.BooleanVar(value=True)
        self._synced = False
        self._joints_dirty = False
        self._xyz_dirty = False
        self._recording = []
        self._replay_stop = threading.Event()
        self._ramp_stop = threading.Event()
        self._ramp_thread = None
        # 水平前伸
        self.reach = None
        self.reach_home = None
        self.reach_q = queue.Queue()
        self.reach_samples = deque(maxlen=3000)
        self._reach_dirty = False
        self._reach_finalized = True    # 还没跑过，不需要收尾

        self._build_toolbar()
        # 日志先 pack 到底部，保证它不会被高的页签内容挤没
        self._build_log()
        body = ttk.PanedWindow(self, orient=tk.HORIZONTAL)
        body.pack(fill=tk.BOTH, expand=True, padx=6, pady=(0, 4))
        left = ttk.Frame(body)
        right = ttk.Frame(body)
        body.add(left, weight=3)
        body.add(right, weight=2)
        self._build_tabs(left)
        self._build_monitor(right)

        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(50, self._drain_rx)
        self.after(POLL_MS, self._poll_feedback)
        self.after(FOLLOW_MS, self._follow_tick)
        self.after(150, self._reach_chart_tick)
        self.refresh_ports()

    # =============================================================== 顶部工具条

    def _build_toolbar(self):
        bar = ttk.Frame(self)
        bar.pack(fill=tk.X, padx=6, pady=6)

        ttk.Label(bar, text="串口").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=44, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="刷新", width=6, command=self.refresh_ports).pack(side=tk.LEFT)

        ttk.Label(bar, text="  波特率").pack(side=tk.LEFT)
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(bar, textvariable=self.baud_var, width=9, state="readonly",
                     values=("115200", "921600", "57600", "9600")).pack(side=tk.LEFT, padx=4)

        self.conn_btn = ttk.Button(bar, text="连接", width=8, command=self.toggle_connect)
        self.conn_btn.pack(side=tk.LEFT, padx=8)

        self.state_lbl = ttk.Label(bar, text="● 未连接", foreground="#999")
        self.state_lbl.pack(side=tk.LEFT)

        ttk.Button(bar, text="全部停止", command=self.stop_all).pack(side=tk.RIGHT, padx=4)
        ttk.Button(bar, text="松扭矩", command=lambda: self.tx({"T": 210, "cmd": 0})).pack(side=tk.RIGHT, padx=4)
        ttk.Button(bar, text="回初始位姿", command=lambda: self.tx({"T": 100})).pack(side=tk.RIGHT, padx=4)

    def refresh_ports(self):
        items, self._port_map = [], {}
        for p in list_ports.comports():
            label = f"{p.device} - {p.description}"
            items.append(label)
            self._port_map[label] = p.device
        self.port_cb["values"] = items
        if items and not self.port_var.get():
            # 优先选 CP2102 / CH340
            pick = next((i for i in items if any(k in i for k in ("CP210", "CH340", "CH910", "Silicon"))), items[0])
            self.port_var.set(pick)
        self.log(f"发现 {len(items)} 个串口", "sys")

    # =================================================================== 连接

    def toggle_connect(self):
        if self.arm is not None and self.arm.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        label = self.port_var.get()
        port = self._port_map.get(label, label.split(" ")[0] if label else None)
        if not port:
            messagebox.showwarning("没有串口", "请先选择串口")
            return
        try:
            self._synced = False
            self.arm = RoArmM3(port, baudrate=int(self.baud_var.get()),
                               on_message=self.rx_q.put, connect=True)
        except Exception as exc:
            self.arm = None
            messagebox.showerror("连接失败", str(exc))
            self.log(f"连接失败: {exc}", "err")
            return
        self.conn_btn.config(text="断开")
        self.state_lbl.config(text=f"● 已连接 {port}", foreground="#22aa22")
        self.log(f"已连接 {port} @ {self.baud_var.get()}", "sys")
        self.tx({"T": 105})

    def disconnect(self):
        self._replay_stop.set()
        self._ramp_stop.set()
        if self.reach is not None and self.reach.is_running():
            self.reach.abort()
            self.reach.join(1.5)
        try:
            if self.arm:
                self.arm.close()
        finally:
            self.arm = None
        self.conn_btn.config(text="连接")
        self.state_lbl.config(text="● 未连接", foreground="#999")
        self.log("已断开", "sys")

    @property
    def connected(self):
        return self.arm is not None and self.arm.is_open

    # =============================================================== 发送 / 日志

    def tx(self, cmd, quiet=False):
        """发送一条 JSON 指令（dict）。"""
        if not self.connected:
            if not quiet:
                self.log("未连接，指令未发送", "err")
            return False
        try:
            self.arm.send(cmd)
        except (RoArmError, OSError) as exc:
            self.log(f"发送失败: {exc}", "err")
            return False
        if not quiet:
            self.log(json.dumps(cmd, ensure_ascii=False, separators=(",", ":")), "tx")
        return True

    def _build_log(self):
        frame = ttk.LabelFrame(self, text="通信日志")
        frame.pack(side=tk.BOTTOM, fill=tk.X, expand=False, padx=6, pady=(0, 6))
        top = ttk.Frame(frame)
        top.pack(fill=tk.X)
        ttk.Checkbutton(top, text="暂停刷新", variable=self.log_paused).pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="清空", width=6, command=lambda: self.txt.delete("1.0", tk.END)).pack(side=tk.LEFT)
        self.hide_fb = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="隐藏周期反馈(T:105/1051)", variable=self.hide_fb).pack(side=tk.LEFT, padx=8)

        self.txt = tk.Text(frame, height=7, wrap="none", font=("Consolas", 9))
        sb = ttk.Scrollbar(frame, command=self.txt.yview)
        self.txt.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.txt.pack(fill=tk.BOTH, expand=True)
        self.txt.tag_config("tx", foreground="#0a58ca")
        self.txt.tag_config("rx", foreground="#555555")
        self.txt.tag_config("err", foreground="#cc2222")
        self.txt.tag_config("sys", foreground="#7a3fbf")

    def log(self, text, tag="rx"):
        # Tk 不是线程安全的：工作线程里的日志先进队列，由主线程统一写
        if threading.current_thread() is not threading.main_thread():
            self.ui_q.put((text, tag))
            return
        if self.log_paused.get():
            return
        prefix = {"tx": ">> ", "rx": "<< ", "err": "!! ", "sys": "-- "}.get(tag, "   ")
        self.txt.insert(tk.END, f"{time.strftime('%H:%M:%S')} {prefix}{text}\n", tag)
        if int(self.txt.index("end-1c").split(".")[0]) > 800:
            self.txt.delete("1.0", "300.0")
        self.txt.see(tk.END)

    # =============================================================== 接收循环

    def _drain_rx(self):
        try:
            while True:
                text, tag = self.ui_q.get_nowait()
                self.log(text, tag)
        except queue.Empty:
            pass
        try:
            while True:
                msg = self.rx_q.get_nowait()
                if msg.get("T") == 1051:
                    self.fb = msg
                    self._update_monitor(msg)
                    # 连上后第一次拿到反馈，先把滑块拉到机械臂的真实位置，
                    # 否则第一次"下发"会从默认值一步跨到目标，造成关节猛冲
                    if not self._synced and self.auto_sync.get():
                        self._synced = True
                        self.sync_sliders_from_fb()
                    if not self.hide_fb.get():
                        self.log(json.dumps(msg, separators=(",", ":")), "rx")
                else:
                    self.log(json.dumps(msg, ensure_ascii=False, separators=(",", ":")), "rx")
        except queue.Empty:
            pass
        self._drain_reach()
        self.after(50, self._drain_rx)

    def _poll_feedback(self):
        # 前伸控制器自己按控制周期请求反馈，这里再轮询会挤占串口带宽
        busy = self.reach is not None and self.reach.is_running()
        if self.connected and self.poll_on.get() and not busy:
            self.tx({"T": 105}, quiet=self.hide_fb.get())
        self.after(POLL_MS, self._poll_feedback)

    def _reach_chart_tick(self):
        if self._reach_dirty:
            self._reach_dirty = False
            self._reach_draw()
            if self.reach is not None and self.reach.is_running():
                self._reach_set_status(self.reach.phase)
        # 收尾只看"控制线程结束了没有"，不能看相位：碰撞停止这个相位在判定那一刻
        # （还在跑，接着要退回）和真正结束时都会出现，只看相位会提前放开按钮。
        rc = self.reach
        if rc is not None and not rc.is_running() and not self._reach_finalized:
            self._reach_finalized = True
            self._reach_set_status(rc.phase)
            self.rc_start_btn.state(["!disabled"])
            self._reach_show_stats()
        # 运行中放慢重绘：Tk 重绘占的是主线程，画太勤会把控制线程的 40ms 节拍挤歪
        busy = rc is not None and rc.is_running()
        self.after(300 if busy else 150, self._reach_chart_tick)

    def _follow_tick(self):
        if self.connected:
            if self._joints_dirty and self.follow_joints.get():
                self._send_joints()
            if self._xyz_dirty and self.follow_xyz.get():
                self._send_xyz(direct=True)
        self._joints_dirty = self._xyz_dirty = False
        self.after(FOLLOW_MS, self._follow_tick)

    # ------------------------------------------------------------ 平滑下发

    RAMP_HZ = 30.0          # PC 端插值的下发频率

    def _start_ramp(self, worker):
        """启动一次插值下发；会先掐掉上一次没跑完的。"""
        self._ramp_stop.set()
        th = self._ramp_thread
        if th is not None and th.is_alive():
            th.join(timeout=0.5)
        self._ramp_stop.clear()
        self._ramp_thread = threading.Thread(target=worker, daemon=True)
        self._ramp_thread.start()

    def _ramp(self, start, target, send_fn, speed, min_delta=0.4, weights=None):
        """把 start -> target 拆成小步，按 speed（单位/秒）下发。

        start / target 是同键的 dict。send_fn(dict) 负责组报文并发送。
        weights 用于把不同量纲的分量折算到同一把尺子上（比如坐标是 mm、
        姿态角是弧度，1 rad 大致按 60 mm 算），否则纯转姿态的动作会不做插值。
        """
        keys = list(target)
        w = weights or {}
        max_delta = max(abs(target[k] - start.get(k, target[k])) * w.get(k, 1.0) for k in keys)
        if max_delta < min_delta:
            send_fn(target)
            return
        per_tick = max(float(speed), 1.0) / self.RAMP_HZ
        n = min(int(math.ceil(max_delta / per_tick)), 3000)
        dt = 1.0 / self.RAMP_HZ
        for i in range(1, n + 1):
            if self._ramp_stop.is_set():
                self.log("平滑下发已中止", "sys")
                return
            f = i / n
            send_fn({k: start.get(k, target[k]) + (target[k] - start.get(k, target[k])) * f
                     for k in keys})
            time.sleep(dt)

    def _fb_joints_deg(self):
        return {j: float(self.fb.get(key, 0.0)) * DEG for j, _, key in JOINT_UI}

    def stop_all(self):
        """T:123 把角度模式和坐标模式的 6 个通道全部置停，并中止插值下发。"""
        self._ramp_stop.set()
        for m in (0, 1):
            for axis in range(1, 7):
                self.tx({"T": 123, "m": m, "axis": axis, "cmd": 0, "spd": 0}, quiet=True)
        self.log("已发送全部停止 (T:123 cmd:0 x12)", "sys")

    # ================================================================== 页签

    def _build_tabs(self, parent):
        nb = ttk.Notebook(parent)
        nb.pack(fill=tk.BOTH, expand=True)
        for name, builder in (
            ("关节控制", self._tab_joints),
            ("坐标控制", self._tab_cartesian),
            ("水平前伸", self._tab_reach),
            ("夹爪/参数", self._tab_params),
            ("任务文件", self._tab_mission),
            ("轨迹录制", self._tab_record),
            ("FLASH文件", self._tab_files),
            ("WiFi", self._tab_wifi),
            ("ESP-NOW", self._tab_espnow),
            ("系统", self._tab_system),
            ("控制台", self._tab_console),
        ):
            f = ttk.Frame(nb, padding=8)
            nb.add(f, text=name)
            builder(f)

    # ---------------------------------------------------------- 关节控制页

    def _tab_joints(self, f):
        self.joint_rows = {}
        box = ttk.LabelFrame(f, text="关节角度（度）—— 滑块 = 目标角度，±按钮 = 连续点动 T:123", padding=6)
        box.pack(fill=tk.X)
        for j, name, _ in JOINT_UI:
            lo, hi = JOINT_LIMITS_RAD[j]
            row = SliderRow(box, name, lo * DEG, hi * DEG, init=0.0, unit="°",
                            on_change=self._on_joint_slider,
                            on_jog=lambda d, jj=j: self._jog(jj, d, joint_mode=True))
            row.pack(fill=tk.X, pady=1)
            self.joint_rows[j] = row
        self.joint_rows[Joint.ELBOW].set(90.0)
        self.joint_rows[Joint.HAND].set(180.0)

        opt = ttk.Frame(f)
        opt.pack(fill=tk.X, pady=6)
        ttk.Label(opt, text="速度 spd").grid(row=0, column=0, sticky="w")
        self.j_spd = tk.IntVar(value=30)
        ttk.Spinbox(opt, from_=0, to=4000, textvariable=self.j_spd, width=8).grid(row=0, column=1, padx=4)
        ttk.Label(opt, text="加速度 acc").grid(row=0, column=2, sticky="w", padx=(12, 0))
        self.j_acc = tk.IntVar(value=10)
        ttk.Spinbox(opt, from_=0, to=254, textvariable=self.j_acc, width=8).grid(row=0, column=3, padx=4)
        ttk.Label(opt, text="点动速度").grid(row=0, column=4, sticky="w", padx=(12, 0))
        self.jog_spd = tk.IntVar(value=5)
        ttk.Spinbox(opt, from_=1, to=20, textvariable=self.jog_spd, width=6).grid(row=0, column=5, padx=4)

        mode = ttk.Frame(f)
        mode.pack(fill=tk.X)
        self.j_unit = tk.StringVar(value="deg")
        ttk.Radiobutton(mode, text="角度制 T:122", variable=self.j_unit, value="deg").pack(side=tk.LEFT)
        ttk.Radiobutton(mode, text="弧度制 T:102", variable=self.j_unit, value="rad").pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(mode, text="滑块实时跟随", variable=self.follow_joints).pack(side=tk.LEFT, padx=16)
        ttk.Checkbutton(mode, text="平滑下发（PC端插值，按 spd 限速）",
                        variable=self.smooth_joints).pack(side=tk.LEFT)

        btns = ttk.Frame(f)
        btns.pack(fill=tk.X, pady=8)
        ttk.Button(btns, text="下发全部关节", command=self._send_joints).pack(side=tk.LEFT)
        ttk.Button(btns, text="仅下发选中关节 T:121/101",
                   command=self._send_single_joint).pack(side=tk.LEFT, padx=6)
        ttk.Label(btns, text="选中关节").pack(side=tk.LEFT, padx=(12, 2))
        self.sel_joint = tk.IntVar(value=1)
        ttk.Combobox(btns, textvariable=self.sel_joint, width=4, state="readonly",
                     values=(1, 2, 3, 4, 5, 6)).pack(side=tk.LEFT)
        ttk.Button(btns, text="从反馈同步滑块", command=self.sync_sliders_from_fb).pack(side=tk.LEFT, padx=12)
        ttk.Button(btns, text="回初始位姿 T:100", command=lambda: self.tx({"T": 100})).pack(side=tk.LEFT)

        ttk.Label(f, foreground="#888", wraplength=560, justify="left",
                  text="提示：T:100/103/104 在固件里是阻塞执行的，运动期间发过去的指令可能被丢弃；"
                       "需要连续下发轨迹请用坐标页的 T:1041。").pack(anchor="w", pady=(8, 0))

    def _on_joint_slider(self):
        self._joints_dirty = True

    def _emit_joints(self, deg_by_joint, unit, spd, acc, quiet=True):
        """按指定单位制把一组关节角（度）组成报文发出去。

        unit/spd/acc 必须由调用方在主线程里取好再传进来 —— 插值线程不能碰 tk 变量。
        """
        if unit == "deg":
            cmd = {"T": 122, "spd": spd, "acc": acc}
            for j, _, _ in JOINT_UI:
                cmd[JOINT_KEY_122[j]] = round(deg_by_joint[j], 2)
        else:
            cmd = {"T": 102, "spd": spd, "acc": acc}
            for j, _, _ in JOINT_UI:
                cmd[JOINT_KEY_102[j]] = round(deg_by_joint[j] / DEG, 4)
        self.tx(cmd, quiet=quiet)

    def _send_joints(self):
        unit, spd, acc = self.j_unit.get(), self.j_spd.get(), self.j_acc.get()
        target = {j: self.joint_rows[j].get() for j, _, _ in JOINT_UI}
        # 跟随模式每次只挪一点点，本来就是平滑的，直接发
        if self.follow_joints.get() or not self.smooth_joints.get() or not self.fb:
            self._emit_joints(target, unit, spd, acc, quiet=self.follow_joints.get())
            return
        start = self._fb_joints_deg()
        delta = max(abs(target[j] - start[j]) for j in target)
        if delta >= 0.4:
            self.log(f"平滑下发关节：最大偏差 {delta:.1f}° @ {spd}°/s", "sys")
        self._start_ramp(lambda: self._ramp(
            start, target, lambda d: self._emit_joints(d, unit, spd, acc, quiet=True),
            speed=spd))

    def _send_single_joint(self):
        unit, spd, acc = self.j_unit.get(), self.j_spd.get(), self.j_acc.get()
        j = Joint(self.sel_joint.get())
        val = self.joint_rows[j].get()

        def emit(d):
            a = d[j]
            if unit == "deg":
                self.tx({"T": 121, "joint": int(j), "angle": round(a, 2),
                         "spd": spd, "acc": acc}, quiet=True)
            else:
                self.tx({"T": 101, "joint": int(j), "rad": round(a / DEG, 4),
                         "spd": spd, "acc": acc}, quiet=True)

        if not self.smooth_joints.get() or not self.fb:
            emit({j: val})
            self.log(f"单关节 {j.name} -> {val:.1f}°", "sys")
            return
        start = {j: self._fb_joints_deg()[j]}
        self.log(f"平滑下发单关节 {j.name}: {start[j]:.1f}° -> {val:.1f}° @ {spd}°/s", "sys")
        self._start_ramp(lambda: self._ramp(start, {j: val}, emit, speed=spd))

    def _jog(self, axis, direction, joint_mode=True):
        cmd = 0 if direction == 0 else (1 if direction > 0 else 2)
        self.tx({"T": 123, "m": 0 if joint_mode else 1, "axis": int(axis),
                 "cmd": cmd, "spd": self.jog_spd.get() if cmd else 0})

    def sync_sliders_from_fb(self):
        if not self.fb:
            self.log("还没有收到反馈", "err")
            return
        for j, _, key in JOINT_UI:
            self.joint_rows[j].set(float(self.fb.get(key, 0.0)) * DEG)
        for key, row in (("x", self.x_row), ("y", self.y_row), ("z", self.z_row)):
            row.set(float(self.fb.get(key, 0.0)))
        self.t_row.set(float(self.fb.get("t", 0.0)) * DEG)
        self.r_row.set(float(self.fb.get("r", 0.0)) * DEG)
        self.g_row.set(float(self.fb.get("g", 3.14)) * DEG)
        self.grip_row.set(float(self.fb.get("g", 3.14)) * DEG)
        self.log("滑块已同步到当前反馈", "sys")

    # ---------------------------------------------------------- 坐标控制页

    def _tab_cartesian(self, f):
        box = ttk.LabelFrame(f, text="末端位姿（逆运动学）—— ±按钮 = 坐标模式连续点动 T:123 m:1", padding=6)
        box.pack(fill=tk.X)
        self.x_row = SliderRow(box, "X (mm)", -500, 600, 235, unit="mm", on_change=self._on_xyz_slider,
                               on_jog=lambda d: self._jog(1, d, joint_mode=False))
        self.y_row = SliderRow(box, "Y (mm)", -600, 600, 0, unit="mm", on_change=self._on_xyz_slider,
                               on_jog=lambda d: self._jog(2, d, joint_mode=False))
        self.z_row = SliderRow(box, "Z (mm)", -400, 700, 234, unit="mm", on_change=self._on_xyz_slider,
                               on_jog=lambda d: self._jog(3, d, joint_mode=False))
        self.t_row = SliderRow(box, "T 俯仰", -180, 180, 0, unit="°", on_change=self._on_xyz_slider,
                               on_jog=lambda d: self._jog(4, d, joint_mode=False))
        self.r_row = SliderRow(box, "R 翻转", -180, 180, 0, unit="°", on_change=self._on_xyz_slider,
                               on_jog=lambda d: self._jog(5, d, joint_mode=False))
        self.g_row = SliderRow(box, "G 夹爪", 62, 180, 180, unit="°", on_change=self._on_xyz_slider,
                               on_jog=lambda d: self._jog(6, d, joint_mode=False))
        for r in (self.x_row, self.y_row, self.z_row, self.t_row, self.r_row, self.g_row):
            r.pack(fill=tk.X, pady=1)

        opt = ttk.Frame(f)
        opt.pack(fill=tk.X, pady=6)
        ttk.Label(opt, text="速度系数 spd").grid(row=0, column=0, sticky="w")
        self.c_spd = tk.DoubleVar(value=0.25)
        ttk.Spinbox(opt, from_=0.0, to=10.0, increment=0.05, textvariable=self.c_spd,
                    width=8, format="%.2f").grid(row=0, column=1, padx=4)
        ttk.Checkbutton(opt, text="滑块实时跟随（用 T:1041）",
                        variable=self.follow_xyz).grid(row=0, column=2, padx=16)
        ttk.Label(opt, text="平滑速度").grid(row=0, column=3, sticky="w", padx=(12, 0))
        self.c_rate = tk.DoubleVar(value=60.0)
        ttk.Spinbox(opt, from_=5, to=500, increment=5, textvariable=self.c_rate,
                    width=7).grid(row=0, column=4, padx=4)
        ttk.Label(opt, text="mm/s").grid(row=0, column=5, sticky="w")
        ttk.Checkbutton(opt, text="T:1041 平滑下发（PC端插值）",
                        variable=self.smooth_xyz).grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 0))

        btns = ttk.Frame(f)
        btns.pack(fill=tk.X, pady=6)
        ttk.Button(btns, text="T:104 目标位姿（带速度曲线/阻塞）",
                   command=lambda: self._send_xyz(direct=False)).pack(side=tk.LEFT)
        ttk.Button(btns, text="T:1041 直接控制（非阻塞）",
                   command=lambda: self._send_xyz(direct=True)).pack(side=tk.LEFT, padx=6)
        ttk.Button(btns, text="从反馈同步", command=self.sync_sliders_from_fb).pack(side=tk.LEFT, padx=6)

        single = ttk.LabelFrame(f, text="单轴控制 T:103（阻塞）", padding=6)
        single.pack(fill=tk.X, pady=6)
        ttk.Label(single, text="轴").grid(row=0, column=0)
        self.axis_var = tk.StringVar(value="3 Z")
        ttk.Combobox(single, textvariable=self.axis_var, width=10, state="readonly",
                     values=("1 X", "2 Y", "3 Z", "4 Pitch", "5 Roll", "6 Gripper")).grid(row=0, column=1, padx=4)
        self.axis_pos = labeled_entry(single, "位置", "250", width=10, row=0, col=2, label_width=6)
        ttk.Button(single, text="发送", command=self._send_axis).grid(row=0, column=4, padx=8)

        step = ttk.LabelFrame(f, text="增量步进（读一次反馈后用 T:1041 走过去）", padding=6)
        step.pack(fill=tk.X, pady=6)
        ttk.Label(step, text="步长 mm").grid(row=0, column=0)
        self.step_mm = tk.DoubleVar(value=10.0)
        ttk.Spinbox(step, from_=0.5, to=100, increment=0.5, textvariable=self.step_mm,
                    width=6).grid(row=0, column=1, padx=4)
        pads = [("X+", (1, 0, 0)), ("X-", (-1, 0, 0)), ("Y+", (0, 1, 0)),
                ("Y-", (0, -1, 0)), ("Z+", (0, 0, 1)), ("Z-", (0, 0, -1))]
        for i, (txt, vec) in enumerate(pads):
            ttk.Button(step, text=txt, width=5,
                       command=lambda v=vec: self._step_xyz(*v)).grid(row=0, column=2 + i, padx=2)

    def _on_xyz_slider(self):
        self._xyz_dirty = True

    def _xyz_cmd(self):
        return dict(x=round(self.x_row.get(), 2), y=round(self.y_row.get(), 2),
                    z=round(self.z_row.get(), 2), t=round(self.t_row.get() / DEG, 4),
                    r=round(self.r_row.get() / DEG, 4), g=round(self.g_row.get() / DEG, 4))

    def _send_xyz(self, direct=True):
        c = self._xyz_cmd()
        if not direct:
            # T:104 由固件自己做速度曲线，不需要 PC 端插值
            self.tx({"T": 104, **c, "spd": float(self.c_spd.get())})
            return
        # T:1041 没有速度字段（wiki：以最快速度运动），一步跨太远就会猛冲，
        # 所以这里在 PC 端按 mm/s 拆成小步下发
        if self.follow_xyz.get() or not self.smooth_xyz.get() or not self.fb:
            self.tx({"T": 1041, **c}, quiet=self.follow_xyz.get())
            return
        start = {"x": float(self.fb.get("x", c["x"])), "y": float(self.fb.get("y", c["y"])),
                 "z": float(self.fb.get("z", c["z"])), "t": float(self.fb.get("t", c["t"])),
                 "r": float(self.fb.get("r", c["r"])), "g": float(self.fb.get("g", c["g"]))}
        rate = float(self.c_rate.get())          # 主线程里取好，线程里不能碰 tk 变量
        dist = math.dist((start["x"], start["y"], start["z"]), (c["x"], c["y"], c["z"]))
        self.log(f"平滑下发 T:1041：直线距离 {dist:.1f} mm @ {rate:.0f} mm/s", "sys")

        def emit(d):
            self.tx({"T": 1041, "x": round(d["x"], 2), "y": round(d["y"], 2), "z": round(d["z"], 2),
                     "t": round(d["t"], 4), "r": round(d["r"], 4), "g": round(d["g"], 4)}, quiet=True)

        # 用折算后偏差最大的分量驱动插值步数，姿态角同步过渡
        self._start_ramp(lambda: self._ramp(
            start, c, emit, speed=rate, min_delta=1.0,
            weights={"x": 1.0, "y": 1.0, "z": 1.0, "t": 60.0, "r": 60.0, "g": 60.0}))

    def _send_axis(self):
        try:
            pos = float(self.axis_pos.get())
        except ValueError:
            self.log("单轴位置不是数字", "err")
            return
        axis = int(self.axis_var.get().split()[0])
        self.tx({"T": 103, "axis": axis, "pos": pos, "spd": float(self.c_spd.get())})

    def _step_xyz(self, dx, dy, dz):
        if not self.fb:
            self.log("还没有反馈，无法做增量移动", "err")
            return
        s = float(self.step_mm.get())
        self.tx({"T": 1041,
                 "x": round(self.fb["x"] + dx * s, 2),
                 "y": round(self.fb["y"] + dy * s, 2),
                 "z": round(self.fb["z"] + dz * s, 2),
                 "t": round(self.fb.get("t", 0.0), 4),
                 "r": round(self.fb.get("r", 0.0), 4),
                 "g": round(self.fb.get("g", 3.14), 4)})

    # ---------------------------------------------------------- 水平前伸页

    def _tab_reach(self, outer):
        # 这一页控件多，放进滚动容器，窗口小的时候不会把图表挤扁
        sf = ScrollFrame(outer)
        sf.pack(fill=tk.BOTH, expand=True)
        f = sf.inner

        # ---- 初始位置 ----
        box = ttk.LabelFrame(f, text="① 先把机械臂调水平（底座/肩/肘/腕），再记录初始位置", padding=6)
        box.pack(fill=tk.X)
        b = ttk.Frame(box)
        b.pack(fill=tk.X)
        ttk.Button(b, text="记录当前为水平初始位置",
                   command=self._reach_record_home).pack(side=tk.LEFT)
        ttk.Button(b, text="回到初始位置", command=self._reach_go_home).pack(side=tk.LEFT, padx=6)
        ttk.Button(b, text="松扭矩（手动摆姿势）",
                   command=lambda: self.tx({"T": 210, "cmd": 0})).pack(side=tk.LEFT, padx=6)
        ttk.Button(b, text="开扭矩",
                   command=lambda: self.tx({"T": 210, "cmd": 1})).pack(side=tk.LEFT)
        self.reach_home_lbl = ttk.Label(box, text="（尚未记录）", font=("Consolas", 9),
                                        foreground="#666", justify="left")
        self.reach_home_lbl.pack(anchor="w", pady=(4, 0))

        # ---- 算法版本预设 ----
        pv = ttk.LabelFrame(f, text="算法版本（选一个会自动把下面的参数配好）", padding=6)
        pv.pack(fill=tk.X, pady=(6, 0))
        self.rc_preset = tk.StringVar(value="v4")
        row = ttk.Frame(pv)
        row.pack(fill=tk.X)
        for key, label in (("v1", "V1 闭环补偿"), ("v2", "V2 +滞后前馈"),
                           ("v3", "V3 +两阶段探测"), ("v4", "V4 中段不抖"),
                           ("custom", "自定义")):
            ttk.Radiobutton(row, text=label, variable=self.rc_preset, value=key,
                            command=self._reach_apply_preset).pack(side=tk.LEFT, padx=(0, 12))
        self.rc_preset_lbl = ttk.Label(pv, text="", foreground="#555", wraplength=560,
                                       justify="left", font=("", 8))
        self.rc_preset_lbl.pack(anchor="w", pady=(3, 0))

        # ---- 参数：左右两栏 ----
        cols = ttk.Frame(f)
        cols.pack(fill=tk.X, pady=6)
        left = ttk.Frame(cols)
        right = ttk.Frame(cols)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(8, 0))

        mo = ttk.LabelFrame(left, text="② 轨迹与运动", padding=6)
        mo.pack(fill=tk.X)
        row = 0
        ttk.Label(mo, text="算法").grid(row=row, column=0, sticky="w")
        self.rc_profile = tk.StringVar()
        self._profile_map = {}
        vals = []
        for key, label, ok in profile_choices():
            vals.append(label)
            self._profile_map[label] = key
            if key == "scurve":
                self.rc_profile.set(label)
        ttk.Combobox(mo, textvariable=self.rc_profile, values=vals, width=30,
                     state="readonly").grid(row=row, column=1, columnspan=3, sticky="w", pady=1)
        row += 1
        self.rc_vals = {}
        for label, key, default, lo, hi, step in (
            ("速度 mm/s", "max_vel", 40.0, 1, 300, 5),
            ("加速度 mm/s²", "max_acc", 80.0, 5, 2000, 10),
            ("加加速度 mm/s³", "max_jerk", 400.0, 10, 20000, 50),
            ("控制频率 Hz", "rate_hz", 25.0, 5, 50, 1),
            # 反馈率 = 控制频率 / 这个数。别超过链路实测吞吐（本机 26~27Hz）。
            # 所有调参数据都是在 25/2 = 12.5Hz 下跑的。
            ("每几拍取一次反馈", "fb_divisor", 2, 1, 10, 1),
            ("行程上限 mm（安全兜底）", "max_travel", 300.0, 10, 600, 10),
            ("终点 mm（0=走到上限）", "stroke_mm", 0.0, 0, 600, 10),
            ("停留时间 s", "dwell_s", 2.0, 0, 120, 0.5),
            ("回位稳定 s", "settle_s", 3.0, 0, 20, 0.5),
        ):
            ttk.Label(mo, text=label).grid(row=row, column=0, sticky="w", pady=1)
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(mo, from_=lo, to=hi, increment=step, textvariable=v,
                        width=9).grid(row=row, column=1, sticky="w", padx=4)
            self.rc_vals[key] = v
            row += 1
        # 终点按起始姿态用连杆模型算出来，不用人拍
        au = ttk.Frame(mo)
        au.grid(row=row, column=0, columnspan=4, sticky="w", pady=(3, 2))
        self.rc_auto_stroke = tk.BooleanVar(value=True)
        ttk.Checkbutton(au, text="终点自动算 = 几何可用行程 ×",
                        variable=self.rc_auto_stroke).pack(side=tk.LEFT)
        self.rc_stroke_frac = tk.DoubleVar(value=0.70)
        ttk.Spinbox(au, from_=0.1, to=1.0, increment=0.05,
                    textvariable=self.rc_stroke_frac, width=6).pack(side=tk.LEFT, padx=4)
        ttk.Button(au, text="预览", width=6,
                   command=self._reach_preview_stroke).pack(side=tk.LEFT, padx=4)
        row += 1
        # 挂载工具的偏置（法兰坐标系）。不进控制回路，只影响"杆尖在哪"和统计口径。
        tl = ttk.Frame(mo)
        tl.grid(row=row, column=0, columnspan=4, sticky="w", pady=(0, 2))
        ttk.Label(tl, text="工具偏置  沿法兰轴").pack(side=tk.LEFT)
        for key in ("tool_along", "tool_perp"):
            v = tk.DoubleVar(value=0.0)
            ttk.Spinbox(tl, from_=-600, to=600, increment=5, textvariable=v,
                        width=7).pack(side=tk.LEFT, padx=3)
            self.rc_vals[key] = v
            if key == "tool_along":
                ttk.Label(tl, text="  垂直法兰轴").pack(side=tk.LEFT)
        ttk.Label(tl, text=" mm（装 90° 转接座时管子在'垂直法兰轴'方向）").pack(side=tk.LEFT)
        row += 1
        self.rc_stroke_lbl = ttk.Label(mo, text="", foreground="#0a58ca",
                                       wraplength=340, justify="left", font=("", 8))
        self.rc_stroke_lbl.grid(row=row, column=0, columnspan=4, sticky="w")
        row += 1
        ttk.Label(mo, text="方向").grid(row=row, column=0, sticky="w")
        self.rc_axis = tk.StringVar(value="joint")
        ttk.Radiobutton(mo, text="关节空间直驱（推荐：不走固件笛卡尔通路）",
                        variable=self.rc_axis, value="joint",
                        command=self._reach_axis_hint).grid(
            row=row, column=1, columnspan=3, sticky="w")
        row += 1
        ttk.Radiobutton(mo, text="沿底座朝向（base 角不变）", variable=self.rc_axis,
                        value="radial", command=self._reach_axis_hint).grid(
            row=row, column=1, columnspan=3, sticky="w")
        row += 1
        ttk.Radiobutton(mo, text="沿世界 X 轴（锁 y/z；base≠0 时 base 会转）",
                        variable=self.rc_axis, value="x",
                        command=self._reach_axis_hint).grid(
            row=row, column=1, columnspan=3, sticky="w")
        row += 1
        self.rc_axis_hint = ttk.Label(mo, text="", foreground="#cc6600", wraplength=340,
                                      justify="left", font=("", 8))
        self.rc_axis_hint.grid(row=row, column=0, columnspan=4, sticky="w")
        row += 1
        self.rc_return = tk.BooleanVar(value=True)
        ttk.Checkbutton(mo, text="到极限停留后自动返回初始位置",
                        variable=self.rc_return).grid(row=row, column=0, columnspan=3, sticky="w")

        sa = ttk.LabelFrame(right, text="③ 安全与限位", padding=6)
        sa.pack(fill=tk.X)
        row = 0
        for label, key, default, lo, hi, step in (
            ("关节可用行程 %", "joint_limit_frac", 95.0, 30, 100, 1),
            # 这两个是抗饱和的阈值，**必须明显大于正常跟踪滞后 v·τ**，
            # 否则会一直触发、把实测噪声抄进指令（表现是前伸比回缩抖）。
            # 默认值跟 ReachConfig 保持一致，别在这里另立一套。
            ("指令超前上限 mm", "windup_limit", _RC.windup_limit, 2, 120, 1),
            ("再允许滞后 s", "lag_allow_s", _RC.lag_allow_s, 0.0, 2.0, 0.05),
            ("连续超限拍数", "track_err_ticks", 5, 1, 50, 1),
            ("偏离平面容差 mm", "plane_tol", 60.0, 3, 200, 1),
            ("直线度公差 mm", "z_tol", 2.0, 0.2, 30, 0.2),
            ("硬保护 mm", "z_hard", 15.0, 3, 80, 1),
        ):
            ttk.Label(sa, text=label).grid(row=row, column=0, sticky="w", pady=1)
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(sa, from_=lo, to=hi, increment=step, textvariable=v,
                        width=9).grid(row=row, column=1, sticky="w", padx=4)
            self.rc_vals[key] = v
            row += 1
        self.rc_lookahead = tk.BooleanVar(value=True)
        ttk.Checkbutton(sa, text="预测性刹车（按角速度预判，避免刹停时冲出限位）",
                        variable=self.rc_lookahead).grid(row=row, column=0, columnspan=3, sticky="w")
        row += 1
        self.rc_zguard = tk.BooleanVar(value=True)
        ttk.Checkbutton(sa, text="超出硬保护就刹停（直线度公差只是质量指标，不掐运动）",
                        variable=self.rc_zguard).grid(row=row, column=0, columnspan=3, sticky="w")
        row += 1
        self.rc_preflight = tk.BooleanVar(value=True)
        ttk.Checkbutton(sa, text="开跑前做空指令自检",
                        variable=self.rc_preflight).grid(row=row, column=0, columnspan=3, sticky="w")
        row += 1
        ttk.Label(sa, text="俯仰来源").grid(row=row, column=0, sticky="w")
        self.rc_pitch = tk.StringVar(value="tit")
        ttk.Radiobutton(sa, text="tit", variable=self.rc_pitch,
                        value="tit").grid(row=row, column=1, sticky="w")
        ttk.Radiobutton(sa, text="t", variable=self.rc_pitch,
                        value="t").grid(row=row, column=2, sticky="w")

        # ---- 闭环 ----
        cl = ttk.LabelFrame(f, text="④ 反馈闭环与抖动抑制", padding=6)
        cl.pack(fill=tk.X)
        self.rc_lock = tk.BooleanVar(value=True)
        self.rc_lock_base = tk.BooleanVar(value=True)
        self.rc_lock_pitch = tk.BooleanVar(value=False)
        self.rc_drive_cl = tk.BooleanVar(value=False)
        self.rc_windup = tk.BooleanVar(value=True)
        ttk.Checkbutton(cl, text="锁定 y/z", variable=self.rc_lock).grid(row=0, column=0, sticky="w")
        ttk.Checkbutton(cl, text="锁定 base 角", variable=self.rc_lock_base).grid(row=0, column=1, sticky="w", padx=8)
        ttk.Checkbutton(cl, text="锁定末端俯仰", variable=self.rc_lock_pitch).grid(row=0, column=2, sticky="w", padx=8)
        ttk.Checkbutton(cl, text="前伸方向闭环", variable=self.rc_drive_cl).grid(row=0, column=3, sticky="w", padx=8)
        ttk.Checkbutton(cl, text="抗指令饱和", variable=self.rc_windup).grid(row=0, column=4, sticky="w", padx=8)
        for i, (label, key, default, lo, hi, step) in enumerate((
            ("Kp", "kp", 0.25, 0.0, 2.0, 0.05),
            ("Ki 1/s", "ki", 1.6, 0.0, 8.0, 0.1),
            ("EMA α", "ema_alpha", 0.35, 0.05, 1.0, 0.05),
            ("死区 mm", "deadband_mm", 0.8, 0.0, 10.0, 0.1),
            ("修正限幅 mm", "corr_limit", 45.0, 0.5, 80.0, 0.5),
        )):
            r_, c_ = (1, i) if i < 3 else (2, i - 3)
            ttk.Label(cl, text=label).grid(row=r_, column=c_ * 2, sticky="e", pady=2)
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(cl, from_=lo, to=hi, increment=step, textvariable=v,
                        width=7).grid(row=r_, column=c_ * 2 + 1, sticky="w", padx=(2, 14))
            self.rc_vals[key] = v

        ff = ttk.Frame(cl)
        ff.grid(row=3, column=0, columnspan=10, sticky="w", pady=(4, 0))
        self.rc_ff_auto = tk.BooleanVar(value=True)
        ttk.Checkbutton(ff, text="速度前馈（在线辨识伺服滞后 τ）",
                        variable=self.rc_ff_auto).pack(side=tk.LEFT)
        ttk.Label(ff, text="  τ s").pack(side=tk.LEFT)
        v = tk.DoubleVar(value=0.30)
        ttk.Spinbox(ff, from_=0.0, to=0.6, increment=0.02, textvariable=v,
                    width=7).pack(side=tk.LEFT, padx=4)
        self.rc_vals["lag_ff"] = v
        ttk.Label(ff, foreground="#cc6600", font=("", 8),
                  text="τ 会把速度纹波乘 τ 搬进位置指令；实测 τ=0 时抖动最小"
                  ).pack(side=tk.LEFT, padx=(8, 0))

        # 俯仰（姿态保持）单独一套。用户的核心要求是"前伸全程保持初始设定的
        # 角度不变"，而实测瓶颈就是这个死区：0.30° -> 0.09° 让姿态误差降 33%。
        # 到 0.352°（4 个编码器步）就是硬件地板了，再缩没用。
        pt = ttk.Frame(cl)
        pt.grid(row=4, column=0, columnspan=10, sticky="w", pady=(4, 0))
        ttk.Label(pt, text="俯仰(姿态保持)：").pack(side=tk.LEFT)
        for label, key, lo, hi, step in (
            ("死区°", "pitch_deadband_deg", 0.0, 3.0, 0.03),
            ("kp(0=同上)", "pitch_kp", 0.0, 2.0, 0.05),
            ("ki(0=同上)", "pitch_ki", 0.0, 10.0, 0.2),
            ("限幅°", "pitch_corr_limit_deg", 0.5, 30.0, 0.5),
        ):
            ttk.Label(pt, text="  " + label).pack(side=tk.LEFT)
            v = tk.DoubleVar(value=0.0)
            ttk.Spinbox(pt, from_=lo, to=hi, increment=step, textvariable=v,
                        width=7).pack(side=tk.LEFT, padx=3)
            self.rc_vals[key] = v
        ttk.Label(pt, foreground="#666", font=("", 8),
                  text=" 编码器一步 0.0879°").pack(side=tk.LEFT)

        # v4 调出来的三个平顺化开关。斜率限幅和"只在新帧更新"实测都更差，
        # 默认关掉，留在界面上是为了能复现那两个反例。
        sm = ttk.Frame(cl)
        sm.grid(row=5, column=0, columnspan=10, sticky="w", pady=(4, 0))
        self.rc_pi_on_fresh = tk.BooleanVar(value=False)
        ttk.Checkbutton(sm, text="闭环只在新反馈帧更新（实测更差）",
                        variable=self.rc_pi_on_fresh).pack(side=tk.LEFT)
        for label, key, default, lo, hi, step in (
            ("斜率限幅 mm/拍（0=关，实测更差）", "corr_slew", 0.0, 0.0, 2.0, 0.05),
            ("过此比例行程不再微调（0=关）", "corr_freeze_frac", 0.85, 0.0, 1.0, 0.05),
        ):
            ttk.Label(sm, text="  " + label).pack(side=tk.LEFT)
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(sm, from_=lo, to=hi, increment=step, textvariable=v,
                        width=6).pack(side=tk.LEFT, padx=4)
            self.rc_vals[key] = v

        li = ttk.LabelFrame(f, text="⑤ 起步整定（把静摩擦释放的瞬态放在正式段之前消化掉）", padding=6)
        li.pack(fill=tk.X, pady=(0, 4))
        for i, (label, key, default, lo, hi, step) in enumerate((
            ("整定段长 mm", "leadin_mm", 30.0, 0, 150, 5),
            ("整定速度 mm/s", "leadin_vel", 15.0, 2, 100, 1),
            ("等回位上限 s", "leadin_settle_s", 3.0, 0, 30, 0.5),
        )):
            ttk.Label(li, text=label).grid(row=0, column=i * 2, sticky="e", padx=(0, 2))
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(li, from_=lo, to=hi, increment=step, textvariable=v,
                        width=7).grid(row=0, column=i * 2 + 1, sticky="w", padx=(0, 12))
            self.rc_vals[key] = v
        ttk.Label(li, foreground="#666", font=("", 8), wraplength=560, justify="left",
                  text="整定段长填 0 就关闭。统计和直线度判定都只算正式前伸段。"
                  ).grid(row=1, column=0, columnspan=8, sticky="w", pady=(3, 0))

        tp = ttk.LabelFrame(f, text="⑥ 两阶段 / 连续往复", padding=6)
        tp.pack(fill=tk.X, pady=(0, 4))
        self.rc_probe = tk.BooleanVar(value=True)
        self.rc_droop_ff = tk.BooleanVar(value=True)
        self.rc_droop_learn = tk.BooleanVar(value=True)
        ttk.Checkbutton(tp, text="两阶段探测", variable=self.rc_probe).grid(row=0, column=0, sticky="w")
        ttk.Checkbutton(tp, text="下垂前馈", variable=self.rc_droop_ff).grid(row=0, column=1, sticky="w", padx=8)
        ttk.Checkbutton(tp, text="在线学习", variable=self.rc_droop_learn).grid(row=0, column=2, sticky="w", padx=8)
        # 学到的 5mm 分箱表是锯齿状的（实测逐箱跳变最大 3.16mm），直接当前馈用
        # 就是中段抖动的主要来源。这里选的是**应用侧**怎么降阶，存盘仍存原始曲线。
        dg = ttk.Frame(tp)
        dg.grid(row=0, column=3, columnspan=4, sticky="w", padx=(12, 0))
        ttk.Label(dg, text="查表用").pack(side=tk.LEFT)
        self.rc_droop_src = tk.StringVar(value="cmd")
        ttk.Combobox(dg, textvariable=self.rc_droop_src, width=6, state="readonly",
                     values=("cmd", "meas")).pack(side=tk.LEFT, padx=3)
        ttk.Label(dg, text="曲线降阶").pack(side=tk.LEFT, padx=(6, 0))
        self.rc_droop_fit = tk.StringVar(value="linear")
        ttk.Combobox(dg, textvariable=self.rc_droop_fit, width=8, state="readonly",
                     values=("linear", "const", "table")).pack(side=tk.LEFT, padx=3)
        ttk.Label(tp, foreground="#666", font=("", 8), wraplength=560, justify="left",
                  text="cmd/linear 是实测最优：指令 z 粗糙度 0.271 -> 0.065mm。"
                       "table 是旧行为（原样插值），会把锯齿印到指令上，越跑越抖。"
                  ).grid(row=2, column=0, columnspan=8, sticky="w", pady=(3, 0))
        for i, (label, key, default, lo, hi, step) in enumerate((
            ("探测速度 mm/s", "probe_vel", 60.0, 5, 300, 5),
            ("安全裕度", "probe_margin", 0.98, 0.5, 1.0, 0.01),
            ("往复次数", "cycles", 1, 1, 999, 1),
        )):
            ttk.Label(tp, text=label).grid(row=1, column=i * 2, sticky="e", padx=(0, 2), pady=(4, 0))
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(tp, from_=lo, to=hi, increment=step, textvariable=v,
                        width=7).grid(row=1, column=i * 2 + 1, sticky="w", padx=(0, 12), pady=(4, 0))
            self.rc_vals[key] = v

        # ---- 碰撞检测 ----
        co = ttk.LabelFrame(f, text="⑦ 碰撞检测（负载超阈值 → 就地停 → 沿原路退回起点）",
                            padding=6)
        co.pack(fill=tk.X, pady=(0, 4))
        self.rc_load = tk.BooleanVar(value=True)
        ttk.Checkbutton(co, text="启用碰撞检测", variable=self.rc_load).grid(
            row=0, column=0, sticky="w")
        for i, (label, key, default, lo, hi, step) in enumerate((
            ("负载阈值", "load_limit", 300, 50, 2000, 25),
            ("连续新帧数", "collide_ticks", 2, 1, 20, 1),
            ("回退 mm", "collide_backoff_mm", 3.0, 0.0, 30.0, 0.5),
            ("停住保持 s", "collide_hold_s", 0.4, 0.0, 5.0, 0.1),
            ("退回速度 mm/s", "retrace_vel", 30.0, 5, 150, 5),
        )):
            ttk.Label(co, text=label).grid(row=1, column=i * 2, sticky="e",
                                          padx=(0, 2), pady=(4, 0))
            v = tk.DoubleVar(value=default)
            ttk.Spinbox(co, from_=lo, to=hi, increment=step, textvariable=v,
                        width=7).grid(row=1, column=i * 2 + 1, sticky="w",
                                      padx=(0, 10), pady=(4, 0))
            self.rc_vals[key] = v
        ttk.Label(co, foreground="#cc6600", font=("", 8), wraplength=620,
                  justify="left",
                  text="这台机器正常运动的负载峰值是 135（肘，前伸段），所以阈值 300 有 2.2 倍余量。"
                       "两个盲区：① base 关节的负载字段恒为 0，底座回转方向的碰撞检测不到；"
                       "② 只信 torswitch=1 的关节（拆掉的 roll/夹爪负载是垃圾值）。"
                  ).grid(row=2, column=0, columnspan=12, sticky="w", pady=(4, 0))
        ttk.Label(co, foreground="#666", font=("", 8), wraplength=620,
                  justify="left",
                  text="撞上之后不走「平滑刹停」（那是再往前走一段再停，撞上东西时最不该做）："
                       "钉在末端**实测**位置往回「回退 mm」，保持一下，"
                       "然后照来路面包屑开环退回起点，退回时闭环不参与。"
                       "退回 2s 负载还压不下来会判定卡住并急停（原地保持扭矩，不松）。"
                  ).grid(row=3, column=0, columnspan=12, sticky="w", pady=(1, 0))

        # ---- 控制 ----
        ct = ttk.Frame(f)
        ct.pack(fill=tk.X, pady=6)
        self.rc_start_btn = ttk.Button(ct, text="▶ 开始水平前伸", command=self._reach_start)
        self.rc_start_btn.pack(side=tk.LEFT)
        ttk.Button(ct, text="停止（平滑刹停后返回）",
                   command=self._reach_stop).pack(side=tk.LEFT, padx=6)
        tk.Button(ct, text="■ 急停 (Esc)", command=self._reach_estop,
                  bg="#cc2222", fg="white", activebackground="#aa1111",
                  activeforeground="white", font=("", 10, "bold"), relief=tk.RAISED,
                  padx=12).pack(side=tk.LEFT, padx=10)
        ttk.Button(ct, text="导出 CSV", command=self._reach_export).pack(side=tk.RIGHT)

        self.rc_status = ttk.Label(f, text="状态：未开始", font=("", 10, "bold"))
        self.rc_status.pack(anchor="w")
        self.rc_collide_lbl = ttk.Label(f, text="", foreground="#cc2222",
                                        font=("", 9, "bold"), wraplength=640,
                                        justify="left")
        self.rc_collide_lbl.pack(anchor="w")
        self.rc_stats = ttk.Label(f, text="", font=("Consolas", 9), foreground="#555",
                                  justify="left")
        self.rc_stats.pack(anchor="w", pady=(2, 4))

        # ---- 实时曲线 ----
        ch = ttk.LabelFrame(f, text="实时曲线（上：前伸行程 指令 vs 实测；下：y/z 偏差）", padding=4)
        ch.pack(fill=tk.X, pady=(0, 6))
        self.rc_canvas = tk.Canvas(ch, bg="white", highlightthickness=0, height=155)
        self.rc_canvas.pack(fill=tk.X)
        self.rc_canvas.bind("<Configure>", lambda e: self._reach_draw())

        # 控件的**原始**默认值（套预设之前）。test_gui_reach.py 拿它跟
        # ReachConfig 的默认值比，防止两边悄悄分叉 —— windup_limit 就这么
        # 分叉过一次，害得一打开 GUI 就把抗饱和那个回归带回来。
        self._rc_defaults = {k: v.get() for k, v in self.rc_vals.items()}
        self._reach_apply_preset()
        self.bind_all("<Escape>", lambda e: self._reach_estop())

    # ---- 水平前伸：动作 ----

    def _reach_apply_preset(self):
        """把预设里的参数刷到界面控件上。"""
        name = self.rc_preset.get()
        if name == "custom":
            self.rc_preset_lbl.config(text="自定义：下面的参数按你自己设的来。")
            return
        p = PRESETS[name]
        flags = {"lock_axes": self.rc_lock, "lock_base": self.rc_lock_base,
                 "lock_pitch": self.rc_lock_pitch, "lag_ff_auto": self.rc_ff_auto,
                 "probe_first": self.rc_probe, "use_z_guard": self.rc_zguard,
                 "droop_ff": self.rc_droop_ff, "droop_learn": self.rc_droop_learn,
                 "pi_on_fresh": self.rc_pi_on_fresh, "use_load_limit": self.rc_load}
        strs = {"droop_src": self.rc_droop_src, "droop_fit": self.rc_droop_fit}
        profs = {k: lb for lb, k in self._profile_map.items()}
        for k, v in p.items():
            if k.startswith("_"):
                continue
            if k in flags:
                flags[k].set(bool(v))
            elif k in strs:
                strs[k].set(str(v))
            elif k == "profile":
                if v in profs:
                    self.rc_profile.set(profs[v])
            elif k in self.rc_vals:
                self.rc_vals[k].set(v)
        self.rc_preset_lbl.config(text=f"{name.upper()}：{p['_desc']}")

    def _link_model(self):
        """连杆模型，加载一次缓存住。关节空间模式必须有它才能算逆解。"""
        if getattr(self, "_model_cache", None) is None:
            try:
                import json
                import kinematics as K
                with open("data/link_model.json", encoding="utf-8") as fp:
                    self._model_cache = K.LinkModel.from_dict(json.load(fp))
            except Exception as exc:
                self.log(f"[前伸] 读不到 data/link_model.json：{exc}"
                         f"（关节空间模式需要它，先跑 py kinematics.py）", "err")
                self._model_cache = None
        return self._model_cache

    def _reach_geom_stroke(self, frac):
        """按记录的起始姿态算"保持末端水平还能伸多远"，返回 (终点mm, 说明)。

        用的是 kinematics.py 标定出来的连杆模型（位置残差 RMS 0.0016mm）。
        开跑前先拿模型正解核对一次固件报的 xyz —— 对不上就说明模型或反馈字段
        有问题，这时候算出来的行程不能用，直接拒绝。
        """
        h = self.reach_home
        if h is None:
            return None, "还没有记录初始位置"
        try:
            import json
            import kinematics as K
        except Exception as exc:
            return None, f"kinematics 不可用: {exc}"
        try:
            with open("data/link_model.json", encoding="utf-8") as fp:
                model = K.LinkModel.from_dict(json.load(fp))
        except Exception as exc:
            return None, f"读不到 data/link_model.json（先跑 py kinematics.py）: {exc}"
        j = h.joints
        fx, fy, fz, _ = model.fk(j["base"], j["shoulder"], j["elbow"], j["wrist"])
        err = math.dist((fx, fy, fz), (h.x, h.y, h.z))
        if err > 2.0:
            return None, (f"连杆模型和固件报的 xyz 差 {err:.1f}mm，行程算不准。"
                          f"先跑 py kinematics.py 重新标定。")
        frac_limit = self.rc_vals["joint_limit_frac"].get() / 100.0
        bands = K.bands_from_limits(
            {k: JOINT_LIMITS_RAD[Joint[k.upper()]]
             for k in ("shoulder", "elbow", "wrist")}, frac_limit)
        # 关节模式下**不查任何笛卡尔量** —— 那些判据用的是固件那个幻影夹爪尖
        # 的坐标，手臂折回来时会把物理上完全能跑的姿态否掉。
        joint_mode = self.rc_axis.get() == "joint"
        if joint_mode:
            probs, notes = K.check_start_pose_joint(model, h, bands)
        else:
            probs, notes = K.check_start_pose(model, h)
        if probs:
            return None, "起始姿态不能用：\n" + "\n".join("· " + x for x in probs)
        for x in notes:
            self.log(f"[前伸] 提示：{x}", "sys")
        if joint_mode:
            j2 = h.joints
            rep = K.reach_report_joint(model, j2["shoulder"], j2["elbow"],
                                       j2["wrist"], bands, frac)
        else:
            rep = K.reach_report(model, h.radius, h.z, h.tit, bands, frac)
        msg = (f"正解自检 {err:.3f}mm   几何可用行程 {rep['s_geom']:.1f}mm"
               f"（卡在: {rep['limiter']}）\n"
               f"终点 = {frac * 100:.0f}% × {rep['s_geom']:.1f} = "
               f"{rep['s_target']:.1f}mm   到位关节角 {rep['q_target_deg']}")
        ta, tp = self.rc_vals["tool_along"].get(), self.rc_vals["tool_perp"].get()
        if ta or tp:
            tool = K.Tool(ta, tp)
            dr, dz_t = model.tool_offset(h.tit, tool)
            lev = K.tilt_lever_z(model, h.tit, tool)
            msg += (f"\n杆尖 (r={h.radius + dr:.0f}, z={h.z + dz_t:.0f}) -> "
                    f"(r={h.radius + dr + rep['s_target']:.0f}, "
                    f"z={h.z + dz_t:.0f})    姿态恒定，杆尖位移 = 法兰位移"
                    f"\n姿态抖动的水平力臂 {lev:.0f}mm："
                    f"俯仰抖 0.01° -> 杆尖高度抖 {lev * math.radians(0.01):.3f}mm")
        return rep["s_target"], msg

    def _reach_preview_stroke(self):
        stroke, msg = self._reach_geom_stroke(self.rc_stroke_frac.get())
        if stroke is None:
            self.rc_stroke_lbl.config(text="⚠ " + msg, foreground="#cc2222")
            self.log(f"[前伸] 终点算不出来：{msg}", "err")
            return
        self.rc_stroke_lbl.config(text=msg, foreground="#0a58ca")
        self.rc_vals["stroke_mm"].set(round(stroke, 1))
        cap = max(self.rc_vals["max_travel"].get(), stroke * 1.12)
        self.rc_vals["max_travel"].set(round(cap, 0))

    def _reach_axis_hint(self):
        """base 角不为 0 时，提醒"沿世界 X 轴"会把 base 转过去。"""
        h = self.reach_home
        base_deg = (h.theta * DEG) if h else (
            math.degrees(math.atan2(self.fb["y"], self.fb["x"])) if self.fb else 0.0)
        if self.rc_axis.get() == "joint":
            self.rc_axis_hint.config(
                text="关节空间直驱：base 关节角直接下发保持不变，"
                     "qs+qe+qw 恒定（= 朝向不变），腕心沿水平线前伸。"
                     "不使用固件的笛卡尔逆解，也没有基于末端 xyz 的判据。",
                foreground="#227722")
            return
        if self.rc_axis.get() == "x" and abs(base_deg) > 1.0:
            self.rc_axis_hint.config(
                text=f"⚠ 当前底座朝向 {base_deg:.1f}°，沿世界 X 轴前伸会让 base 角一路转向 0°。"
                     f"要保持 base 不变，请选“沿底座朝向”。")
        else:
            self.rc_axis_hint.config(text="")

    def _reach_record_home(self):
        if not self.fb:
            self.log("还没有反馈，无法记录", "err")
            return
        self.reach_home = HomePose.from_feedback(self.fb, self.rc_pitch.get())
        self.reach_home_lbl.config(text="初始位置：" + self.reach_home.describe(),
                                   foreground="#227722")
        self.log(f"已记录水平初始位置（底座朝向 {self.reach_home.theta * DEG:.2f}°）", "sys")
        self._reach_axis_hint()

    def _reach_go_home(self):
        if self.reach_home is None:
            self.log("还没有记录初始位置", "err")
            return
        h = self.reach_home
        self.x_row.set(h.x)
        self.y_row.set(h.y)
        self.z_row.set(h.z)
        self.t_row.set(h.t * DEG)
        self.r_row.set(h.r * DEG)
        self.g_row.set(h.g * DEG)
        self._send_xyz(direct=True)          # 走平滑下发，不会猛冲

    def _reach_config(self):
        v = {k: var.get() for k, var in self.rc_vals.items()}
        return ReachConfig(
            axis_mode=self.rc_axis.get(),
            profile=self._profile_map[self.rc_profile.get()],
            rate_hz=v["rate_hz"], fb_divisor=max(1, int(v["fb_divisor"])),
            max_vel=v["max_vel"], max_acc=v["max_acc"],
            max_jerk=v["max_jerk"], max_travel=v["max_travel"],
            joint_limit_frac=v["joint_limit_frac"] / 100.0,
            lookahead_brake=self.rc_lookahead.get(),
            track_err_limit=v["windup_limit"] + 3.0,
            track_err_ticks=int(v["track_err_ticks"]),
            plane_tol=v["plane_tol"], load_limit=int(v["load_limit"]),
            use_load_limit=self.rc_load.get(),
            collide_ticks=max(1, int(v["collide_ticks"])),
            collide_backoff_mm=v["collide_backoff_mm"],
            collide_hold_s=v["collide_hold_s"], retrace_vel=v["retrace_vel"],
            ema_alpha=v["ema_alpha"], lock_axes=self.rc_lock.get(),
            lock_base=self.rc_lock_base.get(),
            lock_pitch=self.rc_lock_pitch.get(), drive_closed_loop=self.rc_drive_cl.get(),
            kp=v["kp"], ki=v["ki"], deadband_mm=v["deadband_mm"],
            corr_limit=v["corr_limit"],
            anti_windup=self.rc_windup.get(), windup_limit=v["windup_limit"],
            lag_allow_s=v["lag_allow_s"],
            pitch_source=self.rc_pitch.get(), preflight=self.rc_preflight.get(),
            dwell_s=v["dwell_s"], return_home=self.rc_return.get(),
            settle_s=v["settle_s"],
            lag_ff=v["lag_ff"], lag_ff_auto=self.rc_ff_auto.get(),
            use_z_guard=self.rc_zguard.get(), z_tol=v["z_tol"], z_hard=v["z_hard"],
            probe_first=self.rc_probe.get(), probe_vel=v["probe_vel"],
            probe_margin=v["probe_margin"], droop_ff=self.rc_droop_ff.get(),
            droop_learn=self.rc_droop_learn.get(), cycles=max(1, int(v["cycles"])),
            leadin_mm=v["leadin_mm"], leadin_vel=v["leadin_vel"],
            leadin_settle_s=v["leadin_settle_s"],
            stroke_mm=v["stroke_mm"],
            droop_src=self.rc_droop_src.get(), droop_fit=self.rc_droop_fit.get(),
            pi_on_fresh=self.rc_pi_on_fresh.get(), corr_slew=v["corr_slew"],
            corr_freeze_frac=v["corr_freeze_frac"],
            tool_along=v["tool_along"], tool_perp=v["tool_perp"],
            pitch_kp=v["pitch_kp"], pitch_ki=v["pitch_ki"],
            pitch_deadband_deg=v["pitch_deadband_deg"],
            pitch_corr_limit_deg=v["pitch_corr_limit_deg"],
        )

    def _reach_start(self):
        if not self.connected:
            self.log("未连接", "err")
            return
        if self.reach is not None and self.reach.is_running():
            self.log("前伸已经在运行", "err")
            return
        if self.reach_home is None:
            messagebox.showwarning("先记录初始位置",
                                   "请先把机械臂调水平，然后点“记录当前为水平初始位置”。")
            return
        limits = {n: JOINT_LIMITS_RAD[Joint[n.upper()]] for n in GUARD_JOINTS}
        if self.rc_auto_stroke.get():
            stroke, msg = self._reach_geom_stroke(self.rc_stroke_frac.get())
            if stroke is None:
                self.rc_stroke_lbl.config(text="⚠ " + msg, foreground="#cc2222")
                messagebox.showerror("终点算不出来", msg)
                return
            self.rc_stroke_lbl.config(text=msg, foreground="#0a58ca")
            self.rc_vals["stroke_mm"].set(round(stroke, 1))
            self.rc_vals["max_travel"].set(
                round(max(self.rc_vals["max_travel"].get(), stroke * 1.12), 0))
            self.log(f"[前伸] 终点按起始姿态算出来 {stroke:.1f}mm", "sys")
        cfg = self._reach_config()
        self.reach_samples.clear()
        self.reach = HorizontalReach(
            self.arm, self.reach_home, cfg, limits, model=self._link_model(),
            on_event=lambda m, l="info": self.reach_q.put(("event", l, m)),
            on_sample=lambda s: self.reach_q.put(("sample", s)),
            on_phase=lambda p: self.reach_q.put(("phase", p)),
        )
        self.reach.start()
        self.rc_start_btn.state(["disabled"])
        self._reach_finalized = False
        self.rc_collide_lbl.config(text="")
        self.log(f"水平前伸启动：{cfg.profile}", "sys")

    def _reach_stop(self):
        if self.reach and self.reach.is_running():
            self.reach.request_stop()
            self.log("已请求平滑停止", "sys")

    def _reach_estop(self):
        if self.reach and self.reach.is_running():
            self.reach.abort()
            self.log("急停！", "err")
        else:
            self.stop_all()

    def _reach_export(self):
        if self.reach is None or not self.reach.samples:
            self.log("没有可导出的数据", "err")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv",
                                            filetypes=[("CSV", "*.csv")])
        if path:
            n = self.reach.to_csv(path)
            self.log(f"已导出 {n} 条采样到 {path}", "sys")

    def _drain_reach(self):
        try:
            while True:
                item = self.reach_q.get_nowait()
                kind = item[0]
                if kind == "event":
                    _, level, msg = item
                    tag = {"error": "err", "warn": "err", "ok": "sys"}.get(level, "sys")
                    self.log(f"[前伸] {msg}", tag)
                elif kind == "sample":
                    self.reach_samples.append(item[1])
                    self._reach_dirty = True
                elif kind == "phase":
                    self._reach_set_status(item[1])
        except queue.Empty:
            pass

    def _reach_set_status(self, phase):
        rc = self.reach
        txt = f"状态：{phase}"
        if rc:
            if rc.reached:
                txt += f"   最远前伸 {rc.reached:.1f} mm"
            if rc.stop_reason:
                txt += f"   |  {rc.stop_reason}"
        color = {"已急停": "#cc2222", PHASE_COLLIDE: "#cc2222",
                 PHASE_RETRACE: "#cc6600", "完成": "#227722"}.get(phase, "#0a58ca")
        self.rc_status.config(text=txt, foreground=color)
        # 撞了要显眼，而且要说清"停在哪、退到哪"
        if rc is not None and rc.collision:
            c = rc.collision
            extra = (f"⚠ 碰撞：{c['joint']} 负载 {c['load']:.0f} > 阈值 {c['limit']}"
                     f"（{c['phase']} 阶段，行程 {c['s_meas']:.1f}mm，t={c['t']:.2f}s）"
                     f"　→ 就地停在 {c['s_hold']:.1f}mm，来路 {len(rc.trail)} 个记录点")
            if phase == PHASE_COLLIDE and not rc.is_running():
                extra += f"，已沿原路退回（最终 {rc.samples[-1]['s_meas']:.2f}mm）"
            self.rc_collide_lbl.config(text=extra)
        elif not (rc is not None and rc.is_running()):
            self.rc_collide_lbl.config(text="")
        # 收尾（放开按钮、出统计）统一由 _reach_chart_tick 按"线程结束"来做

    def _reach_show_stats(self):
        if self.reach is None or not self.reach.samples:
            return
        last_pass = self.reach.samples[-1].get("pass_no", 1)
        st = self.reach.jitter_stats("前伸", pass_no=last_pass)
        if not st:
            return
        cfg_tol = self.rc_vals["z_tol"].get()
        txt = (f"正式前伸段 {st['n']} 拍  "
               f"跟踪误差 均值 {st['err']['mean']:.2f} / σ {st['err']['std']:.2f}mm   "
               f"侧向 峰峰 {st['lat']['pp']:.2f}mm   base 角 峰峰 {st['base']['pp']:.3f}°   "
               f"末端倾角 峰峰 {st['tit']['pp']:.2f}°")
        main = [s for s in self.reach.samples if s["phase"] == "前伸" and "dz" in s]
        if main:
            by_cycle = {}
            for s in main:
                by_cycle.setdefault(s.get("cycle", 1), []).append(s["dz"])
            lines = []
            for c, dzs in sorted(by_cycle.items()):
                bad = sum(1 for v in dzs if abs(v) > cfg_tol)
                d1 = [dzs[i + 1] - dzs[i] for i in range(len(dzs) - 1)]
                rms = (sum(v * v for v in d1) / len(d1)) ** 0.5 if d1 else 0.0
                lines.append(f"第{c}轮 最大|dz| {max(abs(v) for v in dzs):.2f}mm  "
                             f"超差 {100 * bad / len(dzs):.1f}%  抖动RMS {rms:.3f}mm")
            txt += f"\n【直线度 公差±{cfg_tol:.1f}mm】" + "   ".join(lines)
        txt += self._reach_core_stats()
        self.rc_stats.config(text=txt)

    def _reach_core_stats(self):
        """正式的中段指标（metrics.py）。上面那几行是快速回归用的粗指标。

        这一组才是调参时该看的：只用新反馈帧、从原始反馈重算、0.5~3Hz 带通、
        只统计中段（起步整定段和靠近极限那一截都不算）。填了工具偏置还会
        多报一组**杆尖**的 —— 挂了杆之后法兰那组会系统性低估。
        """
        rc, h = self.reach, self.reach_home
        if rc is None or h is None or not rc.samples:
            return ""
        try:
            import json
            import kinematics as K
            import metrics as M
        except Exception as exc:
            return f"\n（中段指标算不出来：{exc}）"
        model = tool = None
        ta, tp = self.rc_vals["tool_along"].get(), self.rc_vals["tool_perp"].get()
        if ta or tp:
            try:
                with open("data/link_model.json", encoding="utf-8") as fp:
                    model = K.LinkModel.from_dict(json.load(fp))
                tool = K.Tool(ta, tp)
            except Exception:
                model = tool = None
        cyc = rc.samples[-1].get("cycle", 1)
        try:
            r = M.analyse(rc.samples, rc.z_ref, h.theta, cycle=cyc,
                          model=model, tool=tool, tit0=rc.pitch_ref)
        except Exception as exc:
            return f"\n（中段指标算不出来：{exc}）"
        if not r.get("ok"):
            return f"\n【中段指标】不可用：{r.get('why', '?')}"
        out = (f"\n【中段抖动 第{cyc}轮】总 {r['jitter']:.3f}mm "
               f"(dz {r['jit_dz']:.3f} / 侧向 {r['jit_lat']:.3f} / 行程 {r['jit_s']:.3f})"
               f"   指令z粗糙 {r['jit_cmd_z']:.3f}   指令s粗糙 {r['jit_cmd_s']:.3f}"
               f"\n    窗口 {r['s_lo']:.0f}~{r['s_hi']:.0f}mm ({r['n_core']} 新帧)"
               f"   中段|dz|max {r['dz_core']['max_abs']:.2f}mm"
               f"   尾段(靠近极限)|dz|max {r['dz_tail']['max_abs']:.2f}mm")
        if "tit_err_core" in r:
            out += (f"\n【姿态保持】离设定角最远 {r['tit_err_core']['max_abs']:.3f}°"
                    f"（{r['tit_err_core']['max_abs'] / 0.0879:.1f} 个编码器步）"
                    f"   峰峰 {r['tit_err_core']['pp']:.3f}°"
                    f"   带通抖动 {r['jit_tit_deg']:.4f}°"
                    f"   ← 这台机器的地板是 4 步 = 0.352°")
        if "jit_tip" in r:
            out += (f"\n【杆尖】总抖动 {r['jit_tip']:.3f}mm "
                    f"(高度 {r['jit_tip_dz']:.3f}，是法兰的 "
                    f"{r['tip_over_flange']:.2f} 倍)"
                    f"   中段|dz|max {r['dz_tip_core']['max_abs']:.2f}mm"
                    f"   ← 挂了杆看这一组，法兰那组会低估")
        # 抗饱和触发计数：正常应该几乎不涨。一直涨说明阈值定低了、
        # 实测噪声被抄进了指令 —— 表现就是前伸明显比回缩抖。
        ext = [x for x in rc.samples
               if x["phase"] == "前伸" and x.get("cycle", 1) == cyc]
        if ext and "resync_ticks" in ext[0]:
            n_rs = ext[-1]["resync_ticks"] - ext[0]["resync_ticks"]
            frac = 100.0 * n_rs / max(1, len(ext))
            warn = ("   ⚠ 触发太频繁：把「指令超前上限」或「再允许滞后」调大，"
                    "否则实测噪声会被抄进指令，前伸会比回缩抖"
                    if frac > 10 else "   ✓ 正常")
            out += f"\n【抗饱和】前伸段触发 {n_rs}/{len(ext)} 拍 ({frac:.0f}%){warn}"
        return out

    def _reach_draw(self):
        c = self.rc_canvas
        c.delete("all")
        W = c.winfo_width() or 600
        H = c.winfo_height() or 170
        if W < 80 or H < 60:
            return
        pad = 26
        h1 = int((H - pad) * 0.62)          # 上图高度
        c.create_line(pad, h1, W - 4, h1, fill="#ddd")
        c.create_text(6, 10, text="行程 mm", anchor="w", fill="#888", font=("", 8))
        c.create_text(6, h1 + 12, text="偏差 mm", anchor="w", fill="#888", font=("", 8))

        data = list(self.reach_samples)
        if len(data) < 2:
            return
        # 抽稀：画布最多几百像素宽，画上千个点纯属浪费。
        # 重绘发生在主线程，画得越久越容易把控制线程的节拍挤歪。
        max_pts = max(120, W - 40)
        if len(data) > max_pts:
            k = len(data) / max_pts
            data = [data[int(i * k)] for i in range(max_pts)]
        n = len(data)
        s_all = [d["s_cmd"] for d in data] + [d["s_meas"] for d in data]
        smin, smax = min(s_all), max(s_all)
        if smax - smin < 1.0:
            smax = smin + 1.0

        def px(i):
            return pad + (W - pad - 6) * i / max(1, n - 1)

        def py1(v):
            return 6 + (h1 - 12) * (1.0 - (v - smin) / (smax - smin))

        for key, color in (("s_cmd", "#4a90d9"), ("s_meas", "#e2574c")):
            pts = []
            for i, d in enumerate(data):
                pts.extend((px(i), py1(d[key])))
            c.create_line(*pts, fill=color, width=1)
        c.create_text(W - 8, 8, text="■ 指令", anchor="e", fill="#4a90d9", font=("", 8))
        c.create_text(W - 8, 20, text="■ 实测", anchor="e", fill="#e2574c", font=("", 8))
        c.create_text(pad - 2, 24, text=f"{smax:.0f}", anchor="e", fill="#999", font=("", 7))
        c.create_text(pad - 2, h1 - 8, text=f"{smin:.0f}", anchor="e", fill="#999", font=("", 7))

        # 下图：y/z 偏差
        home = self.reach_home
        if home is None:
            return
        devs = [(d["y_meas"] - home.y, d["z_meas"] - home.z) for d in data]
        m = max(1.0, max(max(abs(a), abs(b)) for a, b in devs))
        base = h1 + (H - h1) / 2

        def py2(v):
            return base - (H - h1 - 16) / 2 * (v / m)

        c.create_line(pad, base, W - 4, base, fill="#eee")
        for idx, color, label in ((0, "#22aa88", "y"), (1, "#aa7722", "z")):
            pts = []
            for i, dv in enumerate(devs):
                pts.extend((px(i), py2(dv[idx])))
            c.create_line(*pts, fill=color, width=1)
        c.create_text(W - 8, h1 + 10, text="■ y  ■ z", anchor="e", fill="#666", font=("", 8))
        c.create_text(pad - 2, py2(m) + 8, text=f"+{m:.1f}", anchor="e", fill="#999", font=("", 7))
        c.create_text(pad - 2, py2(-m) - 6, text=f"-{m:.1f}", anchor="e", fill="#999", font=("", 7))

    # ------------------------------------------------------- 夹爪 / 参数页

    def _tab_params(self, f):
        g = ttk.LabelFrame(f, text="夹爪 T:106（1.08 rad 闭合 ~ 3.14 rad 张开）", padding=6)
        g.pack(fill=tk.X)
        self.grip_row = SliderRow(g, "夹爪角度", 62, 180, 180, unit="°",
                                  on_change=lambda: self.tx(
                                      {"T": 106, "cmd": round(self.grip_row.get() / DEG, 4),
                                       "spd": self.grip_spd.get(), "acc": self.grip_acc.get()}, quiet=True)
                                  if self.grip_follow.get() else None)
        self.grip_row.pack(fill=tk.X)
        r = ttk.Frame(g)
        r.pack(fill=tk.X, pady=4)
        self.grip_spd = tk.IntVar(value=0)
        self.grip_acc = tk.IntVar(value=0)
        self.grip_follow = tk.BooleanVar(value=False)
        ttk.Label(r, text="spd").pack(side=tk.LEFT)
        ttk.Spinbox(r, from_=0, to=4000, textvariable=self.grip_spd, width=7).pack(side=tk.LEFT, padx=4)
        ttk.Label(r, text="acc").pack(side=tk.LEFT)
        ttk.Spinbox(r, from_=0, to=254, textvariable=self.grip_acc, width=7).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(r, text="拖动即发", variable=self.grip_follow).pack(side=tk.LEFT, padx=8)
        ttk.Button(r, text="发送", command=lambda: self.tx(
            {"T": 106, "cmd": round(self.grip_row.get() / DEG, 4),
             "spd": self.grip_spd.get(), "acc": self.grip_acc.get()})).pack(side=tk.LEFT, padx=8)
        ttk.Button(r, text="张开", command=lambda: self.tx({"T": 106, "cmd": 3.14, "spd": 0, "acc": 0})).pack(side=tk.LEFT)
        ttk.Button(r, text="闭合", command=lambda: self.tx({"T": 106, "cmd": 1.08, "spd": 0, "acc": 0})).pack(side=tk.LEFT, padx=4)

        t = ttk.LabelFrame(f, text="扭矩锁 T:210", padding=6)
        t.pack(fill=tk.X, pady=6)
        ttk.Button(t, text="开启扭矩锁", command=lambda: self.tx({"T": 210, "cmd": 1})).pack(side=tk.LEFT)
        ttk.Button(t, text="关闭扭矩锁（可手动拖动）",
                   command=lambda: self.tx({"T": 210, "cmd": 0})).pack(side=tk.LEFT, padx=6)

        d = ttk.LabelFrame(f, text="动态外力自适应 T:112（各关节扭矩上限）", padding=6)
        d.pack(fill=tk.X, pady=6)
        self.dyn = {}
        for i, (k, dv) in enumerate((("b", 60), ("s", 110), ("e", 50), ("t", 50), ("r", 50), ("h", 50))):
            ttk.Label(d, text=k).grid(row=0, column=i * 2, padx=(6, 0))
            v = tk.IntVar(value=dv)
            ttk.Spinbox(d, from_=0, to=1000, textvariable=v, width=6).grid(row=0, column=i * 2 + 1)
            self.dyn[k] = v
        ttk.Button(d, text="开启 mode:1", command=lambda: self.tx(
            {"T": 112, "mode": 1, **{k: v.get() for k, v in self.dyn.items()}})).grid(row=1, column=0, columnspan=4, pady=6, sticky="w")
        ttk.Button(d, text="关闭 mode:0（全部 1000）", command=lambda: self.tx(
            {"T": 112, "mode": 0, "b": 1000, "s": 1000, "e": 1000,
             "t": 1000, "r": 1000, "h": 1000})).grid(row=1, column=4, columnspan=6, pady=6, sticky="w")

        p = ttk.LabelFrame(f, text="关节 PID T:108 / T:109", padding=6)
        p.pack(fill=tk.X, pady=6)
        ttk.Label(p, text="关节").grid(row=0, column=0)
        self.pid_joint = tk.IntVar(value=3)
        ttk.Combobox(p, textvariable=self.pid_joint, width=4, state="readonly",
                     values=(1, 2, 3, 4, 5, 6)).grid(row=0, column=1, padx=4)
        ttk.Label(p, text="P").grid(row=0, column=2)
        self.pid_p = tk.IntVar(value=16)
        ttk.Spinbox(p, from_=0, to=255, textvariable=self.pid_p, width=6).grid(row=0, column=3, padx=4)
        ttk.Label(p, text="I").grid(row=0, column=4)
        self.pid_i = tk.IntVar(value=0)
        ttk.Spinbox(p, from_=0, to=255, textvariable=self.pid_i, width=6).grid(row=0, column=5, padx=4)
        ttk.Button(p, text="设置", command=lambda: self.tx(
            {"T": 108, "joint": self.pid_joint.get(),
             "p": self.pid_p.get(), "i": self.pid_i.get()})).grid(row=0, column=6, padx=8)
        ttk.Button(p, text="全部恢复默认 T:109",
                   command=lambda: self.tx({"T": 109})).grid(row=0, column=7)

        l = ttk.LabelFrame(f, text="LED T:114", padding=6)
        l.pack(fill=tk.X, pady=6)
        self.led_row = SliderRow(l, "亮度", 0, 255, 0, fmt="{:.0f}",
                                 on_change=lambda: self.tx({"T": 114, "led": int(self.led_row.get())}, quiet=True))
        self.led_row.pack(fill=tk.X)
        ttk.Button(l, text="全亮", command=lambda: (self.led_row.set(255), self.tx({"T": 114, "led": 255}))).pack(side=tk.LEFT, pady=4)
        ttk.Button(l, text="熄灭", command=lambda: (self.led_row.set(0), self.tx({"T": 114, "led": 0}))).pack(side=tk.LEFT, padx=6)

    # ---------------------------------------------------------- 任务文件页

    def _tab_mission(self, f):
        top = ttk.Frame(f)
        top.pack(fill=tk.X)
        self.mi_name = labeled_entry(top, "任务名", "mission_a", row=0, col=0)
        self.mi_intro = labeled_entry(top, "简介", "test mission", width=30, row=0, col=2)

        p = ttk.Frame(f)
        p.pack(fill=tk.X, pady=4)
        self.mi_step = labeled_entry(p, "step(JSON)", '{"T":114,"led":255}', width=42, row=0, col=0)
        self.mi_num = labeled_entry(p, "stepNum", "1", width=8, row=1, col=0)
        self.mi_spd = labeled_entry(p, "spd", "0.25", width=8, row=1, col=2, label_width=6)
        self.mi_delay = labeled_entry(p, "delay(ms)", "1000", width=8, row=2, col=0)
        self.mi_times = labeled_entry(p, "times", "1", width=8, row=2, col=2, label_width=6)

        def num():
            return int(float(self.mi_num.get()))

        grid = ttk.Frame(f)
        grid.pack(fill=tk.X, pady=8)
        cmds = [
            ("T:220 新建任务", lambda: self.tx({"T": 220, "name": self.mi_name.get(), "intro": self.mi_intro.get()})),
            ("T:221 读取任务", lambda: self.tx({"T": 221, "name": self.mi_name.get()})),
            ("T:222 末尾加JSON", lambda: self.tx({"T": 222, "name": self.mi_name.get(), "step": self.mi_step.get()})),
            ("T:223 末尾加当前位姿", lambda: self.tx({"T": 223, "name": self.mi_name.get(), "spd": float(self.mi_spd.get())})),
            ("T:224 末尾加延时", lambda: self.tx({"T": 224, "name": self.mi_name.get(), "delay": int(self.mi_delay.get())})),
            ("T:225 插入JSON", lambda: self.tx({"T": 225, "name": self.mi_name.get(), "stepNum": num(), "step": self.mi_step.get()})),
            ("T:226 插入当前位姿", lambda: self.tx({"T": 226, "name": self.mi_name.get(), "stepNum": num(), "spd": float(self.mi_spd.get())})),
            ("T:227 插入延时", lambda: self.tx({"T": 227, "name": self.mi_name.get(), "stepNum": num(), "spd": int(self.mi_delay.get())})),
            ("T:228 替换为JSON", lambda: self.tx({"T": 228, "name": self.mi_name.get(), "stepNum": num(), "step": self.mi_step.get()})),
            ("T:229 替换为当前位姿", lambda: self.tx({"T": 229, "name": self.mi_name.get(), "stepNum": num(), "spd": float(self.mi_spd.get())})),
            ("T:230 替换为延时", lambda: self.tx({"T": 230, "name": self.mi_name.get(), "stepNum": num(), "delay": int(self.mi_delay.get())})),
            ("T:231 删除某步", lambda: self.tx({"T": 231, "name": self.mi_name.get(), "stepNum": num()})),
            ("T:241 执行某步", lambda: self.tx({"T": 241, "name": self.mi_name.get(), "stepNum": num()})),
            ("T:242 播放任务", lambda: self.tx({"T": 242, "name": self.mi_name.get(), "times": int(self.mi_times.get())})),
        ]
        for i, (txt, fn) in enumerate(cmds):
            ttk.Button(grid, text=txt, width=22,
                       command=self._guard(fn)).grid(row=i // 3, column=i % 3, padx=3, pady=3, sticky="w")

        ttk.Label(f, foreground="#888", wraplength=560, justify="left",
                  text="任务文件保存在机械臂的 FLASH 里。T:223/226/229 会把“机械臂当前实际位姿”写成一步，"
                       "配合关闭扭矩锁手动摆姿势最方便。times 填 -1 表示无限循环。").pack(anchor="w")

    def _guard(self, fn):
        def wrapper():
            try:
                fn()
            except ValueError as exc:
                self.log(f"参数错误: {exc}", "err")
        return wrapper

    # ---------------------------------------------------------- 轨迹录制页

    def _tab_record(self, f):
        ttk.Label(f, wraplength=560, justify="left",
                  text="PC 端轨迹录制：关掉扭矩锁后用手把机械臂摆到想要的姿势，点“记录当前点”，"
                       "反复几次后即可回放。回放用 T:102 逐点下发，与机械臂 FLASH 里的任务文件互不影响。"
                  ).pack(anchor="w", pady=(0, 8))

        b = ttk.Frame(f)
        b.pack(fill=tk.X)
        ttk.Button(b, text="关扭矩锁", command=lambda: self.tx({"T": 210, "cmd": 0})).pack(side=tk.LEFT)
        ttk.Button(b, text="开扭矩锁", command=lambda: self.tx({"T": 210, "cmd": 1})).pack(side=tk.LEFT, padx=4)
        ttk.Button(b, text="记录当前点", command=self._rec_add).pack(side=tk.LEFT, padx=12)
        ttk.Button(b, text="删除选中", command=self._rec_del).pack(side=tk.LEFT)
        ttk.Button(b, text="清空", command=self._rec_clear).pack(side=tk.LEFT, padx=4)

        b2 = ttk.Frame(f)
        b2.pack(fill=tk.X, pady=6)
        ttk.Label(b2, text="每点停留 ms").pack(side=tk.LEFT)
        self.rec_dwell = tk.IntVar(value=1200)
        ttk.Spinbox(b2, from_=100, to=10000, increment=100, textvariable=self.rec_dwell, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Label(b2, text="循环次数").pack(side=tk.LEFT, padx=(12, 0))
        self.rec_loops = tk.IntVar(value=1)
        ttk.Spinbox(b2, from_=1, to=999, textvariable=self.rec_loops, width=6).pack(side=tk.LEFT, padx=4)
        ttk.Label(b2, text="spd").pack(side=tk.LEFT, padx=(12, 0))
        self.rec_spd = tk.IntVar(value=30)
        ttk.Spinbox(b2, from_=0, to=4000, textvariable=self.rec_spd, width=7).pack(side=tk.LEFT, padx=4)
        ttk.Button(b2, text="回放", command=self._rec_play).pack(side=tk.LEFT, padx=12)
        ttk.Button(b2, text="停止回放", command=lambda: self._replay_stop.set()).pack(side=tk.LEFT)
        ttk.Button(b2, text="保存…", command=self._rec_save).pack(side=tk.RIGHT)
        ttk.Button(b2, text="载入…", command=self._rec_load).pack(side=tk.RIGHT, padx=4)

        self.rec_list = tk.Listbox(f, height=14, font=("Consolas", 9))
        self.rec_list.pack(fill=tk.BOTH, expand=True, pady=6)

    def _rec_add(self):
        if not self.fb:
            self.log("还没有反馈", "err")
            return
        pt = {k: round(float(self.fb.get(v, 0.0)), 4)
              for k, v in (("base", "b"), ("shoulder", "s"), ("elbow", "e"),
                           ("wrist", "t"), ("roll", "r"), ("hand", "g"))}
        self._recording.append(pt)
        self.rec_list.insert(tk.END, f"{len(self._recording):3d}  " +
                             "  ".join(f"{k[:2]}:{v * DEG:7.2f}" for k, v in pt.items()))

    def _rec_del(self):
        sel = self.rec_list.curselection()
        if not sel:
            return
        i = sel[0]
        self._recording.pop(i)
        self._refresh_rec_list()

    def _rec_clear(self):
        self._recording.clear()
        self._refresh_rec_list()

    def _refresh_rec_list(self):
        self.rec_list.delete(0, tk.END)
        for i, pt in enumerate(self._recording, 1):
            self.rec_list.insert(tk.END, f"{i:3d}  " +
                                 "  ".join(f"{k[:2]}:{v * DEG:7.2f}" for k, v in pt.items()))

    def _rec_play(self):
        if not self._recording:
            self.log("没有录制的点", "err")
            return
        if not self.connected:
            self.log("未连接", "err")
            return
        self._replay_stop.clear()
        dwell = self.rec_dwell.get() / 1000.0
        loops = self.rec_loops.get()
        spd = self.rec_spd.get()
        points = list(self._recording)

        def worker():
            self.log(f"开始回放 {len(points)} 点 x{loops}", "sys")
            for n in range(loops):
                for pt in points:
                    if self._replay_stop.is_set():
                        self.log("回放已停止", "sys")
                        return
                    self.tx({"T": 102, **pt, "spd": spd, "acc": 10}, quiet=True)
                    time.sleep(dwell)
            self.log("回放结束", "sys")

        threading.Thread(target=worker, daemon=True).start()

    def _rec_save(self):
        if not self._recording:
            return
        path = filedialog.asksaveasfilename(defaultextension=".json",
                                            filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as fp:
                json.dump(self._recording, fp, ensure_ascii=False, indent=2)
            self.log(f"已保存 {path}", "sys")

    def _rec_load(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if path:
            with open(path, encoding="utf-8") as fp:
                self._recording = json.load(fp)
            self._refresh_rec_list()
            self.log(f"已载入 {len(self._recording)} 个点", "sys")

    # -------------------------------------------------------- FLASH 文件页

    def _tab_files(self, f):
        top = ttk.Frame(f)
        top.pack(fill=tk.X)
        self.fs_name = labeled_entry(top, "文件名", "file.txt", width=24, row=0, col=0)
        self.fs_line = labeled_entry(top, "行号 lineNum", "1", width=8, row=1, col=0)
        ttk.Label(top, text="content", width=12, anchor="w").grid(row=2, column=0, sticky="nw", pady=2)
        self.fs_content = tk.Text(top, height=4, width=52, font=("Consolas", 9))
        self.fs_content.grid(row=2, column=1, sticky="w", pady=2)
        self.fs_content.insert("1.0", "inputContentHere.")

        def content():
            return self.fs_content.get("1.0", "end-1c")

        def line():
            return int(float(self.fs_line.get()))

        grid = ttk.Frame(f)
        grid.pack(fill=tk.X, pady=10)
        cmds = [
            ("T:200 扫描全部文件", lambda: self.tx({"T": 200})),
            ("T:201 新建文件", lambda: self.tx({"T": 201, "name": self.fs_name.get(), "content": content()})),
            ("T:202 读取文件", lambda: self.tx({"T": 202, "name": self.fs_name.get()})),
            ("T:203 删除文件", lambda: self.tx({"T": 203, "name": self.fs_name.get()})),
            ("T:204 末尾追加行", lambda: self.tx({"T": 204, "name": self.fs_name.get(), "content": content()})),
            ("T:205 指定行插入", lambda: self.tx({"T": 205, "name": self.fs_name.get(), "lineNum": line(), "content": content()})),
            ("T:206 替换指定行", lambda: self.tx({"T": 206, "name": self.fs_name.get(), "lineNum": line(), "content": content()})),
            ("T:207 读取指定行", lambda: self.tx({"T": 207, "name": self.fs_name.get(), "lineNum": line()})),
            ("T:208 删除指定行", lambda: self.tx({"T": 208, "name": self.fs_name.get(), "lineNum": line()})),
        ]
        for i, (txt, fn) in enumerate(cmds):
            ttk.Button(grid, text=txt, width=22,
                       command=self._guard(fn)).grid(row=i // 3, column=i % 3, padx=3, pady=3, sticky="w")

        ttk.Label(f, foreground="#888", wraplength=560, justify="left",
                  text="返回内容会打印在下方通信日志里。任务文件的后缀是 .mission，"
                       "例如读取任务用 T:202 name=mission_a.mission。").pack(anchor="w")

    # ------------------------------------------------------------- WiFi 页

    def _tab_wifi(self, f):
        ttk.Label(f, foreground="#cc6600", wraplength=560, justify="left",
                  text="注意：改 WiFi 配置会影响机械臂的无线连接方式，串口控制不受影响。"
                       "改错了可以用系统页的 T:604 清空 NVS 恢复出厂 WiFi 设置。").pack(anchor="w", pady=(0, 8))
        top = ttk.Frame(f)
        top.pack(fill=tk.X)
        self.ap_ssid = labeled_entry(top, "AP ssid", "RoArm-M3", width=22, row=0, col=0)
        self.ap_pw = labeled_entry(top, "AP password", "12345678", width=22, row=1, col=0)
        self.sta_ssid = labeled_entry(top, "STA ssid", "yourWiFiName", width=22, row=2, col=0)
        self.sta_pw = labeled_entry(top, "STA password", "yourWiFiPassword", width=22, row=3, col=0)
        ttk.Label(top, text="开机模式", width=12, anchor="w").grid(row=4, column=0, sticky="w", pady=2)
        self.wifi_mode = tk.StringVar(value="3 AP+STA")
        ttk.Combobox(top, textvariable=self.wifi_mode, width=20, state="readonly",
                     values=("0 关闭", "1 AP", "2 STA", "3 AP+STA")).grid(row=4, column=1, sticky="w")

        def mode():
            return int(self.wifi_mode.get().split()[0])

        grid = ttk.Frame(f)
        grid.pack(fill=tk.X, pady=10)
        cmds = [
            ("T:401 设置开机模式", lambda: self.tx({"T": 401, "cmd": mode()})),
            ("T:402 设为 AP", lambda: self.tx({"T": 402, "ssid": self.ap_ssid.get(), "password": self.ap_pw.get()})),
            ("T:403 设为 STA", lambda: self.tx({"T": 403, "ssid": self.sta_ssid.get(), "password": self.sta_pw.get()})),
            ("T:404 设为 AP+STA", lambda: self.tx({"T": 404, "ap_ssid": self.ap_ssid.get(), "ap_password": self.ap_pw.get(),
                                                  "sta_ssid": self.sta_ssid.get(), "sta_password": self.sta_pw.get()})),
            ("T:405 查询 WiFi 信息", lambda: self.tx({"T": 405})),
            ("T:406 按当前状态存配置", lambda: self.tx({"T": 406})),
            ("T:407 按输入存配置", lambda: self.tx({"T": 407, "mode": mode(),
                                                "ap_ssid": self.ap_ssid.get(), "ap_password": self.ap_pw.get(),
                                                "sta_ssid": self.sta_ssid.get(), "sta_password": self.sta_pw.get()})),
            ("T:408 关闭 WiFi", lambda: self.tx({"T": 408})),
        ]
        for i, (txt, fn) in enumerate(cmds):
            ttk.Button(grid, text=txt, width=22,
                       command=self._guard(fn)).grid(row=i // 3, column=i % 3, padx=3, pady=3, sticky="w")

    # ---------------------------------------------------------- ESP-NOW 页

    def _tab_espnow(self, f):
        top = ttk.Frame(f)
        top.pack(fill=tk.X)
        self.en_mac = labeled_entry(top, "MAC", "FF:FF:FF:FF:FF:FF", width=24, row=0, col=0)
        self.en_dev = labeled_entry(top, "dev 编号", "0", width=8, row=1, col=0)
        self.en_megs = labeled_entry(top, "megs 消息", "hello!", width=36, row=2, col=0)
        ttk.Label(top, text="工作方式 T:301", width=12, anchor="w").grid(row=3, column=0, sticky="w", pady=2)
        self.en_mode = tk.StringVar(value="3 Follower")
        ttk.Combobox(top, textvariable=self.en_mode, width=22, state="readonly",
                     values=("0 关闭", "1 流组播 Leader", "2 流单播/广播 Leader", "3 Follower")).grid(row=3, column=1, sticky="w")
        ttk.Label(top, text="广播从动 T:300", width=12, anchor="w").grid(row=4, column=0, sticky="w", pady=2)
        self.en_bmode = tk.StringVar(value="1 可被广播控制")
        ttk.Combobox(top, textvariable=self.en_bmode, width=22, state="readonly",
                     values=("0 仅指定MAC可控", "1 可被广播控制")).grid(row=4, column=1, sticky="w")

        ang = ttk.LabelFrame(f, text="组播/单播下发的关节角（弧度）与命令类型", padding=6)
        ang.pack(fill=tk.X, pady=8)
        self.en_ang = {}
        for i, (k, dv) in enumerate((("b", 0.0), ("s", 0.0), ("e", 1.57), ("h", 1.57))):
            ttk.Label(ang, text=k).grid(row=0, column=i * 2, padx=(6, 0))
            v = tk.DoubleVar(value=dv)
            ttk.Spinbox(ang, from_=-3.2, to=3.2, increment=0.01, textvariable=v,
                        width=7, format="%.2f").grid(row=0, column=i * 2 + 1)
            self.en_ang[k] = v
        self.en_cmd = tk.IntVar(value=0)
        ttk.Radiobutton(ang, text="cmd:0 转到角度", variable=self.en_cmd, value=0).grid(row=1, column=0, columnspan=3, sticky="w", pady=4)
        ttk.Radiobutton(ang, text="cmd:1 执行 megs 里的 JSON", variable=self.en_cmd, value=1).grid(row=1, column=3, columnspan=5, sticky="w")

        def payload():
            return {"dev": int(self.en_dev.get()),
                    **{k: float(v.get()) for k, v in self.en_ang.items()},
                    "cmd": self.en_cmd.get(), "megs": self.en_megs.get()}

        grid = ttk.Frame(f)
        grid.pack(fill=tk.X, pady=6)
        cmds = [
            ("T:300 设广播从动模式", lambda: self.tx({"T": 300, "mode": int(self.en_bmode.get().split()[0]),
                                                **({"mac": self.en_mac.get()} if self.en_bmode.get().startswith("0") else {})})),
            ("T:301 设工作方式", lambda: self.tx({"T": 301, "mode": int(self.en_mode.get().split()[0])})),
            ("T:302 查询本机 MAC", lambda: self.tx({"T": 302})),
            ("T:303 添加 peer", lambda: self.tx({"T": 303, "mac": self.en_mac.get()})),
            ("T:304 删除 peer", lambda: self.tx({"T": 304, "mac": self.en_mac.get()})),
            ("T:305 组播控制", lambda: self.tx({"T": 305, **payload()})),
            ("T:306 单播/广播控制", lambda: self.tx({"T": 306, "mac": self.en_mac.get(), **payload()})),
        ]
        for i, (txt, fn) in enumerate(cmds):
            ttk.Button(grid, text=txt, width=22,
                       command=self._guard(fn)).grid(row=i // 3, column=i % 3, padx=3, pady=3, sticky="w")

        ttk.Label(f, foreground="#888", wraplength=560, justify="left",
                  text="MAC 填 FF:FF:FF:FF:FF:FF 即为广播。cmd:1 时 megs 里要放一条完整 JSON 指令字符串，"
                       "例如 {\"T\":114,\"led\":255}。").pack(anchor="w")

    # ------------------------------------------------------------- 系统页

    def _tab_system(self, f):
        s = ttk.LabelFrame(f, text="舵机中位标定 T:502（仅在重新装配后使用）", padding=6)
        s.pack(fill=tk.X)
        ttk.Label(s, text="舵机 ID (11~17)").pack(side=tk.LEFT)
        self.mid_id = tk.IntVar(value=11)
        ttk.Spinbox(s, from_=11, to=17, textvariable=self.mid_id, width=6).pack(side=tk.LEFT, padx=6)
        ttk.Button(s, text="把当前位置设为中位", command=self._set_middle).pack(side=tk.LEFT, padx=8)
        ttk.Label(f, foreground="#cc2222", wraplength=560, justify="left",
                  text="警告：T:502 会永久改写舵机零点。只有拆装过舵机、需要重新标定时才用，"
                       "误操作会让机械臂的零位全部错乱。").pack(anchor="w", pady=(2, 10))

        n = ttk.LabelFrame(f, text="NVS 存储区 T:604", padding=6)
        n.pack(fill=tk.X)
        ttk.Button(n, text="清空 NVS（恢复默认 WiFi 配置）", command=self._clear_nvs).pack(side=tk.LEFT)
        ttk.Label(f, foreground="#888", wraplength=560, justify="left",
                  text="清空后需要给机械臂断电重启才会生效。").pack(anchor="w", pady=(2, 10))

        i = ttk.LabelFrame(f, text="连接自检", padding=6)
        i.pack(fill=tk.X, pady=6)
        ttk.Button(i, text="运行自检", command=self._self_check).pack(side=tk.LEFT)
        ttk.Label(i, text="  依次检查：串口通、反馈可解析、电压正常、扭矩锁状态").pack(side=tk.LEFT)
        self.check_txt = tk.Text(f, height=12, font=("Consolas", 9))
        self.check_txt.pack(fill=tk.BOTH, expand=True, pady=6)

    def _set_middle(self):
        if messagebox.askyesno("确认", f"确定把舵机 ID {self.mid_id.get()} 的当前位置设为中位？\n"
                                       "这会永久改写零点，仅在重新装配后使用。"):
            self.tx({"T": 502, "id": self.mid_id.get()})

    def _clear_nvs(self):
        if messagebox.askyesno("确认", "确定清空 NVS 存储区？WiFi 配置会恢复默认，需要断电重启生效。"):
            self.tx({"T": 604})

    def _self_check(self):
        self.check_txt.delete("1.0", tk.END)

        def out(line):
            self.check_txt.insert(tk.END, line + "\n")
            self.check_txt.see(tk.END)

        if not self.connected:
            out("[X] 串口未连接")
            return
        out(f"[√] 串口已打开: {self.arm.port} @ {self.arm.baudrate}")

        def worker():
            try:
                fb = self.arm.feedback(timeout=2.0)
            except Exception as exc:
                self.after(0, lambda: out(f"[X] 未收到 T:1051 反馈: {exc}"))
                self.after(0, lambda: out("     检查：12V 电源是否接上、波特率是否 115200、"
                                          "是否有其它程序占用串口"))
                return

            def report():
                out("[√] 收到 T:1051 反馈")
                out(f"     末端坐标 x={fb.get('x'):.1f} y={fb.get('y'):.1f} z={fb.get('z'):.1f} mm")
                v = (fb.get("v") or 0) / 100.0
                flag = "√" if 9.0 <= v <= 13.5 else "!"
                out(f"[{flag}] 母线电压 {v:.2f} V" + ("" if flag == "√" else "   （偏离 12V，检查电源）"))
                locked = [k for k in ("torswitchB", "torswitchS", "torswitchE",
                                      "torswitchT", "torswitchR", "torswitchG") if fb.get(k) == 1]
                out(f"[√] 扭矩锁开启的关节: {len(locked)}/6")
                loads = {k: fb.get(k) for k in ("tB", "tS", "tE", "tT", "tR", "tG")}
                out(f"[√] 关节负载: {loads}")
                out("")
                out("自检完成。若要测试运动，去“关节控制”页把某个关节转 10° 看看是否响应。")
            self.after(0, report)

        threading.Thread(target=worker, daemon=True).start()

    # ------------------------------------------------------------- 控制台页

    def _tab_console(self, f):
        ttk.Label(f, text="直接发送任意 JSON 指令（Ctrl+Enter 或点发送）：").pack(anchor="w")
        self.cons = tk.Text(f, height=4, font=("Consolas", 10))
        self.cons.pack(fill=tk.X, pady=4)
        self.cons.insert("1.0", '{"T":105}')
        self.cons.bind("<Control-Return>", lambda e: (self._console_send(), "break"))
        ttk.Button(f, text="发送", command=self._console_send).pack(anchor="w")

        ttk.Label(f, text="常用指令速查（双击填入上面的输入框）：").pack(anchor="w", pady=(10, 2))
        self.snip = tk.Listbox(f, height=18, font=("Consolas", 9))
        self.snip.pack(fill=tk.BOTH, expand=True)
        for s in (
            '{"T":100}                                                     回初始位姿',
            '{"T":105}                                                     请求反馈',
            '{"T":101,"joint":1,"rad":0,"spd":0,"acc":10}                  单关节弧度',
            '{"T":102,"base":0,"shoulder":0,"elbow":1.57,"wrist":0,"roll":0,"hand":3.14,"spd":0,"acc":10}',
            '{"T":121,"joint":1,"angle":0,"spd":10,"acc":10}               单关节角度',
            '{"T":122,"b":0,"s":0,"e":90,"t":0,"r":0,"h":180,"spd":10,"acc":10}',
            '{"T":106,"cmd":3.14,"spd":0,"acc":0}                          夹爪',
            '{"T":103,"axis":2,"pos":0,"spd":0.25}                         单轴',
            '{"T":104,"x":235,"y":0,"z":234,"t":0,"r":0,"g":3.14,"spd":0.25}',
            '{"T":1041,"x":235,"y":0,"z":234,"t":0,"r":0,"g":3.14}',
            '{"T":123,"m":0,"axis":1,"cmd":1,"spd":5}                      连续运动',
            '{"T":108,"joint":3,"p":16,"i":0}                              关节PID',
            '{"T":109}                                                     PID恢复默认',
            '{"T":112,"mode":1,"b":60,"s":110,"e":50,"t":50,"r":50,"h":50} 外力自适应',
            '{"T":114,"led":255}                                           LED',
            '{"T":210,"cmd":0}                                             扭矩锁关',
            '{"T":200}                                                     扫描文件',
            '{"T":220,"name":"mission_a","intro":"test"}                   新建任务',
            '{"T":242,"name":"mission_a","times":1}                        播放任务',
            '{"T":302}                                                     查MAC',
            '{"T":405}                                                     查WiFi信息',
            '{"T":502,"id":11}                                             设舵机中位',
            '{"T":604}                                                     清空NVS',
        ):
            self.snip.insert(tk.END, s)
        self.snip.bind("<Double-Button-1>", self._snip_pick)

    def _snip_pick(self, _):
        sel = self.snip.curselection()
        if not sel:
            return
        text = self.snip.get(sel[0]).split("  ")[0].strip()
        self.cons.delete("1.0", tk.END)
        self.cons.insert("1.0", text)

    def _console_send(self):
        raw = self.cons.get("1.0", "end-1c").strip()
        if not raw:
            return
        try:
            cmd = json.loads(raw)
        except json.JSONDecodeError as exc:
            self.log(f"JSON 格式错误: {exc}", "err")
            return
        self.tx(cmd)

    # =============================================================== 右侧监控

    def _build_monitor(self, parent):
        opt = ttk.Frame(parent)
        opt.pack(fill=tk.X)
        ttk.Checkbutton(opt, text=f"自动轮询反馈 ({POLL_MS}ms)", variable=self.poll_on).pack(side=tk.LEFT)
        ttk.Button(opt, text="读一次", command=lambda: self.tx({"T": 105})).pack(side=tk.LEFT, padx=6)
        ttk.Button(opt, text="清空轨迹", command=lambda: self.trail.clear()).pack(side=tk.LEFT)
        ttk.Checkbutton(opt, text="自动同步滑块",
                        variable=self.auto_sync).pack(side=tk.LEFT, padx=8)

        box = ttk.LabelFrame(parent, text="实时反馈 T:1051", padding=6)
        box.pack(fill=tk.X, pady=4)
        self.mon = {}
        rows = [("末端 X", "x", "mm"), ("末端 Y", "y", "mm"), ("末端 Z", "z", "mm"), ("母线电压", "v", "V")]
        for i, (name, key, unit) in enumerate(rows):
            ttk.Label(box, text=name, width=8, anchor="w").grid(row=i, column=0, sticky="w")
            lab = ttk.Label(box, text="—", width=12, anchor="e", font=("Consolas", 10, "bold"))
            lab.grid(row=i, column=1, sticky="e")
            ttk.Label(box, text=unit, width=4).grid(row=i, column=2, sticky="w")
            self.mon[key] = lab

        jbox = ttk.LabelFrame(parent, text="各关节（角度 / 负载 / 扭矩锁）", padding=6)
        jbox.pack(fill=tk.X, pady=4)
        ttk.Label(jbox, text="关节", width=12, anchor="w").grid(row=0, column=0)
        for c, h in enumerate(("角度°", "弧度", "负载", "扭矩")):
            ttk.Label(jbox, text=h, width=8, anchor="e").grid(row=0, column=c + 1)
        self.jmon = {}
        for i, (j, name, key) in enumerate(JOINT_UI):
            ttk.Label(jbox, text=name, width=12, anchor="w").grid(row=i + 1, column=0, sticky="w")
            cells = []
            for c in range(4):
                lab = ttk.Label(jbox, text="—", width=8, anchor="e", font=("Consolas", 9))
                lab.grid(row=i + 1, column=c + 1)
                cells.append(lab)
            self.jmon[key] = cells

        vbox = ttk.LabelFrame(parent, text="末端位置可视化（左：俯视 X-Y   右：侧视 R-Z）", padding=4)
        vbox.pack(fill=tk.BOTH, expand=True, pady=4)
        self.canvas = tk.Canvas(vbox, bg="white", highlightthickness=0, height=260)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", lambda e: self._draw_canvas())

    def _update_monitor(self, fb):
        for key in ("x", "y", "z"):
            v = fb.get(key)
            self.mon[key].config(text=f"{v:8.1f}" if isinstance(v, (int, float)) else "—")
        self.mon["v"].config(text=f"{(fb.get('v') or 0) / 100.0:8.2f}")

        load_keys = {"b": "tB", "s": "tS", "e": "tE", "t": "tT", "r": "tR", "g": "tG"}
        tor_keys = {"b": "torswitchB", "s": "torswitchS", "e": "torswitchE",
                    "t": "torswitchT", "r": "torswitchR", "g": "torswitchG"}
        for _, _, key in JOINT_UI:
            rad = fb.get(key)
            cells = self.jmon[key]
            if isinstance(rad, (int, float)):
                cells[0].config(text=f"{rad * DEG:7.2f}")
                cells[1].config(text=f"{rad:7.4f}")
            cells[2].config(text=str(fb.get(load_keys[key], "—")))
            on = fb.get(tor_keys[key])
            cells[3].config(text="ON" if on == 1 else ("OFF" if on == 0 else "—"),
                            foreground="#22aa22" if on == 1 else "#cc2222")

        if all(isinstance(fb.get(k), (int, float)) for k in ("x", "y", "z")):
            self.trail.append((fb["x"], fb["y"], fb["z"]))
        self._draw_canvas()

    def _draw_canvas(self):
        c = self.canvas
        c.delete("all")
        W = c.winfo_width() or 400
        H = c.winfo_height() or 260
        if W < 60 or H < 60:
            return
        half = W // 2
        span = 560.0            # 视图半径 mm

        def px_top(x, y):
            k = (min(half, H) - 20) / (2 * span)
            return half / 2 + y * k, H / 2 - x * k

        def px_side(rr, z):
            k = (min(half, H) - 20) / (2 * span)
            return half + 20 + rr * k, H - 30 - z * k

        # 俯视图
        c.create_line(2, 0, 2, H, fill="#ddd")
        cx, cy = px_top(0, 0)
        for rad in (200, 400, 500):
            k = (min(half, H) - 20) / (2 * span)
            c.create_oval(cx - rad * k, cy - rad * k, cx + rad * k, cy + rad * k, outline="#eee")
        c.create_line(cx, 4, cx, H - 4, fill="#e8e8e8")
        c.create_line(4, cy, half - 4, cy, fill="#e8e8e8")
        c.create_text(8, 12, text="俯视 X-Y", anchor="w", fill="#888", font=("", 8))

        # 侧视图
        c.create_line(half, 0, half, H, fill="#ddd")
        ox, oy = px_side(0, 0)
        c.create_line(half + 4, oy, W - 4, oy, fill="#e8e8e8")
        c.create_line(ox, 4, ox, H - 4, fill="#e8e8e8")
        c.create_text(half + 8, 12, text="侧视 R-Z", anchor="w", fill="#888", font=("", 8))

        if not self.trail:
            return
        pts_t, pts_s = [], []
        for (x, y, z) in self.trail:
            pts_t.extend(px_top(x, y))
            pts_s.extend(px_side(math.hypot(x, y), z))
        if len(pts_t) >= 4:
            c.create_line(*pts_t, fill="#bcd6f5", width=1)
            c.create_line(*pts_s, fill="#bcd6f5", width=1)

        x, y, z = self.trail[-1]
        tx_, ty_ = px_top(x, y)
        sx_, sy_ = px_side(math.hypot(x, y), z)
        c.create_line(cx, cy, tx_, ty_, fill="#4a90d9", width=2)
        c.create_line(ox, oy, sx_, sy_, fill="#4a90d9", width=2)
        for (px, py) in ((tx_, ty_), (sx_, sy_)):
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#e2574c", outline="")
        c.create_text(tx_ + 6, ty_ - 8, text=f"({x:.0f},{y:.0f})", anchor="w", fill="#666", font=("", 8))
        c.create_text(sx_ + 6, sy_ - 8, text=f"z={z:.0f}", anchor="w", fill="#666", font=("", 8))

    # ================================================================== 收尾

    def on_close(self):
        self._replay_stop.set()
        self._ramp_stop.set()
        if self.reach is not None and self.reach.is_running():
            self.reach.abort()
            self.reach.join(1.5)
        try:
            if self.connected:
                self.arm.close()
        except Exception:
            pass
        self.destroy()


if __name__ == "__main__":
    RoArmGUI().mainloop()
