# -*- coding: utf-8 -*-
"""
K 型热电偶（ESP32 + MRC167A）：串口采集、记录导出、温度判据。

**协议是插上板子直接嗅出来的**（COM6 @115200，2026-08-28）：

    666609,24.000\\r\\n
    <上电以来的毫秒数>,<摄氏度>

实测特征，都会影响上层怎么用：

  · **20 Hz**（每 50ms 一行）。远快于实验需要，所以显示和记录都由上位机按
    自己的间隔取最新值，不是每来一行记一条。
  · 温度**分辨率 0.25℃**（24.000 / 24.250 交替跳）—— MAX6675 那一档的台阶。
    判据的容差比这个还小就没有意义，界面上会拦。
  · **打开串口会复位 ESP32**，板子的毫秒数从头开始。所以时间轴一律用 PC 的
    时钟，板子那一列只用来看掉线/重启，不进导出的数据。

解析器同时认几种常见写法（纯数字 / JSON / key=value），换固件不至于读不出来。
认不出来的行计进 `bad_lines`，最近一行留在 `last_raw` 里，界面上能看到。

三块东西都不碰界面，可以离线测（test_thermo.py）：

    Thermocouple   串口读取 + 最新值 + 实测速率 + 升降温趋势
    TempRecorder   按间隔记录 + 导出 Excel / CSV
    TempGate       温度判据：等到目标温度再开始计时（等待块 / 前伸停留都用它）
"""

import json
import math
import os
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, asdict

import serial
from serial.tools import list_ports

from i18n import t

BAUDRATE = 115200
# K 型热电偶的合理量程。超出这个范围的值一律当故障帧（断偶时 MAX6675 会报
# 满量程或 0），不能让它们进曲线，更不能让它们去满足温度判据。
T_MIN, T_MAX = -270.0, 1400.0
SENSOR_STEP = 0.25              # 实测分辨率，容差别设得比它还小

# 解析：认这几种写法。第一条就是这块板子的格式。
_NUM = r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?"
_RE_PAIR = re.compile(rf"^\s*(\d+)\s*,\s*({_NUM})\s*$")        # 毫秒,温度
_RE_BARE = re.compile(rf"^\s*({_NUM})\s*(?:C|℃|degC)?\s*$")     # 只有温度
_RE_KV = re.compile(rf"(?i)\b(temp\w*|tc|t|c|celsius|value)\s*[:=]\s*({_NUM})")
_JSON_KEYS = ("temp_c", "temperature", "temp", "tc", "celsius", "value", "t", "c")


def parse_line(line):
    """一行原始数据 -> (设备毫秒 或 None, 温度℃)；认不出来返回 None。"""
    if not line:
        return None
    s = line.strip().strip("\x00")
    if not s:
        return None
    m = _RE_PAIR.match(s)
    if m:
        return int(m.group(1)), float(m.group(2))
    m = _RE_BARE.match(s)
    if m:
        return None, float(m.group(1))
    if s[0] in "{[":
        try:
            d = json.loads(s)
        except ValueError:
            d = None
        if isinstance(d, dict):
            for k in _JSON_KEYS:
                for kk in (k, k.upper(), k.capitalize()):
                    if kk in d:
                        try:
                            return (int(d["ms"]) if "ms" in d else None), float(d[kk])
                        except (TypeError, ValueError):
                            pass
    m = _RE_KV.search(s)
    if m:
        return None, float(m.group(2))
    return None


def valid_temp(t):
    return t is not None and math.isfinite(t) and T_MIN <= t <= T_MAX


def find_thermo_ports(exclude=()):
    """可能是热电偶板的串口。已经被机械臂占着的端口排除掉。

    这台机器上机械臂和热电偶板都是 CP210x，光看描述分不开，所以**不猜**：
    两个都列出来，让人选，只是把已连接的那个排除掉。
    """
    out = []
    for p in list_ports.comports():
        if p.device in exclude:
            continue
        out.append((p.device, f"{p.device} - {p.description}"))
    return out


class Thermocouple:
    """串口读温度。后台线程收行，主线程用 `read()` 非阻塞取最新值。

    `read()` 返回 (温度, 数据年龄秒)；从没收到过数据就是 (None, inf)。
    上层拿"年龄"判断数据新不新 —— 温度判据在数据变陈的时候必须停下来，
    绝不能拿一个几分钟前的读数去满足"到温了"。
    """

    # 趋势用的历史按这个间隔抽稀（20Hz 全存没意义，只会让最小二乘变慢），
    # 而且**只留最近这么一段**：数码管那一路不需要历史，留着纯属占内存。
    # 判据默认只看最近 120s，10 分钟的窗口已经比任何用得上的趋势窗口都长。
    HIST_DT = 0.5
    HIST_KEEP_S = 600.0         # 只保留最近 10 分钟
    HIST_MAX = int(HIST_KEEP_S / HIST_DT)   # = 1200 条，几十 KB 封顶

    def __init__(self, port=None, baudrate=BAUDRATE, on_line=None, on_event=None):
        self.port = port
        self.baudrate = baudrate
        self.on_line = on_line or (lambda raw: None)
        self.on_event = on_event or (lambda msg, level="info": None)
        self._ser = None
        self._thread = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._t_mono = None         # 最新值的 time.monotonic()
        self._t_wall = None         # 对应的 time.time()，导出用
        self._temp = None
        self._dev_ms = None
        self._hist = deque(maxlen=self.HIST_MAX)
        self._hist_last = -1e9
        self._n = 0
        self._rate_t0 = None
        self.bad_lines = 0
        self.last_raw = ""
        self.last_error = ""

    # ---- 连接 ----

    def connect(self, port=None, baudrate=None):
        if self.is_open:
            return True
        self.port = port or self.port
        self.baudrate = int(baudrate or self.baudrate)
        if not self.port:
            raise ValueError("没有选串口")
        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.3)
        # 打开串口会复位 ESP32，板子要一两秒才开始吐数据；先清掉复位期间的噪声
        time.sleep(0.2)
        try:
            self._ser.reset_input_buffer()
        except OSError:
            pass
        self._stop.clear()
        self._n = 0
        self._rate_t0 = time.monotonic()
        self.bad_lines = 0
        self._thread = threading.Thread(target=self._reader, name="thermo", daemon=True)
        self._thread.start()
        self.on_event(f"热电偶已连接 {self.port} @{self.baudrate}", "info")
        return True

    def close(self):
        self._stop.set()
        th, self._thread = self._thread, None
        if th is not None and th.is_alive():
            th.join(timeout=1.0)
        if self._ser is not None:
            try:
                self._ser.close()
            except OSError:
                pass
        self._ser = None
        with self._lock:
            self._t_mono = None
        self.on_event("热电偶已断开", "info")

    @property
    def is_open(self):
        return self._ser is not None and getattr(self._ser, "is_open", False)

    def _reader(self):
        while not self._stop.is_set():
            try:
                raw = self._ser.readline()
            except (OSError, serial.SerialException) as exc:
                self.last_error = str(exc)
                self.on_event(f"热电偶读取失败：{exc}", "error")
                break
            if not raw:
                continue
            try:
                line = raw.decode("ascii", "replace").strip()
            except Exception:                            # noqa: BLE001
                continue
            if not line:
                continue
            self.last_raw = line
            self.on_line(line)
            got = parse_line(line)
            if got is None or not valid_temp(got[1]):
                self.bad_lines += 1
                continue
            dev_ms, temp = got
            now, wall = time.monotonic(), time.time()
            with self._lock:
                self._t_mono, self._t_wall = now, wall
                self._temp, self._dev_ms = temp, dev_ms
                self._n += 1
                if now - self._hist_last >= self.HIST_DT:
                    self._hist_last = now
                    self._hist.append((now, temp))
                    # deque 的 maxlen 已经封顶了，这里再按时间掐一刀：
                    # 采样断续（掉线重连）时条数没满但时间已经很旧了
                    cut = now - self.HIST_KEEP_S
                    while self._hist and self._hist[0][0] < cut:
                        self._hist.popleft()

    # ---- 取数 ----

    def read(self):
        """(温度, 数据年龄秒)。没数据就是 (None, inf)。"""
        with self._lock:
            if self._t_mono is None:
                return None, float("inf")
            return self._temp, time.monotonic() - self._t_mono

    def snapshot(self):
        with self._lock:
            age = float("inf") if self._t_mono is None else time.monotonic() - self._t_mono
            span = max(1e-6, time.monotonic() - (self._rate_t0 or time.monotonic()))
            return {"temp": self._temp, "age": age, "wall": self._t_wall,
                    "dev_ms": self._dev_ms, "rate": self._n / span,
                    "n": self._n, "bad": self.bad_lines, "open": self.is_open}

    def trend(self, window_s=120.0):
        """最近这段时间的升降温速率 ℃/s（最小二乘斜率）。数据不够返回 0。"""
        with self._lock:
            pts = [p for p in self._hist if p[0] >= time.monotonic() - window_s]
        return slope(pts)


def slope(points):
    """[(t, v)] -> 最小二乘斜率。点太少或时间跨度太小就返回 0。"""
    n = len(points)
    if n < 3:
        return 0.0
    t0 = points[0][0]
    xs = [p[0] - t0 for p in points]
    ys = [p[1] for p in points]
    if xs[-1] - xs[0] < 1e-6:
        return 0.0
    mx, my = sum(xs) / n, sum(ys) / n
    den = sum((x - mx) ** 2 for x in xs)
    if den <= 1e-12:
        return 0.0
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den


# ------------------------------------------------------------------ 记录

class TempRecorder:
    """按固定间隔记一条温度。开始 / 暂停 / 终止就是播放器那三个键。

    暂停期间不记也不推进相对时间以外的东西：**相对时间一律是"从点开始那一刻
    算起的墙钟时间"**，暂停的那段在图上就是一条水平的间隔 —— 这样导出的数据
    和实验日志能对得上，而不是被压缩成连续的。
    """

    ST_IDLE, ST_REC, ST_PAUSE = "idle", "recording", "paused"

    def __init__(self, interval_s=1.0):
        self.interval_s = float(interval_s)
        self.state = self.ST_IDLE
        self.rows = []              # [(墙钟秒, 相对秒, 温度)]
        self.t0_wall = None
        self.t0_mono = None
        self._next = 0.0
        self.paused_s = 0.0
        self._pause_t = None

    # ---- 播放器三个键 ----

    def start(self):
        """从头开始记（会清掉上一次的数据，界面上要先问一句）。"""
        self.rows = []
        self.t0_wall = time.time()
        self.t0_mono = time.monotonic()
        self._next = self.t0_mono
        self.paused_s = 0.0
        self._pause_t = None
        self.state = self.ST_REC

    def pause(self):
        if self.state == self.ST_REC:
            self.state = self.ST_PAUSE
            self._pause_t = time.monotonic()

    def resume(self):
        if self.state == self.ST_PAUSE:
            self.state = self.ST_REC
            self._pause_t = None
            self._next = time.monotonic()

    def toggle_pause(self):
        if self.state == self.ST_REC:
            self.pause()
        elif self.state == self.ST_PAUSE:
            self.resume()

    def stop(self):
        """终止：停止记录，但**数据留着**，等着导出。"""
        self.state = self.ST_IDLE
        self._pause_t = None

    def clear(self):
        self.rows = []
        self.t0_wall = self.t0_mono = None
        self.state = self.ST_IDLE

    # ---- 采集 ----

    def tick(self, temp, now_mono=None, now_wall=None):
        """界面定时器每次调一下；到间隔了才真记。返回是否记了一条。"""
        if self.state != self.ST_REC or not valid_temp(temp):
            return False
        now = time.monotonic() if now_mono is None else now_mono
        if now < self._next:
            return False
        # 按固定栅格推进，落后了就对齐到当前时刻，不追帧（不然暂停回来会连发）
        self._next = max(now + self.interval_s, self._next + self.interval_s)
        wall = time.time() if now_wall is None else now_wall
        self.rows.append((wall, now - self.t0_mono, float(temp)))
        return True

    # ---- 结果 ----

    @property
    def count(self):
        return len(self.rows)

    @property
    def duration_s(self):
        return self.rows[-1][1] if self.rows else 0.0

    def span(self):
        """(最低温, 最高温)；没数据返回 None。"""
        if not self.rows:
            return None
        temps = [r[2] for r in self.rows]
        return min(temps), max(temps)

    def export(self, path):
        """导出。`.xlsx` 走 openpyxl，其它后缀写 CSV。返回写了多少行。

        列：绝对时间（年-月-日 时:分:秒）/ 相对时间 s / 温度℃ / 相对时间 h:mm:ss
        前两列就是要求的那两列，后面两列是给人看的。
        """
        if not self.rows:
            raise ValueError("还没有记录到数据")
        ext = os.path.splitext(path)[1].lower()
        head = ["绝对时间", "相对时间(s)", "温度(℃)", "相对时间(h:mm:ss)"]
        body = [[time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(w)),
                 round(rel, 3), t, hms(rel)] for w, rel, t in self.rows]
        if ext in (".xlsx", ".xlsm"):
            try:
                from openpyxl import Workbook
            except ImportError as exc:
                raise RuntimeError(
                    f"没装 openpyxl，导不了 Excel（{exc}）。"
                    f"改存 .csv，或者 pip install openpyxl") from exc
            wb = Workbook()
            ws = wb.active
            ws.title = "温度记录"
            ws.append(head)
            for row in body:
                ws.append(row)
            for col, w in zip("ABCD", (21, 14, 11, 17)):
                ws.column_dimensions[col].width = w
            ws.freeze_panes = "A2"
            wb.save(path)
        else:
            import csv
            with open(path, "w", encoding="utf-8-sig", newline="") as fp:
                wr = csv.writer(fp)
                wr.writerow(head)
                wr.writerows(body)
        return len(body)


def hms(seconds):
    seconds = int(round(max(0.0, seconds)))
    return f"{seconds // 3600}:{seconds % 3600 // 60:02d}:{seconds % 60:02d}"


# 开跑前自检：数据比这个还旧就不算"链路通"
READY_STALE_S = 5.0


def readiness_problems(thermo, recorder, need_steps, auto_record=True,
                       interval_s=None):
    """流程要用温度判据时，开跑前的链路自检。返回一串"为什么不能开始"。

    空列表 = 可以开跑。用了温度判据却没有温度，只有两种结局：盲等，或者在
    错误的温度下动作 —— 两种都不能接受，所以这里**拦死**，不给"要不要继续"的
    选项。判据步骤的列表由 `Program.needs_temp()` 给。

    单独抽出来是为了能离线测：真炉子上试一次要几个小时。
    """
    if not need_steps:
        return []
    where = "、".join(f"第 {i} 步" for i in need_steps)
    probs = []
    if thermo is None or not thermo.is_open:
        probs.append(f"{where} 用了温度判据，但**热电偶没有连接**"
                     f"（「热电偶」菜单 -> 选串口 -> 连接）")
    else:
        temp, age = thermo.read()
        if temp is None:
            probs.append(f"热电偶连上了 {thermo.port}，但**一直没收到有效读数**"
                         f"（波特率不对？板子没在吐数？"
                         f"坏行 {thermo.bad_lines} 条，最近一行：{thermo.last_raw!r}）")
        elif age > READY_STALE_S:
            probs.append(f"热电偶的数据已经陈了 {age:.0f}s（最后一个读数 "
                         f"{temp:.1f}℃）—— 线掉了或者板子重启了")
    if interval_s is None:
        interval_s = getattr(recorder, "interval_s", None)
    try:
        interval_s = float(interval_s)
    except (TypeError, ValueError):
        interval_s = -1.0
    if not (0 < interval_s <= 3600):
        probs.append(f"**温度记录间隔没设好**（现在是 {interval_s!r}，"
                     f"要在 0~3600 秒之间）")
    if recorder is not None and recorder.state == TempRecorder.ST_IDLE \
            and not auto_record:
        probs.append("**温度记录还没开始**：点右边的 ▶ 开始记录，"
                     "或者在「热电偶」菜单里打开"
                     "「运行到温度判据时自动开始记录」")
    return probs


# ------------------------------------------------------------------ 温度判据

STATE_WAIT = "等待到温"
STATE_HOLD = "计时中"
STATE_PAUSE = "跌出判据带"
STATE_DONE = "完成"
STATE_FAIL = "失败"


@dataclass
class GateSpec:
    """温度判据的设置。存进流程文件里的就是这些字段。"""

    enabled: bool = False
    target_c: float = 900.0
    tol: float = 10.0
    tol_mode: str = "abs"           # "abs" = ±℃ ； "percent" = 目标的百分比
    # 沿趋势方向冲过判据带还算不算数。用户的原话：前面大多数是升温的话，
    # 到 950℃ 也继续计时。炉子过冲是常态，关掉它会让计时一直被打断。
    allow_overshoot: bool = True
    # 反方向跌出判据带（升温过程中炉子掉了）怎么办
    on_drop: str = "pause"          # pause=暂停计时  restart=从头计  ignore=照记
    timeout_s: float = 0.0          # 等到温的最长时间，0 = 不限
    trend_window_s: float = 120.0   # 用多长一段历史判断在升温还是降温
    trend_min_rate: float = 0.05    # ℃/s，超过才算"在升/降温"（≈3℃/min）
    stale_abort_s: float = 60.0     # 读不到温度这么久就判失败（不能盲等）

    def tol_c(self):
        if self.tol_mode == "percent":
            return abs(self.target_c) * abs(self.tol) / 100.0
        return abs(self.tol)

    def band(self):
        t = self.tol_c()
        return self.target_c - t, self.target_c + t

    def short(self):
        """块里显示用的短写法（对话框里才用完整的 describe）。"""
        key = "耦合 {t}℃ ±{tol}%" if self.tol_mode == "percent" \
            else "耦合 {t}℃ ±{tol}℃"
        return t(key).format(t=f"{self.target_c:g}", tol=f"{self.tol:g}")

    def describe(self):
        lo, hi = self.band()
        return (self.short() + " -> "
                + t("判据带 {lo}~{hi}℃").format(lo=f"{lo:.1f}", hi=f"{hi:.1f}"))

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        if isinstance(d, cls):
            return cls(**asdict(d))
        d = dict(d or {})
        valid = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in d.items() if k in valid})


class TempGate:
    """"等到温度达标，再保持 hold_s" 这条判据的状态机。

    进入（开始计时）的判据按**趋势**给，而不是死板的"必须落在带里"：

        升温中  T ≥ 目标 − 容差      （从下面上来，够到带的下沿就算到）
        降温中  T ≤ 目标 + 容差      （降温实验，掉到带的上沿就算到）
        平稳    |T − 目标| ≤ 容差

    计时开始之后，**沿着来的方向冲过带**（升温冲到 950℃）不打断计时 ——
    这是用户明确要的，炉子过冲是常态。反方向跌出去（升温过程中炉子掉到
    880℃ 以下）才按 `on_drop` 处理，默认暂停计时、回到带里接着累加。

    读不到温度（拔了线 / 板子重启）超过 `stale_abort_s` 判失败，**不会**
    拿陈数据继续计时。
    """

    def __init__(self, spec, hold_s, clock=time.monotonic):
        self.spec = spec
        self.hold_s = max(0.0, float(hold_s))
        self.clock = clock
        self.state = STATE_WAIT
        self.t_start = clock()
        self.held_s = 0.0           # 已经累计的计时
        self.entered_at = None      # 第一次到温的时刻
        self.temp = None
        self.rate = 0.0             # ℃/s
        self.approach = 0           # +1 从低往高逼近，-1 从高往低
        self.peak_over = 0.0        # 沿趋势方向最大冲过带外多少度
        self.drops = 0              # 反方向跌出判据带的次数
        self.reason = ""
        self._hist = deque(maxlen=4800)
        self._last = None           # 上一次 update 的时刻
        self._stale_since = None

    # ---- 主循环每拍调一次 ----

    def update(self, temp, age=0.0, now=None):
        """喂一个新读数，返回当前状态。`age` 是这个读数有多旧（秒）。"""
        now = self.clock() if now is None else now
        prev, self._last = self._last, now
        dt = 0.0 if prev is None else max(0.0, now - prev)
        if self.state in (STATE_DONE, STATE_FAIL):
            return self.state

        fresh = valid_temp(temp) and age <= max(2.0, self.spec.stale_abort_s * 0.1)
        if not fresh:
            # 数据陈了：**不计时**，也不判到温。超过阈值直接判失败。
            if self._stale_since is None:
                self._stale_since = now
            if now - self._stale_since > self.spec.stale_abort_s:
                self.state = STATE_FAIL
                self.reason = (f"连续 {self.spec.stale_abort_s:.0f}s 读不到温度"
                               f"（热电偶掉线？）")
            return self.state
        self._stale_since = None
        self.temp = float(temp)
        self._hist.append((now, self.temp))
        self._trim(now)
        self.rate = slope(list(self._hist))
        if self.approach == 0:
            lo, hi = self.spec.band()
            # 逼近方向：第一次拿到读数时在带的哪一侧就是从哪边来的
            self.approach = 1 if self.temp < lo else (-1 if self.temp > hi else 0)

        if self.state == STATE_WAIT:
            self._update_wait(now)
        else:
            self._update_hold(now, dt)
        return self.state

    def _trim(self, now):
        w = max(5.0, self.spec.trend_window_s)
        while self._hist and self._hist[0][0] < now - w:
            self._hist.popleft()

    def _dir(self):
        """当前认定的"来的方向"：优先用逼近方向，其次用实时趋势。"""
        if self.approach:
            return self.approach
        if self.rate > self.spec.trend_min_rate:
            return 1
        if self.rate < -self.spec.trend_min_rate:
            return -1
        return 0

    def _update_wait(self, now):
        lo, hi = self.spec.band()
        trend = (1 if self.rate > self.spec.trend_min_rate else
                 -1 if self.rate < -self.spec.trend_min_rate else 0)
        d = self.approach or trend
        if d > 0:
            ok = self.temp >= lo
        elif d < 0:
            ok = self.temp <= hi
        else:
            ok = lo <= self.temp <= hi
        if ok:
            self.state = STATE_HOLD
            self.entered_at = now
            self.held_s = 0.0
            return
        if self.spec.timeout_s > 0 and now - self.t_start > self.spec.timeout_s:
            self.state = STATE_FAIL
            self.reason = (f"等了 {self.spec.timeout_s:.0f}s 还没到 "
                           f"{self.spec.target_c:g}℃（当前 {self.temp:.1f}℃）")

    def _update_hold(self, now, dt):
        lo, hi = self.spec.band()
        d = self._dir()
        in_band = lo <= self.temp <= hi
        over = (d > 0 and self.temp > hi) or (d < 0 and self.temp < lo)
        if over:
            self.peak_over = max(self.peak_over,
                                 self.temp - hi if d > 0 else lo - self.temp)
        counting = in_band or (over and self.spec.allow_overshoot)
        if counting:
            if self.state == STATE_PAUSE:
                self.state = STATE_HOLD
            self.held_s += dt
        else:
            if self.state != STATE_PAUSE:
                self.drops += 1
            if self.spec.on_drop == "ignore":
                self.held_s += dt
            elif self.spec.on_drop == "restart":
                self.held_s = 0.0
                self.state = STATE_PAUSE
            else:                                   # pause
                self.state = STATE_PAUSE
        if self.held_s >= self.hold_s:
            self.state = STATE_DONE
            self.reason = "计时完成"

    # ---- 给界面看的 ----

    @property
    def done(self):
        return self.state == STATE_DONE

    @property
    def failed(self):
        return self.state == STATE_FAIL

    @property
    def remaining_s(self):
        return max(0.0, self.hold_s - self.held_s)

    def status(self):
        cur = "--" if self.temp is None else f"{self.temp:.1f}℃"
        rate = self.rate * 60.0
        arrow = "↑" if rate > 0.5 else ("↓" if rate < -0.5 else "→")
        lo, hi = self.spec.band()
        if self.state == STATE_WAIT:
            aim = lo if (self._dir() >= 0) else hi
            return t("等待到温 {cur} {ar}{rate}℃/min -> {aim}℃").format(
                cur=cur, ar=arrow, rate=f"{abs(rate):.1f}", aim=f"{aim:.1f}")
        if self.state == STATE_PAUSE:
            return t("跌出判据带（暂停计时）{cur}  已计 {held}").format(
                cur=cur, held=hms(self.held_s))
        if self.state == STATE_DONE:
            return t("温度判据完成（共计 {held}）").format(held=hms(self.held_s))
        if self.state == STATE_FAIL:
            return t("温度判据失败：{why}").format(why=self.reason)
        extra = (t("  过冲 +{d}℃").format(d=f"{self.peak_over:.0f}")
                 if self.peak_over > 0.5 else "")
        return t("计时中 {held} / {total}  {cur} {ar}").format(
            held=hms(self.held_s), total=hms(self.hold_s), cur=cur,
            ar=arrow) + extra

    def snapshot(self):
        lo, hi = self.spec.band()
        return {"state": self.state, "target": self.spec.target_c,
                "lo": lo, "hi": hi, "held_s": self.held_s, "hold_s": self.hold_s,
                "temp": self.temp, "rate": self.rate, "status": self.status()}


# ------------------------------------------------------------------ 仿真

class SimThermoSerial:
    """假串口：按给定的温度曲线吐 `<ms>,<℃>`，格式和真板子一致。

    `profile(t)` 是"开机 t 秒时的温度"。默认给一条"5℃/s 升到 900 再保温"的
    快进曲线，测试里跑几秒就能走完一个到温-计时的完整流程。
    """

    def __init__(self, *a, profile=None, rate_hz=20.0, noise=0.0, **kw):
        self.is_open = True
        self.profile = profile or (lambda t: min(25.0 + 5.0 * t, 900.0))
        self.dt = 1.0 / rate_hz
        self.noise = noise
        self.t0 = time.monotonic()
        self._next = self.t0
        self._n = 0

    def readline(self):
        now = time.monotonic()
        if now < self._next:
            time.sleep(min(self.dt, self._next - now))
        self._next = max(now, self._next + self.dt)
        t = time.monotonic() - self.t0
        temp = float(self.profile(t))
        if self.noise:
            temp += (hash((self._n, 7)) % 1000 / 1000.0 - 0.5) * 2 * self.noise
        self._n += 1
        # 真板子是 0.25℃ 一档，仿真也量化一下，免得测试比真机"干净"
        temp = round(temp / SENSOR_STEP) * SENSOR_STEP
        return f"{int(t * 1000)},{temp:.3f}\r\n".encode()

    def close(self):
        self.is_open = False

    def reset_input_buffer(self):
        pass

    def write(self, data):
        return len(data)


def sim_thermocouple(profile=None, **kw):
    """接了仿真串口的 Thermocouple，测试和空跑都用它。"""
    tc = Thermocouple(port="SIM", **kw)
    tc._ser = SimThermoSerial(profile=profile)
    tc._stop.clear()
    tc._rate_t0 = time.monotonic()
    tc._thread = threading.Thread(target=tc._reader, name="thermo-sim", daemon=True)
    tc._thread.start()
    return tc


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="热电偶串口自检")
    ap.add_argument("--port", default=None, help="不给就列出所有串口")
    ap.add_argument("--baud", type=int, default=BAUDRATE)
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()
    if not a.port:
        for dev, label in find_thermo_ports():
            print(" ", label)
        raise SystemExit("用 --port COMx 指定一个")
    tc = Thermocouple(a.port, a.baud, on_line=lambda s: None)
    tc.connect()
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        time.sleep(0.5)
        s = tc.snapshot()
        print(f"  {s['temp']}℃  年龄 {s['age']:.2f}s  速率 {s['rate']:.1f}Hz  "
              f"坏行 {s['bad']}  趋势 {tc.trend(30) * 60:+.2f}℃/min  "
              f"原始 {tc.last_raw!r}")
    tc.close()
