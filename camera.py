# -*- coding: utf-8 -*-
"""
摄像头预览 + 延时摄影（不含界面）。

序列面板用它做两件事：右上角实时预览，以及按流程里的"延时摄影"块开始/停止拍摄。

取流用 OpenCV（`pip install opencv-python`），**只在真的要开摄像头时才 import**：
没装也不影响面板启动和其余功能，界面上会写清楚缺什么。存盘用 Pillow，
所以"存 JPEG"这条路不依赖 OpenCV。

    Camera            后台线程抓帧，主线程 `latest()` 非阻塞取最新一帧
    Timelapse         按间隔存帧 + 写索引表（绝对时间 / 相对时间 / 文件名）
    FakeSource        合成画面，没接摄像头也能测（test_camera.py 用它）

内存约定和热电偶那边一致：**预览不留历史**，只保留最新一帧；
存下来的照片直接落盘，不在内存里攒。
"""

import os
import threading
import time

# 预览尺寸的候选（宽×高）。真机上能不能给这个分辨率由摄像头说了算，
# 设不上就退回它自己的默认值。
RESOLUTIONS = ["640x480", "800x600", "1280x720", "1920x1080"]
DEFAULT_RES = "1280x720"
JPEG_QUALITY = 90


def parse_res(text):
    try:
        w, h = str(text).lower().split("x")
        return max(16, int(w)), max(16, int(h))
    except (ValueError, AttributeError):
        return parse_res(DEFAULT_RES)


class FakeSource:
    """合成画面：一条随时间移动的竖条 + 时间戳格子。没有摄像头也能跑通整条路。"""

    def __init__(self, width=320, height=240, fps=15.0):
        self.width, self.height, self.fps = width, height, fps
        self.t0 = time.monotonic()
        self.n = 0

    def read(self):
        import numpy as np
        t = time.monotonic() - self.t0
        h, w = self.height, self.width
        img = np.zeros((h, w, 3), dtype="uint8")
        img[:, :, 2] = 40
        x = int((t * 60) % max(1, w))
        img[:, max(0, x - 6):x + 6, 1] = 220           # 一条扫过去的绿带
        img[::32, :, 0] = 90                            # 横向网格
        img[:, ::32, 0] = 90
        self.n += 1
        return True, img

    def release(self):
        pass


class Camera:
    """后台抓帧。`latest()` 给最新一帧（RGB ndarray），不留历史。"""

    def __init__(self, on_event=None):
        self.on_event = on_event or (lambda msg, level="info": None)
        self.index = 0
        self.res = DEFAULT_RES
        self._src = None
        self._thread = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame = None
        self._t = None
        self._n = 0
        self._t0 = None
        self.last_error = ""

    # ---- 开关 ----

    def open(self, index=0, res=DEFAULT_RES, backend=None):
        """打开摄像头。`backend="fake"` 用合成画面（测试 / 没有摄像头时演示）。"""
        if self.is_open:
            return True
        self.index, self.res = int(index), res
        w, h = parse_res(res)
        if backend == "fake":
            self._src = FakeSource(w, h)
        else:
            try:
                import cv2
            except ImportError as exc:
                self.last_error = (f"没装 opencv-python，开不了摄像头（{exc}）。"
                                   f"装一下： pip install opencv-python")
                raise RuntimeError(self.last_error) from exc
            # Windows 上默认后端打开慢且容易报错，指定 DSHOW
            cap = cv2.VideoCapture(int(index),
                                   getattr(cv2, "CAP_DSHOW", 0) or 0)
            if not cap.isOpened():
                cap.release()
                self.last_error = f"打不开摄像头 {index}（被别的程序占着？）"
                raise RuntimeError(self.last_error)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self._src = _CvSource(cap)
        self._stop.clear()
        self._n = 0
        self._t0 = time.monotonic()
        self._thread = threading.Thread(target=self._loop, name="camera",
                                        daemon=True)
        self._thread.start()
        self.on_event(f"摄像头已打开（{index}，{res}）", "info")
        return True

    def close(self):
        self._stop.set()
        th, self._thread = self._thread, None
        if th is not None and th.is_alive():
            th.join(timeout=1.0)
        if self._src is not None:
            try:
                self._src.release()
            except Exception:                            # noqa: BLE001
                pass
        self._src = None
        with self._lock:
            self._frame, self._t = None, None
        self.on_event("摄像头已关闭", "info")

    @property
    def is_open(self):
        return self._src is not None

    def _loop(self):
        while not self._stop.is_set():
            try:
                ok, frame = self._src.read()
            except Exception as exc:                     # noqa: BLE001
                self.last_error = str(exc)
                self.on_event(f"摄像头读取失败：{exc}", "error")
                break
            if not ok or frame is None:
                time.sleep(0.05)
                continue
            with self._lock:
                # 只留最新一帧，**不攒历史** —— 预览不需要，攒了就是白占内存
                self._frame = frame
                self._t = time.monotonic()
                self._n += 1
            time.sleep(0.01)

    # ---- 取帧 ----

    def latest(self):
        """(帧, 数据年龄秒)。没有帧就是 (None, inf)。"""
        with self._lock:
            if self._t is None:
                return None, float("inf")
            return self._frame, time.monotonic() - self._t

    def snapshot(self):
        with self._lock:
            age = float("inf") if self._t is None else time.monotonic() - self._t
            span = max(1e-6, time.monotonic() - (self._t0 or time.monotonic()))
            shape = None if self._frame is None else self._frame.shape
            return {"open": self.is_open, "age": age, "fps": self._n / span,
                    "n": self._n, "shape": shape, "index": self.index}


class _CvSource:
    """把 cv2 的 BGR 转成 RGB，别的地方就不用再管 OpenCV 的通道顺序了。"""

    def __init__(self, cap):
        self.cap = cap

    def read(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            return False, None
        return True, frame[:, :, ::-1]          # BGR -> RGB

    def release(self):
        self.cap.release()


class Timelapse:
    """延时摄影：按间隔把帧存成 JPEG，另写一张索引表。

    播放器那三个键的语义和温度记录一致：开始 = 新开一段（换一个带时间戳的
    子目录，不会覆盖上一次）；暂停 = 不存但不收摊；终止 = 收摊，文件都在。
    """

    ST_IDLE, ST_REC, ST_PAUSE = "idle", "recording", "paused"

    def __init__(self, out_dir="data/timelapse", interval_s=5.0, duration_s=0.0,
                 prefix="shot"):
        self.out_dir = out_dir
        self.interval_s = float(interval_s)
        self.duration_s = float(duration_s)     # 0 = 不限
        self.prefix = prefix
        self.state = self.ST_IDLE
        self.session_dir = None
        self.rows = []                          # [(墙钟, 相对秒, 文件名)]
        self.t0_mono = None
        self.t0_wall = None
        self._next = 0.0
        self.last_path = None
        self.last_error = ""

    # ---- 播放器三个键 ----

    def start(self, stamp=None):
        stamp = stamp or time.strftime("%Y%m%d_%H%M%S")
        self.session_dir = os.path.join(self.out_dir, stamp)
        os.makedirs(self.session_dir, exist_ok=True)
        self.rows = []
        self.t0_mono = time.monotonic()
        self.t0_wall = time.time()
        self._next = self.t0_mono               # 开始就先拍一张
        self.state = self.ST_REC
        return self.session_dir

    def pause(self):
        if self.state == self.ST_REC:
            self.state = self.ST_PAUSE

    def resume(self):
        if self.state == self.ST_PAUSE:
            self.state = self.ST_REC
            self._next = time.monotonic()

    def toggle_pause(self):
        if self.state == self.ST_REC:
            self.pause()
        elif self.state == self.ST_PAUSE:
            self.resume()

    def stop(self):
        if self.state == self.ST_IDLE:
            return None
        self.state = self.ST_IDLE
        return self.write_index()

    # ---- 采集 ----

    @property
    def count(self):
        return len(self.rows)

    @property
    def elapsed_s(self):
        if self.t0_mono is None:
            return 0.0
        return time.monotonic() - self.t0_mono

    def due_in(self, now=None):
        if self.state != self.ST_REC:
            return None
        now = time.monotonic() if now is None else now
        return max(0.0, self._next - now)

    def tick(self, frame, now=None):
        """界面定时器每次调一下；到间隔了才真存。返回存下来的路径或 None。"""
        if self.state != self.ST_REC or frame is None:
            return None
        now = time.monotonic() if now is None else now
        if self.duration_s > 0 and now - self.t0_mono >= self.duration_s:
            self.stop()
            return None
        if now < self._next:
            return None
        self._next = max(now + self.interval_s, self._next + self.interval_s)
        rel = now - self.t0_mono
        name = f"{self.prefix}_{len(self.rows) + 1:05d}.jpg"
        path = os.path.join(self.session_dir, name)
        try:
            from PIL import Image
            Image.fromarray(frame).save(path, quality=JPEG_QUALITY)
        except Exception as exc:                         # noqa: BLE001
            self.last_error = str(exc)
            return None
        self.rows.append((time.time(), rel, name))
        self.last_path = path
        return path

    def write_index(self):
        """索引表：和温度导出同一套口径（绝对时间 / 相对时间 / 文件名）。"""
        if not self.rows or not self.session_dir:
            return None
        import csv
        path = os.path.join(self.session_dir, "index.csv")
        with open(path, "w", encoding="utf-8-sig", newline="") as fp:
            wr = csv.writer(fp)
            wr.writerow(["绝对时间", "相对时间(s)", "文件名"])
            for wall, rel, name in self.rows:
                wr.writerow([time.strftime("%Y-%m-%d %H:%M:%S",
                                           time.localtime(wall)),
                             round(rel, 3), name])
        return path

    def describe(self):
        every = f"每 {self.interval_s:g}s"
        total = "不限时长" if self.duration_s <= 0 else f"共 {self.duration_s:g}s"
        return f"{every}，{total} -> {self.out_dir}"


def readiness_problems(camera, timelapse, need_steps, auto_start=True,
                       interval_s=None):
    """流程里用了"延时摄影"块时，开跑前的自检。返回一串"为什么不能开始"。

    和热电偶那边一条思路：**不给"仍要继续"**。摄像头没开、目录写不了，
    跑完才发现一张照片都没有，那一趟实验就白做了。
    """
    if not need_steps:
        return []
    probs = []
    if camera is None or not camera.is_open:
        probs.append("流程里有「延时摄影」块，但**摄像头没有打开**"
                     "（「摄像头」菜单 -> 打开）")
    else:
        frame, age = camera.latest()
        if frame is None:
            probs.append(f"摄像头开着但**一直没有画面**（{camera.last_error or '被占用？'}）")
        elif age > 5.0:
            probs.append(f"摄像头的画面已经停了 {age:.0f}s")
    if interval_s is None:
        interval_s = getattr(timelapse, "interval_s", None)
    try:
        interval_s = float(interval_s)
    except (TypeError, ValueError):
        interval_s = -1.0
    if not (0 < interval_s <= 86400):
        probs.append(f"**拍摄间隔没设好**（现在是 {interval_s!r}）")
    if timelapse is not None:
        out = timelapse.out_dir
        try:
            os.makedirs(out, exist_ok=True)
            probe = os.path.join(out, ".write_test")
            with open(probe, "w", encoding="utf-8") as fp:
                fp.write("ok")
            os.remove(probe)
        except (OSError, ValueError) as exc:
            # ValueError：路径里有非法字符（比如 空字符），makedirs 直接抛这个。
            # 自检本身绝不能因为一个坏路径就把面板炸掉。
            probs.append(f"**存储位置写不了**：{out}（{exc}）")
    if timelapse is not None and timelapse.state == Timelapse.ST_IDLE \
            and not auto_start:
        probs.append("**延时摄影还没开始**：点右边的 ▶ 开始，"
                     "或者在「摄像头」菜单里打开「运行到摄影块时自动开始」")
    return probs
