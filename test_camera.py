# -*- coding: utf-8 -*-
"""
摄像头 / 延时摄影的离线测试（不需要真摄像头，也不需要 opencv）。

    py test_camera.py

取流那一层用合成画面（`camera.FakeSource`）顶上，所以这里考的是真正容易错的
部分：**间隔对不对、暂停会不会丢数据、总时长到了会不会自己收工、索引表写没写、
开跑前的自检拦不拦得住**。这几条错了，跑完一趟延时实验才发现照片不对，
那一趟就白做了。
"""

import os
import sys
import tempfile
import time

import camera as CAM

fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        fails.append(name)


def head(t):
    print(f"\n{'=' * 70}\n{t}\n{'=' * 70}")


def main():
    head("1) 分辨率与合成画面")
    check("分辨率能解析", CAM.parse_res("1280x720") == (1280, 720))
    check("乱写就退回默认", CAM.parse_res("abc") == CAM.parse_res(CAM.DEFAULT_RES))
    src = CAM.FakeSource(80, 60)
    ok, frame = src.read()
    check("合成画面给的是 RGB 三通道", ok and frame.shape == (60, 80, 3),
          None if frame is None else frame.shape)

    head("2) 摄像头对象（合成后端）")
    cam = CAM.Camera()
    check("没打开时没有画面", cam.latest() == (None, float("inf")))
    cam.open(0, "320x240", backend="fake")
    time.sleep(0.5)
    frame, age = cam.latest()
    check("打开之后能取到帧", frame is not None and age < 0.5, f"age={age:.2f}s")
    snap = cam.snapshot()
    check("统计里有帧率和尺寸", snap["fps"] > 5 and snap["shape"][2] == 3, snap)
    check("**只留最新一帧**（预览不攒历史）",
          not hasattr(cam, "_frames") and not isinstance(cam._frame, list))
    cam.close()
    check("关掉之后 is_open 为假", not cam.is_open)

    head("3) 延时摄影：间隔 / 暂停 / 总时长 / 索引表")
    out = tempfile.mkdtemp(prefix="tl_")
    tl = CAM.Timelapse(out_dir=out, interval_s=1.0)
    d = tl.start(stamp="testrun")
    check("开一段就建一个带时间戳的子目录", os.path.isdir(d), d)
    base = tl.t0_mono
    _, frame = src.read()
    for i in range(10):                          # 0~4.5s，每 0.5s 喂一次
        tl.tick(frame, now=base + i * 0.5)
    check("按 1s 间隔存，不是每次 tick 都存", tl.count == 5, tl.count)
    check("文件真的落盘了",
          len([f for f in os.listdir(d) if f.endswith(".jpg")]) == 5,
          os.listdir(d))
    tl.pause()
    tl.tick(frame, now=base + 9.0)
    check("暂停期间不存", tl.count == 5)
    tl.resume()
    tl.tick(frame, now=base + 9.5)
    check("恢复后接着存", tl.count == 6)
    check("相对时间是从开始那一刻算的",
          abs(tl.rows[-1][1] - 9.5) < 1e-6, tl.rows[-1][1])
    idx = tl.stop()
    check("终止时写了索引表", idx and os.path.exists(idx), idx)
    with open(idx, encoding="utf-8-sig") as fp:
        lines = fp.read().strip().splitlines()
    check("索引表 = 表头 + 每张一行", len(lines) == 7, len(lines))
    check("索引表第一列是绝对时间", lines[0].startswith("绝对时间")
          and "-" in lines[1].split(",")[0], lines[1])

    tl2 = CAM.Timelapse(out_dir=out, interval_s=0.5, duration_s=2.0)
    tl2.start(stamp="dur")
    b2 = tl2.t0_mono
    for i in range(12):
        tl2.tick(frame, now=b2 + i * 0.5)
    check("到了总时长自己收工", tl2.state == CAM.Timelapse.ST_IDLE, tl2.state)
    check("收工前该拍的都拍了", 4 <= tl2.count <= 5, tl2.count)

    head("4) 开跑前的自检")
    tl3 = CAM.Timelapse(out_dir=out, interval_s=5.0)
    check("流程里没有摄影块就不查", CAM.readiness_problems(None, tl3, []) == [])
    probs = CAM.readiness_problems(None, tl3, [2])
    check("没打开摄像头 -> 拦下来", any("没有打开" in p for p in probs), probs)
    cam2 = CAM.Camera()
    cam2.open(0, "160x120", backend="fake")
    time.sleep(0.4)
    check("打开且有画面就放行", CAM.readiness_problems(cam2, tl3, [2]) == [],
          CAM.readiness_problems(cam2, tl3, [2]))
    probs = CAM.readiness_problems(cam2, tl3, [2], interval_s=0)
    check("拍摄间隔没设好 -> 拦下来", any("间隔" in p for p in probs), probs)
    probs = CAM.readiness_problems(cam2, tl3, [2], auto_start=False)
    check("关了自动开始又没在拍 -> 拦下来",
          any("还没开始" in p for p in probs), probs)
    bad = CAM.Timelapse(out_dir=os.path.join(out, "nul\0bad"), interval_s=5.0)
    probs = CAM.readiness_problems(cam2, bad, [2])
    check("存储位置写不了 -> 拦下来", any("写不了" in p for p in probs), probs)
    cam2.close()

    print()
    if fails:
        print(f"{len(fails)} 项失败: " + "; ".join(fails))
        return 1
    print("摄像头 / 延时摄影测试全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
