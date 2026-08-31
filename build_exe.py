# -*- coding: utf-8 -*-
"""
把指令序列面板打包成一个 Windows exe。

    py build_exe.py            # 单文件 exe（dist/RoArmSequencer.exe）
    py build_exe.py --onedir   # 文件夹版（启动快，适合打包成 zip 发布）

打完之后会自己跑一遍冒烟测试（`--selftest`：把界面搭起来、画一遍、退出，
看退出码），过不了就不算打包成功。

几个打包上的坑，都在下面的参数里处理了：

  · `data/link_model.json` **必须**带上 —— 关节空间前伸要靠它算逆解和终点。
    运行时的查找顺序见 `reach_method._find_data`：exe 旁边 -> 当前目录 ->
    打包进去的那份，所以用户想换一份标定模型，把 data/ 放到 exe 旁边就行。
  · `serial.tools.list_ports` 是运行时才 import 的，PyInstaller 扫不到。
  · `cv2`（摄像头取流）**不打进去**：装了 opencv 的机器上会从系统里找；
    没装也不影响面板启动，预览区会写清楚缺什么。
  · 单文件模式启动要解压到临时目录，第一次点开有几秒延迟；`--onedir` 没有。
"""

import argparse
import os
import shutil
import subprocess
import sys

NAME = "RoArmSequencer"
ENTRY = "sequencer_gui.py"
# 运行时才 import、或者被条件 import 挡住的模块，PyInstaller 静态扫不到
HIDDEN = [
    "serial.tools.list_ports",   # 列串口
    "openpyxl",                  # 温度记录导出 xlsx
    "PIL.ImageTk",               # 摄像头预览
    "ruckig",                    # 时间最优轨迹（没装就自动跳过）
]
# 明确排除的大件：没用到，带上只是让 exe 变胖
EXCLUDE = ["matplotlib", "pandas", "scipy", "pytest", "IPython", "notebook",
           "tkinter.test", "test"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--onedir", action="store_true",
                    help="打成文件夹（启动快），默认是单文件")
    ap.add_argument("--console", action="store_true",
                    help="保留控制台窗口（调试用）")
    ap.add_argument("--clean", action="store_true", help="先清掉 build/ dist/")
    a = ap.parse_args()

    root = os.path.dirname(os.path.abspath(__file__))
    os.chdir(root)
    if a.clean:
        for d in ("build", "dist"):
            shutil.rmtree(d, ignore_errors=True)

    sep = ";" if os.name == "nt" else ":"
    cmd = [sys.executable, "-m", "PyInstaller", "--noconfirm",
           "--name", NAME,
           "--onedir" if a.onedir else "--onefile",
           "--console" if a.console else "--windowed",
           "--add-data", f"data{os.sep}link_model.json{sep}data"]
    for m in HIDDEN:
        cmd += ["--hidden-import", m]
    for m in EXCLUDE:
        cmd += ["--exclude-module", m]
    cmd.append(ENTRY)

    print("打包命令：\n  " + " ".join(cmd) + "\n")
    r = subprocess.run(cmd)
    if r.returncode != 0:
        print("PyInstaller 失败")
        return r.returncode

    exe = (os.path.join("dist", NAME, NAME + ".exe") if a.onedir
           else os.path.join("dist", NAME + ".exe"))
    if not os.path.exists(exe):
        print(f"没找到产物 {exe}")
        return 1
    size = os.path.getsize(exe) / 1e6
    print(f"\n产物：{exe}  ({size:.1f} MB)")

    print("跑冒烟测试（--selftest）…")
    r = subprocess.run([exe, "--selftest"], capture_output=True, timeout=180)
    ok = r.returncode == 0
    print(("  通过：" if ok else "  失败：")
          + (r.stdout or b"").decode("utf-8", "replace").strip()
          + (r.stderr or b"").decode("utf-8", "replace").strip()[:400])
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
