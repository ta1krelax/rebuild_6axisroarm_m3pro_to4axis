# -*- coding: utf-8 -*-
"""
中英切换的自测。

    py test_i18n.py

做两件事：

  1. 把界面在**英文模式**下整个走一遍（每个菜单、每份帮助、每个对话框、
     每种块的摘要、判据状态、自检提示），凡是查不到翻译的中文原句都会被
     `i18n.MISSES` 记下来 —— 有一条就算失败。漏翻不会崩，只会显示成中文，
     所以不卡这一下就没人会发现。
  2. 换语言**不许改数据**：块的种类、动作、时间单位这些进 JSON 的字段
     永远是原值，翻译只发生在显示那一刻。
"""

import sys
import tkinter as tk

import i18n

fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        fails.append(name)


def head(x):
    print(f"\n{'=' * 70}\n{x}\n{'=' * 70}")


def touch_everything(app, GUI, SQ, TC, CAM, prog):
    """把所有会显示文字的地方都过一遍。"""
    for s in prog.steps:
        prog.summary_columns(s)
        prog.summary(s)
    prog.motion.summary()
    prog.validate()
    prog.to_text()

    for name in list(app._menus):
        app._toggle_menu(name)
        app.update()
        app._close_menu()
        GUI.HelpDialog(app, name).destroy()

    app._live_offline()
    app._update_live({"b": -1.5, "s": -0.6, "e": 2.6, "t": 1.1, "x": 300, "y": 0,
                      "z": 200, "tS": 60, "tE": 130, "tT": 70, "v": 1190})
    app._draw_led()
    app._draw_chart()
    app._draw_cam()
    for state in (None, "rec", "pause", "stop"):
        if state == "rec":
            app.recorder.start()
            app.shots.start(stamp="i18n")
        elif state == "pause":
            app.recorder.pause()
            app.shots.pause()
        elif state == "stop":
            app.recorder.stop()
            app.shots.stop()
        app._update_rec_ui()
        app._update_shot_ui()
    app.recorder.clear()
    app._temp_ready_problems()
    app._cam_ready_problems()
    TC.readiness_problems(None, app.recorder, [1])
    CAM.readiness_problems(None, app.shots, [1])

    # 判据的每一种状态文字
    g = TC.TempGate(TC.GateSpec(enabled=True, target_c=900, tol=10), hold_s=60)
    for temp in (500, 895, 900, 950, 860):
        g.update(temp, age=0.0)
        g.status()
    g.state = TC.STATE_FAIL
    g.reason = "x"
    g.status()

    # 对话框：只建控件，不进模态循环
    pairs = [(GUI.PoseDialog, SQ.KIND_POSE), (GUI.ReachDialog, SQ.KIND_REACH),
             (GUI.WaitDialog, SQ.KIND_WAIT), (GUI.LoopDialog, SQ.KIND_LOOP),
             (GUI.TrackDialog, SQ.KIND_RECORD)]
    for cls, kind in pairs:
        step = next(x for x in prog.steps if x.kind == kind)
        top = tk.Toplevel(app)
        top.withdraw()
        d = cls.__new__(cls)
        d.app, d.step = app, step
        d.body(GUI.ttk.Frame(top))
        top.destroy()
    top = tk.Toplevel(app)
    top.withdraw()
    d = GUI.MotionDialog.__new__(GUI.MotionDialog)
    d.app = app
    d.motion = SQ.MotionProfile.from_dict(prog.motion.to_dict())
    d.body(GUI.ttk.Frame(top))
    top.destroy()


def main():
    head("1) 基本行为")
    i18n.set_lang("zh")
    check("中文模式原样返回", i18n.t("温度监测") == "温度监测")
    i18n.set_lang("en")
    check("英文模式查表", i18n.t("温度监测") == "Temperature", i18n.t("温度监测"))
    check("带占位符能 format",
          i18n.t("循环 {n} 次", n=3) == "loop 3×", i18n.t("循环 {n} 次", n=3))
    i18n.clear_misses()
    check("查不到就原样返回中文（不崩）", i18n.t("这句故意没翻译") == "这句故意没翻译")
    check("查不到会被记下来", i18n.dump_misses() == ["这句故意没翻译"],
          i18n.dump_misses())
    i18n.set_lang("zh")

    head("2) 换语言不许改数据")
    import sequence as SQ
    prog = SQ.new_demo_program()
    before = prog.to_dict()
    i18n.set_lang("en")
    after = prog.to_dict()
    del before["saved_at"], after["saved_at"]
    check("存盘内容一个字都没变", before == after)
    w = next(x for x in prog.steps if x.kind == SQ.KIND_WAIT)
    w.params["unit"] = "小时"
    check("时间单位存的还是中文原值（不随语言变）",
          w.params["unit"] == "小时" and SQ.TIME_UNITS[w.params["unit"]] == 3600.0)
    check("块的种类是 ascii 不受影响",
          all(s.kind in SQ.KINDS for s in prog.steps))

    head("3) 英文模式下把界面走一遍，看有没有漏翻")
    try:
        import camera as CAM
        import sequencer_gui as GUI
        import thermocouple as TC
        app = GUI.SequencerApp(program=prog)
    except Exception as exc:                            # noqa: BLE001
        print(f"起不了 Tk，跳过：{exc}")
        i18n.set_lang("zh")
        return 1 if fails else 0
    app.withdraw()
    app.update()
    prog.add(SQ.KIND_SHOT, 430, 300)
    i18n.clear_misses()
    touch_everything(app, GUI, SQ, TC, CAM, prog)
    app.update()
    miss = i18n.dump_misses()
    check(f"英文模式没有漏翻的句子（漏 {len(miss)} 条）", not miss,
          "; ".join(miss[:5]))

    head("4) 界面能来回切，控件跟着重建")
    app.set_language("中文")
    app.update()
    check("切回中文后菜单是中文",
          app._tab_btns["热电偶"].cget("text") == "热电偶",
          app._tab_btns["热电偶"].cget("text"))
    app.set_language("English")
    app.update()
    check("切成英文后菜单是英文",
          app._tab_btns["热电偶"].cget("text") == "Thermocouple",
          app._tab_btns["热电偶"].cget("text"))
    check("重建之后运行按钮还在顶栏",
          app.run_btn.winfo_manager() == "pack")
    check("重建之后画布还在画块", len(app.canvas.find_all()) > 5)
    app.set_ui_font("大")
    app.update()
    check("换字号也能重建", len(app.canvas.find_all()) > 5)
    app.set_ui_font("中")
    app.set_language("中文")
    app.update()
    app.destroy()
    i18n.set_lang("zh")

    print()
    if fails:
        print(f"{len(fails)} 项失败: " + "; ".join(fails))
        return 1
    print("中英切换测试全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
