# -*- coding: utf-8 -*-
"""
指令序列的离线测试（模型 + 执行引擎 + 面板接线，都不需要真机）。

    py test_sequence.py

分四节：

  1. 数据模型：默认参数、摘要、存读往返、校验、按位置重排
  2. 执行引擎：空跑的执行顺序、循环到底跑几遍、停止/急停、出错中止
  3. 真机通路：接仿真臂，位置块真的下发 T:102 且被钳位；前伸块跑完整条流程
  4. 面板接线：拖块 / 箭头 / 排版 / 参数字段没跟 ReachConfig 分叉

第 4 节里的字段比对是仿 test_gui_reach.py 的做法：前伸块的参数对话框是靠
"字段名 -> ReachConfig 字段"手工对上的，漏一个不会报错，只会让机械臂按错的
参数跑。
"""

import math
import sys
import time
import tempfile
import types
from dataclasses import fields

import roarm_m3
import sim_arm

roarm_m3.serial.Serial = sim_arm.SimArmSerial

import reach_method as RM
import sequence as SQ
from horizontal_reach import ReachConfig

fails = []


def check(name, cond, extra=""):
    print(f"  [{'OK ' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        fails.append(name)


def head(t):
    print(f"\n{'=' * 70}\n{t}\n{'=' * 70}")


def ev(x, y):
    return types.SimpleNamespace(x=x, y=y, x_root=0, y_root=0)


# ------------------------------------------------------------------ 1

def test_model():
    head("1) 数据模型")
    prog = SQ.new_demo_program()
    check("示例流程有 6 步（含两个轨道块）", len(prog.steps) == 6,
          [s.kind for s in prog.steps])
    check("轨道块在流程里", [s.kind for s in prog.steps].count(SQ.KIND_RECORD) == 2)
    errs, warns = prog.validate()
    check("示例流程能通过校验", not errs, errs)

    for s in prog.steps:
        lines = prog.summary(s)
        check(f"{s.label} 有摘要", bool(lines), " | ".join(lines))

    with tempfile.TemporaryDirectory() as d:
        path = f"{d}/p.json"
        prog.save(path)
        back = SQ.Program.load(path)
    check("存读往返：步数一样", len(back.steps) == len(prog.steps))
    lp0 = next(x for x in prog.steps if x.kind == SQ.KIND_LOOP)
    lp1 = next(x for x in back.steps if x.kind == SQ.KIND_LOOP)
    reach1 = next(x for x in back.steps if x.kind == SQ.KIND_REACH)
    check("存读往返：循环目标还指着前伸那一步",
          lp1.params["target_id"] == reach1.id)
    check("存读往返：运动参数是流程级的，一起存了",
          back.motion.to_dict() == prog.motion.to_dict())
    check("存读往返：轨道块的动作保住了",
          [x.action() for x in back.steps if x.kind in SQ.TRACK_KINDS]
          == ["start", "stop"])

    # 删掉被循环指着的那一步 -> 目标要被清掉，而不是留个坏引用
    p2 = SQ.new_demo_program()
    p2.remove(next(x for x in p2.steps if x.kind == SQ.KIND_REACH).id)
    check("删掉目标后循环块的目标被清空",
          next(x for x in p2.steps if x.kind == SQ.KIND_LOOP)
          .params["target_id"] is None)
    errs, _ = p2.validate()
    check("目标为空时校验拦下来", any("回跳目标" in e for e in errs), errs)

    # 按画布位置重排
    p3 = SQ.Program()
    a = p3.add(SQ.KIND_WAIT, 60, 300)
    b = p3.add(SQ.KIND_WAIT, 60, 40)
    c = p3.add(SQ.KIND_WAIT, 300, 44)     # 和 b 同一行，靠右 -> 排在 b 后面
    p3.reorder_by_position()
    check("按位置重排：上面的排前面，同一行左边的排前面",
          [s.id for s in p3.steps] == [b.id, c.id, a.id],
          [s.id for s in p3.steps])

    # 拖到两个块中间：只动被拖的那一个，插到它落点所在的位置
    p4 = SQ.Program()
    s1 = p4.add(SQ.KIND_POSE, 60, 40)
    s2 = p4.add(SQ.KIND_REACH, 60, 200)
    s3 = p4.add(SQ.KIND_WAIT, 60, 360)
    s4 = p4.add(SQ.KIND_LOOP, 60, 520)
    late = p4.add(SQ.KIND_POSE, 300, 280)      # 摆在 s2 和 s3 中间（靠右）
    idx = p4.reinsert_by_position(late.id)
    check("拖到两块中间就插在中间那一步", idx == 2, idx)
    check("其余块的相对顺序不变",
          [s.id for s in p4.steps] == [s1.id, s2.id, late.id, s3.id, s4.id],
          [s.id for s in p4.steps])
    check("原地微调不改顺序（返回 -1）",
          p4.reinsert_by_position(late.id) == -1)
    late.y = 10                                # 拖到最上面
    check("拖到最上面就变成第一步", p4.reinsert_by_position(late.id) == 0,
          [s.kind for s in p4.steps])

    # 上移下移
    p3.move(a.id, -1)
    check("上移一位", p3.steps[1].id == a.id, [s.id for s in p3.steps])
    check("复制会插在原块后面", p3.duplicate(a.id) is not None and
          p3.steps[2].kind == SQ.KIND_WAIT)

    # 等待块的时间单位：显示按单位，存盘和执行永远是秒
    w = SQ.Step.make(99, SQ.KIND_WAIT)
    w.params.update(seconds=90.0, unit="分钟")
    check("等待块按选定单位显示", "1.5 分钟" in " ".join(prog.summary(w)),
          prog.summary(w))
    check("非秒单位时把秒数也标出来", "= 90 秒" in " ".join(prog.summary(w)))
    check("存的仍然是秒", w.params["seconds"] == 90.0)
    check("没指定单位时自动挑读起来顺的", SQ.split_duration(120) == (2.0, "分钟"),
          SQ.split_duration(120))
    check("零点几秒不会被折成分钟", SQ.split_duration(1.5) == (1.5, "秒"),
          SQ.split_duration(1.5))
    w2 = SQ.Step.from_dict(w.to_dict())
    check("单位能存读往返", w2.params["unit"] == "分钟")
    w3 = SQ.Step.from_dict({"id": 1, "kind": SQ.KIND_WAIT,
                            "params": {"seconds": 3.0}})     # 老文件没有 unit
    check("老流程文件缺单位也能读", w3.params["unit"] == SQ.DEFAULT_UNIT)

    m = prog.motion.reach_method()
    # 默认档从 v5 换成了 v6：数值一样，只把姿态修正限幅放开到 4°（挂长杆必须）
    check("默认用 V6 长杆档", m.preset == "v6", m.preset)
    check("速度还是 80mm/s（和 V5 一样）", abs(m.config().max_vel - 80.0) < 1e-9)
    check("姿态修正限幅放开到 4°",
          abs(m.config().pitch_corr_limit_deg - 4.0) < 1e-9,
          m.config().pitch_corr_limit_deg)

    # 两列摘要：左边位置、右边时间
    pose = next(x for x in prog.steps if x.kind == SQ.KIND_POSE)
    L, R = prog.summary_columns(pose)
    check("位置块左列是关节角", "ba-87.0°" in L[0], L)
    check("位置块右列是时间", "再停" in R[0], R)
    reach = next(x for x in prog.steps if x.kind == SQ.KIND_REACH)
    L, R = prog.summary_columns(reach)
    check("前伸块左列也是起始位置（不再写运动参数）",
          "ba" in L[0] and "mm/s" not in " ".join(L + R), L + R)
    check("前伸块右列是停留时间", "停留" in R[0], R)

    # 循环：n = 这一段总共跑几遍
    lp = next(x for x in prog.steps if x.kind == SQ.KIND_LOOP)
    lp.params["loops"] = 3
    L, R = prog.summary_columns(lp)
    check("循环块左列写回到第几步", "回到" in L[0], L)
    check("循环块右列写循环几次", R == ["循环 3 次"], R)
    lp.params["loops"] = 1
    check("1 次 = 不循环", "不回跳" in prog.summary_columns(lp)[1][0],
          prog.summary_columns(lp))

    # 老文件迁移：count（回跳次数）-> loops（总遍数）
    old = SQ.Step.from_dict({"id": 1, "kind": SQ.KIND_LOOP,
                             "params": {"target_id": 7, "count": 2}})
    check("老文件的回跳 2 次 = 现在的循环 3 次", old.params["loops"] == 3,
          old.params)
    old_prog = SQ.Program.from_dict({
        "format": SQ.FILE_FORMAT, "steps": [
            {"id": 1, "kind": SQ.KIND_REACH,
             "params": {"method": {"preset": "v4", "overrides": {"dwell_s": 7.0}}}}]})
    check("老文件里每块自带的运动参数被搬到流程级",
          old_prog.motion.reach_method().preset == "v4",
          old_prog.motion.reach_method().preset)
    check("老文件里的停留时间搬到块上",
          abs(old_prog.steps[0].dwell_s() - 7.0) < 1e-9,
          old_prog.steps[0].dwell_s())


# ------------------------------------------------------------------ 2

def test_engine():
    head("2) 执行引擎（空跑）")
    prog = SQ.Program()
    w1 = prog.add(SQ.KIND_WAIT, 0, 0)
    w1.params["seconds"] = 0.1
    w2 = prog.add(SQ.KIND_WAIT, 0, 0)
    w2.params["seconds"] = 0.1
    lp = prog.add(SQ.KIND_LOOP, 0, 0)
    lp.params.update(target_id=w2.id, loops=3)          # w2 共跑 3 遍

    seen = []
    run = SQ.SequenceRunner(prog, arm=None, dry_run=True, time_scale=0.0,
                            on_step=lambda sid, st, info=None:
                            seen.append((sid, st)) if st == SQ.ST_RUN else None)
    run.start()
    run.join(10)
    order = [sid for sid, _ in seen]
    check("执行顺序 = 1,2,循环,2,循环,2,循环",
          order == [w1.id, w2.id, lp.id, w2.id, lp.id, w2.id, lp.id], order)
    check("回跳 2 次 = 那一段跑 3 遍",
          order.count(w2.id) == 3, order.count(w2.id))
    check("正常结束", run.report()["reason"] == "正常结束", run.report())

    # 循环计数会复位：同一段再跑一次，圈数还是 3
    seen.clear()
    run2 = SQ.SequenceRunner(prog, arm=None, dry_run=True, time_scale=0.0,
                             on_step=lambda sid, st, info=None:
                             seen.append((sid, st)) if st == SQ.ST_RUN else None)
    run2.start()
    run2.join(10)
    check("再跑一遍圈数不变（计数器复位了）",
          [sid for sid, _ in seen].count(w2.id) == 3)

    # 轨道块：在对的时刻喊一声（引擎不认识记录器，只调回调）
    calls = []
    tp = SQ.Program()
    tp.add(SQ.KIND_RECORD, 0, 0).params["action"] = "start"
    tw = tp.add(SQ.KIND_WAIT, 0, 0)
    tw.params["seconds"] = 0.0
    tp.add(SQ.KIND_SHOT, 0, 0).params["action"] = "stop"
    runt = SQ.SequenceRunner(tp, dry_run=True, time_scale=0.0,
                             track_ctl=lambda k, a: calls.append((k, a)) or "ok")
    runt.start(); runt.join(5)
    check("轨道块按顺序触发了记录器",
          calls == [(SQ.KIND_RECORD, "start"), (SQ.KIND_SHOT, "stop")], calls)
    check("空跑也会喊（空跑就是拿来验记录时机的）",
          runt.report()["reason"] == "正常结束")
    runt2 = SQ.SequenceRunner(tp, dry_run=True, time_scale=0.0)   # 没接记录器
    runt2.start(); runt2.join(5)
    check("没接记录器时只警告、不炸整段",
          runt2.report()["reason"] == "正常结束", runt2.report())

    # 停止
    slow = SQ.Program()
    for _ in range(4):
        s = slow.add(SQ.KIND_WAIT, 0, 0)
        s.params["seconds"] = 5.0
    run3 = SQ.SequenceRunner(slow, arm=None, dry_run=True, time_scale=1.0)
    run3.start()
    time.sleep(0.3)
    run3.request_stop()
    run3.join(5)
    check("停止后线程收工", not run3.is_running())
    check("停止时没有跑完全部步骤", run3.report()["executed"] < 4,
          run3.report()["executed"])

    # 出错中止：循环目标被人为改坏
    bad = SQ.Program()
    bad.add(SQ.KIND_WAIT, 0, 0).params["seconds"] = 0.0
    blp = bad.add(SQ.KIND_LOOP, 0, 0)
    blp.params.update(target_id=bad.steps[0].id, loops=2)
    errs, _ = bad.validate()
    blp.params["target_id"] = 9999                      # 校验之后再改坏
    run4 = SQ.SequenceRunner(bad, arm=None, dry_run=True, time_scale=0.0)
    run4.program.validate = lambda: ([], [])            # 绕过校验，直接考执行期
    run4.start()
    run4.join(5)
    check("坏目标在执行期被抓住、整段停下",
          run4.report()["reason"] == "出错中止", run4.report()["reason"])
    check("错误被记下来", bool(run4.report()["errors"]), run4.report()["errors"])


# ------------------------------------------------------------------ 3

def test_sim():
    head("3) 真机通路（仿真臂）")
    arm = roarm_m3.RoArmM3("SIM")
    arm.send({"T": 105})
    time.sleep(0.3)

    # ---- 位置块 ----
    prog = SQ.Program()
    st = prog.add(SQ.KIND_POSE, 0, 0)
    st.params.update(joints_deg={"base": -20.0, "shoulder": -10.0,
                                 "elbow": 100.0, "wrist": 30.0})
    prog.motion.joint_speed_deg_s = 120.0
    prog.motion.joint_settle_s = 0.0
    prog.motion.wait_settle = False
    prog.motion.guard_load = False        # 仿真臂不报负载，这里只考插值下发
    run = SQ.SequenceRunner(prog, arm=arm)
    run.start()
    run.join(30)
    sent = [c for c in arm._ser.sent if c.get("T") == 102]
    check("位置块下发了 T:102", len(sent) > 3, f"{len(sent)} 条")
    if sent:
        last = sent[-1]
        check("最后一帧就是目标角度",
              abs(math.degrees(last["elbow"]) - 100.0) < 0.6,
              f"elbow={math.degrees(last['elbow']):.2f}°")
        check("插值是单调推进的，不是一步跳过去",
              abs(math.degrees(sent[0]["elbow"]) - 100.0) > 1.0,
              f"第一帧 elbow={math.degrees(sent[0]['elbow']):.2f}°")

    # 超出限位要被钳住（`arm.joints()` 里那道硬钳位）
    arm._ser.sent.clear()
    prog2 = SQ.Program()
    st2 = prog2.add(SQ.KIND_POSE, 0, 0)
    st2.params.update(joints_deg={"base": 0.0, "shoulder": 999.0,
                                  "elbow": 100.0, "wrist": 0.0})
    prog2.motion.joint_speed_deg_s = 120.0
    prog2.motion.joint_settle_s = 0.0
    prog2.motion.wait_settle = False
    prog2.motion.guard_load = False
    run = SQ.SequenceRunner(prog2, arm=arm)
    run.start()
    run.join(30)
    worst = max((c["shoulder"] for c in arm._ser.sent if c.get("T") == 102),
                default=0.0)
    check("超限的关节角被硬钳位", worst <= 1.5708 + 1e-6,
          f"下发过的最大 shoulder={math.degrees(worst):.1f}°")

    # 上面那一步把肩钳在了 90°（可用区间之外），起始姿态校验会直接否掉，
    # 所以先摆回一个正常姿态再测前伸 —— 否则测的是"姿态不合格"这条别的路径。
    back = SQ.Program()
    back.add(SQ.KIND_POSE, 0, 0).params.update(
        joints_deg={"base": 0.0, "shoulder": -10.0, "elbow": 100.0, "wrist": 30.0})
    back.motion.joint_speed_deg_s = 120.0
    back.motion.joint_settle_s = 0.3
    back.motion.wait_settle = False
    back.motion.guard_load = False
    run = SQ.SequenceRunner(back, arm=arm)
    run.start()
    run.join(30)

    # ---- 位置移动的负载保护（"安全设置也用到位置变化上"）----
    guard = SQ.Program()
    guard.add(SQ.KIND_POSE, 0, 0).params.update(
        joints_deg={"base": 0.0, "shoulder": -20.0, "elbow": 110.0, "wrist": 20.0})
    guard.motion.joint_speed_deg_s = 20.0
    guard.motion.wait_settle = False
    guard.motion.guard_load = True
    m = guard.motion.reach_method()
    # 仿真臂空载就报 90，把阈值压到 50 就等于"一动就超阈值"
    m.overrides = {**m.overrides, "load_limit": 50, "collide_ticks": 1}
    guard.motion.method = m.to_dict()
    runp = SQ.SequenceRunner(guard, arm=arm, on_event=lambda m_, lv="info": None)
    runp.start(); runp.join(30)
    check("位置移动时负载超阈值 -> 停下并整段中止",
          runp.report()["reason"] == "出错中止"
          and any("负载" in e for e in runp.report()["errors"]),
          "; ".join(runp.report()["errors"])[:90])
    guard.motion.guard_load = False
    runp = SQ.SequenceRunner(guard, arm=arm, on_event=lambda m_, lv="info": None)
    runp.start(); runp.join(30)
    check("关掉负载保护就照常走完", runp.report()["reason"] == "正常结束",
          runp.report()["reason"])

    # ---- 前伸块：模型对不上时必须拒绝，不能瞎跑 ----
    prog3 = SQ.Program()
    # 运动参数现在是流程级的（面板上的「运动调整」），块里只剩起始位置和停留
    prog3.motion.method = RM.ReachMethod(
        auto_stroke=False, stroke_mm=60.0,
        overrides={"preflight": False, "leadin_mm": 0.0, "settle_s": 0.3,
                   "max_vel": 60.0, "droop_ff": False}).to_dict()
    prog3.motion.guard_load = False
    r = prog3.add(SQ.KIND_REACH, 0, 0)
    r.params.update(use_start_pose=False, seconds=0.2)
    run = SQ.SequenceRunner(prog3, arm=arm, on_event=lambda m, lv="info": None)
    run.start()
    run.join(60)
    rep = run.report()
    check("仿真臂对不上标定模型时前伸块被拒绝并中止整段",
          rep["reason"] == "出错中止"
          and any("标定" in e or "差" in e for e in rep["errors"]),
          "; ".join(rep["errors"])[:100])

    # 把正解自检的容差放开，走一遍完整流程（仿真臂用的是另一套连杆参数，
    # 自检必然过不去；放开之后控制器本身照样能跑）
    old_tol = RM.FK_TOL_MM
    RM.FK_TOL_MM = 1e9
    try:
        run = SQ.SequenceRunner(prog3, arm=arm, on_event=lambda m, lv="info": None)
        run.start()
        run.join(120)
        rep = run.report()
        res = rep["reaches"][0] if rep["reaches"] else None
        check("放开自检后前伸块跑完了", rep["reason"] == "正常结束", rep["reason"])
        check("拿到了前伸结果", res is not None and res.controller is not None)
        if res is not None and res.controller is not None:
            check("确实伸出去了", res.reached > 30.0, f"{res.reached:.1f}mm")
            check("有采样", len(res.controller.samples) > 20,
                  f"{len(res.controller.samples)} 条")
    finally:
        RM.FK_TOL_MM = old_tol
    arm.close()


# ------------------------------------------------------------------ 3b

def test_temp_coupling():
    head("3b) 温度耦合（等待块 / 前伸停留）")
    import thermocouple as TC

    prog = SQ.Program()
    w = prog.add(SQ.KIND_WAIT, 60, 40)
    w.params["seconds"] = 0.5                       # 到温后保持 0.5s
    w.params["temp_gate"] = TC.GateSpec(
        enabled=True, target_c=100.0, tol=5.0, timeout_s=30.0).to_dict()
    check("摘要里写了温度判据",
          any("耦合" in x for x in prog.summary(w)), prog.summary(w))
    check("needs_temp 报出用了判据的步骤", prog.needs_temp() == [1],
          prog.needs_temp())

    errs, warns = prog.validate()
    check("合法的判据能过校验", not errs, errs)
    w.params["temp_gate"]["tol"] = 0.05             # 比传感器一步（0.25℃）还小
    errs, _ = prog.validate()
    check("容差比传感器分辨率还小要拦下来", errs, errs)
    w.params["temp_gate"]["tol"] = 5.0
    w.params["temp_gate"]["timeout_s"] = 0.0
    _, warns = prog.validate()
    check("没设超时会提醒", any("超时" in x for x in warns), warns)
    w.params["temp_gate"]["timeout_s"] = 30.0

    # 只有等待块，不碰机械臂；但 arm=None 会被当成空跑，所以给个占位的
    fake_arm = types.SimpleNamespace(send=lambda *a, **k: None,
                                     latest=lambda *a, **k: None)

    # 没有温度源就必须拦下来，绝不能当成"死等"或者直接跳过
    run = SQ.SequenceRunner(prog, arm=fake_arm, dry_run=False, temp_source=None)
    run.start(); run.join(5)
    check("没连热电偶时整段报错停下",
          any("热电偶" in e for e in run.errors), run.errors)

    # 假温度源：先 50℃，0.4s 之后跳到 99℃（在判据带 95~105 里）
    t0 = time.time()
    temps = []

    def src():
        v = 50.0 if time.time() - t0 < 0.4 else 99.0
        temps.append(v)
        return v, 0.0

    steps = []
    run = SQ.SequenceRunner(prog, arm=fake_arm, dry_run=False, temp_source=src,
                            on_step=lambda sid, st, info=None: steps.append(
                                (st, (info or {}).get("phase", ""))))
    t_start = time.time()
    run.start(); run.join(20)
    el = time.time() - t_start
    check("等到温 + 保持之后才算完",
          run.finished_reason == "正常结束" and el >= 0.85, f"{el:.2f}s")
    check("界面能拿到「等待到温 / 计时中」的状态",
          any("等待到温" in x for _, x in steps)
          and any("计时中" in x for _, x in steps),
          [x for _, x in steps if x][:3])

    # 到不了温 -> 超时失败，整段停下（不能一直挂着）
    w.params["temp_gate"]["timeout_s"] = 1.0
    run = SQ.SequenceRunner(prog, arm=fake_arm, dry_run=False,
                            temp_source=lambda: (25.0, 0.0))
    run.start(); run.join(20)
    check("到不了温就超时中止", run.errors and "还没到" in run.errors[0],
          run.errors)

    # 空跑不该真的等 5 小时
    w.params["seconds"] = 18000.0
    run = SQ.SequenceRunner(prog, dry_run=True, time_scale=0.0,
                            temp_source=lambda: (25.0, 0.0))
    t_start = time.time()
    run.start(); run.join(20)
    check("空跑跳过温度判据", time.time() - t_start < 3.0
          and run.finished_reason == "正常结束", run.finished_reason)

    # 前伸块的停留也能挂判据（这里只查接线：判据 done 之后停留就结束）
    r = SQ.Step.make(9, SQ.KIND_REACH)
    r.params["temp_gate"] = TC.GateSpec(enabled=True, target_c=100.0,
                                        tol=5.0).to_dict()
    check("前伸块的摘要也写了停留的温度耦合",
          any("耦合" in x for x in SQ.Program([r]).summary(r)),
          SQ.Program([r]).summary(r))
    gate = TC.TempGate(SQ.gate_spec(r), hold_s=0.3)
    clk = time.monotonic()
    while time.monotonic() - clk < 1.2 and not gate.done:
        gate.update(100.0, age=0.0)
        time.sleep(0.05)
    check("判据自己能在到温后结束停留", gate.done, gate.status())


# ------------------------------------------------------------------ 4

def test_gui():
    head("4) 面板接线")
    # 参数对话框和 ReachConfig 分叉过一次就够了：这里逐字段查
    cfg_fields = {f.name for f in fields(ReachConfig)}
    bad = [k for _, items in SQ.REACH_EDIT_FIELDS for k, *_ in items
           if k not in cfg_fields]
    check("前伸参数编辑的字段全都是 ReachConfig 的字段", not bad, bad)
    keys = {k for _, items in SQ.REACH_EDIT_FIELDS for k, *_ in items}
    check("整数字段都在编辑列表里", SQ.REACH_INT_FIELDS <= keys,
          SQ.REACH_INT_FIELDS - keys)

    try:
        import sequencer_gui as GUI
        app = GUI.SequencerApp(program=SQ.Program())
    except Exception as exc:                            # noqa: BLE001
        print(f"起不了 Tk，跳过面板测试：{exc}")
        return
    app.withdraw()
    app.update()

    a = app._add_at(SQ.KIND_POSE, 60, 40)
    b = app._add_at(SQ.KIND_REACH, 60, 200)
    c = app._add_at(SQ.KIND_LOOP, 60, 400)
    c.params["target_id"] = b.id
    app._redraw()
    app.update()
    check("三个块都在", len(app.program.steps) == 3)
    check("画布上画出了块", len(app.canvas.find_withtag(f"b{a.id}")) > 3)
    n_edges = len(app.canvas.find_withtag("edge"))
    # 2 条顺序箭头 + 1 条循环箭头 + 循环箭头旁边那个 ×N 标签
    check("箭头数量对得上（顺序 2 条 + 循环 1 条 + 标签）", n_edges == 4, n_edges)

    check("点中块能选中", app._hit(70, 50) is a, app._hit(70, 50))
    check("点空白处选不中", app._hit(900, 700) is None)

    # 默认行为：拖到哪儿就是第几步
    app._on_canvas_press(ev(70, 50))
    app._on_canvas_drag(ev(210, 300))                   # 拖到 b 和 c 中间
    app._on_canvas_release(ev(210, 300))
    app.update()
    check("拖动改了块的位置", (a.x, a.y) != (60, 40), (a.x, a.y))
    check("拖到两块中间，执行顺序跟着变成中间那一步",
          app.program.steps[1] is a, [s.kind for s in app.program.steps])

    app.auto_order.set(False)
    order_before = [s.id for s in app.program.steps]
    app._on_canvas_press(ev(a.x + 5, a.y + 5))
    app._on_canvas_drag(ev(a.x + 5, 640))               # 拖到最下面
    app._on_canvas_release(ev(a.x + 5, 640))
    app.update()
    check("关掉「按落点排顺序」之后拖动只挪位置、不改顺序",
          [s.id for s in app.program.steps] == order_before,
          [s.kind for s in app.program.steps])
    app.auto_order.set(True)
    app.program.reorder_by_position()                   # 顺序和位置重新对齐

    # 顶栏：运行区常显，别的菜单浮在上面而不是把它顶掉
    check("运行按钮在顶栏里（pack 布局）",
          app.run_btn.winfo_manager() == "pack", app.run_btn.winfo_manager())
    for name in ("文件", "机械臂", "视图"):
        app._toggle_menu(name)
        app.update()
        check(f"「{name}」菜单浮出来了（place，不参与布局）",
              app._open_menu == name
              and app._menus[name].winfo_manager() == "place",
              f"{app._open_menu} / {app._menus[name].winfo_manager()}")
        check(f"开着「{name}」的时候运行按钮还在",
              app.run_btn.winfo_manager() == "pack")
        app._toggle_menu(name)
        app.update()
        check(f"再点一次「{name}」收起来", app._open_menu is None, app._open_menu)
    app._toggle_menu("文件")
    app._on_canvas_press(ev(900, 700))                  # 点画布空白处
    app.update()
    check("点画布会把菜单收起来", app._open_menu is None)

    # 左栏的机械臂当前参数
    app._update_live({"b": -1.52, "s": -0.61, "e": 2.61, "t": 1.15,
                      "x": 300.0, "y": -8.0, "z": 210.0,
                      "tS": 60, "tE": 130, "tT": 70, "v": 1190})
    app.update()
    check("左栏显示了底座角度", "-87" in app.live["base"].cget("text"),
          app.live["base"].cget("text"))
    check("左栏算了姿态 Σ", app.live["sigma"].cget("text").endswith("°"),
          app.live["sigma"].cget("text"))
    check("负载峰值只看肩肘腕", app.live["load"].cget("text").startswith("130"),
          app.live["load"].cget("text"))
    check("角度是加粗字体", "bold" in str(app.live["base"].cget("font")),
          str(app.live["base"].cget("font")))
    app._live_offline()
    check("断开后左栏清空", app.live["base"].cget("text") == "--")

    # 温度面板：数码管 / 播放器 / 曲线 / 判据带
    import thermocouple as TC
    check("菜单里有热电偶那一组", "热电偶" in app._menus, list(app._menus))
    check("右边有温度面板（在上下分栏里）",
          app.temp_dock.winfo_manager() == "panedwindow",
          app.temp_dock.winfo_manager())
    check("右边上半是摄像头预览",
          app.cam_pane.winfo_manager() == "panedwindow")
    app._draw_led()
    check("没连的时候数码管画的是空读数",
          len(app.led.find_all()) > 20, len(app.led.find_all()))
    app.thermo = TC.sim_thermocouple(profile=lambda t: 100.0 + 50.0 * t)
    time.sleep(0.6)
    app._draw_led()
    app.update()
    check("连上之后数码管有内容", len(app.led.find_all()) > 20)
    check("温度源能读到数", app._temp_source()[0] is not None, app._temp_source())

    app.recorder.interval_s = 0.05
    app.recorder.start()
    for _ in range(12):
        app.recorder.tick(app._temp_source()[0])
        time.sleep(0.06)
    app._update_rec_ui()
    app._draw_chart()
    app.update()
    check("记录中标签写了点数", "记录中" in app.rec_lbl.cget("text"),
          app.rec_lbl.cget("text"))
    check("曲线画出来了", len(app.chart.find_all()) > 10,
          len(app.chart.find_all()))
    app.temp_record_pause()
    check("暂停后标签变了", "暂停" in app.rec_lbl.cget("text"),
          app.rec_lbl.cget("text"))
    app.temp_record_stop()
    check("终止之后数据还在（等着导出）", app.recorder.count > 3,
          app.recorder.count)
    with tempfile.TemporaryDirectory() as d:
        n = app.recorder.export(f"{d}/t.xlsx")
        check("面板上的记录能导出", n == app.recorder.count, n)
    app.gate_view = {"state": "计时中", "target": 900.0, "lo": 890.0, "hi": 910.0,
                     "held_s": 5.0, "hold_s": 60.0, "temp": 900.0, "rate": 0.0,
                     "status": ""}
    app._draw_chart()
    app.update()
    check("判据带能画上去（曲线会自动把带包进量程）",
          len(app.chart.find_all()) > 10)
    app.gate_view = None

    # 开跑前的温度链路自检 + 跑到判据那一步自动开始记录
    gw = app.program.add(SQ.KIND_WAIT, 60, 700)
    gw.params["temp_gate"] = TC.GateSpec(enabled=True, target_c=100.0,
                                         tol=5.0).to_dict()
    app.recorder.clear()
    check("有温度判据、热电偶开着就放行",
          not app._temp_ready_problems(), app._temp_ready_problems())
    app.tc_record_s.set(0.0)
    check("记录间隔没设好 -> 无法开始",
          any("记录间隔" in p for p in app._temp_ready_problems()),
          app._temp_ready_problems())
    app.tc_record_s.set(1.0)
    app.auto_record.set(False)
    check("关掉自动记录又没在记 -> 无法开始",
          any("还没开始" in p for p in app._temp_ready_problems()),
          app._temp_ready_problems())
    app.auto_record.set(True)
    check("打开自动记录就放行", not app._temp_ready_problems())
    app._auto_start_record()
    check("跑到温度判据那一步会自动开始记录",
          app.recorder.state == TC.TempRecorder.ST_REC, app.recorder.state)
    app.temp_record_pause()
    app._auto_start_record()
    check("暂停中的自动继续（不清数据）",
          app.recorder.state == TC.TempRecorder.ST_REC, app.recorder.state)
    app.recorder.stop()
    app.recorder.clear()
    app.program.remove(gw.id)
    app.thermo.close()
    check("热电偶断开后自检又会拦下来",
          any("没有连接" in p for p in TC.readiness_problems(
              app.thermo, app.recorder, [1])))

    # 温度判据编辑器：勾上才展开，参数能原样取回来
    gf = GUI._TempGateFrame(app, app, TC.GateSpec(
        enabled=True, target_c=900.0, tol=10.0, tol_mode="abs",
        allow_overshoot=True, on_drop="pause", timeout_s=7200.0))
    app.update()
    got = TC.GateSpec.from_dict(gf.get())
    check("判据编辑器存得回原值",
          (got.target_c, got.tol, got.on_drop, got.timeout_s)
          == (900.0, 10.0, "pause", 7200.0), gf.get())
    check("编辑器算出了判据带", "890" in gf.band_lbl.cget("text"),
          gf.band_lbl.cget("text"))
    gf.enabled.set(False)
    gf._toggle()
    app.update()
    check("不勾耦合温度就把参数收起来", not gf.box.winfo_ismapped()
          or gf.box.winfo_manager() == "")
    gf.destroy()

    app.tidy()
    ys = [s.y for s in app.program.steps]
    check("一键整理：按执行顺序从上往下码好", ys == sorted(ys), ys)
    check("一键整理：左对齐", len({s.x for s in app.program.steps}) == 1)

    # 空跑一遍，看高亮状态有没有走到位
    app.program.steps[:] = [s for s in app.program.steps if s.kind != SQ.KIND_LOOP]
    w = app.program.add(SQ.KIND_WAIT, 60, 600)
    w.params["seconds"] = 0.2
    app.run_program(dry=True)
    t0 = time.time()
    while time.time() - t0 < 30:
        app.update()
        time.sleep(0.03)
        if app.runner is not None and not app.runner.is_running():
            break
    app.update()
    time.sleep(0.2)
    app.update()
    states = {s.id: app.step_state.get(s.id) for s in app.program.steps}
    check("空跑之后每个块都标成已完成",
          all(v == SQ.ST_DONE for v in states.values()), states)
    check("状态栏写了结果", "结束" in app.status_lbl.cget("text"),
          app.status_lbl.cget("text"))

    app.destroy()


def main():
    test_model()
    test_engine()
    test_sim()
    test_temp_coupling()
    test_gui()
    print()
    if fails:
        print(f"{len(fails)} 项失败: " + "; ".join(fails))
        return 1
    print("指令序列测试全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
