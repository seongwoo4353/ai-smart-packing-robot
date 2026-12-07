"""감시를 상자 좌표로 (BOX_SUSPECT, 계획 Task 8)."""
import math

from packing_looping.box_locate.frame import BoxPose, to_base
from packing_looping.contracts import Mode, PlanStep, Scene, Stage, Track
from packing_looping.judge import JudgeConfig, JudgeCtx, assess

CFG = JudgeConfig()
POSE = BoxPose(333.6, 74.2, 0.0)
A = PlanStep("a#1", "ta", "pick_place", (*to_base(POSE, 60.0, 40.0), 0.0), in_box=(60.0, 40.0, 0.0))
B = PlanStep("b#1", "tb", "pick_place", (*to_base(POSE, 200.0, 150.0), 0.0), in_box=(200.0, 150.0, 0.0))


def scene(*tracks):
    return Scene(1.0, tuple(Track(tid, "x", (x, y, 40.0), conf=1.0) for tid, x, y in tracks))


def ctx(pose=POSE, placed=(A, B)):
    return JudgeCtx(stage=Stage.EXECUTE, placed=placed, box_pose=pose)


def at(pose, step):
    return to_base(pose, *step.in_box[:2])


def test_rigid_move_two_items():
    moved = BoxPose(POSE.x - 20.0, POSE.y - 5.0, math.radians(-1.5))
    v = assess(scene(("ta", *at(moved, A)), ("tb", *at(moved, B))), 1.0, ctx(), CFG)
    assert v.code == "BOX_SUSPECT" and v.mode == Mode.REPLAN and "통째" in v.reason


def test_one_item_moved_in_box():
    ax, ay = at(POSE, A)
    v = assess(scene(("ta", ax + 30.0, ay), ("tb", *at(POSE, B))), 1.0, ctx(), CFG)
    assert v.code == "BOX_SUSPECT" and "상자 안 물건 이동" in v.reason and "a#1" in v.reason


def test_single_visible():
    ax, ay = at(POSE, A)
    v = assess(scene(("ta", ax + 30.0, ay)), 1.0, ctx(), CFG)
    assert v.code == "BOX_SUSPECT" and "상자 확인 필요" in v.reason


def test_under_threshold_continue():
    ax, ay = at(POSE, A)
    v = assess(scene(("ta", ax + 5.0, ay), ("tb", *at(POSE, B))), 1.0, ctx(), CFG)
    assert v.mode == Mode.CONTINUE


def test_box_frame_reference_used():
    moved = BoxPose(POSE.x - 20.0, POSE.y - 5.0, math.radians(-1.5))
    v = assess(scene(("ta", *at(moved, A)), ("tb", *at(moved, B))), 1.0, ctx(pose=moved), CFG)
    assert v.mode == Mode.CONTINUE                                # 이미 따라간 자세 기준이면 '그대로'


def test_no_box_pose_falls_back_to_target():
    old = PlanStep("a#1", "ta", "pick_place", (500.0, 0.0, 0.0))
    v = assess(scene(("ta", 530.0, 0.0)), 1.0, JudgeCtx(stage=Stage.EXECUTE, placed=(old,)), CFG)
    assert v.mode == Mode.REPLAN and v.code == "BOX_SUSPECT"


def test_monitor_takes_box_pose_from_box_result():
    from packing_looping.bus import InProcBus
    from packing_looping.contracts import Ev, Event
    from packing_looping.judge import Judge
    from packing_looping.monitor import Monitor
    bus = InProcBus()
    m = Monitor(bus, None, Judge(), lambda: 0.0)
    box = {"decision": "follow", "applied": True, "from_pose": [333.6, 74.2, 0.0], "to_pose": [320.0, 66.0, -1.8]}
    bus.publish(Ev.BOX_RESULT, Event(Ev.BOX_RESULT, 0.0, "o1", 1, {"status": "ok", "box": box}))
    bp = m.ctx.box_pose
    assert (bp.x, bp.y) == (320.0, 66.0) and abs(math.degrees(bp.yaw) + 1.8) < 1e-9
    bus.publish(Ev.BOX_RESULT, Event(Ev.BOX_RESULT, 0.0, "o1", 1, {"status": "box", "box": {**box, "applied": False,
                                                                                           "decision": "same"}}))
    assert m.ctx.box_pose.x == 333.6
