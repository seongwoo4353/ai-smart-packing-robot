"""안내 방송 문장 고르기 · 소리 캐시 · 노드 (소리는 내지 않음)."""
import os
import random
import threading
import time
from types import SimpleNamespace as N

import pytest

from ui.announce import ABORTED, CANCELED, FAIL_SPEECH, SUCCEEDED, Announcer, eul_reul
from ui.speech import Engine, Speaker, cache_path


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def _plan(n=2, replan=False, order_id="O1"):
    items = [N(sequence=i + 1, instance_id=f"I{i + 1}", product_id=pid) for i, pid in enumerate(["P002", "P001", "P004"][:n])]
    return N(order_id=order_id, box_id="B001", is_replan=replan, items=items)


def test_plan_then_box_then_confirm():
    c = Clock()
    a = Announcer(confirm_required=True, clock=c)
    assert a.on_plan(_plan()) == ["적재 계획이 나왔습니다. 1호 상자에 물건 2개를 담습니다."]
    assert a.on_plan(_plan()) == []                                   # latched 재수신은 말하지 않음
    box = {"code": "BOX_SELECTED", "text": "1호 상자를 사용합니다. 빨간 테이프 자리에 놓아 주세요."}
    assert a.on_alert(box) == [box["text"], "화면에서 계획을 확인하고 네 또는 아니오를 눌러 주세요."]   # 놓고 나서 누르게
    c.t = 5.0
    assert a.tick() == []                                             # 이미 말함
    # 상자 안내가 없으면 1 초 뒤 확인 요청, 바로 다음 주문도 반복 막기에 걸리지 않음
    assert a.on_plan(_plan(order_id="O2")) and a.tick() == []
    c.t = 6.1
    assert a.tick() == ["화면에서 계획을 확인하고 네 또는 아니오를 눌러 주세요."]
    assert Announcer(confirm_required=False, clock=c).on_plan(_plan()) and a.tick() == []
    assert a.on_plan(_plan(1, replan=True)) == ["남은 물건 1개를 다시 계획했습니다."]


def test_progress_names_items_and_start_warning():
    a = Announcer()
    a.on_plan(_plan(3))
    fb = lambda iid, k: N(current_instance_id=iid, completed_items=k, total_items=3)  # noqa: E731
    assert a.on_feedback(fb("I1", 0)) == ["로봇 작업을 시작합니다. 로봇 주변에서 떨어져 주세요.", "3개 중 1번째, 오레오를 담습니다."]
    assert a.on_feedback(fb("I1", 0)) == []                           # 같은 단계 반복 피드백
    assert a.on_feedback(fb("I3", 2)) == ["3개 중 3번째, 몽쉘을 담습니다."]
    assert Announcer(progress=False).on_feedback(fb("I1", 0)) == []


def test_status_once_per_goal():
    a = Announcer()
    assert a.on_status([(b"g1", 2)]) == []                            # 실행 중
    assert a.on_status([(b"g1", SUCCEEDED)]) == ["물건 하나 작업 끝났습니다."]   # 계획 · 진행을 못 받았을 때
    assert a.on_status([(b"g1", SUCCEEDED)]) == []
    assert a.on_status([(b"g2", ABORTED)]) == ["로봇 작업이 실패했습니다. 다시 계획합니다."]
    assert a.on_status([(b"g3", CANCELED)]) == ["로봇 작업을 멈췄습니다."]


def test_per_item_goals_say_item_done_and_order_done_once():
    """2026-11-29 개선 2: 물건마다 goal (total_items=1) → 시작 안내 한 번, 계획 기준 n/전체, 물건마다 "… 작업 끝났습니다"."""
    from ui.announce import ORDER_DONE_SPEECH, START_SPEECH
    a = Announcer(confirm_required=False)
    a.on_plan(_plan(3))
    fb = lambda iid: N(current_instance_id=iid, completed_items=0, total_items=1)  # noqa: E731
    said = []
    for k, (iid, gid) in enumerate([("I1", b"g1"), ("I2", b"g2"), ("I3", b"g3")]):
        said += a.on_feedback(fb(iid), gid)
        said += a.on_feedback(fb(iid), gid)                           # 같은 단계 반복 피드백
        said += a.on_status([(gid, 2)]) + a.on_status([(gid, SUCCEEDED)])
    assert said == [START_SPEECH, "3개 중 1번째, 오레오를 담습니다.", "오레오 작업 끝났습니다.",
                    "3개 중 2번째, 빼빼로를 담습니다.", "빼빼로 작업 끝났습니다.",
                    "3개 중 3번째, 몽쉘을 담습니다.", "몽쉘 작업 끝났습니다."]
    assert "상자 포장을 마쳤습니다. 수고하셨습니다." not in said
    assert a.on_alert({"code": "ORDER_DONE", "kind": "order_done", "text": "주문 작업을 모두 마쳤습니다"}) == [ORDER_DONE_SPEECH]
    # 다음 주문: 시작 안내 다시 한 번, 번호도 1 부터
    a.on_plan(_plan(1, order_id="O2"))
    assert a.on_feedback(fb("I1"), b"g4") == [START_SPEECH, "오레오를 담습니다."]


def test_replan_keeps_order_count_and_skips_non_item_goal():
    a = Announcer(confirm_required=False)
    a.on_plan(_plan(3))
    fb = lambda iid: N(current_instance_id=iid, completed_items=0, total_items=1)  # noqa: E731
    a.on_feedback(N(current_instance_id="box_B001", completed_items=0, total_items=1), b"box")   # 상자 운반 goal
    assert a.on_status([(b"box", SUCCEEDED)]) == []                   # 물건이 아니라 말하지 않음
    a.on_feedback(fb("I1"), b"g1")
    a.on_status([(b"g1", SUCCEEDED)])
    a.on_feedback(fb("I2"), b"g2")
    assert a.on_status([(b"g2", ABORTED)]) == ["로봇 작업이 실패했습니다. 다시 계획합니다."]
    replan = N(order_id="O1", box_id="B001", is_replan=True,
               items=[N(sequence=1, instance_id="I2", product_id="P001"), N(sequence=2, instance_id="I3", product_id="P004")])
    assert a.on_plan(replan) == ["남은 물건 2개를 다시 계획했습니다."]
    assert a.on_feedback(fb("I2"), b"g3") == ["3개 중 2번째, 빼빼로를 담습니다."]   # 시작 안내 반복 없음


def test_alerts_and_repeat_guard():
    c = Clock()
    a = Announcer(repeat_s=4.0, clock=c)
    box = {"kind": "box_selected", "code": "BOX_SELECTED", "text": "1호 상자를 사용합니다. 빨간 테이프 자리에 놓아 주세요."}
    assert a.on_alert(box) == [box["text"]]
    c.t = 2.0
    assert a.on_alert(box) == []                                      # 4 초 안에 같은 문장
    c.t = 10.0
    assert a.on_alert(box) == [box["text"]]
    assert a.on_alert({"code": "USER_CANCELLED", "text": "작업 취소 (...)"}) == ["작업을 취소했습니다."]
    assert a.on_alert({"code": "IK_FAILED", "text": "긴 오류 문장"}) == [FAIL_SPEECH]
    assert a.on_alert({"kind": "manual", "code": "stop_OK", "text": "로봇을 멈췄습니다"}) == ["로봇을 멈췄습니다"]


def test_josa():
    assert [eul_reul(w) for w in ("빼빼로", "몽쉘", "아이스팩", "물건", "abc")] == ["빼빼로를", "몽쉘을", "아이스팩을", "물건을", "abc를"]


class FakeEngine(Engine):
    name, ext = "fake", "mp3"

    def __init__(self):
        self.calls = 0

    def synthesize(self, text, path):
        self.calls += 1
        open(path, "wb").write(text.encode())


def test_speaker_caches_and_survives_failure(tmp_path):
    eng = FakeEngine()
    sp = Speaker(eng, str(tmp_path), log=lambda m: None, play=False)
    p1 = sp.audio_file("안녕하세요")
    assert sp.audio_file("안녕하세요") == p1 and eng.calls == 1 and os.path.isfile(p1)
    assert cache_path(str(tmp_path), eng, "다른 문장") != p1

    class Broken(FakeEngine):
        def synthesize(self, text, path):
            raise OSError("인터넷 없음")
    logs = []
    Speaker(Broken(), str(tmp_path), log=logs.append, play=False).speak("x")
    assert any("실패" in m for m in logs)


def test_node_speaks_alert_and_publishes(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.executors import MultiThreadedExecutor
    from std_msgs.msg import String
    from ui.announcer_node import AnnouncerNode

    os.environ["ROS_DOMAIN_ID"] = str(random.randint(150, 230))
    rclpy.init()
    try:
        spoken = []
        node = AnnouncerNode(speaker=N(name="fake", speak=spoken.append))
        other = rclpy.create_node("announce_test")
        heard = []
        other.create_subscription(String, "/announce", lambda m: heard.append(m.data), 10)
        pub = other.create_publisher(String, "/alert", 10)
        ex = MultiThreadedExecutor(num_threads=3)
        ex.add_node(node)
        ex.add_node(other)
        threading.Thread(target=ex.spin, daemon=True).start()
        end = time.monotonic() + 5
        while not spoken and time.monotonic() < end:
            pub.publish(String(data='{"kind":"plan_failed","code":"USER_CANCELLED","text":"x"}'))
            time.sleep(0.2)
        time.sleep(0.3)
        assert spoken[0] == "작업을 취소했습니다." and heard and heard[0] == "작업을 취소했습니다."
        ex.shutdown()
    finally:
        rclpy.try_shutdown()


def test_say_done_false_speaks_only_cv_result_and_recounts():
    """2026-11-30: 제어 성공은 말하지 않고 CV 판단만 말한다. 다시 담으면 진행 개수를 되돌린다."""
    a = Announcer(say_done=False)
    a.on_plan(_plan(2))
    fb = lambda iid: N(current_instance_id=iid, completed_items=0, total_items=1)  # noqa: E731
    assert a.on_feedback(fb("I1"), b"g1")[-1] == "2개 중 1번째, 오레오를 담습니다."
    assert a.on_status([(b"g1", SUCCEEDED)]) == []
    reload = {"kind": "manual", "code": "ITEM_RELOAD", "text": "적재를 다시 진행합니다."}
    assert a.on_alert(reload) == [reload["text"]]
    assert a.on_feedback(fb("I1"), b"g2")[-1] == "2개 중 1번째, 오레오를 담습니다."      # 3번째가 아니라 1번째
    assert a.on_status([(b"g2", SUCCEEDED)]) == []
    ok = {"kind": "manual", "code": "ITEM_LOADED", "text": "오레오가 잘 적재 되었습니다."}
    assert a.on_alert(ok) == [ok["text"]]
    seen = {"kind": "manual", "code": "PERCEPTION_RETRY", "text": "물건이 인식이 안 되었습니다. 10초 뒤 다시 인식합니다."}
    assert a.on_alert(seen) == [seen["text"]]
