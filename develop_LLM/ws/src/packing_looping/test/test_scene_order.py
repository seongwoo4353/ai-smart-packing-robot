"""보이는 물건 주문 · 말하기 (docs/2026-12-02-보이는물건주문-음성-설계.md)."""
from packing_looping.adapters import TrackerPerception
from packing_looping.scene_order import SceneOrderConfig, count_visible, describe, inventory, spoken_name
from packing_looping.speech import SpeechQueue, alert_to_speech, shorten
from packing_looping.world.track import Detection, TrackState

PICKUP = (400.0, 720.0, -330.0, 0.0)
KNOWN = {"OREO_original", "다이제"}


def det(x, y, product):
    return Detection(x, y, 0.0, 1.0, product, 0.9, (60.0, 50.0, 40.0))


def perc_with(frames, t0=0.0):
    p = TrackerPerception(PICKUP)
    for k, ds in enumerate(frames):
        p.feed(t0 + k * 0.1, ds)
    return p


def test_counts_confirmed_tracks_by_product():
    p = perc_with([[det(500, -100, "OREO_original"), det(600, -200, "OREO_original"), det(450, -50, "다이제")]] * 6)
    got, unknown = count_visible(p.tk.tracks.values(), PICKUP, 0.0, KNOWN)
    assert got == {"OREO_original": 2, "다이제": 1} and unknown == {}
    assert describe(got) == "오레오 2개, 다이제 1개" and inventory(got) == {"오레오": 2, "다이제": 1}


def test_skips_unknown_in_box_and_stale_tracks():
    p = perc_with([[det(500, -100, "OREO_original"), det(600, -200, "chocopick")]] * 6)
    oreo = next(t for t in p.tk.tracks.values() if t.product == "OREO_original")
    got, unknown = count_visible(p.tk.tracks.values(), PICKUP, 0.0, KNOWN)
    assert got == {"OREO_original": 1} and unknown == {"chocopick": 1}
    assert count_visible(p.tk.tracks.values(), PICKUP, 10.0, KNOWN)[0] == {}           # 세기 시작 뒤 검출 없음
    p.tk.mark(oreo.id, TrackState.IN_BOX)
    assert count_visible(p.tk.tracks.values(), PICKUP, 0.0, KNOWN)[0] == {}             # 상자 안은 안 셈


def test_low_confidence_not_counted():
    p = perc_with([[det(500, -100, "OREO_original")]] * 1)                             # 한 번 봄 → 확률 낮음
    assert count_visible(p.tk.tracks.values(), PICKUP, 0.0, KNOWN, SceneOrderConfig(p_min=0.99))[0] == {}


def test_spoken_names():
    assert spoken_name("OREO_original") == "오레오" and spoken_name("pepero_almond") == "빼빼로"
    assert spoken_name("다이제") == "다이제"


def test_alert_to_speech():
    assert alert_to_speech({"code": "BOX_SELECTED", "text": "B002 상자를 사용합니다. 작업 위치에 놓아 주세요."}) \
        == "B002 상자를 사용합니다. 작업 위치에 놓아 주세요."
    assert alert_to_speech({"code": "ORDER_DONE", "text": "주문 완료: 남은 물건 없음"}) == "포장을 마쳤습니다."
    assert "일부" in alert_to_speech({"code": "ORDER_DONE", "text": "주문 완료: 부분 완료 — 위치 확인 불가"})
    assert alert_to_speech({"code": "ITEMS_LEFT", "text": "x"}) is None
    assert shorten("계획 실패(상자에 다 안 들어감) — 물건 · 상자를 확인") == "계획 실패(상자에 다 안 들어감)"
    assert shorten("계획 실패(작업대에서 못 찾음: 초코비 1개 (보이는 것: 다이제 1)) — 정리") == "계획 실패"


def test_speech_queue_dedups_and_bounds():
    t = [0.0]
    q = SpeechQueue(lambda: t[0], dedup_s=3.0, max_len=2)
    assert q.put("a") and not q.put("a") and q.put("b") and q.put("c")
    assert q.get() == "b" and q.get() == "c" and q.get() is None                       # 옛것부터 버림
    t[0] = 5.0
    assert q.put("a")


def test_extra_items_only_more_than_needed():
    from packing_looping.scene_order import extra_items
    assert extra_items({"OREO_original": 1, "jelly_red": 1}, {"OREO_original": 1}) == {"jelly_red": 1}
    assert extra_items({"다이제": 3}, {"다이제": 1}) == {"다이제": 2}
    assert extra_items({"다이제": 1}, {"다이제": 2}) == {}                        # 들고 있음 · 상자 안 → 적게 보일 뿐
