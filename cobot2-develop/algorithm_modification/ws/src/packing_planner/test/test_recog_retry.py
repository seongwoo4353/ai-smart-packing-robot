"""물건이 인식 안 될 때 알림 문장 · 다시 인식할 실패 고르기 (recog_retry.py, 2026-11-30). ROS 없이."""
import pytest

from packing_planner.recog_retry import edge_items, retry_text, retryable

EDGE = ("PerceptionError: 40장 안에 '모든 물건이 화면 안 · 5장 연속 같음' 장면 없음 | 마지막 장면: "
        "OREO_original 0.94(가장자리: 오른쪽), jelly_red 0.84 | 다 보인 장면 0/40장, 최장 연속 0장")   # 11-30 14:55 실물


@pytest.mark.parametrize("code, message, want", [
    ("PERCEPTION_FAILED", EDGE, True),
    ("PERCEPTION_FAILED", "0개 인식 (작업대에 물건이 없거나 모두 제외됨)", True),
    ("PERCEPTION_FAILED", "PerceptionError: 카메라 영상 없음 (5.0초)", True),
    ("ORDER_MISMATCH", "P001: 주문 1개, 인식 0개", True),
    ("PERCEPTION_FAILED", "PerceptionError: 두산 서비스 없음 (dsr_msgs2 · 로봇 bringup 확인)", False),
    ("PERCEPTION_FAILED", "PerceptionError: 관찰 자세 [1, 2, 3] 안전 검사: x 1.0 가 범위 밖", False),
    ("UNREACHABLE", "집을 수 없는 자리", False),
    ("TIMEOUT", "/perception/objects 타임아웃 (60s)", False),
])
def test_retry_only_when_item_not_seen(code, message, want):
    assert retryable(code, message) is want


def test_text_tells_which_item_is_cut():
    assert edge_items(EDGE) == [("오레오", "오른쪽")]
    assert retry_text(EDGE, 10) == ("물건이 인식이 안 되었습니다. 오레오 일부가 카메라 화면 오른쪽 밖에 있습니다. "
                                    "10초 뒤 다시 인식합니다.")
    assert edge_items("peppero_almond 0.71(가장자리: 왼쪽·위)") == [("빼빼로", "왼쪽·위")]
    assert retry_text("P001: 주문 1개, 인식 0개", 10) == "물건이 인식이 안 되었습니다. 10초 뒤 다시 인식합니다."
    assert "카메라 영상이 들어오지 않습니다" in retry_text("PerceptionError: 카메라 영상 없음 (5.0초)", 10)
