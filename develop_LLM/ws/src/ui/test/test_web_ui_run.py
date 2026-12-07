"""화면 개선 (2026-11-30): 실행 정보(--run) 해석 · 글로 주문 해석. ROS 노드 없이 함수만."""
import json

import pytest

pytest.importorskip("fastapi")
from ui.web_ui import build_text_order, parse_text_order, run_info  # noqa: E402


def test_parse_text_order_pairs():
    assert parse_text_order("빼빼로 2, 오레오 1개") == [{"name": "빼빼로", "count": 2}, {"name": "오레오", "count": 1}]
    assert parse_text_order("젤리 2 빼빼로 2") == [{"name": "젤리", "count": 2}, {"name": "빼빼로", "count": 2}]
    assert parse_text_order("빼빼로2·오레오 1") == [{"name": "빼빼로", "count": 2}, {"name": "오레오", "count": 1}]
    assert parse_text_order("젤리랑 2") == [{"name": "젤리", "count": 2}]          # 조사 떼기


def test_parse_text_order_empty_means_all():
    assert parse_text_order("") == [] and parse_text_order("전부 담아 줘") == []
    assert parse_text_order("빼빼로 0") == []


def test_build_text_order_same_shape_as_voice():
    o = build_text_order("빼빼로 2", "group")
    assert o["order_status"] == "ok" and o["mode"] == "group" and o["items"] == [{"name": "빼빼로", "count": 2}]
    assert set(o) >= {"raw_text", "exclude", "valuables", "conditions", "question", "order_id"}


def test_run_info_from_bringup_json():
    r = run_info(json.dumps({"mode": "real", "switches": {"robot": "real", "voice": "on"}, "arm": True,
                             "warnings": ["w"], "host": "192.168.1.100"}))
    assert r["mode"] == "real" and r["moves_real_robot"] and not r["text_order"] and r["warnings"] == ["w"]
    dry = run_info(json.dumps({"mode": "real", "switches": {"robot": "real"}, "arm": False}))
    assert not dry["moves_real_robot"] and not dry["text_order"]


def test_run_info_guesses_from_robot_without_bringup():
    assert run_info("", "none")["mode"] == "mock" and run_info("", "none")["text_order"]
    sim = run_info("", "virtual")
    assert sim["mode"] == "sim" and sim["moves"] and not sim["moves_real_robot"]
    assert run_info("not json", "none")["warnings"]


def test_run_info_carries_grasp_guard():
    """2026-11-30: 내려가기 전 손목 카메라 확인 · 그리퍼 모드를 화면에 보여 줌."""
    r = run_info(json.dumps({"mode": "real", "switches": {"robot": "real"}, "arm": True,
                             "vision": True, "gripper": "modbus"}))
    assert r["vision"] is True and r["gripper"] == "modbus"
    assert run_info("", "none")["vision"] is False
