"""robot.yaml 상자가 DB 상자 B001 · B002 · B003 을 모두 갖는지 (2026-11-29 통합: 1 : B001, 2 : B002, 3 : B003)."""
import os
from types import SimpleNamespace as N

from robot_control.config import load_config
from robot_control.pack_plan import box_size_mismatch, match_box_id

CFG = load_config(os.path.join(os.path.dirname(__file__), '..', 'config', 'robot.yaml'))
DB_BOXES = {'B001': (211, 180, 90), 'B002': (260, 170, 150), 'B003': (340, 245, 100)}   # db/seed/Box.json


def _plan(box_id, inner):
    return N(box_id=box_id, box_inner_mm=N(x=inner[0], y=inner[1], z=inner[2]))


def test_every_db_box_is_configured():
    for box_id, inner in DB_BOXES.items():
        assert match_box_id(_plan(box_id, inner), CFG) == box_id
        assert box_size_mismatch(_plan(box_id, inner), CFG) == ''


def test_unknown_box_is_refused():
    assert '상자 불일치' in box_size_mismatch(_plan('B009', (100, 100, 100)), CFG)
