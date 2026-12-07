"""run_log.py 시험: 날짜별 파일에 한 줄씩, 폴더가 없으면 대체 폴더, 끄기."""
import datetime as dt

from robot_control.pick_test import PlannedPick, run_summary
from robot_control.run_log import append_run, format_params, run_log_dir

WHEN = dt.datetime(2026, 11, 27, 14, 10, 32)


def cfg_with(folder, enabled=True):
    return {'run_log': {'enabled': enabled, 'dir': str(folder)}}


def test_appends_one_line_per_run(tmp_path):
    cfg = cfg_with(tmp_path / 'run_log')
    append_run(cfg, 'pick_test', {'target': 'box', 'dry_run': False}, '성공 3/3', 110.24, WHEN)
    path = append_run(cfg, 'pack_server', {'items': 3}, '실패 1/3\n(줄바꿈)', 5.0, WHEN)
    assert path == tmp_path / 'run_log' / '2026-11-27.log'
    lines = path.read_text(encoding='utf-8').splitlines()
    assert lines == [
        '2026-11-27 14:10:32 | pick_test | target=box dry_run=false | 성공 3/3 | 110.2 s',
        '2026-11-27 14:10:32 | pack_server | items=3 | 실패 1/3 (줄바꿈) | 5.0 s']


def test_falls_back_when_parent_missing(tmp_path):
    cfg = cfg_with(tmp_path / 'no_such_parent' / 'run_log')
    assert str(run_log_dir(cfg)).endswith('.ros/robot_control_runs')


def test_disabled_writes_nothing(tmp_path):
    cfg = cfg_with(tmp_path / 'x', enabled=False)
    assert append_run(cfg, 'pick_test', {}, '', 0.0, WHEN) is None
    assert not (tmp_path / 'x').exists()


def test_write_error_only_warns(tmp_path):
    folder = tmp_path / 'run_log'
    (folder / '2026-11-27.log').mkdir(parents=True)      # 파일 자리에 폴더가 있어 쓰기 실패
    warnings = []
    assert append_run(cfg_with(folder), 'pick_test', {}, 'r', 0.0, WHEN,
                      warn=warnings.append) is None
    assert len(warnings) == 1 and '실행에는 영향 없음' in warnings[0]


def test_format_params():
    assert format_params({'vision': '', 'item': 'all', 'dry_run': True}) == \
        "vision='' item=all dry_run=true"


def test_run_summary_text():
    picks = [PlannedPick(n, None, []) for n in ('oreo', 'pepero', 'mychew')]
    assert run_summary(['oreo', 'pepero', 'mychew'], picks, []) == '성공 3/3'
    assert run_summary(['oreo'], picks, ['monshell: GRIP']) == \
        '일부 실패 1/3 (실패 pepero, mychew) · 계획 거절 1'
