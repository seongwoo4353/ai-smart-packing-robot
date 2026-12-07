"""실행 기록: 노드를 한 번 돌릴 때마다 날짜별 파일에 한 줄 남긴다 (일일정리에서 횟수 · 성공 / 실패를 셀 때 씀).

  <robot.yaml run_log.dir>/<YYYY-MM-DD>.log
  2026-11-27 14:10:32 | pick_test | target=box item=all dry_run=false vision=off | 성공 3/3 | 110.2 s

- 기록 실패(폴더 권한 등)로 로봇 실행이 멈추면 안 되므로, 쓰기 오류는 경고만 하고 넘어간다.
- run_log.dir 의 부모 폴더가 없으면 (다른 팀원 PC 등) ~/.ros/robot_control_runs 에 쓴다.
- ROS · DSR_ROBOT2 를 import 하지 않는다.
"""
from __future__ import annotations

import datetime as dt
import os
import time
from pathlib import Path

FALLBACK_DIR = '~/.ros/robot_control_runs'


def run_log_dir(cfg: dict) -> Path:
    """기록 폴더. 설정 폴더의 부모가 없으면 FALLBACK_DIR."""
    wanted = Path(os.path.expanduser(str(cfg.get('run_log', {}).get('dir', '') or FALLBACK_DIR)))
    if wanted.parent.is_dir():
        return wanted
    return Path(os.path.expanduser(FALLBACK_DIR))


def format_params(params: dict) -> str:
    """{'target': 'box', 'dry_run': False} → 'target=box dry_run=false'."""
    def text(v):
        return str(v).lower() if isinstance(v, bool) else (str(v) if v != '' else "''")
    return ' '.join(f'{k}={text(v)}' for k, v in params.items())


def append_run(cfg: dict, node: str, params: dict, result: str, duration_s: float,
               when: dt.datetime | None = None, warn=print) -> Path | None:
    """한 줄 추가. 쓴 파일 경로 (끄거나 실패하면 None)."""
    if not cfg.get('run_log', {}).get('enabled', True):
        return None
    when = when or dt.datetime.now()
    line = (f"{when:%Y-%m-%d %H:%M:%S} | {node} | {format_params(params)} | "
            f"{result.replace(chr(10), ' ')} | {duration_s:.1f} s\n")
    try:
        folder = run_log_dir(cfg)
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{when:%Y-%m-%d}.log'
        with path.open('a', encoding='utf-8') as f:
            f.write(line)
        return path
    except OSError as e:
        warn(f'실행 기록을 못 씀 (실행에는 영향 없음): {e}')
        return None


class RunTimer:
    """실행 시작 시각 · 걸린 시간."""

    def __init__(self, now=time.monotonic):
        self._now = now
        self.started_at = dt.datetime.now()
        self._t0 = now()

    @property
    def elapsed_s(self) -> float:
        return self._now() - self._t0
