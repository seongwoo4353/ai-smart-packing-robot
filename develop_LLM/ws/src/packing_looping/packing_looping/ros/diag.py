"""[진단 → 화면] 노드가 0.5 s 마다 보내는 `/looping/diag` (String JSON) 만들기. ROS 없음 (시험 가능).

노드는 이미 재는 값만 읽어 모은다 (지휘 스레드에서 무거운 일 없음). 쌓기 · 원인 판단 · DB 저장은 화면 서버가 한다.
필드 (없으면 None):
  t       벽시계 s
  perc    frames · skipped_old · overwritten (지난 보고 뒤 개수), scene_age_s · latency_s · feed_max_ms ·
          excluded[] (뺀 검출 이유) · tracks
  judge   mode · reason · pose_age_s · descending · stage
  plan    version · item · looks_item · looks_order · unconfirmed[]
  motion  skill · seg · goal[3] · tip[3] · dist · v_req[3] · v_sent[3] · n_ceil · n_box · owner · stopped ·
          grip_busy · holding · width · teach
  loop    tick_max_ms (지난 보고 뒤 최대) · slow_calls[] (최근 [느린호출])
"""
from __future__ import annotations

import math
from typing import Any

PERC_KEYS = ("frames", "skipped_old", "overwritten")


def clean(x: Any, nd: int = 3) -> Any:
    """JSON 으로 보낼 수 있게: NaN · inf → None, numpy → 파이썬, float 반올림."""
    if x is None or isinstance(x, (bool, str)):
        return x
    if isinstance(x, dict):
        return {str(k): clean(v, nd) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v, nd) for v in x]
    if hasattr(x, "tolist"):                                  # numpy 배열 · 스칼라
        return clean(x.tolist(), nd)
    if isinstance(x, int):
        return x
    try:
        f = float(x)
    except (TypeError, ValueError):
        return str(x)
    return round(f, nd) if math.isfinite(f) else None


def perc_delta(cur: dict, prev: dict) -> dict:
    """누적 개수 → 지난 보고 뒤 개수."""
    return {k: int(cur.get(k, 0) or 0) - int(prev.get(k, 0) or 0) for k in PERC_KEYS}


def snapshot(t: float, perc: dict | None = None, judge: dict | None = None, plan: dict | None = None,
             motion: dict | None = None, loop: dict | None = None) -> dict:
    return clean({"t": t, "perc": perc or {}, "judge": judge or {}, "plan": plan or {}, "motion": motion or {},
                  "loop": loop or {}})
