"""개인용 RL 결과 저장소: SQLite 파일 하나 (~/cobot2_rl_runs/rl_results.sqlite).

표 3개
  runs     : 학습 · 평가 1회 (설정 JSON, seed, 이어 학습 출처, 메모)
  episodes : 에피소드 1개 (물건 · 자세 · 결과 · 보상 · 힘 · 손안 이동). kind = train | eval | rule
  evals    : 평가 1회의 물건 · 자세별 성공률 (결정 수별)
서버가 없어 네트워크가 필요 없고, 파이썬 기본 sqlite3 만 쓴다. 팀 MongoDB 와는 따로다.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import sqlite3

RUNS_DIR = Path.home() / "cobot2_rl_runs"
DB_PATH = RUNS_DIR / "rl_results.sqlite"

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
    run_id TEXT PRIMARY KEY, kind TEXT, started TEXT, finished TEXT,
    seed INTEGER, resumed_from TEXT, config_json TEXT, note TEXT);
CREATE TABLE IF NOT EXISTS episodes (
    id INTEGER PRIMARY KEY AUTOINCREMENT, run_id TEXT, kind TEXT, timesteps INTEGER,
    product_id TEXT, pose TEXT, reason TEXT, success INTEGER, reward REAL, steps INTEGER,
    force_n REAL, tilt_deg REAL, slip_mm REAL, turn_deg REAL, first_error_mm REAL, recorded TEXT);
CREATE TABLE IF NOT EXISTS evals (
    id INTEGER PRIMARY KEY AUTOINCREMENT, run_id TEXT, kind TEXT, timesteps INTEGER,
    product_id TEXT, pose TEXT, episodes INTEGER, successes INTEGER, mean_reward REAL, recorded TEXT);
CREATE INDEX IF NOT EXISTS episodes_run ON episodes (run_id, kind);
CREATE INDEX IF NOT EXISTS evals_run ON evals (run_id, timesteps);
"""


@dataclass(frozen=True)
class EpisodeRow:
    kind: str
    timesteps: int
    product_id: str
    pose: str
    reason: str
    reward: float
    steps: int
    force_n: float
    tilt_deg: float
    slip_mm: float
    turn_deg: float
    first_error_mm: float

    @classmethod
    def from_info(cls, kind: str, timesteps: int, info: dict, reward: float, steps: int) -> "EpisodeRow":
        slip_m, turn_deg = info.get("hand_change", (float("nan"), float("nan")))
        return cls(kind, timesteps, info["product_id"], info["pose"], info["reason"], reward, steps,
                   info.get("force_n", float("nan")), info.get("tilt_deg", float("nan")),
                   slip_m * 1000, turn_deg, info.get("first_error_mm", float("nan")))


class RunStore:
    def __init__(self, path: Path = DB_PATH):
        path.parent.mkdir(parents=True, exist_ok=True)
        self._db = sqlite3.connect(path)
        self._db.executescript(SCHEMA)

    def start_run(self, run_id: str, kind: str, config: dict, seed: int,
                  resumed_from: str | None = None, note: str = "") -> None:
        self._db.execute("INSERT OR REPLACE INTO runs VALUES (?, ?, ?, NULL, ?, ?, ?, ?)",
                         (run_id, kind, _now(), seed, resumed_from, json.dumps(config, default=str), note))
        self._db.commit()

    def finish_run(self, run_id: str) -> None:
        self._db.execute("UPDATE runs SET finished = ? WHERE run_id = ?", (_now(), run_id))
        self._db.commit()

    def add_episodes(self, run_id: str, rows: list[EpisodeRow]) -> None:
        now = _now()
        self._db.executemany(
            "INSERT INTO episodes (run_id, kind, timesteps, product_id, pose, reason, success, reward, steps,"
            " force_n, tilt_deg, slip_mm, turn_deg, first_error_mm, recorded)"
            " VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            [(run_id, r.kind, r.timesteps, r.product_id, r.pose, r.reason, int(r.reason == "success"),
              r.reward, r.steps, r.force_n, r.tilt_deg, r.slip_mm, r.turn_deg, r.first_error_mm, now)
             for r in rows])
        self._db.commit()

    def add_eval(self, run_id: str, kind: str, timesteps: int, rows: list[EpisodeRow]) -> None:
        """평가 에피소드들을 episodes 에 넣고, 물건 · 자세별 성공률을 evals 에 넣는다."""
        self.add_episodes(run_id, rows)
        groups: dict[tuple[str, str], list[EpisodeRow]] = {}
        for row in rows:
            groups.setdefault((row.product_id, row.pose), []).append(row)
        now = _now()
        self._db.executemany(
            "INSERT INTO evals (run_id, kind, timesteps, product_id, pose, episodes, successes, mean_reward,"
            " recorded) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)",
            [(run_id, kind, timesteps, pid, pose, len(g), sum(r.reason == "success" for r in g),
              sum(r.reward for r in g) / len(g), now) for (pid, pose), g in sorted(groups.items())])
        self._db.commit()

    def query(self, sql: str, params: tuple = ()) -> list[tuple]:
        return self._db.execute(sql, params).fetchall()

    def close(self) -> None:
        self._db.close()


def append_jsonl(path: Path, rows: list[EpisodeRow]) -> None:
    """DB 가 깨져도 다시 만들 수 있게 폴더에 원본도 남긴다."""
    with path.open("a", encoding="utf-8") as file:
        for row in rows:
            file.write(json.dumps(row.__dict__, ensure_ascii=False) + "\n")


def _now() -> str:
    return datetime.now().isoformat(timespec="seconds")
