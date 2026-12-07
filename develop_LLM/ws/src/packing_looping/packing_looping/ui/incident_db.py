"""멈춤 사건 기록 → MongoDB (팀 DB `AI_Smart_Packing_Robot`, 컬렉션 `LoopingIncident`).

접속 주소: 환경변수 MONGO_URI → 패키지 `ws/src/packing_looping/resource/.env` 의 MONGO_URI (2026-12-03: 패키지 폴더 하나만 있어도).
주소는 로그 · 화면 · 상태에 절대 남기지 않는다 (오류도 예외 종류 이름만).
쓰기는 따로 스레드 (줄 + 3번 재시도). 실패 · 주소 없음 · pymongo 없음이면 메모리에만 남기고 status() 로 이유를 알림.
제어와 무관 (화면 서버 안에서만 돈다).
"""
from __future__ import annotations

import os
import queue
import threading
import time
from pathlib import Path
from typing import Callable

DB_NAME = "AI_Smart_Packing_Robot"
COLL = "LoopingIncident"


def _read_uri(f: Path) -> str:
    for line in f.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = line.strip()
        if line.startswith("MONGO_URI") and "=" in line:
            return line.split("=", 1)[1].strip().strip('"').strip("'")
    return ""


def find_uri(start: str | Path | None = None) -> str:
    """MONGO_URI 환경변수 → 패키지 resource/.env 만 (패키지 폴더 하나만 있어도, 2026-12-03).
    소스에서 돌면 위로 올라가다 만나는 packing_looping 패키지 폴더(package.xml 있음)의 resource/.env,
    colcon 설치 경로에서 돌면 위로 올라가다 만나는 ws/ 의 src/packing_looping/resource/.env. 저장소 db/.env 는 안 읽음."""
    if os.environ.get("MONGO_URI"):
        return os.environ["MONGO_URI"]
    starts = [Path(start)] if start else [Path(__file__).resolve().parent, Path.cwd()]
    for s in starts:
        for d in [s, *s.parents]:
            cands = [d / "src" / "packing_looping" / "resource" / ".env"]
            if (d / "package.xml").is_file():
                cands.insert(0, d / "resource" / ".env")
            for f in cands:
                if f.is_file():
                    uri = _read_uri(f)
                    if uri:
                        return uri
    return ""


def _default_client(uri: str, timeout_ms: int):
    from pymongo import MongoClient
    return MongoClient(uri, serverSelectionTimeoutMS=timeout_ms)


class IncidentDB:
    def __init__(self, uri: str | Callable[[], str] | None = None, db: str = DB_NAME, coll: str = COLL,
                 client_factory: Callable[[str, int], object] | None = None, timeout_ms: int = 3000,
                 retries: int = 3, retry_s: float = 1.0, sync: bool = False, keep_unsaved: int = 50):
        self._uri = uri if uri is not None else find_uri
        self.db_name, self.coll_name = db, coll
        self.factory, self.timeout_ms = client_factory or _default_client, timeout_ms
        self.retries, self.retry_s, self.sync = retries, retry_s, sync
        self._coll = None
        self._q: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self.saved = 0
        self.unsaved: list[dict] = []
        self.keep_unsaved = keep_unsaved
        self.ok: bool | None = None
        self.why = "아직 저장한 적 없음"
        self._t: threading.Thread | None = None

    # ---------------------------------------------------------------- 연결
    def _collection(self):
        if self._coll is not None:
            return self._coll
        uri = self._uri() if callable(self._uri) else self._uri
        if not uri:
            raise LookupError("MONGO_URI 없음 (환경변수 · db/.env)")
        c = self.factory(uri, self.timeout_ms)
        coll = c[self.db_name][self.coll_name]
        try:
            coll.create_index([("wall_time", -1)])
            coll.create_index("order_id")
        except Exception:                                    # 인덱스는 없어도 저장은 됨
            pass
        self._coll = coll
        return coll

    @staticmethod
    def _reason(e: Exception) -> str:
        if isinstance(e, LookupError):
            return str(e)
        if isinstance(e, ImportError):
            return "pymongo 없음"
        return f"DB 저장 실패 ({type(e).__name__})"             # 메시지에 주소가 들어갈 수 있어 이름만

    # ---------------------------------------------------------------- 쓰기
    def put(self, doc: dict) -> None:
        if self.sync:
            self._write(doc)
            return
        if self._t is None:
            self._t = threading.Thread(target=self._loop, name="looping-incident-db", daemon=True)
            self._t.start()
        self._q.put(doc)

    def _loop(self) -> None:
        while True:
            self._write(self._q.get())

    def _write(self, doc: dict) -> None:
        err = None
        for k in range(max(1, self.retries)):
            try:
                self._collection().insert_one(dict(doc))      # insert 가 _id 를 넣으므로 복사본
                with self._lock:
                    self.saved += 1
                    self.ok, self.why = True, f"저장됨 ({self.saved}건)"
                return
            except Exception as e:
                err = e
                self._coll = None
                if isinstance(e, (LookupError, ImportError)):
                    break
                if not self.sync and k + 1 < self.retries:
                    time.sleep(self.retry_s)
        with self._lock:
            self.ok, self.why = False, self._reason(err)
            self.unsaved = (self.unsaved + [doc])[-self.keep_unsaved:]

    # ---------------------------------------------------------------- 읽기
    def status(self) -> dict:
        with self._lock:
            return {"ok": self.ok, "why": self.why, "saved": self.saved, "unsaved": len(self.unsaved),
                    "pending": self._q.qsize(), "collection": f"{self.db_name}.{self.coll_name}"}

    def recent(self, n: int = 50) -> tuple[list[dict], str]:
        """DB 의 최근 사건 (진단 열 빼고). 실패면 ([], 이유)."""
        try:
            cur = self._collection().find({}, {"_id": 0, "samples": 0}).sort("wall_time", -1).limit(int(n))
            return list(cur), ""
        except Exception as e:
            self._coll = None
            return [], self._reason(e)

    def get(self, incident_id: str) -> dict | None:
        try:
            return self._collection().find_one({"incident_id": incident_id}, {"_id": 0})
        except Exception:
            self._coll = None
            return None
