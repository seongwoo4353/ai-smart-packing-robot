"""개발자 탭 원인 카드 · 사건 기록 · MongoDB 저장 · 자원 (docs/2026-12-02-화면3탭-설계.md)."""
from packing_looping.ui.diag_store import DiagStore, is_stop_event, rank
from packing_looping.ui.incident_db import IncidentDB, find_uri
from packing_looping.ui.resources import parse_gpu


def d(t, scene=0.2, pose=0.01, feed=40.0, tick=20.0, slow=(), excluded=()):
    return {"t": t, "perc": {"scene_age_s": scene, "feed_max_ms": feed, "excluded": list(excluded)},
            "judge": {"pose_age_s": pose}, "loop": {"tick_max_ms": tick, "slow_calls": list(slow)},
            "plan": {"item": "OREO#1"}}


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


# ------------------------------------------------------------------ 원인 순위
def test_rank_orders_by_first_crossing():
    """12-02 실물 모양: 느린 호출 → 자세 늦음 → 장면 늦음 순으로 나빠짐 → 느린 호출이 1위."""
    s = [d(1.0), d(1.5, slow=["[느린호출] RG2 폭 쓰기 0.90 s"]), d(2.0, pose=1.0), d(2.5, scene=1.3, pose=1.0)]
    r = rank(s)
    assert [x["key"] for x in r] == ["slow_call", "pose_age", "scene_age"]
    assert r[0]["first_t"] == 1.5


def test_rank_edge_exclusion_and_empty():
    assert rank([d(1.0, excluded=["OREO_original(0.96): 화면 가장자리에 걸림 → 뺌"])])[0]["key"] == "edge"
    assert rank([]) == [] and rank([{"t": 1.0}]) == []                   # 진단이 비어도 죽지 않음


def test_diag_missing_is_safe():
    st = DiagStore(clock=Clock())
    inc = st.on_event({"kind": "stage", "data": {"from": "EXECUTE", "to": "PAUSED", "why": "관측 공백"}})
    assert inc is not None and inc["suspect"] is None and inc["samples"] == []
    assert st.latest() is None and st.series() == []


# ------------------------------------------------------------------ 사건 기록
def test_incident_keeps_only_window_and_merges():
    c = Clock()
    got = []
    st = DiagStore(window_s=5.0, merge_s=2.0, clock=c, on_incident=got.append)
    for k in range(20):
        st.add(d(90.0 + k * 0.5, scene=0.2 if k < 18 else 1.3))
    c.t = 100.0
    st.on_event({"kind": "verdict", "data": {"mode": "PAUSE_AND_OBSERVE", "reason": "관측 공백"}, "order_id": "o1"})
    c.t = 100.5
    st.on_event({"kind": "stage", "data": {"from": "EXECUTE", "to": "PAUSED", "why": "관측 공백"}})
    assert len(got) == 1                                                   # 2 s 안 두 사건 → 하나
    inc = got[0]
    assert all(100.0 - s["t"] <= 5.0 for s in inc["samples"]) and len(inc["samples"]) == 10
    assert inc["suspect"]["key"] == "scene_age" and len(inc["triggers"]) == 2
    assert inc["order_id"] == "o1" and inc["item_id"] == "OREO#1"
    c.t = 103.0
    st.on_event({"kind": "stage", "data": {"from": "REOBSERVE", "to": "REOBSERVE", "why": "x"}})
    st.on_event({"kind": "stage", "data": {"from": "CHECK_NEXT", "to": "PAUSED", "why": "확인 불가"}})
    assert len(got) == 2 and len(st.incidents()) == 2 and "samples" not in st.incidents()[0]


def test_incident_debounce():
    c = Clock()
    st = DiagStore(merge_s=2.0, clock=c)
    for k in range(5):
        c.t = 100.0 + k * 0.3
        st.on_event({"kind": "stage", "data": {"from": "A", "to": "PAUSED"}})
    assert len(st.incidents()) == 1


def test_stop_event_rules():
    assert is_stop_event({"kind": "stage", "data": {"from": "EXECUTE", "to": "CHECK_NEXT", "why": "X 다시 찾기 (PRECHECK)"}})
    assert not is_stop_event({"kind": "stage", "data": {"from": "VERIFY", "to": "CHECK_NEXT", "why": "다음"}})
    assert is_stop_event({"kind": "finished", "data": {"stage": "DONE", "why": "부분 완료 — 위치 확인 불가"}})
    assert not is_stop_event({"kind": "finished", "data": {"stage": "DONE", "why": "남은 물건 없음"}})
    assert not is_stop_event({"kind": "verdict", "data": {"mode": "CONTINUE"}})


# ------------------------------------------------------------------ MongoDB
class FakeColl:
    def __init__(self, fail=0):
        self.docs, self.fail = [], fail

    def create_index(self, *a, **k):
        pass

    def insert_one(self, doc):
        if self.fail:
            self.fail -= 1
            raise ConnectionError("mongodb+srv://user:secret@host 접속 실패")
        doc["_id"] = len(self.docs)
        self.docs.append(doc)


def factory(coll, seen):
    def f(uri, timeout_ms):
        seen.append(uri)
        return {"AI_Smart_Packing_Robot": {"LoopingIncident": coll}}
    return f


def test_store_writes_incident_document():
    coll, seen = FakeColl(), []
    db = IncidentDB(uri="mongodb://x", client_factory=factory(coll, seen), sync=True)
    db.put({"incident_id": "a", "wall_time": 1.0, "suspect": {"key": "scene_age"}})
    assert coll.docs[0]["incident_id"] == "a" and db.status()["ok"] is True and db.status()["saved"] == 1


def test_store_falls_back_to_memory_and_hides_uri():
    coll = FakeColl(fail=5)
    db = IncidentDB(uri="mongodb+srv://user:secret@host", client_factory=factory(coll, []), sync=True, retries=3)
    db.put({"incident_id": "b", "wall_time": 2.0})
    st = db.status()
    assert st["ok"] is False and st["unsaved"] == 1 and "secret" not in str(st) and "ConnectionError" in st["why"]
    nouri = IncidentDB(uri="", sync=True)
    nouri.put({"incident_id": "c"})
    assert nouri.status()["ok"] is False and "MONGO_URI 없음" in nouri.status()["why"]


def test_find_uri_reads_package_resource_env(tmp_path, monkeypatch):
    """패키지 폴더 하나만 있어도 (docs/2026-12-03-상자찾기-설계.md): ws/src/packing_looping/resource/.env."""
    monkeypatch.delenv("MONGO_URI", raising=False)
    res = tmp_path / "ws" / "src" / "packing_looping" / "resource"
    res.mkdir(parents=True)
    (res / ".env").write_text("X=1\nMONGO_URI='mongodb://from-package'\n")
    (tmp_path / "ws" / "src" / "packing_looping" / "package.xml").write_text("<package/>")
    inst = tmp_path / "ws" / "install" / "packing_looping" / "lib" / "site-packages" / "packing_looping" / "ui"
    inst.mkdir(parents=True)
    assert find_uri(inst) == "mongodb://from-package"                     # colcon 설치 경로에서 돌 때
    src = tmp_path / "ws" / "src" / "packing_looping" / "packing_looping" / "ui"
    src.mkdir(parents=True)
    assert find_uri(src) == "mongodb://from-package"                      # 소스에서 돌 때


def test_find_uri_ignores_repo_db_env(tmp_path, monkeypatch):
    monkeypatch.delenv("MONGO_URI", raising=False)
    (tmp_path / "db").mkdir()
    (tmp_path / "db" / ".env").write_text("MONGO_URI='mongodb://repo'\n")
    sub = tmp_path / "a" / "b"
    sub.mkdir(parents=True)
    assert find_uri(sub) == ""


# ------------------------------------------------------------------ 자원
def test_parse_gpu():
    assert parse_gpu("37, 2100, 8192\n") == {"util": 37.0, "mem_used_mb": 2100.0, "mem_total_mb": 8192.0}
    assert parse_gpu("") is None and parse_gpu("N/A") is None
