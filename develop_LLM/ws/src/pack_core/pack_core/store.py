"""조정 값 저장소: 제안 값 → DB, 개발자 화면에서 고침 → DB, 튜너가 DB 값에서 시작해 받아들인 값을 DB 에 씀.

값 하나 = ParamDef (key 로 구분). 종류 kind 와 누가 바꿀 수 있나
  tune      판정 숫자 (κ · ε · A_min · η · T_hold · f)   개발자 O · 튜너 O (locked 면 튜너 X)
  target    목표 기준 (바른 결과 · 오경보 · 시간 · LLM)  개발자 O · 튜너 X (사람이 실행 결과 보고 정함)
  weight    목적 가중치                                 개발자 O
  safety    안전 기준 (정지 반응 · 정지 거리 · 손끝 높이)  개발자는 '더 엄하게' 만 · 튜너 X. 헛집기 · 충돌 0 은 못 바꿈
  measured  자가 측정 값 (v_max · d_c · z_min …)       자가 측정이 씀, 개발자는 보기만
  fixed     작업 공간 (평면도)                          보기만

저장 위치: MONGO_URI (환경변수 → 위로 올라가며 db/.env) 가 있으면 MongoDB AI_Smart_Packing_Robot
  컬렉션 TuningParam (값) · TuningChange (바뀐 기록). 없거나 연결 실패면 JSON 파일 (~/.cache/cobot2_pack/params.json).
실행 환경(profile) 별로 따로 둔다: sim (가상 · 에뮬레이터) / real (실물). 문서에 profile 필드, JSON 은 params_real.json.
  real 의 시작값은 profile.judge() 가 launch 인자 + robot.yaml 을 보고 정한 값 (제안값을 그냥 넣지 않음).
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

from .calib.routine import CalibPlan, SafetyBounds
from .profile import RunProfile
from .eval.constraints import DEFAULT_CONSTRAINTS, PARAM_SPACE, Constraint, Objective
from .workspace import WORKSPACE

DB_NAME = "AI_Smart_Packing_Robot"
DEFAULT_JSON = Path.home() / ".cache" / "cobot2_pack" / "params.json"
KINDS = ("tune", "target", "weight", "safety", "measured", "fixed")
GROUP = {"tune": "판정 숫자", "target": "목표 기준", "weight": "목적 가중치", "safety": "안전 기준",
         "measured": "자가 측정", "fixed": "작업 공간"}


@dataclass
class ParamDef:
    key: str
    label: str
    kind: str
    value: float
    default: float
    lo: float | None = None
    hi: float | None = None
    unit: str = ""
    note: str = ""
    locked: bool = False             # tune: 튜너가 안 움직임
    stricter: str = ""               # safety: "lower" = 작을수록 엄함, "higher" = 클수록 엄함, "" = 못 바꿈
    source: str = "제안"             # 제안 · 개발자 · 튜너 · 자가 측정
    updated_at: float = 0.0
    updated_by: str = ""

    def to_dict(self) -> dict:
        d = asdict(self)
        d["group"] = GROUP[self.kind]
        return d


TUNE_LABEL = {"kappa": ("잡음 몇 배부터 다르다 κ", ""), "gone": ("비어 보이면 사라짐 ε_g", "비율"),
              "moved": ("바뀌면 움직임", "비율"), "min_area_mm2": ("침입 최소 넓이 A_min", "mm²"),
              "eta": ("잔차 감소율 η", "비율"), "hold_s": ("위험 뒤 자주 보기 유지 T_hold", "s"),
              "closed_hz": ("자주 볼 때 주기 f", "Hz")}


def seed_params(profile: RunProfile | None = None) -> list[ParamDef]:
    out = _seed_base()
    if profile is None or not profile.overrides:
        return out
    why = {n.key: n.reason for n in profile.notes}
    res = []
    for p in out:
        if p.key in profile.overrides:
            v = float(profile.overrides[p.key])
            note = why.get(p.key) or why.get("fixed.workspace" if p.kind == "fixed" else "", p.note)
            p = replace(p, value=v, default=v, note=f"[{profile.name} 판단] {note}", source=f"{profile.name} 판단")
        res.append(p)
    return res


def _seed_base() -> list[ParamDef]:
    out: list[ParamDef] = []
    for k, (lo, hi, d) in PARAM_SPACE.items():
        lbl, unit = TUNE_LABEL.get(k, (k, ""))
        out.append(ParamDef(f"tune.{k}", lbl, "tune", d, d, lo, hi, unit, "설계 4장 [제안]"))
    for c in DEFAULT_CONSTRAINTS:
        key = f"{c.kind}.{c.metric}"
        if c.kind == "target":
            lo, hi = (0.0, 1.0) if "rate" in c.metric else (0.0, 60.0)
            out.append(ParamDef(key, c.name, "target", c.target, c.target, lo, hi, "", f"{c.op} · {c.note}"))
        else:
            strict = "" if c.op == "==" else ("lower" if c.op == "<=" else "higher")
            out.append(ParamDef(key, c.name, "safety", c.target, c.target, None, None, "", f"{c.op} · {c.note}",
                                stricter=strict))
    ob = Objective()
    for k, lbl in (("w_time", "시간 가중치"), ("w_llm", "LLM 호출 가중치"), ("w_yolo", "다시 인식 가중치")):
        v = getattr(ob, k)
        out.append(ParamDef(f"weight.{k}", lbl, "weight", v, v, 0.0, 100.0, "", "목적 = 인식 횟수 + Σ 가중치 × 지표"))
    sb, cp = SafetyBounds(), CalibPlan()
    for k, lbl, unit, strict in (("stop_max_mm", "정지 명령 뒤 더 가도 되는 거리", "mm", "lower"),
                                 ("speed_cap", "속도 상한", "mm/s", "lower"),
                                 ("min_clear_mm", "손끝 최소 높이 (빈 작업대 위)", "mm", "higher"),
                                 ("box_mm", "자가 측정 이동 범위 (홈 ±)", "mm", "lower")):
        v = getattr(sb, k)
        out.append(ParamDef(f"safety.{k}", lbl, "safety", v, v, None, None, unit, "[제안]", stricter=strict))
    out.append(ParamDef("safety.commit_margin_mm", "커밋 거리 여유 m_c", "safety", cp.commit_margin_mm,
                        cp.commit_margin_mm, None, None, "mm", "[제안] d_c = z_min − ℓ_cam + m_c", stricter="higher"))
    for k, lbl, unit in (("v_max", "접근 속도 상한", "mm/s"), ("d_commit", "커밋 거리 d_c", "mm"),
                         ("z_min", "깊이 최소 측정 거리", "mm"), ("l_cam", "손목 카메라 ↔ 손끝", "mm"),
                         ("cmd_latency_s", "명령 지연 (p95)", "s"), ("segment_mm", "짧은 이동 구간", "mm"),
                         ("v_observe_max", "움직이며 볼 속도 상한", "mm/s")):
        out.append(ParamDef(f"measured.{k}", lbl, "measured", float("nan"), float("nan"), None, None, unit,
                            "자가 측정 전 (값 없음)"))
    w = WORKSPACE
    for k, lbl, v in (("x_min", "작업 공간 X 최소", w.x_min), ("x_max", "작업 공간 X 최대", w.x_max),
                      ("y_min", "작업 공간 Y 최소", w.y_min), ("y_max", "작업 공간 Y 최대", w.y_max)):
        out.append(ParamDef(f"fixed.{k}", lbl, "fixed", round(v, 2), round(v, 2), None, None, "mm",
                            "docs/설계/작업대 평면도.html 홈 18개"))
    return out


class EditError(ValueError):
    pass


def validate_edit(cur: ParamDef, value: float, locked: bool | None = None) -> ParamDef:
    """개발자 화면 한 칸 고침 → 검사한 새 값. 안 되면 EditError (이유 문장)."""
    if cur.kind in ("measured", "fixed"):
        raise EditError(f"'{cur.label}' 은 보기만 됩니다 ({GROUP[cur.kind]})")
    value = float(value)
    if value != value:
        raise EditError("숫자가 아닙니다")
    if cur.kind == "safety":
        if not cur.stricter:
            raise EditError(f"'{cur.label}' 은 바꿀 수 없는 안전 기준입니다")
        if (cur.stricter == "lower" and value > cur.default) or (cur.stricter == "higher" and value < cur.default):
            raise EditError(f"'{cur.label}' 은 제안값 {cur.default:g} 보다 엄하게만 바꿀 수 있습니다")
    if cur.lo is not None and value < cur.lo or cur.hi is not None and value > cur.hi:
        raise EditError(f"'{cur.label}' 범위는 {cur.lo:g} ~ {cur.hi:g} 입니다")
    return replace(cur, value=value, locked=cur.locked if locked is None else bool(locked))


# ---------------------------------------------------------------- 저장소
class ParamStore:
    where = ""
    profile: RunProfile | None = None

    @property
    def profile_name(self) -> str:
        return self.profile.name if self.profile else "sim"

    def _read(self) -> dict[str, dict]: ...
    def _write(self, docs: list[dict]) -> None: ...
    def _append_changes(self, rows: list[dict]) -> None: ...
    def changes(self, limit: int = 50) -> list[dict]: ...

    def load(self) -> dict[str, ParamDef]:
        """저장된 값 + 새로 생긴 제안 값 (저장 안 된 key 는 제안값으로 채움)."""
        stored = self._read()
        out = {}
        for p in seed_params(self.profile):
            d = stored.get(p.key)
            if d:
                fields = {k: d[k] for k in ParamDef.__dataclass_fields__ if k in d}
                p = replace(p, **{k: fields[k] for k in ("value", "locked", "source", "updated_at", "updated_by")
                                  if k in fields})
            out[p.key] = p
        return out

    def save(self, defs: list[ParamDef], who: str, source: str) -> None:
        old = self.load()
        now = time.time()
        rows, docs = [], []
        for p in defs:
            p = replace(p, source=source, updated_by=who, updated_at=now)
            docs.append(p.to_dict())
            prev = old.get(p.key)
            docs[-1]["profile"] = self.profile_name
            rows.append({"key": p.key, "from": None if prev is None else prev.value, "to": p.value,
                         "locked": p.locked, "by": who, "source": source, "at": now, "profile": self.profile_name})
        if docs:
            self._write(docs)
            self._append_changes(rows)

    def edit(self, updates: dict[str, dict], who: str) -> dict[str, str]:
        """개발자 화면 저장. updates = {key: {"value": v, "locked": b}}. 반환 = {key: 오류} (빈 dict 면 다 저장)."""
        cur = self.load()
        ok, errors = [], {}
        for k, u in updates.items():
            if k not in cur:
                errors[k] = "모르는 항목"
                continue
            try:
                ok.append(validate_edit(cur[k], u.get("value", cur[k].value), u.get("locked")))
            except (EditError, TypeError, ValueError) as e:
                errors[k] = str(e)
        if not errors:
            self.save(ok, who, "개발자")
        return errors

    def reset(self, keys: list[str], who: str) -> None:
        cur = self.load()
        self.save([replace(cur[k], value=cur[k].default, locked=False) for k in keys if k in cur], who, "제안")

    # ---- 다른 모듈이 쓰는 모양
    def tuning(self) -> tuple[dict, set[str]]:
        cur = self.load()
        vals = {k.split(".", 1)[1]: p.value for k, p in cur.items() if p.kind == "tune"}
        locked = {k.split(".", 1)[1] for k, p in cur.items() if p.kind == "tune" and p.locked}
        return vals, locked

    def constraints(self) -> tuple[Constraint, ...]:
        cur = self.load()
        return tuple(replace(c, target=cur[f"{c.kind}.{c.metric}"].value) if f"{c.kind}.{c.metric}" in cur else c
                     for c in DEFAULT_CONSTRAINTS)

    def objective(self) -> Objective:
        cur = self.load()
        return Objective(**{k: cur[f"weight.{k}"].value for k in ("w_time", "w_llm", "w_yolo")})

    def tuner_accept(self, params: dict, who: str = "OnlineTuner") -> None:
        cur = self.load()
        defs = [replace(cur[f"tune.{k}"], value=float(v)) for k, v in params.items()
                if f"tune.{k}" in cur and not cur[f"tune.{k}"].locked and cur[f"tune.{k}"].value != float(v)]
        self.save(defs, who, "튜너")

    def calib_write(self, calib_params: dict, who: str = "자가 측정") -> None:
        cur = self.load()
        defs = [replace(cur[f"measured.{k}"], value=float(calib_params[k])) for k in
                ("v_max", "d_commit", "z_min", "l_cam", "cmd_latency_s", "segment_mm", "v_observe_max")
                if calib_params.get(k) is not None]
        self.save(defs, who, "자가 측정")


class JsonParamStore(ParamStore):
    def __init__(self, path: str | os.PathLike = DEFAULT_JSON, profile: RunProfile | None = None):
        self.profile = profile
        path = Path(path)
        if profile is not None and profile.name != "sim" and path == DEFAULT_JSON:
            path = path.with_name(f"params_{profile.name}.json")
        self.path = path
        self.where = f"JSON 파일 {self.path} ({self.profile_name})"

    def _all(self) -> dict:
        if not self.path.exists():
            return {"params": {}, "changes": []}
        return json.loads(self.path.read_text(encoding="utf-8"))

    def _dump(self, d: dict) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(d, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
        tmp.replace(self.path)

    def _read(self):
        return self._all()["params"]

    def _write(self, docs):
        d = self._all()
        for doc in docs:
            d["params"][doc["key"]] = doc
        self._dump(d)

    def _append_changes(self, rows):
        d = self._all()
        d["changes"] = (d.get("changes", []) + rows)[-2000:]
        self._dump(d)

    def changes(self, limit=50):
        return list(reversed(self._all().get("changes", [])[-limit:]))


class MongoParamStore(ParamStore):
    def __init__(self, uri: str, db_name: str = DB_NAME, timeout_ms: int = 3000, profile: RunProfile | None = None):
        from pymongo import MongoClient
        self.profile = profile
        self.client = MongoClient(uri, serverSelectionTimeoutMS=timeout_ms)
        self.client.admin.command("ping")
        self.db = self.client[db_name]
        self.where = f"MongoDB {db_name}.TuningParam ({self.profile_name})"

    def _mine(self) -> dict:
        # profile 필드가 없는 예전 문서는 sim 으로 본다
        if self.profile_name == "sim":
            return {"$or": [{"profile": "sim"}, {"profile": {"$exists": False}}]}
        return {"profile": self.profile_name}

    def _read(self):
        return {d["key"]: d for d in self.db.TuningParam.find(self._mine(), {"_id": 0})}

    def _write(self, docs):
        for doc in docs:
            q = {"key": doc["key"], **self._mine()} if self.profile_name != "sim" else \
                {"key": doc["key"], "$or": [{"profile": "sim"}, {"profile": {"$exists": False}}]}
            self.db.TuningParam.replace_one(q, doc, upsert=True)

    def _append_changes(self, rows):
        if rows:
            self.db.TuningChange.insert_many([dict(r) for r in rows])

    def changes(self, limit=50):
        return list(self.db.TuningChange.find(self._mine(), {"_id": 0}).sort("at", -1).limit(limit))


def find_mongo_uri(start: str | os.PathLike | None = None) -> str:
    """MONGO_URI 환경변수 → 없으면 start 에서 위로 올라가며 db/.env 의 MONGO_URI (db_server 와 같은 규칙)."""
    if os.environ.get("MONGO_URI"):
        return os.environ["MONGO_URI"]
    p = Path(start or os.getcwd()).resolve()
    for d in [p, *p.parents]:
        env = d / "db" / ".env"
        if env.is_file():
            for line in env.read_text(encoding="utf-8").splitlines():
                line = line.strip()
                if line.startswith("MONGO_URI") and "=" in line:
                    return line.split("=", 1)[1].strip().strip("'\"")
    return ""


def open_store(json_path: str | os.PathLike = DEFAULT_JSON, prefer_db: bool = True,
               start: str | None = None, profile: RunProfile | None = None) -> ParamStore:
    """DB 가 되면 MongoDB, 안 되면 JSON. 어느 쪽인지는 store.where 로 화면에 보인다."""
    if prefer_db:
        uri = find_mongo_uri(start)
        if uri:
            try:
                return MongoParamStore(uri, profile=profile)
            except Exception:
                pass
    return JsonParamStore(json_path, profile=profile)
