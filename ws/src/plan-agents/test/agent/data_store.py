"""데이터: 온톨로지 물성 딕셔너리 · 상자 목록 · 설정.

나중에 ROS 로 옮길 때 이 모듈만 /ontology/dict · /db/box 서비스 호출로 바꾸면 된다.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent

# 온톨로지 온도(cool/warm/hot) → 적재 코어(bin_packing) 온도 이름
TEMP_TO_CORE = {"cool": "cold", "warm": "room", "hot": "hot"}


def load_config(path: str | Path | None = None) -> dict:
    p = Path(path) if path else ROOT / "config.yaml"
    with open(p, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _read_env_file(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    if not path.is_file():
        return out
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        out[k.strip()] = v.strip().strip('"').strip("'")
    return out


def ensure_openai_key(cfg: dict) -> bool:
    """OPENAI_API_KEY 를 환경변수에 둔다. 값은 출력하지 않는다."""
    if os.environ.get("OPENAI_API_KEY"):
        return True
    for p in (ROOT / ".env", Path(cfg.get("llm", {}).get("env_fallback", "") or "/nonexistent")):
        key = _read_env_file(p).get("OPENAI_API_KEY")
        if key:
            os.environ["OPENAI_API_KEY"] = key
            return True
    return False


@dataclass(frozen=True)
class BoxInfo:
    box_id: str
    name: str
    inner: tuple[float, float, float]

    @property
    def volume(self) -> float:
        x, y, z = self.inner
        return x * y * z


class DataStore:
    def __init__(self, cfg: dict):
        d = cfg["data"]
        self.ontology: dict[str, dict] = {
            k: v for k, v in json.loads((ROOT / d["ontology"]).read_text(encoding="utf-8")).items()
            if not k.startswith("_")}
        raw = json.loads((ROOT / d["boxes"]).read_text(encoding="utf-8"))["boxes"]
        self.boxes = sorted((BoxInfo(b["box_id"], b["name"], tuple(float(v) for v in b["inner"])) for b in raw),
                            key=lambda b: b.volume)

    def ontology_dict(self, keys: list[str] | None = None) -> dict[str, dict]:
        """/ontology/dict 와 같은 동작: keys 가 비면 전체."""
        if not keys:
            return dict(self.ontology)
        return {k: self.ontology[k] for k in keys if k in self.ontology}

    def box(self, box_id: str) -> BoxInfo | None:
        return next((b for b in self.boxes if b.box_id == box_id), None)
