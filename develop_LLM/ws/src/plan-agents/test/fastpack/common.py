"""공통: 그리퍼 여유 없는 설정, 상자 변환, 자세 목록."""
from __future__ import annotations

from dataclasses import dataclass, replace
from itertools import permutations

from core.bin_packing import Box, GripperSpec, Item, PackingConfig

# 그리퍼 여유를 보지 않는 값 (core.check_placement 에 넘기면 손가락 · 폭 검사가 항상 통과)
NOGRIP = GripperSpec(max_open_mm=1e9, min_grip_mm=0.0, open_margin_mm=0.0,
                     finger_clearance_mm=0.0, finger_width_mm=0.0)


@dataclass(frozen=True)
class BoxSpec:
    box_id: str
    inner: tuple[float, float, float]      # data/boxes.json 그대로 [가로, 세로, 높이]

    @property
    def core(self) -> Box:
        x, y, z = self.inner
        return Box(self.box_id, (max(x, y), min(x, y), z))

    @property
    def volume(self) -> float:
        x, y, z = self.inner
        return x * y * z


def pcfg_from(cfg: dict, tipping: bool) -> PackingConfig:
    pk = cfg.get("packing", {})
    return PackingConfig(tolerance_mm=float(pk.get("tolerance_mm", 6.0)),
                         height_margin_mm=float(pk.get("height_margin_mm", 6.0)),
                         allow_tipping=tipping)


def with_tipping(items: list[Item], tip: bool) -> list[Item]:
    """원통 · 육각기둥은 굴러가므로 세우기 · 눕히기 대상에서 뺀다 (plan-agents 와 같은 기준)."""
    return [replace(it, allow_tipping=tip and it.shape == "box") for it in items]


def oris(it: Item, pcfg: PackingConfig) -> list[tuple[int, int, int]]:
    """axes[i] = 상자 축 i 방향의 상품 로컬 축 (core.orientations 와 같음)."""
    if pcfg.allow_tipping and it.allow_tipping:
        return list(dict.fromkeys(permutations(range(3))))
    return [(0, 1, 2), (1, 0, 2)]


def usable(box: Box, pcfg: PackingConfig) -> tuple[float, float, float]:
    W, D, H = box.inner_mm
    return W - 2 * pcfg.tolerance_mm, D - 2 * pcfg.tolerance_mm, H - pcfg.height_margin_mm
