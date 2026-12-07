"""보이는 물건으로 주문 (docs/2026-12-02-보이는물건주문-음성-설계.md). 순수 함수 (ROS 없음).

물건 목록이 빈 주문(음성 "포장 진행해 줘" · 화면 '보이는 물건 포장')이 오면, 관찰 자세에서 멈춘 뒤 잠깐 본 트랙을 상품별로 센다.
센다 = 그 동안 실제로 검출된(t_meas) 작업대 트랙 · 존재 확률 ≥ p_min · 아는 상품. 상자 안 · 손에 든 · 잃은 트랙은 빼고.
"""
from __future__ import annotations

from dataclasses import dataclass

from .seed.order_json import NAME_ALIAS_DEFAULT
from .world.track import TrackState

COUNT_STATES = (TrackState.VISIBLE, TrackState.OCCLUDED, TrackState.STASHED)


@dataclass(frozen=True)
class SceneOrderConfig:
    count_s: float = 1.0      # 관찰 자세에서 멈춘 뒤 세는 시간 [튜닝]
    p_min: float = 0.8        # 트랙 존재 확률 하한 [튜닝]
    min_frames: int = 10      # 세는 동안 이만큼 새 프레임이 들어와야 셈 (12-02 실물: 자세 끊김 뒤 8장 → 오레오 빠짐) [튜닝]
    max_s: float = 4.0        # 프레임이 모자라면 이만큼까지 더 기다림, 넘으면 '영상 부족' [튜닝]
    recent_s: float = 1.5     # 진행 중 새 물건 세기: 최근 이만큼 안에 검출된 트랙만 [튜닝]


def counted_tracks(tracks, pickup, since: float, cfg: SceneOrderConfig = SceneOrderConfig()) -> dict:
    """셀 트랙 {트랙 id: 상품}. 기준은 count_visible 과 같음 (여러 시점에서 센 것을 id 로 합칠 때 씀)."""
    x0, x1, y0, y1 = pickup
    out: dict[str, str] = {}
    for tr in tracks:
        if tr.state not in COUNT_STATES or not tr.product or tr.p < cfg.p_min or tr.t_meas < since:
            continue
        if not (x0 <= tr.s[0] <= x1 and y0 <= tr.s[1] <= y1):
            continue
        out[tr.id] = tr.product
    return out


def split_counts(by_id: dict, known):
    """{트랙 id: 상품} → (상품별 개수, 모르는 상품별 개수)."""
    got: dict[str, int] = {}
    unknown: dict[str, int] = {}
    for product in by_id.values():
        d = got if product in known else unknown
        d[product] = d.get(product, 0) + 1
    return dict(sorted(got.items())), dict(sorted(unknown.items()))


def count_visible(tracks, pickup, since: float, known, cfg: SceneOrderConfig = SceneOrderConfig()):
    """반환 (상품별 개수, 모르는 상품별 개수). pickup = (x0, x1, y0, y1)."""
    return split_counts(counted_tracks(tracks, pickup, since, cfg), known)


_KO = {}
for _ko, _name in NAME_ALIAS_DEFAULT.items():   # 대표 한글 이름 = 표에서 처음 나온 것 (오레오 · 빼빼로 · 마이쮸 · 몽쉘)
    _KO.setdefault(_name, _ko)


def spoken_name(product: str) -> str:
    """말 · 음성 노드용 이름 (OREO_original → 오레오). 한글 이름 상품은 그대로."""
    return _KO.get(product, product)


def describe(counts: dict) -> str:
    return ", ".join(f"{spoken_name(p)} {n}개" for p, n in counts.items())


def extra_items(seen: dict, need: dict) -> dict:
    """진행 중 '보이는 물건' 주문: 작업대에 보이는 수(seen) 가 아직 안 놓은 주문 수(need) 보다 많은 상품 {상품: 더 많은 수}.
    든 물건 · 상자 안은 seen 에 안 들어가므로 need 보다 적게 보일 뿐 더하지 않는다 (사용자 12-02 ③)."""
    return {p: n - need.get(p, 0) for p, n in seen.items() if n > need.get(p, 0)}


def inventory(counts: dict) -> dict:
    """음성 노드 /perception/inventory 형식 {한글 이름: 개수}."""
    out: dict[str, int] = {}
    for p, n in counts.items():
        k = spoken_name(p)
        out[k] = out.get(k, 0) + n
    return out
