"""실물 사진 + 시뮬 렌더링을 묶어 보고서용 그림 3장을 만든다.

먼저 make_sim_images.py 로 시뮬 프레임 · 손목 시점 · 물건 7종을 만들어 둔다.
실행: python3 make_photo_figures.py  (matplotlib, Pillow + webp)
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
FIG_DIR = Path(__file__).resolve().parents[1] / "그림"
ROBOT_PHOTOS = REPO / "IMAGES"
SNACK_PHOTOS = REPO / "history/history_인지/2pazedata_jpg"

SEED = 100103
FRAMES = FIG_DIR / "sim_frames"
PHASES = ((0.4, "0.4 s  접근"), (2.4, "2.4 s  내려가 닫기"), (5.6, "5.6 s  들기 직전"),
          (6.4, "6.4 s  들어서 옮기기"), (8.4, "8.4 s  흔들기 끝 → 손안 판정"))
TEXT, MUTED = "#191919", "#666666"


def setup_style() -> None:
    # NotoSansCJK-Regular.ttc 하나에 한글 포함. matplotlib 은 이 파일을 "JP" 이름으로 등록한다
    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "font.size": 10, "figure.dpi": 150})


def load(path: Path, box: tuple[float, float, float, float] | None = None) -> Image.Image:
    """box = (왼, 위, 오른, 아래) 비율 0~1 로 자르기."""
    image = Image.open(path).convert("RGB")
    if box:
        w, h = image.size
        image = image.crop((int(box[0] * w), int(box[1] * h), int(box[2] * w), int(box[3] * h)))
    return image


def show(ax, image: Image.Image, title: str) -> None:
    ax.imshow(image)
    ax.set_title(title, fontsize=10, color=TEXT, loc="left")
    ax.axis("off")


def frame_at(run: str, time_s: float) -> Path:
    frames = sorted((FRAMES / f"{SEED}_{run}").glob("frame_*.png"))
    return min(frames, key=lambda f: abs(float(f.stem.split("_")[-1].rstrip("s")) - time_s))


def save(fig, name: str) -> None:
    fig.tight_layout()
    fig.savefig(FIG_DIR / name, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def make_real_vs_sim() -> None:
    fig, axes = plt.subplots(2, 2, figsize=(9, 8.2))
    show(axes[0, 0], load(ROBOT_PHOTOS / "IMG_7987.webp", (0, 0.05, 1, 0.8)), "실물: M0609 + RG2, 작업대")
    show(axes[0, 1], load(frame_at("policy", 0.4)), "시뮬(MuJoCo): 같은 로봇 · 그리퍼 · 상자")
    show(axes[1, 0], load(ROBOT_PHOTOS / "IMG_8018.webp", (0, 0.1, 1, 0.85)), "실물: 손목 RealSense D435i + RG2")
    show(axes[1, 1], load(FIG_DIR / f"sim_wrist_{SEED}.png"), "시뮬: 손목 카메라 시점 (시작 자세, 실물 Hand-Eye 위치)")
    fig.suptitle("실물과 시뮬 구성", x=0.01, ha="left", fontsize=12, color=TEXT)
    save(fig, "8a_실물_시뮬_구성.png")


def make_items() -> None:
    fig, axes = plt.subplots(2, 1, figsize=(11, 7.6), gridspec_kw={"height_ratios": [1.5, 1]})
    show(axes[0], load(SNACK_PHOTOS / "IMG_4126.jpg", (0, 0.05, 1, 0.75)), "실물 과자 일부 (인지 파트 촬영)")
    show(axes[1], load(FIG_DIR / "sim_items_7.png"),
         "시뮬 7종: 빼빼로 · 오레오 · 마이쮸 · 다이제 · 초코송이 · 초코비 · 초코픽 (크기 = 팀 DB mongo_seed.json)")
    save(fig, "8b_실물_시뮬_물건.png")


def make_sequence() -> None:
    fig, axes = plt.subplots(2, len(PHASES), figsize=(15, 5.4))
    for row, (run, name) in enumerate((("rule", "규칙 v1.6"), ("policy", "잔차 RL 2차"))):
        for col, (time_s, phase) in enumerate(PHASES):
            show(axes[row, col], load(frame_at(run, time_s), (0.2, 0.0, 0.85, 0.85)),
                 phase if row == 0 else "")
        axes[row, 0].text(-0.06, 0.5, name, transform=axes[row, 0].transAxes, rotation=90,
                          ha="right", va="center", fontsize=11, color=TEXT)
    fig.suptitle(f"같은 판(seed {SEED}, 세운 다이제): 규칙 손안 미끄러짐 3.50 mm → 실패, "
                 "잔차 RL (깊이 +4.5 mm · 기울기 +3.3° · 힘 +0.06) 2.58 mm → 성공 (기준 3 mm)",
                 x=0.01, ha="left", fontsize=11, color=TEXT)
    save(fig, "8c_한판_동작순서_규칙vs정책.png")


def main() -> None:
    setup_style()
    make_real_vs_sim()
    make_items()
    make_sequence()
    print("완료")


if __name__ == "__main__":
    main()
