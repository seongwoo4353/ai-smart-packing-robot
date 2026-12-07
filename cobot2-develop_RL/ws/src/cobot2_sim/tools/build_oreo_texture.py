"""사용자 사진에서 P002 포장의 여섯 면을 재생성한다 (개발용 OpenCV, NumPy)."""
from pathlib import Path

import cv2
import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
PHOTOS = PACKAGE.parents[2] / "오레오"
ASSETS = PACKAGE / "assets"
# 사진의 절반 해상도(384×512)에서 좌상·우상·우하·좌하 순서.
# normal과 up은 물체 좌표계에서 각 면의 바깥 방향과 사진 위쪽 방향이다.
FACES = (
    (8043, [(230, 96), (300, 99), (269, 379), (216, 393)], (0, 0, 1), (1, 0, 0)),
    (8025, [(310, 227), (337, 281), (74, 427), (42, 355)], (0, -1, 0), (1, 0, 0)),
    (8040, [(157, 99), (259, 99), (245, 452), (175, 469)], (0, 0, -1), (1, 0, 0)),
    (8042, [(138, 134), (211, 135), (204, 426), (146, 448)], (0, 1, 0), (1, 0, 0)),
    (8036, [(132, 278), (210, 290), (235, 380), (136, 374)], (1, 0, 0), (0, 0, -1)),
    (8037, [(118, 339), (222, 276), (295, 379), (183, 434)], (-1, 0, 0), (0, 0, 1)),
)


def main():
    atlas = np.zeros((1024, 1024, 3), dtype=np.uint8)
    lines = ["# P002. Normalized half extents; scene_xml applies the DB dimensions."]
    for index, (number, corners, normal, up) in enumerate(FACES):
        img = cv2.imread(str(PHOTOS / f"IMG_{number}.webp"))
        if img is None or img.shape[:2] != (1024, 768):
            raise ValueError(f"IMG_{number}: 768×1024 사진 필요")
        width = 160
        height = 680 if index < 4 else width
        x = 8 + min(index, 4) * 190
        y = 8 if index < 5 else 208
        target = np.float32([(0, 0), (width-1, 0), (width-1, height-1), (0, height-1)])
        transform = cv2.getPerspectiveTransform(np.float32(corners) * 2, target)
        face = cv2.warpPerspective(img, transform, (width, height))
        atlas[y-8:y+height+8, x-8:x+width+8] = cv2.copyMakeBorder(
            face, 8, 8, 8, 8, cv2.BORDER_REPLICATE)
        right = np.cross(up, normal)
        for side, vertical, px, py in [(-1, 1, 0, 0), (-1, -1, 0, height-1),
                                        (1, -1, width-1, height-1), (1, 1, width-1, 0)]:
            vertex = normal + side * right + vertical * np.asarray(up)
            lines.append("v %d %d %d" % tuple(vertex))
            lines.append(f"vt {(x+px+.5)/1024:.8f} {1-(y+py+.5)/1024:.8f}")
        first = 4 * index + 1
        for triangle in ((0, 1, 2), (0, 2, 3)):
            lines.append("f " + " ".join(f"{first+t}/{first+t}" for t in triangle))
    if not cv2.imwrite(str(ASSETS / "oreo_pack.png"), atlas):
        raise OSError("오레오 텍스처 저장 실패")
    (ASSETS / "oreo_pack.obj").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
