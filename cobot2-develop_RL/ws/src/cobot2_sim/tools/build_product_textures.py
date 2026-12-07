"""인지 사진의 면을 투영 보정하고 물품별 UV 메시와 텍스처를 재생성한다."""
from pathlib import Path
import math
import subprocess
import tempfile

import cv2
import numpy as np
from PIL import Image, ImageOps

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parents[2] / "history/history_인지"
OUT = PACKAGE / "assets/products"
TILE = 384
PAD = 4
# EXIF 회전 후 긴 변을 256으로 맞춰 정사각형 중앙에 놓은 좌표.
# 각 면은 왼쪽 위부터 시계 방향. 상자는 위/아래/-Y/+Y/+X/-X,
# 회전체는 옆면 패널들, 위, 아래 순서. 캡이 가려졌으면 같은 포장색으로 근사.
PHOTOS = {
    "P001": [
        (3797, (115,79,146,79,147,138,113,137)),
        (3810, (92,31,154,22,155,181,105,160)),
        (3814, (119,14,154,16,139,205,122,209)),
        (3805, (80,97,175,94,174,101,81,105)),
        (3816, (115,70,126,70,126,113,115,113)),
        (3816, (115,70,126,70,126,113,115,113)),
    ],
    "P003": [
        (3897, (96,27,132,25,149,203,91,204)),
        (3873, (100,12,139,17,189,212,119,227)),
        (3891, (45,91,211,98,205,104,46,98)),
        (3892, (41,82,213,80,215,89,42,91)),
        (3884, (87,134,151,135,148,146,92,146)),
        (3884, (87,134,151,135,148,146,92,146)),
    ],
    "P005": [
        (4181, (67,107,183,102,188,184,66,185)),
        (4176, (189,167,62,170,71,95,182,89)),
        (4197, (55,139,149,55,169,72,74,159)),
        (4206, (67,127,185,125,181,155,68,157)),
        (4194, (35,179,168,155,172,195,45,216)),
        (4190, (5,79,87,83,85,114,9,105)),
    ],
    "P004": [
        (4155, (57,162,58,109,201,105,204,157)),
        (4173, (53,161,58,104,188,100,195,153)),
        (4174, (52,156,54,96,195,94,201,157)),
        (4175, (66,154,69,98,198,101,200,156)),
        (4156, (69,82,181,82,181,196,69,196)),
        (4156, (69,82,181,82,181,196,69,196)),
    ],
    "P006": [
        (4133, (97,53,151,54,149,184,105,185)),
        (4128, (104,66,162,63,156,187,112,185)),
        (4129, (91,55,159,54,155,183,107,180)),
        (4130, (79,54,150,48,147,187,102,185)),
        (4131, (89,58,154,54,146,186,105,185)),
        (4146, (166,67,200,80,178,179,140,171)),
        (4127, (75,46,174,35,186,55,82,66)),
        (4134, (76,63,178,63,178,155,76,155)),
    ],
    "P007": [
        (4212, (82,49,142,40,156,202,113,205)),
        (4217, (65,46,129,53,118,197,61,196)),
        (4228, (62,55,65,116,198,119,201,85)),
        (4218, (89,100,177,100,177,191,89,191)),
        (4232, (101,91,166,91,166,157,101,157)),
    ],
}


def read_photo(number, cache):
    if number >= 4000:
        path = SOURCE / "2pazedata_jpg" / f"IMG_{number}.jpg"
    else:
        folder = "jelly" if number >= 3847 else "Data_peppero/pepero"
        path = cache / f"{number}.jpg"
        if not path.exists():
            subprocess.run(["heif-thumbnailer", "-p", "-s", "1600",
                            str(SOURCE / folder / f"IMG_{number}.HEIC"), str(path)], check=True)
    with Image.open(path) as original:
        photo = ImageOps.exif_transpose(original).convert("RGB")
        photo.thumbnail((1600, 1600))
        return np.asarray(photo)


def build(pid, cache):
    atlas = np.zeros((3*TILE, 3*TILE, 3), np.uint8)
    lines = ["# Normalized product mesh. Scene supplies scale in metres."]
    count = 0

    def polygon(points, uv, tile):
        nonlocal count
        x, y = (tile % 3)*TILE + PAD, (tile // 3)*TILE + PAD
        for point, (u, v) in zip(points, uv):
            lines.append("v %.8f %.8f %.8f" % tuple(point))
            tx = (x + .5 + u*(TILE-2*PAD-1))/atlas.shape[1]
            ty = 1 - (y + .5 + v*(TILE-2*PAD-1))/atlas.shape[0]
            lines.append(f"vt {tx:.8f} {ty:.8f}")
        for j in range(2, len(points)):
            lines.append("f " + " ".join(f"{k}/{k}" for k in (count+1, count+j, count+j+1)))
        count += len(points)

    for i, (number, corners) in enumerate(PHOTOS[pid]):
        photo = read_photo(number, cache)
        h, w = photo.shape[:2]
        scale = max(w,h) / 256
        offset = ((256-w/scale)/2, (256-h/scale)/2)
        quad = np.float32((np.reshape(corners,(4,2))-offset)*scale)
        size = TILE-2*PAD
        dst = np.float32([(0,0),(size-1,0),(size-1,size-1),(0,size-1)])
        patch = cv2.warpPerspective(photo, cv2.getPerspectiveTransform(quad,dst), (size,size))
        x, y = (i%3)*TILE, (i//3)*TILE
        atlas[y:y+TILE,x:x+TILE] = cv2.copyMakeBorder(patch,PAD,PAD,PAD,PAD,cv2.BORDER_REPLICATE)

    uv = [(0,0),(0,1),(1,1),(1,0)]
    if pid in ("P001","P003","P005"):
        top_up = (0,1,0) if pid=="P005" else (1,0,0)
        orientations = [((0,0,1),top_up),((0,0,-1),(1,0,0)),((0,-1,0),(0,0,1)),
                        ((0,1,0),(0,0,1)),((1,0,0),(0,0,1)),((-1,0,0),(0,0,1))]
        for i,(normal,up) in enumerate(orientations):
            right = np.cross(up,normal)
            polygon([normal+(2*u-1)*right+(1-2*v)*np.asarray(up) for u,v in uv],uv,i)
    else:
        panels = len(PHOTOS[pid])-2
        segments = {"P004":48,"P006":6,"P007":24}[pid]
        lower = 39/65 if pid=="P007" else 1.0
        ring = [(math.cos(2*math.pi*j/segments),math.sin(2*math.pi*j/segments))
                for j in range(segments)]
        for j,(cx,cy) in enumerate(ring):
            nx,ny = ring[(j+1)%segments]
            per_panel = segments//panels
            u0,u1 = (j%per_panel)/per_panel,(j%per_panel+1)/per_panel
            polygon([(cx,cy,1),(lower*cx,lower*cy,-1),(lower*nx,lower*ny,-1),(nx,ny,1)],
                    [(u0,0),(u0,1),(u1,1),(u1,0)],j//per_panel)
        for side,vertices,r,i in [(1,ring,1,panels),(-1,ring[::-1],lower,panels+1)]:
            polygon([(r*x,r*y,side) for x,y in vertices],
                    [((1+x*side)/2,(1-y)/2) for x,y in vertices],i)
    (OUT/f"{pid}.obj").write_text("\n".join(lines)+"\n")
    Image.fromarray(atlas).save(OUT/f"{pid}.png")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as directory:
        for product_id in PHOTOS:
            build(product_id, Path(directory))
