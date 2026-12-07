"""상자 찾기 원자료 저장 (12-03: 실물에서 y 벽 점이 안 나오는 원인 찾기). dump_dir 이 있으면 찾기 한 번 = npz 하나."""
import dataclasses
import glob
import math
from dataclasses import dataclass

import numpy as np

import test_box_locate_flow as f
from packing_looping.box_locate.depth import DepthFrame
from packing_looping.box_locate.frame import BoxPose
from packing_looping.world.camera import Intrinsics, look_down
from test_box_locate_flow import Perc, make_cloud, run

INTR = Intrinsics(600.0, 600.0, 320.0, 240.0, 64, 48)


@dataclass(frozen=True)
class DF(DepthFrame):
    points: object = None               # 시험 points_fn 이 바로 씀


class DPerc(Perc):
    def depth_frames_since(self, since):
        return [DF(since + 0.1 * k, 0.0, np.full((48, 64), 265.5), look_down(500.0, 0.0, 300.0), INTR, 31.0,
                   self.cloud) for k in range(3)]


def _cloud():
    return make_cloud(pose=BoxPose(321.0, 66.0, math.radians(-1.8)))


def test_dump_writes_one_npz_with_raw_frames_and_result(tmp_path):
    old = f.CFG
    f.CFG = dataclasses.replace(old, dump_dir=str(tmp_path))
    try:
        run(DPerc(_cloud()), mode="start")
    finally:
        f.CFG = old
    files = glob.glob(str(tmp_path / "*.npz"))
    assert len(files) == 1
    d = np.load(files[0], allow_pickle=False)
    n = len(d["depth"])
    assert d["points"].shape[1] == 3 and len(d["points"]) > 0
    assert d["depth"].ndim == 3 and d["depth"].dtype == np.uint16          # 쓴 프레임마다 (H, W)
    assert d["T_base_cam"].shape == (n, 4, 4) and d["intr"].shape == (n, 4)
    assert d["z_add_mm"].shape == (n,) and d["z_add_mm"][0] == 31.0
    assert d["view"].shape == (n,) and d["view"].max() >= 1                 # 프레임이 몇 번째 시점인지
    assert list(d["pose0"]) == [f.ORIGIN[0], f.ORIGIN[1], 0.0] and list(d["inner"]) == [340.0, 245.0]
    assert math.isclose(float(d["thr"]), float(d["wall_top"]) - f.CFG.wall_tol_mm)
    assert str(d["mode"]) == "start" and str(d["result"])
    assert d["sides"].shape == (4,)                                          # x0 x1 y0 y1 inlier 수


def test_no_dump_by_default(tmp_path):
    run(DPerc(_cloud()), mode="start")
    assert not glob.glob(str(tmp_path / "*.npz"))
