#!/usr/bin/env python3
"""상자마다 자동으로 계산한 촬영 자세를 보여 준다. 로봇에 연결하지 않고 움직이지 않는다."""
import os
import sys
from pathlib import Path
from types import SimpleNamespace as NS

SRC = Path(__file__).resolve().parents[2] / "ws/src"
for p in ("robot_control", "perception", "packing_planner"):
    sys.path.insert(0, str(SRC / p))
os.environ.setdefault("PACKING_PLANNER_CONFIG", str(SRC / "packing_planner/config"))
from packing_planner.box_frame import box_poses_from_specs                                  # noqa: E402
from packing_planner.ontology import load_box_seed, seed_paths                               # noqa: E402
from perception.box_view import view_poses                                                   # noqa: E402
from robot_control.config import load_config                                                 # noqa: E402
from robot_control.dsr_safe import SafetyLimits                                               # noqa: E402
from robot_control.vision_refine import VisionConfig                                          # noqa: E402

cfg = load_config(str(SRC / "robot_control/config/robot.yaml"))
specs = load_box_seed(seed_paths()[0])
specs = list(specs.values()) if isinstance(specs, dict) else list(specs)
poses = box_poses_from_specs(specs)
print("상자 자리는 시드 값, 카메라 내부값은 예상값(640×480, fx 606)입니다. 실행할 때는 DB 자리와 실제 카메라 값을 씁니다.\n")
for s in specs:
    bp = poses.get(s.box_id)
    if bp is None:
        print(f"{s.box_id}: 놓는 자리 없음")
        continue
    inner = getattr(s, "inner_mm", None) or (s.length, s.width, s.height)
    out, why = view_poses((bp.x * 1000, bp.y * 1000, bp.z * 1000), bp.yaw, inner, VisionConfig.from_config(cfg),
                          SafetyLimits.from_config(cfg), NS(fx=606.0, fy=606.0, ppx=320.0, ppy=240.0), (640, 480))
    print(f"{s.box_id} 안쪽 {tuple(inner)} 원점 ({bp.x*1000:.1f}, {bp.y*1000:.1f}, {bp.z*1000:.1f})")
    for q in out:
        print(f"   TCP {q.posx}  카메라~바닥 {q.camera_to_floor_mm} mm  바닥 모서리 화면 {q.corners_px}")
    if not out:
        print("   계산 실패:", why)
