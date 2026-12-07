"""시험용: 제어 파트 /pack 서버(robot_control pack_server)를 상자 B001 ~ B003 모두 받게 띄운다 (2026-11-29, 계획 파트).

robot_control 코드와 robot.yaml 은 바꾸지 않는다. 설정을 읽은 직후 메모리에서만 상자를 더한다.
  - robot.yaml 에 없는 DB 상자(지금은 B001)를 DB Box.corners 로 계산해 other_boxes 에 넣음
    (모서리 · 바닥 · yaw = packing_planner box_frame.box_pose_from_corners, 계획 box_pose 와 같은 값)
  - 벽 윗면 = 바닥 + DB 안쪽 높이 [추정: 실측 전]
  - robot.yaml 에 이미 있는 B002 · B003 은 실측값 그대로
제어 파트가 B001 을 받도록 고치면 이 파일은 필요 없음 → robot_test.launch.py control:=robot 이 원래 pack_server 를 쓰게 됨.

  ros2 run pack_control_sim control_pack_server --ros-args -p dry_run:=true
"""
from __future__ import annotations

import json
import math
import os


def db_boxes_for_robot_yaml(seed_path: str = "") -> dict:
    """mongo_seed.json Box (corners 있는 것) → robot.yaml other_boxes 형식 {box_id: {...}}."""
    from packing_planner.box_frame import box_pose_from_corners
    if not seed_path:
        from packing_planner.ontology import seed_paths
        seed_path = seed_paths()[0]
    with open(seed_path, encoding="utf-8") as f:
        seed = json.load(f)
    out = {}
    for b in seed.get("Box") or seed.get("boxes") or []:
        if not b.get("corners"):
            continue
        L, W, H = float(b["length"]), float(b["width"]), float(b["height"])
        p = box_pose_from_corners([(c["x"], c["y"], c["z"]) for c in b["corners"]], L, W)
        floor = p.z * 1000.0
        out[b["box_id"]] = {
            "name": f"{b.get('box_name', b['box_id'])} (DB corners, 시험용)",
            "inner_mm": [L, W, H],
            "wall_mm": 3.0,
            "inner_corner_mm": [round(p.x * 1000.0, 2), round(p.y * 1000.0, 2)],
            "floor_z_mm": round(floor, 2),
            "wall_top_z_mm": round(floor + H, 2),
            "yaw_deg": round(math.degrees(p.yaw), 3),
        }
    return out


def add_missing_boxes(cfg: dict, db_boxes: dict, log=print) -> dict:
    """robot.yaml 설정(dict)에 없는 상자만 other_boxes 에 더한다. 있는 상자는 그대로."""
    have = {str(cfg["box"].get("id", ""))} | set((cfg.get("other_boxes") or {}).keys())
    other = dict(cfg.get("other_boxes") or {})
    for box_id, raw in db_boxes.items():
        if box_id in have:
            continue
        other[box_id] = raw
        log(f"[시험] {box_id} 상자를 DB corners 로 더함: 모서리 {raw['inner_corner_mm']}, 바닥 {raw['floor_z_mm']}, "
            f"yaw {raw['yaw_deg']}°, 벽 윗면 {raw['wall_top_z_mm']} (추정)")
    cfg = dict(cfg)
    cfg["other_boxes"] = other
    return cfg


def main(args=None) -> None:
    import robot_control.config as rconf
    from robot_control import pack_server

    original = rconf.load_config
    seed = os.environ.get("PACK_TEST_SEED", "")

    def load_with_db_boxes(path=None):
        return add_missing_boxes(original(path), db_boxes_for_robot_yaml(seed))

    rconf.load_config = load_with_db_boxes          # pack_server.main 이 함수 안에서 import 하므로 이걸 씀
    pack_server.main(args)


if __name__ == "__main__":
    main()
