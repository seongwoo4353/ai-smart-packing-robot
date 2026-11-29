"""물건 무게 측정 → 온톨로지 기초 데이터 JSON (테스트 스크립트, ROS 패키지 아님).

흐름
  1. 준비 자세(JREADY)로 이동, 그리퍼 열기
  2. 터미널에 물건 이름 입력
  3. 카메라 창에서 물건 윗면을 클릭 → 로봇 좌표 표시 → 터미널에서 y 입력 시 이동
  4. 반복 REPEAT 회:
       빈 그리퍼로 JREADY에서 힘 Z 평균(기준값) → 집기 → JREADY에서 힘 Z 평균(측정값)
       → 무게 = |측정값 - 기준값| / g → 집었던 자리에 내려놓기
  5. 평균 · 표준편차를 data/ontology/items/<이름>.json 에 저장 (다른 필드는 유지)

무게는 로봇 힘 센서 추정값(get_tool_force)이라 수십 g 오차가 있을 수 있다.
같은 자세(JREADY)에서 빈 상태 / 든 상태를 비교해 자세에 따른 치우침을 줄인다.

실행 (로봇 bringup · RealSense 노드가 켜져 있어야 함)
  cd ws/src/test/무게측정
  python3 weight_measure.py                 # 기본 3회 반복
  python3 weight_measure.py --repeat 5 --samples 30

참고 원본: ~/corecode/Calibration_Tutorial/verify.py (클릭 → 이동 → 집기)
"""
import argparse
import json
import os
import statistics
import sys
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
import DR_init

TEST_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(TEST_DIR)))
sys.path.insert(0, TEST_DIR)

from common.geometry import camera_to_base, load_gripper2cam, median_depth, pixel_to_camera  # noqa: E402
from common.onrobot import RG  # noqa: E402
from common.realsense import ImgNode  # noqa: E402

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 40, 40

GRIPPER_NAME = "rg2"
TOOLCHARGER_IP = "192.168.1.1"
TOOLCHARGER_PORT = "502"

JREADY = [0, 0, 90, 0, 90, 0]   # 준비 · 측정 자세 (verify.py 와 같음)
PICK_Z_OFFSET = 25.0            # 집을 때 TCP z = 클릭한 윗면 z + 이 값 (verify.py: +45 후 -20). 물건에 맞게 조정
APPROACH_HEIGHT = 50.0          # 집는 위치 위로 이만큼 떨어진 곳에서 내려감
MIN_PICK_Z = 2.0                # 집는 z 하한 (base 기준 mm, robot_control.py 의 MIN_DEPTH)
SETTLE_SEC = 1.0                # 측정 전 진동이 가라앉을 때까지 기다리는 시간
GRAVITY = 9.80665
WINDOW = "weight_measure"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def parse_args():
    p = argparse.ArgumentParser(description="클릭한 물건을 집어 무게를 재고 JSON으로 저장")
    p.add_argument("--repeat", type=int, default=3, help="물건 하나당 집어서 재는 횟수 (기본 3)")
    p.add_argument("--samples", type=int, default=20, help="한 번 잴 때 읽는 힘 값 개수 (기본 20)")
    p.add_argument("--out", default=os.path.join(REPO_ROOT, "data", "ontology", "items"),
                   help="JSON 저장 폴더 (기본: 저장소 data/ontology/items)")
    return p.parse_args()


class WeightMeasure:
    def __init__(self, dsr, args):
        self.dsr = dsr
        self.args = args
        self.img_node = ImgNode()
        self.intrinsics = self._wait_intrinsics()
        self.gripper2cam = load_gripper2cam()
        self.gripper = RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT)
        self.clicked = None
        cv2.namedWindow(WINDOW)
        cv2.setMouseCallback(WINDOW, self._on_mouse)

    # ---------- 카메라 ----------
    def _wait_intrinsics(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while self.img_node.get_camera_intrinsic() is None:
            if time.monotonic() > deadline:
                raise RuntimeError("camera_info 를 10초 안에 받지 못함. RealSense 노드와 /camera/color/camera_info 확인")
            rclpy.spin_once(self.img_node, timeout_sec=0.1)
        return self.img_node.get_camera_intrinsic()

    def _on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.clicked = (x, y)

    def wait_click(self, name):
        """카메라 창에 클릭할 때까지 영상을 보여 준다. (u, v) 또는 ESC면 None."""
        self.clicked = None
        while True:
            rclpy.spin_once(self.img_node, timeout_sec=0.03)
            frame = self.img_node.get_color_frame()
            if frame is not None:
                view = frame.copy()
                cv2.putText(view, f"{name}: click object top (ESC: cancel)", (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.imshow(WINDOW, view)
            if (cv2.waitKey(1) & 0xFF) == 27:
                return None
            if self.clicked is not None:
                return self.clicked

    def pixel_to_base(self, u, v):
        depth = None
        for _ in range(30):
            rclpy.spin_once(self.img_node, timeout_sec=0.05)
            frame = self.img_node.get_depth_frame()
            if frame is not None and frame.any():
                depth = median_depth(frame, u, v)
                break
        if depth is None:
            return None
        cam = pixel_to_camera(u, v, depth, self.intrinsics)
        return camera_to_base(cam, self.dsr.get_current_posx()[0], self.gripper2cam)

    # ---------- 로봇 ----------
    def wait_gripper(self, timeout=5.0):
        deadline = time.monotonic() + timeout
        time.sleep(0.3)
        while self.gripper.get_status()[0] and time.monotonic() < deadline:
            time.sleep(0.2)

    def go_ready(self):
        self.dsr.movej(self.dsr.posj(JREADY), vel=VELOCITY, acc=ACC)
        self.dsr.mwait()

    def read_fz(self):
        """JREADY에서 진동이 가라앉은 뒤 base 기준 힘 Z(N)를 samples 번 읽어 평균."""
        time.sleep(SETTLE_SEC)
        values = []
        for _ in range(self.args.samples * 2):
            f = self.dsr.get_tool_force(self.dsr.DR_BASE)
            if isinstance(f, (list, tuple)) and len(f) >= 3:
                values.append(float(f[2]))
            if len(values) >= self.args.samples:
                break
            time.sleep(0.02)
        if not values:
            raise RuntimeError("get_tool_force 값을 읽지 못함")
        return float(np.mean(values))

    def pick_pose(self, target, orient):
        z = max(target[2] + PICK_Z_OFFSET, MIN_PICK_Z)
        pick = [float(target[0]), float(target[1]), z] + list(orient)
        above = pick[:2] + [z + APPROACH_HEIGHT] + pick[3:]
        return self.dsr.posx(pick), self.dsr.posx(above)

    def pick(self, pick, above):
        self.dsr.movel(above, vel=VELOCITY, acc=ACC)
        self.dsr.movel(pick, vel=VELOCITY, acc=ACC)
        self.dsr.mwait()
        self.gripper.close_gripper()
        self.wait_gripper()
        gripped = bool(self.gripper.get_status()[1])
        self.dsr.movel(above, vel=VELOCITY, acc=ACC)
        self.dsr.mwait()
        return gripped

    def place_back(self, pick, above):
        self.dsr.movel(above, vel=VELOCITY, acc=ACC)
        self.dsr.movel(pick, vel=VELOCITY, acc=ACC)
        self.dsr.mwait()
        self.gripper.open_gripper()
        self.wait_gripper()
        self.dsr.movel(above, vel=VELOCITY, acc=ACC)
        self.dsr.mwait()

    # ---------- 측정 ----------
    def measure(self, target):
        orient = self.dsr.get_current_posx()[0][3:6]  # JREADY 자세의 방향 그대로 (위에서 아래로)
        pick, above = self.pick_pose(target, orient)
        samples, raw = [], []
        for i in range(self.args.repeat):
            self.go_ready()
            fz_empty = self.read_fz()
            if not self.pick(pick, above):
                print(f"[{i + 1}/{self.args.repeat}] 잡기 감지 안 됨 → 이 회차는 건너뜀")
                self.gripper.open_gripper()
                self.wait_gripper()
                continue
            self.go_ready()
            fz_loaded = self.read_fz()
            weight_g = abs(fz_loaded - fz_empty) / GRAVITY * 1000.0
            samples.append(round(weight_g, 1))
            raw.append([round(fz_empty, 3), round(fz_loaded, 3)])
            print(f"[{i + 1}/{self.args.repeat}] 빈 {fz_empty:.3f} N, 든 {fz_loaded:.3f} N → {weight_g:.1f} g")
            self.place_back(pick, above)
        self.go_ready()
        return samples, raw

    def run(self):
        self.go_ready()
        self.gripper.open_gripper()
        self.wait_gripper()
        while rclpy.ok():
            name = input("\n물건 이름 (q: 종료): ").strip()
            if name.lower() == "q":
                break
            if not name:
                continue
            uv = self.wait_click(name)
            if uv is None:
                print("취소")
                continue
            target = self.pixel_to_base(*uv)
            if target is None:
                print(f"클릭한 점 {uv} 의 깊이 값이 없음. 다시 클릭하세요")
                continue
            print(f"픽셀 {uv} → 로봇 좌표 x={target[0]:.1f}, y={target[1]:.1f}, z={target[2]:.1f} mm")
            if input("이 위치로 이동해서 집을까요? (y/n): ").strip().lower() != "y":
                continue
            samples, raw = self.measure(target)
            if not samples:
                print("측정값 없음 → 저장하지 않음")
                continue
            path = save_json(self.args.out, name, samples, raw, self.args.samples)
            mean = statistics.mean(samples)
            std = statistics.stdev(samples) if len(samples) > 1 else 0.0
            print(f"{name}: {mean:.1f} g (표준편차 {std:.1f} g, {len(samples)}회) → {path}")

    def close(self):
        cv2.destroyAllWindows()
        try:
            self.gripper.close_connection()
        except Exception:
            pass
        self.img_node.destroy_node()


def save_json(out_dir, name, samples, raw, n_samples):
    """data/ontology/items/<이름>.json 에 무게만 갱신 (다른 속성 필드는 그대로 둠)."""
    os.makedirs(out_dir, exist_ok=True)
    safe = name.replace("/", "_").replace(os.sep, "_")
    path = os.path.join(out_dir, f"{safe}.json")
    data = {}
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    data["name"] = name
    data["weight_g"] = round(statistics.mean(samples), 1)
    data["weight_measure"] = {
        "method": "robot_tool_force",
        "samples_g": samples,
        "std_g": round(statistics.stdev(samples), 1) if len(samples) > 1 else 0.0,
        "fz_empty_loaded_n": raw,
        "force_samples_per_read": n_samples,
        "measured_at": datetime.now().strftime("%Y-%m-%d %H:%M"),
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    return path


class Dsr:
    """DSR_ROBOT2 함수 묶음 (DR_init 노드 설정 뒤에 import 해야 해서 따로 둠)."""

    def __init__(self):
        from DSR_ROBOT2 import DR_BASE, get_current_posx, get_tool_force, movej, movel, mwait
        from DR_common2 import posj, posx
        self.DR_BASE = DR_BASE
        self.get_current_posx = get_current_posx
        self.get_tool_force = get_tool_force
        self.movej, self.movel, self.mwait = movej, movel, mwait
        self.posj, self.posx = posj, posx


def main():
    args = parse_args()
    rclpy.init()
    dsr_node = rclpy.create_node("weight_measure", namespace=ROBOT_ID)
    DR_init.__dsr__node = dsr_node
    try:
        dsr = Dsr()
    except ImportError as e:
        print(f"DSR_ROBOT2 import 실패: {e}")
        return
    app = WeightMeasure(dsr, args)
    try:
        app.run()
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        app.close()
        dsr_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
