"""티칭 팬던트로 지정한 좌표계 아래 물건을 여러 각도에서 촬영 (테스트 스크립트, ROS 패키지 아님).

준비
  - 티칭 팬던트에서 사용자 좌표계(User Coordinate, 예: 101)를 만든다.
    **원점 = 찍을 물건의 중심(또는 바닥 중심)**, Z축은 위쪽. (방향은 쓰지 않고 원점 위치만 쓴다)
  - 로봇 bringup, RealSense 노드(/camera/color/image_raw, /camera/aligned_depth_to_color/image_raw) 실행

준비 점검 (preflight.py, 단계마다 y/n)
  1/4 ROS 2 · 두산 환경 → 2/4 로봇 연결 → 3/4 RealSense 카메라 → 4/4 촬영 위치 · 설정 → 자세 계획 → 촬영 시작 y/n
  - 통과하면 "다음 단계로 갈까요? (y/n)", 실패하면 고치는 방법을 보여주고 "고친 뒤 다시 점검할까요? (y/n)"
  - n 을 고르면 로봇을 움직이지 않고 종료. --yes 면 묻지 않음, --dry-run 은 로봇 · 카메라 단계를 건너뜀

동작
  - 원점을 중심으로 반지름 R의 반구 위 자세들을 만든다.
      고도(elevation) 90° = 바로 위 1장, 그 밖의 고도는 방위각(azimuth) step 간격으로 한 바퀴
  - 각 자세에서 카메라가 원점을 바라보도록 로봇 자세를 계산한다
      기본: 카메라가 TCP 위치 · 방향에 있다고 가정 (TCP Z축 = 카메라 시선 방향)
      --hand-eye 를 주면 T_gripper2camera.npy (손눈 보정값)로 실제 카메라 위치를 반영
  - 이동(amovejx) → 멈춤 대기 → 컬러 · 깊이 저장 → 다음 자세
  - 도달할 수 없는 자세, 특이점 근처 자세는 촬영 전에 미리 빼고 알려준다
      손목(J5≈0°), 팔꿈치 펴짐(J3≈0°), 어깨(TCP 가 base Z축 바로 위) 근처
  - 촬영 중 터미널에 stop · q · 중지 · 정지 를 입력하고 Enter (또는 Ctrl+C)
      → 지금 움직임을 멈추고 수동 모드로 바꿔 직접 교시(콕핏 버튼을 누르고 손으로 이동)를 할 수 있게 한다
        직접 교시가 끝나면 Enter = 그대로 종료, h + Enter = 홈(HOME_POSJ)으로 이동 후 종료
  - 오류로 멈추면 홈으로 간다
  - 촬영이 다 끝나도 홈으로 돌아간다

저장: data/images/<이름>/<YYYYmmdd_HHMMSS>/
  color_000.png, depth_000.png(16bit, mm), meta.json (자세 · 카메라 행렬 · 내부 파라미터)

실행
  cd ws/src/test/다각도촬영
  python3 multiview_capture.py --name 우유 --dry-run                     # 고정 위치(FIXED_CENTER) 사용, 자세만 출력
  python3 multiview_capture.py --name 우유                               # 고정 위치에서 촬영
  python3 multiview_capture.py --name 우유 --radius 300                  # 반지름(카메라 ~ 물건 거리) 지정
  python3 multiview_capture.py --name 우유 --user-coord 101 --dry-run   # 자세만 출력 (로봇 안 움직임)
  python3 multiview_capture.py --name 우유 --user-coord 101
  python3 multiview_capture.py --name 우유 --center 450 0 50            # 좌표계 대신 base 좌표 직접
  python3 multiview_capture.py --name 우유 --user-coord 101 --shots 25   # 장수 지정
  옵션: --radius 300 --elevations 90 60 40 --azimuth-step 45 (또는 --shots N) --target-offset 0
  기본값 장수: 위 1 + 60° 링 8 + 40° 링 8 = 17장
"""
import argparse
import json
import os
import queue
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np

TEST_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(TEST_DIR)))
sys.path.insert(0, TEST_DIR)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import preflight  # noqa: E402  (ROS 를 import 하지 않으므로 source 전에도 불러올 수 있음)
if __name__ == "__main__":
    preflight.ensure_sourced(__file__)   # 이 터미널에서 source 를 안 했으면 source 한 뒤 다시 실행

from common.geometry import CALIB_PATH, load_gripper2cam, matrix_to_posx, posx_to_matrix  # noqa: E402
from preflight import PreflightAbort, ask_yn, run_step  # noqa: E402

# ROS 2 · 두산 모듈은 source 를 안 하면 없다 → 바로 죽지 않고 준비 점검 1단계에서 고치는 방법을 알려준다
try:
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import DR_init
    from common.realsense import ImgNode
    ROS_IMPORT_ERROR = None
except ImportError as _e:
    rclpy = DR_init = ImgNode = SignalHandlerOptions = None
    ROS_IMPORT_ERROR = _e

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 20, 20     # 처음엔 천천히. 동작 확인 후 30
SETTLE_SEC = 0.7          # 멈춘 뒤 흔들림이 가라앉을 때까지
MIN_CAM_HEIGHT = 30.0     # 카메라 · 플랜지가 원점보다 최소 이만큼 위에 있어야 함 (mm)

# 물건을 놓는 고정 위치 (base 좌표 x, y, z mm). --user-coord / --center 를 안 주면 이 값을 쓴다.
# 물건 중심(또는 바닥 중심)에 플랜지를 맞춘 뒤 팬던트의 현재 좌표를 읽어 적는다.
FIXED_CENTER = (450.0, 0.0, 10.0)       # 예: (450.0, 0.0, 50.0)
RADIUS_MM = 290.0         # 반구 반지름 = 카메라(TCP) ~ 물건 중심 거리 mm. --radius 로 덮어씀
MIN_RADIUS_MM = 150.0     # 이보다 가까우면 거부 (RealSense 최소 측정 거리, 충돌 위험)

CAMERA_AT_TCP = True      # True: 카메라 = TCP 라고 가정 (gripper2camera = 단위행렬). --hand-eye 로 끔

HOME_POSJ = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]   # 중지 · 오류 때 돌아갈 자세 (무게측정 JREADY 와 같음)
HOME_VELOCITY, HOME_ACC = 20, 20

# 특이점 여유 (이보다 가까우면 그 자세를 뺀다)
SING_J5_MIN_DEG = 10.0        # 손목 특이점: |J5| 가 0° 근처
SING_J3_MIN_DEG = 10.0        # 팔꿈치 특이점: |J3| 가 0° 근처 (팔이 쭉 펴짐)
SING_SHOULDER_MIN_MM = 100.0  # 어깨 특이점: TCP 가 base Z축에서 이 거리 안
POS_TOL_MM = 5.0              # 이동 뒤 목표와 이만큼 넘게 다르면 도달 실패로 본다

STOP_WORDS = {"stop", "s", "q", "quit", "중지", "정지", "멈춰"}

if DR_init is not None:
    DR_init.__dsr__id = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL


def parse_args():
    p = argparse.ArgumentParser(description="지정 좌표 아래 물건을 여러 각도에서 촬영")
    p.add_argument("--name", help="물건 이름 (저장 폴더 이름). 안 주면 실행할 때 물어봄")
    src = p.add_mutually_exclusive_group(required=False)  # 둘 다 없으면 FIXED_CENTER
    src.add_argument("--user-coord", type=int, help="티칭 팬던트 사용자 좌표계 번호 (원점 = 물건 중심)")
    src.add_argument("--center", type=float, nargs=3, metavar=("X", "Y", "Z"), help="물건 중심 base 좌표 (mm)")
    p.add_argument("--radius", type=float, default=RADIUS_MM,
                   help=f"반구 반지름 = 카메라 ~ 중심 거리 mm (기본 RADIUS_MM={RADIUS_MM:.0f}, 최소 {MIN_RADIUS_MM:.0f})")
    p.add_argument("--elevations", type=float, nargs="+", default=[90.0, 60.0, 40.0], help="고도 각도들 (90 = 바로 위)")
    p.add_argument("--azimuth-step", type=float, default=45.0, help="방위각 간격 deg (기본 45 → 한 바퀴 8장). --shots 를 주면 무시")
    p.add_argument("--shots", type=int, default=None,
                   help="찍을 장수. 고도 90°가 있으면 1장, 나머지를 링(고도)마다 고르게 나눔 (예: 25 → 위 1 + 링 12 · 12)")
    p.add_argument("--target-offset", type=float, default=0.0, help="원점보다 이만큼 위를 바라봄 mm (원점이 바닥이면 물건 높이의 절반)")
    p.add_argument("--out", default=os.path.join(REPO_ROOT, "data", "images"), help="저장 상위 폴더")
    p.add_argument("--hand-eye", action="store_true", help="카메라 = TCP 가정 대신 T_gripper2camera.npy 사용")
    p.add_argument("--dry-run", action="store_true", help="자세만 계산 · 출력하고 움직이지 않음")
    p.add_argument("--yes", action="store_true",
                   help="준비 점검 · 시작 확인 y/n 을 묻지 않음 (점검이 실패하면 그대로 종료)")
    return p.parse_args()


# ---------- 자세 계산 ----------
def look_at_camera(center, elev_deg, azim_deg, radius):
    """카메라가 center를 바라보는 base2cam 4x4. OpenCV 카메라 축: z 앞, x 오른쪽, y 아래."""
    el, az = np.radians(elev_deg), np.radians(azim_deg)
    cam_pos = center + radius * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    z = center - cam_pos
    z /= np.linalg.norm(z)
    x = np.array([-np.sin(az), np.cos(az), 0.0])  # 수평 접선 방향 (z와 항상 직교)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, cam_pos
    return T


def ring_counts(elevations, shots, azimuth_step):
    """고도마다 찍을 장수. shots 가 없으면 360/azimuth_step 장씩, 있으면 위 1장 + 나머지를 고르게."""
    rings = [el for el in elevations if el < 89.9]
    counts = {}
    if shots is None:
        per = max(1, int(round(360.0 / azimuth_step)))
        for el in elevations:
            counts[el] = 1 if el >= 89.9 else per
        return counts
    remaining = shots
    for el in elevations:
        if el >= 89.9:
            counts[el] = 1 if remaining > 0 else 0
            remaining -= counts[el]
    if rings:
        base, extra = divmod(max(remaining, 0), len(rings))
        for k, el in enumerate(rings):
            counts[el] = base + (1 if k < extra else 0)
    return counts


def plan_views(center, args, gripper2cam):
    """[(elev, azim, flange posx)] 목록. 링마다 방향을 번갈아(지그재그) 손목이 크게 돌지 않게 한다."""
    cam2gripper = np.linalg.inv(gripper2cam)
    counts = ring_counts(args.elevations, getattr(args, "shots", None), args.azimuth_step)
    views = []
    reverse = False
    for el in args.elevations:
        n = counts.get(el, 0)
        if n <= 0:
            continue
        if el >= 89.9:
            azims = [0.0]
        else:
            azims = [360.0 * k / n for k in range(n)]
            if reverse:
                azims = azims[::-1]
            reverse = not reverse
        for az in azims:
            base2cam = look_at_camera(center, el, az, args.radius)
            base2gripper = base2cam @ cam2gripper
            if min(base2cam[2, 3], base2gripper[2, 3]) < center[2] + MIN_CAM_HEIGHT:
                print(f"  건너뜀: 고도 {el:.0f}° 방위 {az:.0f}° (너무 낮음)")
                continue
            if np.hypot(base2gripper[0, 3], base2gripper[1, 3]) < SING_SHOULDER_MIN_MM:
                print(f"  건너뜀: 고도 {el:.0f}° 방위 {az:.0f}° (어깨 특이점: TCP 가 base Z축 근처)")
                continue
            views.append((float(el), float(az), matrix_to_posx(base2gripper)))
    return views


# ---------- 로봇 · 카메라 ----------
class StopRequested(Exception):
    """사용자가 중지를 입력함."""


class Dsr:
    def __init__(self, node):
        from DSR_ROBOT2 import (DR_AVOID, DR_QSTOP, DR_STATE_IDLE, amovejx, check_motion, get_current_posj,
                                get_current_posx, get_solution_space, get_user_cart_coord, ikin, movej,
                                set_robot_mode, set_singularity_handling)
        from DRFC import ROBOT_MODE_AUTONOMOUS, ROBOT_MODE_MANUAL
        self.set_robot_mode = set_robot_mode
        self.ROBOT_MODE_AUTONOMOUS, self.ROBOT_MODE_MANUAL = ROBOT_MODE_AUTONOMOUS, ROBOT_MODE_MANUAL
        from DR_common2 import posj, posx
        from dsr_msgs2.srv import MoveStop
        self.get_current_posx, self.get_current_posj = get_current_posx, get_current_posj
        self.get_solution_space, self.get_user_cart_coord = get_solution_space, get_user_cart_coord
        self.amovejx, self.movej, self.check_motion, self.ikin = amovejx, movej, check_motion, ikin
        self.set_singularity_handling, self.DR_AVOID = set_singularity_handling, DR_AVOID
        self.DR_QSTOP, self.DR_STATE_IDLE = DR_QSTOP, DR_STATE_IDLE
        self.posx, self.posj = posx, posj
        self.node = node
        # DSR_ROBOT2 에 stop() 래퍼가 없어서 move_stop 서비스를 직접 부른다
        self._stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
        self._MoveStop = MoveStop

    def move_stop(self):
        if not self._stop_cli.wait_for_service(timeout_sec=1.0):
            print("  move_stop 서비스 없음")
            return
        req = self._MoveStop.Request()
        req.stop_mode = self.DR_QSTOP
        future = self._stop_cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)

    def wait_motion(self, stop_event, timeout=60.0):
        """비동기 이동이 끝날 때까지 기다린다. 기다리는 동안 중지 입력을 확인."""
        t0 = time.monotonic()
        while True:
            if stop_event.is_set():
                self.move_stop()
                raise StopRequested
            busy = self.check_motion() != self.DR_STATE_IDLE
            if not busy and time.monotonic() - t0 > 0.3:   # 시작 직후 IDLE 은 무시
                return True
            if time.monotonic() - t0 > timeout:
                self.move_stop()
                return False
            time.sleep(0.05)

    def go_home(self):
        print(f"홈으로 이동: {HOME_POSJ}")
        try:
            self.move_stop()
            time.sleep(0.5)
            self.set_robot_mode(self.ROBOT_MODE_AUTONOMOUS)   # 수동 모드에서는 이동 명령이 안 먹음
            time.sleep(0.3)
            self.movej(self.posj(HOME_POSJ), vel=HOME_VELOCITY, acc=HOME_ACC)
            print("홈 도착")
        except KeyboardInterrupt:
            self.move_stop()
            print("홈 이동도 중단함 (로봇이 그 자리에 멈춤)")

    def direct_teach(self, input_q):
        """멈춘 뒤 수동 모드로 바꿔 직접 교시를 허용한다. Enter 로 끝, h + Enter 면 홈으로."""
        self.move_stop()
        time.sleep(0.5)
        if self.set_robot_mode(self.ROBOT_MODE_MANUAL) != 0:
            print("수동 모드 전환 실패 → 팬던트에서 직접 수동 모드로 바꾸세요")
        print("\n=== 직접 교시 가능 (수동 모드) ===")
        print("  손목 콕핏의 직접 교시 버튼을 누른 채로 로봇을 손으로 움직이세요")
        print("  끝나면  Enter = 그대로 종료  /  h + Enter = 홈으로 이동 후 종료")
        try:
            line = input_q.get()
        except KeyboardInterrupt:
            print("\n종료 (로봇은 수동 모드 그대로)")
            return
        if line.strip().lower() in ("h", "home", "홈"):
            self.go_home()
        else:
            print("종료 (로봇은 수동 모드 그대로. 다음 촬영을 시작하면 자동 모드로 바뀜)")


def start_stop_listener():
    """터미널 입력을 따로 읽는다. 촬영 중에 중지 단어가 오면 event 를 켜고,
    중지된 뒤의 입력(직접 교시 끝 Enter 등)은 queue 로 넘긴다."""
    stop_event = threading.Event()
    input_q = queue.Queue()

    def listen():
        while True:
            try:
                line = sys.stdin.readline()
            except (OSError, ValueError):
                return
            if not line:
                return
            if stop_event.is_set():
                input_q.put(line)
            elif line.strip().lower() in STOP_WORDS:
                print("\n중지 입력됨 → 멈추고 직접 교시 모드로 바꿉니다")
                stop_event.set()

    threading.Thread(target=listen, daemon=True).start()
    return stop_event, input_q


def filter_singular(dsr, views, sol):
    """역기구학으로 관절값을 구해 도달 불가 · 특이점 근처 자세를 뺀다."""
    ok = []
    for el, az, pose in views:
        q = dsr.ikin(dsr.posx(pose), sol)
        tag = f"고도 {el:.0f}° 방위 {az:.0f}°"
        # ROS 2 의 float64[6] 응답은 numpy 배열로 온다. 실패하면 -1 또는 전부 0
        try:
            q = np.asarray(q, dtype=float).ravel()
        except (TypeError, ValueError):
            q = np.zeros(0)
        if q.size < 6 or np.allclose(q, 0.0):
            print(f"  건너뜀: {tag} (역기구학 해 없음 → 도달 불가)")
            continue
        q = q[:6].tolist()
        if abs(q[4]) < SING_J5_MIN_DEG:
            print(f"  건너뜀: {tag} (손목 특이점 J5={q[4]:.1f}°)")
            continue
        if abs(q[2]) < SING_J3_MIN_DEG:
            print(f"  건너뜀: {tag} (팔꿈치 특이점 J3={q[2]:.1f}°)")
            continue
        ok.append((el, az, pose))
    return ok


def center_from_user_coord(dsr, coord_id):
    ret = dsr.get_user_cart_coord(coord_id)
    if not isinstance(ret, tuple) or len(ret) != 2 or not isinstance(ret[0], (list, tuple)):
        raise RuntimeError(f"사용자 좌표계 {coord_id} 를 읽지 못함 (팬던트에 등록됐는지 확인): {ret}")
    pos, ref = ret
    if ref not in (0, None):
        print(f"주의: 좌표계 {coord_id} 의 기준(ref)이 base(0)가 아님: ref={ref}. 원점 값을 base 좌표로 간주함")
    print(f"사용자 좌표계 {coord_id} 원점: {[round(v, 1) for v in pos[:3]]}")
    return np.array(pos[:3], dtype=float)


def fresh_frames(img_node, timeout=3.0):
    """멈춘 뒤 새로 들어온 컬러 · 깊이 프레임 (이동 중 찍힌 프레임을 버림)."""
    old = img_node.get_color_frame_stamp()
    deadline = time.monotonic() + timeout
    new_count = 0
    while time.monotonic() < deadline:
        rclpy.spin_once(img_node, timeout_sec=0.05)
        stamp = img_node.get_color_frame_stamp()
        if stamp is not None and stamp != old:
            new_count += 1
            old = stamp
            if new_count >= 2:
                break
    return img_node.get_color_frame(), img_node.get_depth_frame()


def capture(dsr, views, args, center, gripper2cam, sol, stop_event, img_node):
    """img_node 는 준비 점검 3단계에서 camera_info · 프레임을 받은 것을 그대로 쓴다."""

    out_dir = os.path.join(args.out, args.name.replace("/", "_"), datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out_dir, exist_ok=True)
    meta = {
        "name": args.name,
        "center_base_mm": center.tolist(),
        "user_coord": args.user_coord,
        "radius_mm": args.radius,
        "intrinsics": img_node.get_camera_intrinsic(),
        "camera_at_tcp": bool(np.allclose(gripper2cam, np.eye(4))),
        "gripper2camera": gripper2cam.tolist(),
        "shots": [],
    }
    meta_path = os.path.join(out_dir, "meta.json")

    for i, (el, az, pose) in enumerate(views):
        if stop_event.is_set():
            raise StopRequested
        print(f"[{i + 1}/{len(views)}] 고도 {el:.0f}° 방위 {az:.0f}°")
        ret = dsr.amovejx(dsr.posx(pose), vel=VELOCITY, acc=ACC, sol=sol)
        if isinstance(ret, int) and ret < 0:
            print("  이동 명령 실패 → 건너뜀")
            continue
        if not dsr.wait_motion(stop_event):
            print("  이동 시간 초과 → 건너뜀")
            continue
        actual = list(dsr.get_current_posx()[0])
        err = float(np.linalg.norm(np.array(actual[:3]) - np.array(pose[:3])))
        if err > POS_TOL_MM:
            print(f"  목표에 도달 못함 (오차 {err:.1f} mm, 특이점 · 제한 가능성) → 건너뜀")
            continue
        time.sleep(SETTLE_SEC)
        if stop_event.is_set():
            raise StopRequested
        color, depth = fresh_frames(img_node)
        if color is None:
            print("  컬러 프레임 없음 → 건너뜀")
            continue
        idx = len(meta["shots"])
        cv2.imwrite(os.path.join(out_dir, f"color_{idx:03d}.png"), color)
        depth_file = None
        if depth is not None:
            depth_file = f"depth_{idx:03d}.png"
            cv2.imwrite(os.path.join(out_dir, depth_file), depth.astype(np.uint16))
        meta["shots"].append({
            "index": idx,
            "elevation_deg": el,
            "azimuth_deg": az,
            "color": f"color_{idx:03d}.png",
            "depth": depth_file,
            "planned_posx": [round(v, 3) for v in pose],
            "robot_posx": [round(float(v), 3) for v in actual],
            "base2camera": (posx_to_matrix(actual) @ gripper2cam).round(4).tolist(),
            "taken_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        })
        with open(meta_path, "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)

    print(f"\n{len(meta['shots'])}/{len(views)}장 저장 → {out_dir}")


def main():
    args = parse_args()
    try:
        while not (args.name or "").strip():
            args.name = input("찍을 물건 이름 (저장 폴더 이름, 예: 우유): ").strip()
    except (KeyboardInterrupt, EOFError):
        print("\n중단")
        return
    args.name = args.name.strip()
    if args.shots is None and not args.yes:
        default_counts = ring_counts(args.elevations, None, args.azimuth_step)
        default_desc = " + ".join(f"{el:.0f}° {n}장" for el, n in default_counts.items() if n > 0)
        default_total = sum(default_counts.values())
        try:
            while True:
                ans = input(f"찍을 장수 (Enter = 기본 {default_total}장: {default_desc}): ").strip()
                if not ans:
                    break
                if ans.isdigit() and int(ans) >= 1:
                    args.shots = int(ans)
                    break
                print("  1 이상의 숫자를 입력하세요 (기본값은 그냥 Enter)")
        except (KeyboardInterrupt, EOFError):
            print("\n중단")
            return
        if args.shots is not None:
            counts = ring_counts(args.elevations, args.shots, args.azimuth_step)
            print("  → " + " + ".join(f"{el:.0f}° {n}장" for el, n in counts.items() if n > 0))
    if args.radius < MIN_RADIUS_MM:
        print(f"반지름 {args.radius:.0f} mm 는 너무 가까움 (최소 {MIN_RADIUS_MM:.0f} mm)")
        return
    camera_at_tcp = CAMERA_AT_TCP and not args.hand_eye

    if args.user_coord is None and args.center is None:
        if FIXED_CENTER is None:
            print("FIXED_CENTER 가 비어 있음: 파일 위쪽에 물건 위치를 적거나 --center / --user-coord 를 주세요")
            return
        args.center = list(FIXED_CENTER)
        print(f"고정 위치 사용: {args.center}")

    # dry-run 은 로봇을 안 움직이므로 점검 결과만 보여주고 y/n 은 묻지 않는다
    auto_yes = args.yes or args.dry_run
    need_robot = not (args.dry_run and args.center is not None)
    node = img_node = dsr = None
    try:
        # 1. ROS 2 · 두산 환경
        run_step("1/4 ROS 2 · 두산 환경",
                 lambda: preflight.check_environment(need_robot, ROS_IMPORT_ERROR if need_robot else None),
                 auto_yes, retry_possible=False)   # source 는 실행 중인 프로그램에 적용 안 됨

        if need_robot:
            # Ctrl+C 때 rclpy 가 먼저 꺼지지 않게 해서, 멈춤 · 홈 이동 서비스를 부를 수 있게 한다
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("multiview_capture", namespace=ROBOT_ID)
            DR_init.__dsr__node = node
            # 2. 로봇 연결 (DSR_ROBOT2 는 서비스가 없으면 영원히 기다리므로 import 전에 확인)
            run_step("2/4 로봇 연결", lambda: preflight.check_robot(node), auto_yes)
            dsr = Dsr(node)

        if not args.dry_run:
            # 3. RealSense
            img_node = ImgNode()
            run_step("3/4 RealSense 카메라", lambda: preflight.check_camera(img_node), auto_yes)

        if args.user_coord is not None:
            center = center_from_user_coord(dsr, args.user_coord)
        else:
            center = np.array(args.center, dtype=float)
        center = center + np.array([0.0, 0.0, args.target_offset])

        # 4. 촬영 위치 · 설정
        run_step("4/4 촬영 위치 · 설정",
                 lambda: preflight.check_setup(center, args, camera_at_tcp, CALIB_PATH), auto_yes)
        gripper2cam = np.eye(4) if camera_at_tcp else load_gripper2cam()

        views = plan_views(center, args, gripper2cam)
        sol = None
        if dsr is not None:
            # 모든 자세를 같은 해(자세 형태)로 풀어 관절이 크게 뒤집히지 않게 한다
            sol = dsr.get_solution_space(dsr.get_current_posj())
            views = filter_singular(dsr, views, sol)
        counts = ring_counts(args.elevations, args.shots, args.azimuth_step)
        plan = " + ".join(f"{el:.0f}° {n}장" for el, n in counts.items() if n > 0)
        print(f"\n=== 자세 계획 ===")
        print(f"바라볼 점(base): {center.round(1).tolist()}, 반지름 {args.radius:.0f} mm")
        print(f"촬영 계획: {plan} = {sum(counts.values())}장 → 실제 가능한 자세 {len(views)}장")
        for el, az, pose in views:
            print(f"  고도 {el:5.1f}° 방위 {az:5.1f}° → posx {[round(v, 1) for v in pose]}")
        if args.dry_run:
            return
        if not views:
            print("가능한 자세가 없음 → --radius, --elevations, 물건 위치를 바꿔 보세요")
            return
        if not ask_yn("이 자세들로 촬영을 시작할까요? 주변에 사람 · 장애물이 없는지 확인", args.yes):
            print("촬영 취소")
            return
        dsr.set_robot_mode(dsr.ROBOT_MODE_AUTONOMOUS)   # 이전 실행에서 수동 모드로 끝났을 수 있음
        try:
            dsr.set_singularity_handling(dsr.DR_AVOID)   # 혹시 특이점에 가까워지면 회피 동작
        except Exception as e:  # noqa: BLE001
            print(f"주의: 특이점 처리 모드 설정 실패: {e}")
        stop_event, input_q = start_stop_listener()
        print("촬영 중 멈추려면 stop (또는 중지) 입력 후 Enter, 또는 Ctrl+C → 멈춘 뒤 직접 교시 가능")
        try:
            capture(dsr, views, args, center, gripper2cam, sol, stop_event, img_node)
            print("촬영 완료 → 홈으로 돌아갑니다")
            dsr.go_home()
        except StopRequested:
            dsr.direct_teach(input_q)
        except KeyboardInterrupt:
            print("\nCtrl+C → 멈추고 직접 교시 모드로 바꿉니다")
            stop_event.set()   # 이후 입력은 queue 로
            dsr.direct_teach(input_q)
        except Exception as e:  # noqa: BLE001
            print(f"\n오류: {e} → 멈추고 홈으로 돌아갑니다")
            dsr.go_home()
            raise
    except PreflightAbort as e:
        print(f"\n준비 점검에서 멈춤: {e} (로봇은 움직이지 않았음)")
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        if img_node is not None:
            img_node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
