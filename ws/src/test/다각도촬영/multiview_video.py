"""물건 주위를 고도별로 원을 그리며 돌면서 영상(컬러 mp4 + 깊이 png + 프레임별 자세)을 찍는다 (테스트 스크립트).

multiview_capture.py(사진)의 영상판. 준비 · 좌표계 · 중지 방법은 같다.

준비
  - 티칭 팬던트 사용자 좌표계(원점 = 물건 중심) 또는 --center X Y Z 또는 FIXED_CENTER (multiview_capture.py 의 값)
  - 로봇 bringup(roboton), RealSense(realsense). 이 터미널의 source 는 자동으로 한다

준비 점검 (단계마다 y/n)
  1/5 ROS 2 · 두산 환경 → 2/5 로봇 연결 → 3/5 RealSense → 4/5 관절값 토픽 → 5/5 촬영 위치 · 설정
  → 링(고도)별 경로 계획 → 촬영 시작 y/n

동작
  - 고도(기본 60° · 40°)마다 물건 중심을 바라보며 반지름 R 원을 --sweep(기본 360°) 만큼 돈다
  - 링 경로는 --step(기본 10°) 간격 자세를 역기구학으로 풀어 관절 공간 스플라인(amovesj, 시간 --ring-sec)으로 이어 움직인다
    관절값은 앞 자세와 이어지게 ±360° 를 맞추고, 특이점 근처 · 도달 불가 · 관절이 크게 튀는 링은 통째로 뺀다
  - 링 시작점까지는 멈춘 채 이동 → 흔들림이 가라앉으면 녹화 시작 → 한 바퀴 → 녹화 끝 (링 사이 이동은 녹화 안 함)
  - 링마다 방향을 번갈아(지그재그) 손목 케이블이 한쪽으로 계속 꼬이지 않게 한다
  - 촬영 중 stop · 중지 + Enter 또는 Ctrl+C → 멈추고 직접 교시 (그때까지 찍은 것은 저장됨)
  - 다 끝나거나 오류면 홈(HOME_POSJ)으로

저장: data/videos/<이름>/<YYYYmmdd_HHMMSS>/
  ring_00_el60.mp4            컬러 영상 (--fps)
  ring_00_el60_depth/000000.png  깊이 16bit mm (영상 프레임과 1:1, 같은 번호)
  meta.json                   내부 파라미터 + 프레임별 시각 · 관절값 · 로봇 posx · base2camera
용량: 깊이 png 가 1장 약 0.3 ~ 1 MB → 기본(10 fps, 30 초 × 2 링 = 600 프레임)이면 수백 MB

실행
  cd ws/src/test/다각도촬영
  python3 multiview_video.py                                # 이름 · 한 바퀴 시간을 물어봄
  python3 multiview_video.py --name 우유 --dry-run           # 경로 계획만 (로봇 연결 필요: 역기구학)
  python3 multiview_video.py --name 우유 --user-coord 101 --ring-sec 40 --fps 15
  옵션: --radius --elevations 60 40 --sweep 360 --step 10 --ring-sec 30 --fps 10 --target-offset 0 --hand-eye --yes
"""
import argparse
import json
import os
import sys
import time
from collections import deque
from datetime import datetime

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TEST_DIR = os.path.dirname(HERE)
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(TEST_DIR)))
sys.path.insert(0, TEST_DIR)
sys.path.insert(0, HERE)

import preflight  # noqa: E402
if __name__ == "__main__":
    preflight.ensure_sourced(__file__)

from common.geometry import CALIB_PATH, load_gripper2cam, matrix_to_posx, posx_to_matrix  # noqa: E402
from preflight import PreflightAbort, ask_yn, run_step  # noqa: E402
import multiview_capture as mc  # noqa: E402  (상수 · 자세 계산 · Dsr · 중지 처리 재사용)

try:
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from common.realsense import ImgNode
except ImportError:
    rclpy = SignalHandlerOptions = JointState = ImgNode = None

ROBOT_ID = mc.ROBOT_ID
JOINT_STATES_TOPIC = f"/{ROBOT_ID}/joint_states"
JOINT_NAMES = [f"joint_{i}" for i in range(1, 7)]
JOINT_LIMIT_DEG = [360.0, 360.0, 150.0, 360.0, 360.0, 360.0]   # M0609 관절 범위 (±)
MAX_JOINT_JUMP_DEG = 40.0     # 이웃한 경로 자세 사이 관절 변화가 이보다 크면 자세가 뒤집힌 것 → 그 링을 뺌
MAX_JOINT_SPEED_DEG = 30.0    # 한 바퀴 동안 관절 평균 속도 상한. 넘으면 --ring-sec 를 늘리라고 안내
MAX_SPLINE_POINTS = 100       # movesj 경유점 최대 개수 (두산 제한)
RING_SEC = 30.0               # 한 바퀴 시간 기본값
VIDEO_FPS = 10.0              # 저장 fps 기본값 (카메라 30 fps 에서 골라 씀)
POSE_MATCH_MS = 50.0          # 프레임 시각과 관절값 시각 차이가 이보다 크면 meta 에 경고 표시


def parse_args():
    p = argparse.ArgumentParser(description="물건 주위를 고도별로 돌며 영상(컬러 + 깊이 + 자세) 촬영")
    p.add_argument("--name", help="물건 이름 (저장 폴더 이름). 안 주면 실행할 때 물어봄")
    src = p.add_mutually_exclusive_group(required=False)
    src.add_argument("--user-coord", type=int, help="티칭 팬던트 사용자 좌표계 번호 (원점 = 물건 중심)")
    src.add_argument("--center", type=float, nargs=3, metavar=("X", "Y", "Z"), help="물건 중심 base 좌표 (mm)")
    p.add_argument("--radius", type=float, default=mc.RADIUS_MM, help=f"카메라 ~ 중심 거리 mm (기본 {mc.RADIUS_MM:.0f})")
    p.add_argument("--elevations", type=float, nargs="+", default=[60.0, 40.0], help="링 고도들 (기본 60 40)")
    p.add_argument("--sweep", type=float, default=360.0, help="한 링에서 도는 각도 deg (기본 360)")
    p.add_argument("--step", type=float, default=10.0, help="경로 자세 간격 deg (기본 10)")
    p.add_argument("--ring-sec", type=float, default=None, help=f"한 바퀴 시간 초 (기본 {RING_SEC:.0f}). 안 주면 물어봄")
    p.add_argument("--fps", type=float, default=VIDEO_FPS, help=f"저장 fps (기본 {VIDEO_FPS:.0f}, 카메라 fps 이하)")
    p.add_argument("--target-offset", type=float, default=0.0, help="원점보다 이만큼 위를 바라봄 mm")
    p.add_argument("--out", default=os.path.join(REPO_ROOT, "data", "videos"), help="저장 상위 폴더")
    p.add_argument("--hand-eye", action="store_true", help="카메라 = TCP 가정 대신 T_gripper2camera.npy 사용")
    p.add_argument("--dry-run", action="store_true", help="경로만 계산 · 출력하고 움직이지 않음")
    p.add_argument("--yes", action="store_true", help="질문 · y/n 을 묻지 않음 (점검 실패 시 종료)")
    return p.parse_args()


def ask_inputs(args):
    """이름 · 한 바퀴 시간을 안 줬으면 물어본다. 중단하면 False."""
    try:
        while not (args.name or "").strip():
            if args.yes:
                print("--yes 로 실행할 때는 --name 이 필요합니다")
                return False
            args.name = input("찍을 물건 이름 (저장 폴더 이름, 예: 우유): ").strip()
        args.name = args.name.strip()
        if args.ring_sec is None:
            args.ring_sec = RING_SEC
            if not args.yes:
                while True:
                    ans = input(f"한 바퀴 도는 시간 초 (Enter = 기본 {RING_SEC:.0f}초, 길수록 천천히): ").strip()
                    if not ans:
                        break
                    try:
                        v = float(ans)
                    except ValueError:
                        v = 0
                    if v >= 5:
                        args.ring_sec = v
                        break
                    print("  5 이상의 숫자를 입력하세요 (기본값은 그냥 Enter)")
    except (KeyboardInterrupt, EOFError):
        print("\n중단")
        return False
    return True


# ---------- 경로 계획 ----------
def ring_azimuths(sweep, step, reverse):
    n = max(2, int(np.ceil(abs(sweep) / step)) + 1)
    n = min(n, MAX_SPLINE_POINTS)
    az = np.linspace(0.0, sweep, n)
    return az[::-1] if reverse else az


def unwrap_to(q, prev):
    """q 의 각 관절을 ±360° 바꿔 prev 와 가장 가깝게 (범위 안에서만)."""
    q = list(q)
    for j in range(6):
        best = q[j]
        for k in (-1, 1):
            cand = q[j] + 360.0 * k
            if abs(cand) <= JOINT_LIMIT_DEG[j] and abs(cand - prev[j]) < abs(best - prev[j]):
                best = cand
        q[j] = best
    return q


def plan_rings(dsr, center, args, gripper2cam, sol, start_q):
    """링마다 [(azim, posx, q)] 경로. 못 쓰는 링은 이유와 함께 뺀다."""
    cam2gripper = np.linalg.inv(gripper2cam)
    rings = []
    prev_q = list(start_q)
    reverse = False
    for el in args.elevations:
        if el >= 89.9:
            print(f"  건너뜀: 고도 {el:.0f}° (바로 위는 원이 아님)")
            continue
        path, reason = [], None
        for az in ring_azimuths(args.sweep, args.step, reverse):
            base2cam = mc.look_at_camera(center, el, az, args.radius)
            base2gripper = base2cam @ cam2gripper
            if min(base2cam[2, 3], base2gripper[2, 3]) < center[2] + mc.MIN_CAM_HEIGHT:
                reason = f"방위 {az:.0f}° 너무 낮음"
                break
            if np.hypot(base2gripper[0, 3], base2gripper[1, 3]) < mc.SING_SHOULDER_MIN_MM:
                reason = f"방위 {az:.0f}° 어깨 특이점"
                break
            pose = matrix_to_posx(base2gripper)
            if dsr is None:
                path.append((float(az), pose, None))
                continue
            try:
                q = np.asarray(dsr.ikin(dsr.posx(pose), sol), dtype=float).ravel()
            except (TypeError, ValueError):
                q = np.zeros(0)
            if q.size < 6 or np.allclose(q, 0.0):
                reason = f"방위 {az:.0f}° 역기구학 해 없음"
                break
            q = unwrap_to(q[:6].tolist(), path[-1][2] if path else prev_q)
            if abs(q[4]) < mc.SING_J5_MIN_DEG:
                reason = f"방위 {az:.0f}° 손목 특이점 J5={q[4]:.1f}°"
                break
            if abs(q[2]) < mc.SING_J3_MIN_DEG:
                reason = f"방위 {az:.0f}° 팔꿈치 특이점 J3={q[2]:.1f}°"
                break
            if path and max(abs(a - b) for a, b in zip(q, path[-1][2])) > MAX_JOINT_JUMP_DEG:
                reason = f"방위 {az:.0f}° 관절이 크게 튐 (자세 뒤집힘)"
                break
            if any(abs(v) > lim for v, lim in zip(q, JOINT_LIMIT_DEG)):
                reason = f"방위 {az:.0f}° 관절 범위 밖"
                break
            path.append((float(az), pose, q))
        if reason:
            print(f"  건너뜀: 고도 {el:.0f}° 링 ({reason}) → --radius / --sweep / 물건 위치를 바꿔 보세요")
            continue
        if dsr is not None:
            travel = max(abs(path[-1][2][j] - path[0][2][j]) for j in range(6))
            speed = travel / args.ring_sec
            if speed > MAX_JOINT_SPEED_DEG:
                need = travel / MAX_JOINT_SPEED_DEG
                print(f"  건너뜀: 고도 {el:.0f}° 링 (관절 평균 {speed:.0f}°/s 너무 빠름 → --ring-sec {need:.0f} 이상)")
                continue
            prev_q = path[-1][2]
        rings.append((float(el), path))
        reverse = not reverse
    return rings


# ---------- 녹화 노드 ----------
class RecNode(ImgNode if ImgNode is not None else object):
    """ImgNode(컬러 · 깊이 · camera_info) + 관절값. 녹화 중이면 프레임을 fps 에 맞춰 저장한다."""

    def __init__(self):
        super().__init__()
        self.joints = deque(maxlen=400)   # (stamp_s, [deg x6]) 100 Hz 기준 약 4초
        self.joint_count = 0
        self.depth_buf = deque(maxlen=10)  # (stamp_s, depth)
        self.create_subscription(JointState, JOINT_STATES_TOPIC, self.joint_callback, 50)
        self.writer = None

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def joint_callback(self, msg):
        try:
            idx = [list(msg.name).index(n) for n in JOINT_NAMES]
            deg = [float(np.degrees(msg.position[i])) for i in idx]
        except (ValueError, IndexError):
            return
        self.joints.append((self._stamp(msg), deg))
        self.joint_count += 1

    def latest_joints(self):
        if not self.joints:
            return None
        t, q = self.joints[-1]
        return t, q, JOINT_NAMES

    def depth_callback(self, msg):
        super().depth_callback(msg)
        self.depth_buf.append((self._stamp(msg), self.depth_frame))

    def color_callback(self, msg):
        super().color_callback(msg)
        if self.writer is not None:
            self.writer.on_color(self._stamp(msg), self.color_frame)

    def nearest(self, buf, t):
        if not buf:
            return None, None
        st, val = min(buf, key=lambda item: abs(item[0] - t))
        return val, (st - t) * 1000.0


class RingWriter:
    """한 링의 mp4 · 깊이 png · 프레임 목록."""

    def __init__(self, node, out_dir, prefix, fps):
        self.node, self.out_dir, self.prefix, self.fps = node, out_dir, prefix, fps
        self.depth_dir = os.path.join(out_dir, f"{prefix}_depth")
        os.makedirs(self.depth_dir, exist_ok=True)
        self.video = None
        self.frames = []
        self.last_t = None

    def on_color(self, t, color):
        if self.last_t is not None and t - self.last_t < 1.0 / self.fps - 0.005:
            return
        self.last_t = t
        if self.video is None:
            h, w = color.shape[:2]
            path = os.path.join(self.out_dir, f"{self.prefix}.mp4")
            self.video = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            if not self.video.isOpened():
                raise RuntimeError(f"영상 파일을 열 수 없음: {path}")
        idx = len(self.frames)
        self.video.write(color)
        depth, depth_dt = self.node.nearest(self.node.depth_buf, t)
        depth_file = None
        if depth is not None:
            depth_file = f"{self.prefix}_depth/{idx:06d}.png"
            cv2.imwrite(os.path.join(self.out_dir, depth_file), depth.astype(np.uint16))
        q, q_dt = self.node.nearest(self.node.joints, t)
        self.frames.append({
            "index": idx,
            "stamp": round(t, 4),
            "depth": depth_file,
            "depth_dt_ms": None if depth_dt is None else round(depth_dt, 1),
            "joints_deg": None if q is None else [round(v, 3) for v in q],
            "pose_dt_ms": None if q_dt is None else round(q_dt, 1),
        })

    def close(self):
        if self.video is not None:
            self.video.release()


# ---------- 로봇 ----------
class VideoDsr(mc.Dsr):
    def __init__(self, node):
        super().__init__(node)
        from DSR_ROBOT2 import amovej, amovesj, fkin
        self.amovej, self.amovesj, self.fkin = amovej, amovesj, fkin


def spin_while_moving(dsr, rec_node, stop_event, timeout):
    """이동이 끝날 때까지 카메라 · 관절값을 받으며 기다린다 (녹화는 RecNode.writer 가 있을 때만)."""
    t0 = time.monotonic()
    next_check = t0 + 0.3          # 시작 직후 IDLE 은 무시
    while True:
        rclpy.spin_once(rec_node, timeout_sec=0.01)
        if stop_event.is_set():
            dsr.move_stop()
            raise mc.StopRequested
        now = time.monotonic()
        if now >= next_check:
            if dsr.check_motion() == dsr.DR_STATE_IDLE:
                return True
            next_check = now + 0.1
        if now - t0 > timeout:
            dsr.move_stop()
            return False


def settle(rec_node, sec):
    t_end = time.monotonic() + sec
    while time.monotonic() < t_end:
        rclpy.spin_once(rec_node, timeout_sec=0.01)


def record(dsr, rec_node, rings, args, center, gripper2cam, stop_event):
    out_dir = os.path.join(args.out, args.name.replace("/", "_"), datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out_dir, exist_ok=True)
    meta = {
        "name": args.name,
        "center_base_mm": center.tolist(),
        "user_coord": args.user_coord,
        "radius_mm": args.radius,
        "ring_sec": args.ring_sec,
        "fps": args.fps,
        "intrinsics": rec_node.get_camera_intrinsic(),
        "camera_at_tcp": bool(np.allclose(gripper2cam, np.eye(4))),
        "gripper2camera": gripper2cam.tolist(),
        "joint_states_topic": JOINT_STATES_TOPIC,
        "rings": [],
    }
    meta_path = os.path.join(out_dir, "meta.json")

    def save_meta():
        with open(meta_path, "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)

    try:
        for r, (el, path) in enumerate(rings):
            prefix = f"ring_{r:02d}_el{el:.0f}"
            print(f"\n[링 {r + 1}/{len(rings)}] 고도 {el:.0f}°: 시작점으로 이동")
            ret = dsr.amovej(dsr.posj(path[0][2]), vel=mc.VELOCITY, acc=mc.ACC)
            if (isinstance(ret, int) and ret < 0) or not spin_while_moving(dsr, rec_node, stop_event, 60.0):
                print("  시작점 이동 실패 → 이 링 건너뜀")
                continue
            settle(rec_node, mc.SETTLE_SEC)
            writer = RingWriter(rec_node, out_dir, prefix, args.fps)
            ring_meta = {"elevation_deg": el, "video": f"{prefix}.mp4", "depth_dir": f"{prefix}_depth",
                         "azimuth_start_deg": path[0][0], "azimuth_end_deg": path[-1][0],
                         "planned_joints_deg": [[round(v, 3) for v in q] for _, _, q in path],
                         "complete": False, "frames": writer.frames}
            meta["rings"].append(ring_meta)
            print(f"  녹화 시작 → {args.ring_sec:.0f}초 동안 {path[0][0]:.0f}° → {path[-1][0]:.0f}°")
            rec_node.writer = writer
            try:
                ret = dsr.amovesj([dsr.posj(q) for _, _, q in path], time=args.ring_sec)
                if isinstance(ret, int) and ret < 0:
                    print("  경로 이동 명령 실패 → 이 링 건너뜀")
                    continue
                ok = spin_while_moving(dsr, rec_node, stop_event, args.ring_sec + 30.0)
                ring_meta["complete"] = bool(ok)
                if not ok:
                    print("  경로 이동 시간 초과 → 멈춤")
            except BaseException:
                dsr.move_stop()   # Ctrl+C 등: 자세 계산 · 저장보다 먼저 로봇을 멈춘다
                raise
            finally:
                rec_node.writer = None
                writer.close()
                add_poses(dsr, writer.frames, gripper2cam)
                save_meta()
                print(f"  {len(writer.frames)} 프레임 저장 ({prefix}.mp4)")
    finally:
        save_meta()
        n = sum(len(rm["frames"]) for rm in meta["rings"])
        print(f"\n링 {len(meta['rings'])}개, 프레임 {n}개 저장 → {out_dir}")


def add_poses(dsr, frames, gripper2cam):
    """녹화가 끝난 뒤(로봇이 멈춘 뒤) 관절값 → posx (정기구학) → base2camera 를 붙인다."""
    late = 0
    for fr in frames:
        if fr["joints_deg"] is None:
            continue
        if fr["pose_dt_ms"] is not None and abs(fr["pose_dt_ms"]) > POSE_MATCH_MS:
            late += 1
        try:
            x = dsr.fkin(dsr.posj(fr["joints_deg"]))
            x = [float(v) for v in list(x)[:6]]
        except Exception:  # noqa: BLE001
            continue
        fr["robot_posx"] = [round(v, 3) for v in x]
        fr["base2camera"] = (posx_to_matrix(x) @ gripper2cam).round(4).tolist()
    if late:
        print(f"  주의: {late} 프레임은 관절값 시각 차이가 {POSE_MATCH_MS:.0f} ms 넘음 (meta 의 pose_dt_ms)")


def main():
    args = parse_args()
    if args.radius < mc.MIN_RADIUS_MM:
        print(f"반지름 {args.radius:.0f} mm 는 너무 가까움 (최소 {mc.MIN_RADIUS_MM:.0f} mm)")
        return
    if args.step <= 0 or args.fps <= 0:
        print("--step, --fps 는 0 보다 커야 합니다")
        return
    if not ask_inputs(args):
        return
    camera_at_tcp = mc.CAMERA_AT_TCP and not args.hand_eye
    if args.user_coord is None and args.center is None:
        args.center = list(mc.FIXED_CENTER)
        print(f"고정 위치 사용: {args.center}")

    auto_yes = args.yes or args.dry_run
    node = rec_node = dsr = None
    try:
        # 역기구학으로 경로를 검사하므로 --dry-run 도 로봇 연결이 필요하다
        run_step("1/5 ROS 2 · 두산 환경", lambda: preflight.check_environment(True, mc.ROS_IMPORT_ERROR),
                 auto_yes, retry_possible=False)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("multiview_video", namespace=ROBOT_ID)
        mc.DR_init.__dsr__node = node
        run_step("2/5 로봇 연결", lambda: preflight.check_robot(node), auto_yes)
        dsr = VideoDsr(node)
        rec_node = RecNode()
        if not args.dry_run:
            run_step("3/5 RealSense 카메라", lambda: preflight.check_camera(rec_node), auto_yes)
            run_step("4/5 관절값 토픽", lambda: preflight.check_joint_states(rec_node, JOINT_STATES_TOPIC), auto_yes)

        if args.user_coord is not None:
            center = mc.center_from_user_coord(dsr, args.user_coord)
        else:
            center = np.array(args.center, dtype=float)
        center = center + np.array([0.0, 0.0, args.target_offset])
        n_frames = int(len(args.elevations) * args.ring_sec * args.fps)
        plan_desc = (f"링 고도: {args.elevations}, 한 링 {args.sweep:.0f}° · {args.ring_sec:.0f}초, "
                     f"{args.fps:.0f} fps → 최대 약 {n_frames} 프레임 (깊이 png 같은 수)")
        run_step("5/5 촬영 위치 · 설정",
                 lambda: preflight.check_setup(center, args, camera_at_tcp, CALIB_PATH, plan_desc), auto_yes)
        gripper2cam = np.eye(4) if camera_at_tcp else load_gripper2cam()

        start_q = [float(v) for v in list(dsr.get_current_posj())[:6]]
        sol = dsr.get_solution_space(dsr.posj(start_q))
        print("\n=== 링 경로 계획 ===")
        rings = plan_rings(dsr, center, args, gripper2cam, sol, start_q)
        for el, path in rings:
            q0, q1 = path[0][2], path[-1][2]
            print(f"  고도 {el:.0f}°: 방위 {path[0][0]:.0f}° → {path[-1][0]:.0f}°, 경유점 {len(path)}개, "
                  f"J6 {q0[5]:.0f}° → {q1[5]:.0f}°")
        print(f"쓸 수 있는 링 {len(rings)}/{len(args.elevations)}개, 예상 시간 약 {len(rings) * (args.ring_sec + 10):.0f}초")
        if args.dry_run:
            return
        if not rings:
            print("쓸 수 있는 링이 없음 → --radius, --elevations, --sweep, 물건 위치를 바꿔 보세요")
            return
        if not ask_yn("이 경로로 영상 촬영을 시작할까요? 주변에 사람 · 장애물이 없는지 확인", args.yes):
            print("촬영 취소")
            return
        dsr.set_robot_mode(dsr.ROBOT_MODE_AUTONOMOUS)
        stop_event, input_q = mc.start_stop_listener()
        print("촬영 중 멈추려면 stop (또는 중지) 입력 후 Enter, 또는 Ctrl+C → 멈춘 뒤 직접 교시 가능")
        try:
            record(dsr, rec_node, rings, args, center, gripper2cam, stop_event)
            print("촬영 완료 → 홈으로 돌아갑니다")
            dsr.go_home()
        except mc.StopRequested:
            dsr.direct_teach(input_q)
        except KeyboardInterrupt:
            print("\nCtrl+C → 멈추고 직접 교시 모드로 바꿉니다")
            stop_event.set()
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
        if rec_node is not None:
            rec_node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
