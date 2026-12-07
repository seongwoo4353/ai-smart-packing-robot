"""다각도 촬영 실행 전 준비 점검 (단계마다 y/n 확인).

단계
  1. ROS 2 · 두산 환경   : ROS_DISTRO, rclpy, cv_bridge, DR_init, DSR_ROBOT2 등을 import 할 수 있는지
  2. 로봇 연결           : dsr_controller2 서비스가 떠 있는지, 현재 관절값을 읽을 수 있는지
  3. RealSense 카메라    : camera_info · 컬러 · 깊이 토픽이 실제로 들어오는지
  4. 촬영 위치 · 설정     : 바라볼 점, 반지름, 카메라 위치(TCP / 손눈 보정) 확인
  (마지막 "자세 계획 → 촬영 시작" y/n 은 multiview_capture.py 에서 묻는다)

- 점검 통과: 결과를 보여주고 "다음 단계로 갈까요? (y/n)"  → n 이면 종료
- 점검 실패: 고치는 방법을 보여주고 "다시 점검할까요? (y/n)" → y 면 같은 단계를 다시, n 이면 종료
- --yes 를 주면 통과한 단계는 묻지 않고 넘어간다 (실패하면 그대로 종료)
"""
import importlib.util
import os
import sys
import time

WS_SETUP = os.path.expanduser(os.environ.get("COBOT2_WS_SETUP", "~/cobot2_ws/install/setup.bash"))
_RESOURCED = "MULTIVIEW_CAPTURE_RESOURCED"


def ensure_sourced(script_path):
    """두산 모듈(DR_init)이 없으면 = 이 터미널에서 source 를 안 한 것.
    Python 은 실행 중에 source 를 할 수 없으므로, setup.bash 를 source 한 bash 에서 스크립트를 같은 인자로 다시 실행한다.
    다시 실행된 쪽은 _RESOURCED 환경변수가 있어서 반복하지 않는다. 그래도 없으면 준비 점검 1단계에서 안내한다.
    (ROS 모듈을 import 하기 전에 불러야 한다)"""
    if (importlib.util.find_spec("DR_init") is not None or os.environ.get(_RESOURCED)
            or not os.path.exists(WS_SETUP)):
        return
    print(f"두산 모듈이 없어서 자동으로 source 합니다: {WS_SETUP}")
    sys.stdout.flush()
    os.environ[_RESOURCED] = "1"
    os.execvp("bash", ["bash", "-c", 'source "$1" >/dev/null && exec "$2" "${@:3}"', "bash",
                       WS_SETUP, sys.executable, os.path.abspath(script_path), *sys.argv[1:]])

BRINGUP_HINT = [
    "로봇 bringup 을 먼저 켜세요 (다른 터미널):",
    "  source ~/cobot2_ws/install/setup.bash",
    "  ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100",
    "  (가상 로봇이면 mode:=real host:=... 를 빼고 실행)",
    "로봇 ID 가 dsr01 이 아니면 multiview_capture.py 의 ROBOT_ID 를 맞추세요",
]
CAMERA_HINT = [
    "RealSense 를 켜세요 (다른 터미널, 둘 중 하나):",
    "  ros2 launch m0609_rg2_bringup bringup.launch.py camera:=true ...   # bringup 과 같이",
    "  ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true",
    "토픽이 /camera/camera/... 로 나오면 이름이 한 단계 더 붙은 것 → bringup 의 camera:=true 를 쓰거나",
    "  rs_launch.py 에 camera_namespace:=/ 를 주세요",
    "USB 3 포트에 꽂혀 있는지, realsense-viewer 로 장치가 보이는지도 확인",
]
SOURCE_HINT = [
    "source 는 그 명령을 친 터미널에만 적용됩니다. 로봇 · 카메라 터미널에서 한 것과 별개로,",
    "**이 스크립트를 실행하는 터미널에서도** 다음을 하고 스크립트를 다시 실행하세요:",
    "  source ~/cobot2_ws/install/setup.bash       # 별칭 s. DR_init, DSR_ROBOT2, dsr_msgs2 (doosan-robot2)",
    "  (ROS_DISTRO 도 없으면 먼저 source /opt/ros/jazzy/setup.bash)",
]

COLOR_TOPIC = "/camera/color/image_raw"
DEPTH_TOPIC = "/camera/aligned_depth_to_color/image_raw"
INFO_TOPIC = "/camera/color/camera_info"


class PreflightAbort(Exception):
    """사용자가 n 을 골랐거나 점검이 실패해 멈춤."""


def ask_yn(question, auto_yes=False):
    if auto_yes:
        print(f"{question} (y/n): y  (--yes)")
        return True
    while True:
        ans = input(f"{question} (y/n): ").strip().lower()
        if ans in ("y", "yes", "ㅛ", "예", "네"):
            return True
        if ans in ("n", "no", "ㅜ", "아니오", "아니요"):
            return False
        print("  y 또는 n 을 입력하세요")


def run_step(title, check, auto_yes=False, retry_possible=True):
    """check() → (ok, lines, value). 통과하면 y/n 으로 다음 단계, 실패하면 y/n 으로 다시 점검.
    retry_possible=False: 실행 중에 고칠 수 없는 실패(예: source 안 함)라 다시 묻지 않고 종료."""
    while True:
        print(f"\n=== 준비 점검: {title} ===")
        try:
            ok, lines, value = check()
        except Exception as e:  # noqa: BLE001  점검 중 예외도 실패로 보여준다
            ok, lines, value = False, [f"점검 중 오류: {e}"], None
        for line in lines:
            print(f"  {line}")
        if ok:
            print("  → 통과")
            if not ask_yn("다음 단계로 갈까요?", auto_yes):
                raise PreflightAbort(f"{title}: 사용자가 중단")
            return value
        print("  → 실패")
        if not retry_possible:
            raise PreflightAbort(f"{title}: 점검 실패 (위 안내대로 고친 뒤 스크립트를 다시 실행하세요)")
        if auto_yes or not ask_yn("고친 뒤 다시 점검할까요?"):
            raise PreflightAbort(f"{title}: 점검 실패")


# ---------- 1. ROS 2 · 두산 환경 ----------
def check_environment(need_robot=True, ros_import_error=None):
    lines = []
    ok = True
    distro = os.environ.get("ROS_DISTRO")
    lines.append(f"ROS_DISTRO = {distro or '(없음: ROS 2 setup.bash 를 source 하지 않음)'}")
    ok &= bool(distro)
    modules = ["rclpy", "cv_bridge", "sensor_msgs"]
    if need_robot:
        modules += ["DR_init", "DSR_ROBOT2", "DR_common2", "DRFC", "dsr_msgs2"]
    for name in modules:
        found = importlib.util.find_spec(name) is not None
        lines.append(f"{'O' if found else 'X'} {name}")
        ok &= found
    if ros_import_error is not None:
        lines.append(f"import 실패: {ros_import_error}")
        ok = False
    if not ok:
        lines += SOURCE_HINT
    return ok, lines, None


# ---------- 2. 로봇 연결 ----------
def check_robot(node, timeout=3.0):
    """서비스가 없으면 DSR_ROBOT2 호출이 영원히 기다리므로 먼저 서비스 존재를 확인한다."""
    from dsr_msgs2.srv import GetCurrentPosj, MoveStop
    lines = []
    services = [
        ("aux_control/get_current_posj", GetCurrentPosj),
        ("motion/move_stop", MoveStop),
    ]
    ns = node.get_namespace().rstrip("/")
    ok = True
    for name, srv in services:
        cli = node.create_client(srv, f"dsr_controller2/{name}")
        up = cli.wait_for_service(timeout_sec=timeout)
        lines.append(f"{'O' if up else 'X'} {ns}/dsr_controller2/{name}")
        node.destroy_client(cli)
        ok &= up
    if not ok:
        found = sorted({n for n, _ in node.get_service_names_and_types() if "dsr_controller2" in n})
        if found:
            lines.append(f"보이는 dsr 서비스 예: {found[:3]} → 네임스페이스(ROBOT_ID)가 다를 수 있음")
        else:
            lines.append("dsr_controller2 서비스가 하나도 안 보임 → bringup 이 안 켜졌거나 다른 ROS_DOMAIN_ID")
        lines += BRINGUP_HINT
        return False, lines, None
    from DSR_ROBOT2 import get_current_posj
    q = get_current_posj()
    if isinstance(q, int) and q < 0:
        lines.append("현재 관절값 읽기 실패")
        lines += BRINGUP_HINT
        return False, lines, None
    lines.append(f"현재 관절값(deg): {[round(float(v), 1) for v in q]}")
    lines.append("팬던트가 자동(원격) 모드로 바뀔 수 있는 상태인지, 비상정지가 풀려 있는지 확인하세요")
    return True, lines, None


# ---------- 3. RealSense ----------
def check_camera(img_node, timeout=5.0):
    import rclpy
    lines = []
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(img_node, timeout_sec=0.1)
        if (img_node.get_camera_intrinsic() is not None and img_node.get_color_frame() is not None
                and img_node.get_depth_frame() is not None):
            break
    info = img_node.get_camera_intrinsic()
    color = img_node.get_color_frame()
    depth = img_node.get_depth_frame()
    lines.append(f"{'O' if info is not None else 'X'} {INFO_TOPIC}"
                 + (f"  fx={info['fx']:.1f} fy={info['fy']:.1f}" if info else ""))
    lines.append(f"{'O' if color is not None else 'X'} {COLOR_TOPIC}"
                 + (f"  {color.shape[1]}x{color.shape[0]}" if color is not None else ""))
    lines.append(f"{'O' if depth is not None else 'X'} {DEPTH_TOPIC}"
                 + (f"  {depth.shape[1]}x{depth.shape[0]}" if depth is not None else ""))
    ok = info is not None and color is not None
    if depth is None:
        lines.append("깊이 없이도 컬러는 저장되지만 depth_*.png 가 빠짐 (align_depth.enable:=true 확인)")
    if color is not None and depth is not None and color.shape[:2] != depth.shape[:2]:
        lines.append("주의: 컬러와 깊이 해상도가 다름 → 정렬(aligned) 깊이가 아닐 수 있음")
    if not ok:
        cams = sorted(n for n, _ in img_node.get_topic_names_and_types() if "camera" in n)
        if cams:
            lines.append(f"보이는 카메라 토픽: {cams[:6]}")
        else:
            lines.append("camera 가 들어간 토픽이 하나도 없음")
        lines += CAMERA_HINT
    return ok, lines, info


# ---------- (영상) 관절값 토픽 ----------
def check_joint_states(rec_node, topic, timeout=3.0):
    """영상 프레임마다 자세를 붙이려면 관절값이 계속 들어와야 한다."""
    import rclpy
    lines = []
    rec_node.joint_count = 0
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(rec_node, timeout_sec=0.05)
    n = rec_node.joint_count
    hz = n / timeout
    lines.append(f"{'O' if n else 'X'} {topic}  {hz:.0f} Hz")
    latest = rec_node.latest_joints()
    if latest is not None:
        lines.append(f"관절 순서: {latest[2]}")
    if not n:
        found = sorted(t for t, _ in rec_node.get_topic_names_and_types() if "joint_states" in t)
        lines.append(f"보이는 joint_states 토픽: {found or '없음'}")
        lines += BRINGUP_HINT
        return False, lines, None
    if hz < 20:
        lines.append("주의: 관절값이 느리게 들어옴 → 프레임과 자세 시각 차이가 커질 수 있음")
    return True, lines, None


# ---------- 4. 촬영 위치 · 설정 ----------
def check_setup(center, args, camera_at_tcp, calib_path, plan_desc=None):
    """plan_desc: 고도 · 장수 줄 대신 보여줄 설명 (영상 촬영처럼 장수가 없을 때)"""
    source = f"사용자 좌표계 {args.user_coord} 원점" if args.user_coord is not None else "--center / FIXED_CENTER"
    if args.target_offset:
        source += f" + target-offset {args.target_offset:.0f} mm"
    lines = [
        f"바라볼 점(base mm): {[round(float(v), 1) for v in center]}  ({source})",
        f"반지름(카메라 ~ 점 거리): {args.radius:.0f} mm",
        plan_desc or (f"고도: {args.elevations}, "
                      + (f"장수: {args.shots}" if args.shots else f"방위 간격: {args.azimuth_step:.0f}°")),
        "카메라 위치: " + ("TCP 와 같다고 가정 (팬던트 TCP 를 카메라 위치로 설정했는지 확인)" if camera_at_tcp
                       else f"손눈 보정값 {os.path.basename(calib_path)}"),
        f"저장 위치: {os.path.join(args.out, args.name)}/<시각>/",
        "물건이 그 점에 놓여 있는지, 로봇 주변(반경 약 1 m)에 사람 · 장애물이 없는지 확인하세요",
    ]
    ok = True
    if not camera_at_tcp and not os.path.exists(calib_path):
        lines.append(f"X 손눈 보정 파일 없음: {calib_path}")
        ok = False
    if center[2] < -50 or center[2] > 600:
        lines.append(f"주의: 점의 높이 z={center[2]:.0f} mm 가 이상함 (좌표계 원점 확인)")
    return ok, lines, None
