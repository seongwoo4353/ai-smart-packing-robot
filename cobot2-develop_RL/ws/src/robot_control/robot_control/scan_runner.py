"""관찰 자세로 가서 카메라 + YOLO 로 작업대 물건을 찾는다 (ROS · 두산 · ultralytics). 계산은 camera_scan.py.

YOLO(ultralytics)는 시스템 파이썬에 없고 가상환경 ~/.venvs/yolo 에만 있다 → 이 기능은 그 파이썬으로 실행:
    ~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args -p source:=camera ...
"""
from __future__ import annotations

import datetime as dt
import os

from .camera_scan import (ScanConfig, ScanResult, detections_from_yolo, draw_scan, frame_ready,
                          frame_signature, scan_items)
from .run_log import run_log_dir
from .vision_refine import VisionConfig, VisionError, depth_to_mm


def load_yolo(cfg: dict):
    try:
        from ultralytics import YOLO
    except ImportError as e:
        raise VisionError('VISION_FAILED', 'ultralytics 가 없음 → ~/.venvs/yolo/bin/python 으로 실행하세요'
                          ) from e
    path = os.path.expanduser(cfg['camera_scan']['model_path'])
    if not os.path.isfile(path):
        raise VisionError('VISION_FAILED', f'YOLO 모델 파일 없음: {path} (README "카메라로 집기" 준비 참고)')
    return YOLO(path)


def move_to_observe(robot, cfg: dict, log) -> None:
    """관찰 자세로 이동. observe_posx 가 있으면 home → movejx, 없으면 observe_j → observe_shift_mm movel."""
    from .dsr_safe import SafetyError, SafetyLimits, pose_problems

    s = cfg['camera_scan']
    if s.get('observe_posx'):
        target = [float(v) for v in s['observe_posx']]
        problems = pose_problems(target, SafetyLimits.from_config(cfg))
        if problems:
            raise SafetyError(problems[0][0], 'pre_grasp', f'관찰 자세 {target}: {problems[0][1]}')
        robot.move_home()
        robot.move_joint_to(target, '관찰 자세 (movejx)')
        log(f'관찰 자세 TCP {[round(v, 1) for v in robot.current_posx()]}')
        return
    robot.move_joints_to(s['observe_j'], '관찰 자세 (관절)')
    shift = [float(v) for v in s.get('observe_shift_mm', [0.0, 0.0, 0.0])]
    if any(shift):
        here = robot.current_posx()
        target = [here[0] + shift[0], here[1] + shift[1], here[2] + shift[2], *here[3:6]]
        robot.move_line_to(target, float(cfg['motion']['movel_vel_mm_s']), '관찰 자세 (직선 이동)')
    log(f'관찰 자세 TCP {[round(v, 1) for v in robot.current_posx()]}')


WINDOW = 'robot_control camera scan'


def scan_with_camera(cfg: dict, node, robot, log, go_to_observe: bool = True,
                     show: bool = True, rviz: bool = True, wait_key: bool = False) -> ScanResult:
    """관찰 자세에서 '모든 물건이 화면 안 + N 장 연속 같은 목록' 인 장면을 찾아 물건 위치를 잰다.

    show    : OpenCV 창 — 찍는 동안 YOLO 바운딩박스 · 마스크, 끝나면 잰 값(통과 초록 · 제외 빨강)
    rviz    : /robot_control/scan_cloud (포인트클라우드) · /robot_control/scan_markers (상자 · 이름표)
    wait_key: 끝난 화면을 키를 누를 때까지 띄움 (dry_run 에서 확인용). 아니면 1.5 초
    """
    from .wrist_camera import WristCamera

    s, scfg, vcfg = cfg['camera_scan'], ScanConfig.from_config(cfg), VisionConfig.from_config(cfg)
    model = load_yolo(cfg)
    camera = WristCamera(node, cfg['vision']['depth_topic'], cfg['vision']['info_topic'],
                         s['color_topic'])
    viz = None
    if rviz:
        from .scan_viz import ScanViz
        viz = ScanViz(node, s.get('rviz_frame', 'base_link'))
    if go_to_observe:
        move_to_observe(robot, cfg, log)
    stable, last, frame = 0, None, None
    for k in range(int(s['max_frames'])):
        settle = float(cfg['vision']['settle_s']) if k == 0 else 0.0
        color, depth, intr = camera.capture_rgbd(float(cfg['vision']['capture_timeout_s']), settle)
        tcp = robot.current_posx()
        result = model(color, conf=scfg.conf_min, verbose=False)[0]
        dets = detections_from_yolo(result, color.shape, scfg.conf_min)
        ready = frame_ready(dets, color.shape, scfg.edge_margin_px)
        sig = frame_signature(dets)
        stable = stable + 1 if (ready and sig == last) else (1 if ready else 0)
        last = sig
        state = (f'stable {stable}/{scfg.stable_frames}' if ready
                 else 'cut at edge / none')
        if show:
            _show_live(result.plot(), f'{list(sig)}  {state}', ready)
        if k % 5 == 0 or stable >= scfg.stable_frames:
            log(f'  인식 {list(sig)} ({state})')
        if stable >= scfg.stable_frames:
            frame = (color, depth, intr, tcp, dets)
            break
    if frame is None:
        _close_window(show)
        raise VisionError('VISION_FAILED', f"{s['max_frames']} 장 안에 '모든 물건이 화면 안 · "
                                           f"{scfg.stable_frames} 장 연속 같음' 장면이 없음")
    color, depth, intr, tcp, dets = frame
    scan = scan_items(dets, depth_to_mm(depth, vcfg.depth_unit_mm), intr, tcp, cfg)
    for note in scan.notes:
        log(f'  📷 {note}')
    if viz is not None:
        viz.publish(scan, vcfg.table_z_mm)
        log('  RViz: /robot_control/scan_cloud · /robot_control/scan_markers '
            '(Fixed Frame base_link)')
    final = draw_scan(color, dets, scan)
    if s.get('save_images', True):
        _save(final, cfg, log)
    if show:
        _show_final(final, wait_key, log)
    return scan


def _show_live(view, text: str, ready: bool) -> None:
    import cv2
    cv2.putText(view, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (0, 255, 0) if ready else (0, 0, 255), 2)
    cv2.imshow(WINDOW, view)
    cv2.waitKey(1)


def _show_final(view, wait_key: bool, log) -> None:
    """끝난 화면. wait_key 면 창에서 키를 누르거나 창을 닫거나 Ctrl+C 할 때까지.

    cv2.waitKey(0) 는 기다리는 동안 파이썬이 Ctrl+C 를 처리하지 못하므로 0.1 초씩 끊어 기다린다.
    """
    import cv2
    cv2.imshow(WINDOW, view)
    if wait_key:
        log('  화면 확인 후 창에서 아무 키 · 창 닫기 · Ctrl+C 로 계속합니다 (RViz 도 이때 확인)')
        try:
            while cv2.waitKey(100) == -1:
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break                       # 창의 X 로 닫음
        finally:
            cv2.destroyAllWindows()
            cv2.waitKey(1)
        return
    cv2.waitKey(1500)
    cv2.destroyWindow(WINDOW)
    cv2.waitKey(1)


def _close_window(show: bool) -> None:
    if show:
        import cv2
        cv2.destroyAllWindows()
        cv2.waitKey(1)


def _save(view, cfg: dict, log) -> None:
    """확인용 사진: <실행 기록 폴더>/scan/<시각>.jpg (저장 실패해도 계속)."""
    import cv2
    try:
        folder = run_log_dir(cfg) / 'scan'
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{dt.datetime.now():%Y-%m-%d_%H%M%S}.jpg'
        cv2.imwrite(str(path), view)
        log(f'  인식 사진: {path}')
    except OSError as e:
        log(f'  인식 사진 저장 실패 (계속 진행): {e}')
