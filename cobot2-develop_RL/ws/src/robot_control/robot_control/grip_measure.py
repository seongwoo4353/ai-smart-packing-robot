"""실물 쥐기 측정: 시뮬이 추정값으로 쓰는 수치를 실물에서 잰다 (사람이 옆에서 보며 한 단계씩).

시험 (-p test:=...)
    crush : 찌그러지는 힘. 팔은 안 움직임. 힘을 start → max 로 올리며 쥐고 2 초 → "찌그러졌나?" 입력
            → 멈춘 폭(읽기 되면)으로 힘 ↔ 눌린 mm 도 남김
    calib : 설정 힘이 실제와 맞나. 손가락 사이에 저울 · 힘 게이지를 끼우고 힘마다 읽은 값(g 또는 N)을 입력
    hold  : 마찰. 지금 팔 자세 = 쥐는 자세 (TP 로 미리 맞춤). 힘을 start → min 으로 줄이며
            쥐고 lift_mm 들고 2 초 → "들고 있나?" → 내려놓기. 떨어지는 힘으로 마찰 μ 범위를 계산
    shake : 세운 오레오 등 손안 미끄러짐. 지금 팔 자세에서 시뮬과 같은 순서
            쥐기 → 50 mm 들기 → 2 초 → 옆 100 mm + 30° → 30 mm 더 → 위아래 ±15 mm × 3 → 되돌아와 내려놓기
            → "밀린 거리 mm?" 입력 (손가락 옆에 펜으로 표시해 두고 잰다)

실행 (빌드 · source 후. 기본 dry_run=true 는 순서만 출력하고 로봇 · 그리퍼를 안 움직임)
    ros2 run robot_control grip_measure --ros-args -p test:=crush -p item:=oreo -p width_mm:=52
    ros2 run robot_control grip_measure --ros-args -p test:=crush -p item:=oreo -p width_mm:=52 \
        -p dry_run:=false -p gripper_mode:=modbus
    ros2 run robot_control grip_measure --ros-args -p test:=hold -p item:=oreo -p width_mm:=52 \
        -p mass_g:=100 -p force_start:=6 -p force_step:=0.5 -p force_min:=2 -p dry_run:=false -p gripper_mode:=modbus
    ros2 run robot_control grip_measure --ros-args -p test:=shake -p item:=oreo -p width_mm:=52 \
        -p force_start:=6 -p dry_run:=false -p gripper_mode:=modbus

기록: <robot.yaml run_log.dir>/measure/<YYYY-MM-DD>.csv (한 번 쥘 때마다 한 줄)
RG2 실제 폭 · 잡힘 비트는 pymodbus 로 읽는다 (-p read:=none 이면 안 읽음, 연결 실패면 경고 후 안 읽음).
RG2 는 실제 쥐는 힘을 알려 주지 않으므로 힘은 모두 '설정값' 이다.
"""
from __future__ import annotations

import csv
import datetime as dt
import time
from dataclasses import dataclass, fields
from pathlib import Path

GRAVITY = 9.81
RG2_MAX_FORCE_N = 40.0
TESTS = ('crush', 'calib', 'hold', 'shake')
ARM_TESTS = ('hold', 'shake')


# ================================================================ 계산 (ROS 없이 시험 가능)
@dataclass(frozen=True)
class MeasureSettings:
    test: str
    item: str
    width_mm: float               # 물건을 쥐는 방향 폭 (DB 또는 자로 잰 값)
    mass_g: float
    force_start: float
    force_step: float
    force_max: float              # crush · calib: 여기까지 올림
    force_min: float              # hold: 여기까지 줄임
    squeeze_mm: float             # 목표 폭 = 물건 폭 − squeeze_mm (힘 상한에서 멈추게 충분히 작게)
    open_margin_mm: float
    hold_s: float
    lift_mm: float                # hold 시험 들기 높이
    vel_mm_s: float
    shake: 'ShakeMotion'

    def __post_init__(self):
        if self.test not in TESTS:
            raise ValueError(f'test 는 {TESTS} 중 하나 (받은 값 {self.test!r})')
        if not 0 < self.force_min <= self.force_start <= self.force_max <= RG2_MAX_FORCE_N:
            raise ValueError(f'힘은 0 < min ≤ start ≤ max ≤ {RG2_MAX_FORCE_N} N 이어야 함')
        if self.force_step <= 0:
            raise ValueError('force_step 은 0 보다 커야 함')

    @property
    def target_width_mm(self) -> float:
        return max(0.0, self.width_mm - self.squeeze_mm)

    @property
    def open_width_mm(self) -> float:
        return self.width_mm + self.open_margin_mm


@dataclass(frozen=True)
class ShakeMotion:
    """시뮬(approach_config) 과 같은 값: 들기 50 · 옆 100 mm + 30° · 더 올림 30 · ±15 mm × 3."""
    lift_mm: float = 50.0
    side_mm: float = 100.0        # BASE +Y 방향 (음수면 −Y)
    turn_deg: float = 30.0
    raise_mm: float = 30.0
    amplitude_mm: float = 15.0
    cycles: int = 3
    shake_vel_mm_s: float = 100.0


def force_schedule(start: float, step: float, end: float) -> list[float]:
    """start 에서 end 까지 step 간격 (올림 · 내림 둘 다). 끝값 포함, 끝값을 넘지 않음."""
    direction = 1.0 if end >= start else -1.0
    count = int(abs(end - start) / step + 1e-9)
    values = [round(start + direction * step * k, 3) for k in range(count + 1)]
    return values if values[-1] == round(end, 3) else values + [round(end, 3)]


def schedule_for(settings: MeasureSettings) -> list[float]:
    if settings.test == 'hold':
        return force_schedule(settings.force_start, settings.force_step, settings.force_min)
    if settings.test == 'shake':
        return [settings.force_start]
    return force_schedule(settings.force_start, settings.force_step, settings.force_max)


def friction_range(mass_g: float, held_force_n: float | None, dropped_force_n: float | None) -> str:
    """두 손가락 마찰로 무게를 버팀: 2 μ F ≥ m g → 떨어진 힘과 버틴 힘 사이에서 μ = m g / (2 F)."""
    weight_n = mass_g / 1000.0 * GRAVITY
    parts = []
    if dropped_force_n:
        parts.append(f'μ < {weight_n / (2 * dropped_force_n):.2f} (떨어진 {dropped_force_n} N)')
    if held_force_n:
        parts.append(f'μ ≥ {weight_n / (2 * held_force_n):.2f} (버틴 {held_force_n} N)')
    return ' · '.join(parts) or '판단 불가 (버틴 · 떨어진 기록 없음)'


def scale_to_newton(text: str) -> float | None:
    """'510g' · '510 g' · '5.0N' · '5' (숫자만이면 g) → N. 숫자가 아니면 None."""
    value = text.strip().lower().replace(' ', '')
    unit_n = value.endswith('n')
    number = value.rstrip('gn')
    try:
        amount = float(number)
    except ValueError:
        return None
    return amount if unit_n else amount / 1000.0 * GRAVITY


def shift(posx, dx=0.0, dy=0.0, dz=0.0, dc=0.0) -> list[float]:
    """posx [x, y, z, a, b, c] 를 BASE 기준으로 옮기고 c(도구 축 회전, ZYZ 마지막) 를 더한다."""
    x, y, z, a, b, c = (float(v) for v in posx)
    return [x + dx, y + dy, z + dz, a, b, c + dc]


def shake_waypoints(start, motion: ShakeMotion) -> list[tuple[str, list[float], bool]]:
    """(이름, 목표 posx, 흔들기 속도로?) 순서. 마지막은 start 로 돌아와 내려놓는 자리."""
    lifted = shift(start, dz=motion.lift_mm)
    moved = shift(lifted, dy=motion.side_mm, dc=motion.turn_deg)
    center = shift(moved, dz=motion.raise_mm)
    path = [('들기', lifted, False), ('옆으로 + 회전', moved, False), ('더 올림', center, False)]
    for k in range(1, motion.cycles + 1):
        path.append((f'흔들기 {k} 위', shift(center, dz=motion.amplitude_mm), True))
        path.append((f'흔들기 {k} 아래', shift(center, dz=-motion.amplitude_mm), True))
    path += [('흔들기 끝', center, True), ('내려옴', moved, False),
             ('되돌아감', lifted, False), ('내려놓기', list(map(float, start)), False)]
    return path


# ================================================================ 기록
@dataclass
class MeasureRow:
    time: str
    test: str
    item: str
    width_mm: float
    force_set_n: float
    target_width_mm: float
    width_read_mm: str = ''
    gripped_bit: str = ''
    fz_before_n: str = ''
    fz_after_n: str = ''
    result: str = ''
    note: str = ''


class MeasureLog:
    """<dir>/measure/<날짜>.csv 에 한 줄씩 (엑셀에서 한글이 안 깨지게 utf-8-sig)."""

    def __init__(self, folder: Path, today: dt.date | None = None):
        self.path = folder / 'measure' / f'{(today or dt.date.today()).isoformat()}.csv'

    def append(self, row: MeasureRow) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        is_new = not self.path.exists()
        with self.path.open('a', encoding='utf-8-sig' if is_new else 'utf-8', newline='') as out:
            writer = csv.writer(out)
            if is_new:
                writer.writerow([f.name for f in fields(MeasureRow)])
            writer.writerow([getattr(row, f.name) for f in fields(MeasureRow)])


def now_text() -> str:
    return dt.datetime.now().strftime('%H:%M:%S')


def fmt(value, digits: int = 1) -> str:
    return '' if value is None else f'{value:.{digits}f}'


# ================================================================ 실행 (사람이 보면서 한 단계씩)
class MeasureSession:
    """시험 1회. robot 은 hold · shake 에만 필요. ask 는 사람 입력 (input 대체 가능)."""

    def __init__(self, settings: MeasureSettings, gripper, reader, log_file: MeasureLog, log,
                 robot=None, check_pose=None, ask=input, sleep=time.sleep):
        self.s, self.gripper, self.reader, self.file, self.log = settings, gripper, reader, log_file, log
        self.robot, self.check_pose, self.ask, self.sleep = robot, check_pose, ask, sleep

    def run(self) -> None:
        {'crush': self.crush, 'calib': self.calib, 'hold': self.hold, 'shake': self.shake}[self.s.test]()

    # ---------------------------------------------------------------- crush · calib (팔 안 움직임)
    def crush(self) -> None:
        for force in schedule_for(self.s):
            if not self._place_item(f'{force} N 으로 쥘 차례'):
                return
            row = self._grip(force)
            self.sleep(self.s.hold_s)
            answer = self.ask('찌그러지거나 자국이 생겼나? (y / n, 뒤에 메모) > ').strip()
            self._release_and_write(row, 'crushed' if answer.lower().startswith('y') else 'ok', answer)
            if answer.lower().startswith('y'):
                self.log(f'결과: {self.s.item} 은 설정 {force} N 에서 찌그러짐 → 상한 후보 {force * 0.7:.1f} N (× 0.7)')
                return
        self.log(f'결과: {self.s.force_max} N 까지 찌그러지지 않음')

    def calib(self) -> None:
        for force in schedule_for(self.s):
            if not self._place_item(f'저울 · 게이지를 손가락 사이에 두기 ({force} N)'):
                return
            row = self._grip(force)
            self.sleep(self.s.hold_s)
            text = self.ask('읽은 값 (g 또는 N, 예: 510g · 5.0N) > ')
            measured = scale_to_newton(text)
            result = '' if measured is None else f'실제 {measured:.2f} N ({measured / force * 100:.0f} %)'
            self._release_and_write(row, result or '입력 오류', text.strip())

    # ---------------------------------------------------------------- hold · shake (팔 움직임)
    def hold(self) -> None:
        start = self._start_pose()
        lifted = shift(start, dz=self.s.lift_mm)
        self._require_safe([('들기', lifted)])
        held, dropped = None, None
        for force in schedule_for(self.s):
            if not self._place_item(f'{force} N 으로 쥐고 {self.s.lift_mm:.0f} mm 들 차례'):
                break
            row = self._grip(force)
            row.fz_before_n = fmt(self._fz())
            self.robot.move_line_to(lifted, self.s.vel_mm_s, 'measure_lift')
            self.sleep(self.s.hold_s)
            row.fz_after_n = fmt(self._fz())
            answer = self.ask('아직 들고 있나? (y / n, 뒤에 메모) > ').strip()
            self.robot.move_line_to(start, self.s.vel_mm_s, 'measure_lower')
            ok = answer.lower().startswith('y')
            self._release_and_write(row, 'held' if ok else 'dropped', answer)
            if ok:
                held = force
            else:
                dropped = force
                break
        self.log(f'결과 ({self.s.item}, {self.s.mass_g:.0f} g): {friction_range(self.s.mass_g, held, dropped)}')

    def shake(self) -> None:
        start = self._start_pose()
        path = shake_waypoints(start, self.s.shake)
        self._require_safe([(name, pose) for name, pose, _ in path])
        force = schedule_for(self.s)[0]
        if not self._place_item(f'{force} N 으로 쥔 뒤 흔들기'):
            return
        row = self._grip(force)
        self.ask('손가락 옆 물건에 펜으로 위치를 표시했으면 Enter > ')
        width_before = row.width_read_mm
        started = time.monotonic()
        for name, pose, fast in path[:-1]:
            self.log(f'  → {name}')
            self.robot.move_line_to(pose, self.s.shake.shake_vel_mm_s if fast else self.s.vel_mm_s,
                                    'measure_shake')
            if name == '들기':
                self.sleep(self.s.hold_s)
        moved_s = time.monotonic() - started
        self.robot.move_line_to(path[-1][1], self.s.vel_mm_s, 'measure_lower')
        after = self.reader.read()
        text = self.ask('표시에서 밀린 거리 (mm, 뒤에 메모) > ').strip()
        row.note = f'{text} | 이동 {moved_s:.1f} s | 폭 {width_before} → {fmt(after.width_mm)}'
        self._release_and_write(row, 'slip_mm=' + (text.split()[0] if text else '?'), row.note)

    # ---------------------------------------------------------------- 공통
    def _place_item(self, what: str) -> bool:
        self.gripper.open(self.s.open_width_mm)
        answer = self.ask(f'[{what}] 물건을 손가락 사이에 두고 Enter (q = 끝) > ').strip().lower()
        return answer != 'q'

    def _grip(self, force: float) -> MeasureRow:
        self.gripper.grip(self.s.target_width_mm, force)
        reading = self.reader.read()
        self.log(f'  쥠: 설정 {force} N · 목표 {self.s.target_width_mm:.1f} mm · '
                 + (reading.describe() if reading.ok else '폭 읽기 없음'))
        return MeasureRow(now_text(), self.s.test, self.s.item, self.s.width_mm, force,
                          self.s.target_width_mm, fmt(reading.width_mm),
                          '' if reading.gripped is None else str(int(reading.gripped)))

    def _release_and_write(self, row: MeasureRow, result: str, note: str) -> None:
        self.gripper.open(self.s.open_width_mm)
        row.result, row.note = result, note
        self.file.append(row)
        self.log(f'  기록: {result} → {self.file.path}')

    def _start_pose(self) -> list[float]:
        self.ask('TP 로 물건을 쥘 자세에 팔을 두었으면 Enter (지금 자세가 쥐는 자세) > ')
        start = self.robot.current_posx()
        self.log(f'쥐는 자세 (BASE): {[round(v, 1) for v in start]}')
        return start

    def _require_safe(self, poses) -> None:
        problems = [f'{name}: {why}' for name, pose in poses for _, why in self.check_pose(pose)]
        if problems:
            raise ValueError('안전 범위 밖 → 시험 안 함\n  ' + '\n  '.join(problems))

    def _fz(self) -> float | None:
        """참고값 (센서 오차 1 ~ 2 N). 읽기 실패해도 시험은 계속한다."""
        try:
            return self.robot.tool_force()[2]
        except Exception as error:                        # get_tool_force 실패 → MotionError
            self.log(f'  [경고] 손목 힘 읽기 실패: {error}')
            return None


# ================================================================ ROS 실행
PARAMS = (('test', 'crush'), ('item', 'item'), ('width_mm', 0.0), ('mass_g', 0.0),
          ('force_start', 3.0), ('force_step', 1.0), ('force_max', 10.0), ('force_min', 2.0),
          ('squeeze_mm', 15.0), ('open_margin_mm', 20.0), ('hold_s', 2.0), ('lift_mm', 30.0),
          ('side_mm', 100.0), ('shake_vel_mm_s', 100.0),
          ('dry_run', True), ('gripper_mode', ''), ('read', 'pymodbus'), ('tcp', ''))


def settings_from(param, cfg: dict) -> MeasureSettings:
    if float(param('width_mm')) <= 0:
        raise ValueError('width_mm (쥐는 방향 물건 폭) 를 꼭 넣어야 함')
    return MeasureSettings(
        test=str(param('test')), item=str(param('item')), width_mm=float(param('width_mm')),
        mass_g=float(param('mass_g')), force_start=float(param('force_start')),
        force_step=float(param('force_step')), force_max=float(param('force_max')),
        force_min=min(float(param('force_min')), float(param('force_start'))),
        squeeze_mm=float(param('squeeze_mm')), open_margin_mm=float(param('open_margin_mm')),
        hold_s=float(param('hold_s')), lift_mm=float(param('lift_mm')),
        vel_mm_s=float(cfg['motion']['movel_vel_mm_s']),
        shake=ShakeMotion(side_mm=float(param('side_mm')), shake_vel_mm_s=float(param('shake_vel_mm_s'))))


def describe_plan(settings: MeasureSettings, log) -> None:
    log(f'시험 {settings.test} · {settings.item} · 폭 {settings.width_mm} mm → 벌림 {settings.open_width_mm} · '
        f'목표 {settings.target_width_mm} mm')
    log(f'힘 순서 (설정값): {schedule_for(settings)}')
    if settings.test == 'shake':
        for name, pose, fast in shake_waypoints([0, 0, 0, 0, 180, 0], settings.shake):
            log(f'  {name:<12} 쥔 자세 기준 {[round(v, 1) for v in pose[:3]]} c {pose[5]:+.0f}°'
                + (' (빠르게)' if fast else ''))


def make_reader(mode: str, cfg: dict, log):
    from .rg2_reader import NoReader, RG2Reader, Target
    if mode != 'pymodbus':
        return NoReader()
    try:
        return RG2Reader(Target.from_config(cfg))
    except Exception as error:                            # pymodbus 없음 · 연결 실패
        log(f'[경고] RG2 폭 읽기 안 됨 → 읽지 않고 진행: {error!r}')
        return NoReader()


def main(args=None) -> None:
    from .config import load_config
    from .dsr_safe import SafetyLimits, pose_problems
    from .gripper import make_gripper
    from .pick_test import apply_overrides, declare_params
    from .robot import DoosanRobot, MotionError, RobotSettings, create_dsr_node, setup_dr_init
    from .run_log import run_log_dir
    import rclpy

    cfg = load_config()
    setup_dr_init(cfg['robot']['id'], cfg['robot']['model'])
    rclpy.init(args=args)
    node = create_dsr_node('grip_measure', cfg['robot']['id'])
    log = node.get_logger().info
    reader, robot = None, None
    try:
        declare_params(node, PARAMS)
        param = lambda name: node.get_parameter(name).value  # noqa: E731
        cfg = apply_overrides(cfg, param('gripper_mode'), '', param('tcp'))
        settings = settings_from(param, cfg)
        describe_plan(settings, log)
        if str(param('dry_run')).lower() in ('true', '1', 'on'):
            log('dry_run=true → 로봇 · 그리퍼를 움직이지 않음. 실제로 하려면 -p dry_run:=false')
            return
        robot = DoosanRobot(node, RobotSettings.from_config(cfg), log)
        robot.prepare()
        gripper = make_gripper(cfg, robot.gripper_functions(), log)
        gripper.setup()
        reader = make_reader(str(param('read')), cfg, log)
        limits = SafetyLimits.from_config(cfg)
        session = MeasureSession(settings, gripper, reader, MeasureLog(run_log_dir(cfg)), log,
                                 robot=robot, check_pose=lambda pose: pose_problems(pose, limits))
        session.run()
    except (MotionError, ValueError) as error:
        node.get_logger().error(f'중단: {error}')
    except KeyboardInterrupt:
        log('중단 요청 → 로봇 정지 (그리퍼는 그대로 둠 — 물건을 쥔 상태면 TP 로 내려놓고 여세요)')
        if robot is not None:
            robot.stop()
    finally:
        if reader is not None:
            reader.close()
        node.destroy_node()
        rclpy.try_shutdown()
