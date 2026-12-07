"""MuJoCo 로봇: 관절 · 직선 이동, 역기구학, RG2, 손목 카메라 (2026-12-01). ROS 없이 동작.

물리는 run() 을 부른 한 스레드에서만 돈다. 다른 스레드는 call() 로 일을 맡기고 끝날 때까지 기다린다.
"""
from __future__ import annotations

import math
import queue
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

from .scene import CAMERA, FINGERS, PARK_X, POOL, TABLE_Z, TCP_M, build_xml, product_names

TICK = 5                       # 명령 1번마다 물리 걸음 수 (0.002 s x 5 = 10 ms)
RG2 = ("rg2_finger_joint", "rg2_left_inner_knuckle_joint", "rg2_left_inner_finger_joint", "rg2_right_outer_knuckle_joint",
       "rg2_right_inner_knuckle_joint", "rg2_right_inner_finger_joint")
SIGN = (1, -1, 1, -1, -1, 1)
# 관절각(rad) → 손가락 안쪽 간격(mm). 모델의 손끝 꼭짓점으로 잰 값
WIDTH_TABLE = ((-.70, 106.6), (-.6, 105.0), (-.5, 102.6), (-.4, 99.2), (-.3, 94.6), (-.2, 89.2), (-.1, 82.8), (0., 75.6), (.1, 67.6),
               (.2, 58.8), (.3, 49.6), (.4, 39.6), (.5, 29.4), (.6, 18.6), (.7, 7.8), (.77, 0.0))


def width_to_rad(mm):
    w = [b for _, b in WIDTH_TABLE][::-1]
    return float(np.interp(mm, w, [a for a, _ in WIDTH_TABLE][::-1]))


def rad_to_width(rad):
    return float(np.interp(rad, [a for a, _ in WIDTH_TABLE], [b for _, b in WIDTH_TABLE]))


class Stopped(Exception):
    pass


class World:
    def __init__(self, assets, seed, hand_eye_mm, home_deg, speed=1.0, grasp="assist", log=print):
        xml, self.products, self.boxes = build_xml(Path(assets), Path(seed), hand_eye_mm)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.ik_data, self.ik_lock = mujoco.MjData(self.model), threading.Lock()
        self.home, self.speed, self.grasp, self.log = np.radians(home_deg), float(speed), grasp, log
        m = self.model
        self.qadr = np.array([m.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)])
        self.vadr = np.array([m.joint(f"joint_{i}").dofadr[0] for i in range(1, 7)])
        self.rg2 = m.actuator("rg2").id
        self.gadr = [m.joint(n).qposadr[0] for n in RG2]
        self.link6, self.cam = m.body("link_6").id, m.camera("wrist").id
        self.fingers = [m.body(n).id for n in FINGERS]
        self.finger_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in self.fingers and m.geom_friction[g, 0] > 1.0]
        from .faults import Faults
        self.faults = Faults("off", log=log)           # sim_node 가 SIM_FAULTS 로 바꿈
        self.items = product_names()
        self.item_body = {k: m.body(f"item_{k}").id for k in self.items}
        self.hold = {k: m.equality(f"hold_{k}").id for k in self.items}
        # 집기 도움 (2026-12-02, 학습에서만): 집는 동안 그리퍼와 '집는 물건이 아닌' 물건의 충돌을 끈다.
        #   그리퍼 geom: contype 2 · conaffinity 2, 나머지: conaffinity 1|2 → 평소엔 모두 닿음.
        #   끌 물건은 conaffinity 1 로 → 그리퍼와만 안 닿고 작업대 · 상자 · 다른 물건과는 그대로 닿음
        self.gripper_geoms = [g for g in range(m.ngeom) if m.geom_contype[g] and m.body(m.geom_bodyid[g]).name.startswith("rg2")]
        self.item_geoms = {k: [g for g in range(m.ngeom) if m.geom_bodyid[g] == self.item_body[k] and m.geom_contype[g]] for k in self.items}
        for g in range(m.ngeom):
            if m.geom_contype[g]:
                m.geom_conaffinity[g] = 3
        for g in self.gripper_geoms:
            m.geom_contype[g], m.geom_conaffinity[g] = 2, 2
        self.ghosted = None                            # 집기 도움 중이면 집는 물건 key
        self.plan_picks = []                           # 계획(/plan/preview)의 집는 자리 [(x_mm, y_mm, product_id)] (sim_node 가 채움)
        self.commands, self.stop_flag, self.running = queue.Queue(), threading.Event(), True
        self.renderer = self.viewer = None
        self.box_on, self.slow, self.frame_hook = "", 0.0, None
        self.last_frame = 0.0
        self._reset_robot()

    # ------------------------------------------------ 스레드
    def call(self, fn, *args, timeout=300.0, **kw):
        """물리 스레드에서 fn 을 실행하고 결과를 돌려준다."""
        if threading.current_thread() is getattr(self, "thread", None):
            return fn(*args, **kw)
        done, box = threading.Event(), {}
        self.commands.put((fn, args, kw, done, box))
        if not done.wait(timeout):
            raise TimeoutError("시뮬레이터 응답 없음")
        if "error" in box:
            raise box["error"]
        return box.get("value")

    def run(self, view=False):
        self.thread = threading.current_thread()
        if view:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data, show_left_ui=False, show_right_ui=False)
            c = self.viewer.cam
            c.lookat[:], c.distance, c.azimuth, c.elevation = [.45, 0, .15], 1.5, 130, -35
        while self.running:
            try:
                fn, args, kw, done, box = self.commands.get_nowait()
            except queue.Empty:
                self.advance()
                continue
            try:
                box["value"] = fn(*args, **kw)
            except Exception as e:                    # 부른 쪽 스레드로 넘김
                box["error"] = e
            done.set()
        self.running = False

    def advance(self, ticks=1):
        """물리를 앞으로. 실제 시간 x speed 에 맞춰 쉰다. 화면 · 카메라도 여기서 갱신."""
        d, m = self.data, self.model
        for _ in range(ticks):
            t0 = time.monotonic()
            for _ in range(TICK):
                d.qfrc_applied[self.vadr] = d.qfrc_bias[self.vadr]
                mujoco.mj_step(m, d)
            now = time.monotonic()
            if self.viewer is not None and not self.viewer.is_running():
                self.viewer = None                     # 창을 닫아도 시뮬레이션은 계속한다
                self.log("[시뮬] 3D 창이 닫혔습니다. 시뮬레이션은 계속합니다 (끝내기: 터미널 1 에서 Ctrl+C)")
            if self.viewer is not None and now - getattr(self, "_drawn", 0) > 1 / 30:
                self.viewer.sync()
                self._drawn = now
            if self.frame_hook is not None and now - self.last_frame > 0.2:
                self.last_frame = now
                self.frame_hook()
            rest = TICK * m.opt.timestep / self.speed - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)

    # ------------------------------------------------ 상태
    def _reset_robot(self):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qadr] = self.home
        self.data.ctrl[:6] = self.home
        self._set_fingers(width_to_rad(60))
        self.data.ctrl[self.rg2] = width_to_rad(60)
        mujoco.mj_forward(self.model, self.data)

    def _set_fingers(self, rad):
        for a, s in zip(self.gadr, SIGN):
            self.data.qpos[a] = s * rad

    def joints(self):
        return np.degrees(self.data.qpos[self.qadr]).copy()

    def _tcp(self, d):
        r = d.xmat[self.link6].reshape(3, 3)
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = r, (d.xpos[self.link6] + r @ [0, 0, TCP_M]) * 1000
        return t

    def tcp(self):
        return self._tcp(self.data)

    def width(self):
        return rad_to_width(self.data.qpos[self.gadr[0]])

    def fk(self, deg):
        with self.ik_lock:
            self.ik_data.qpos[self.qadr] = np.radians(deg)
            mujoco.mj_kinematics(self.model, self.ik_data)
            return self._tcp(self.ik_data)

    def ik(self, target, start_deg, iters=200):
        """target: 4x4 (mm). start 에서 가까운 해. 못 찾으면 None."""
        with self.ik_lock:
            d, m = self.ik_data, self.model
            q = np.radians(start_deg).copy()
            lo, hi = m.jnt_range[[m.joint(f"joint_{i}").id for i in range(1, 7)]].T
            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            for _ in range(iters):
                d.qpos[self.qadr] = q
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                now = self._tcp(d)
                ep = (target[:3, 3] - now[:3, 3]) / 1000
                r = target[:3, :3] @ now[:3, :3].T
                quat, er = np.empty(4), np.empty(3)
                mujoco.mju_mat2Quat(quat, r.ravel())
                mujoco.mju_quat2Vel(er, quat, 1.0)
                if np.linalg.norm(ep) < 1e-5 and np.linalg.norm(er) < 1e-4:
                    return np.degrees(q)
                mujoco.mj_jac(m, d, jp, jr, now[:3, 3] / 1000, self.link6)
                j = np.vstack([jp[:, self.vadr], jr[:, self.vadr]])
                e = np.concatenate([ep, er])
                step = j.T @ np.linalg.solve(j @ j.T + 1e-5 * np.eye(6), e)
                q = np.clip(q + step * min(1.0, 0.3 / max(1e-9, np.abs(step).max())), lo, hi)
        return None

    def ik_best(self, target, start_deg):
        """지금 자세 · home 에서 시작해 관절을 가장 적게 움직이는 해."""
        best = None
        for seed in (start_deg, np.degrees(self.home), [0, 0, 90, 0, 90, 180], [start_deg[0], 0, 90, 0, 90, start_deg[5]]):
            q = self.ik(target, np.array(seed, dtype=float))
            if q is not None:
                q[5] = (q[5] - start_deg[5] + 180) % 360 - 180 + start_deg[5]
                if abs(q[5]) > 359:
                    q[5] -= math.copysign(360, q[5])
                cost = np.abs(q - start_deg).max()
                if best is None or cost < best[0]:
                    best = (cost, q)
        return None if best is None else best[1]

    # ------------------------------------------------ 이동 (물리 스레드)
    def move_joints(self, goal_deg, vel_deg_s):
        self.stop_flag.clear()
        a, b = self.data.ctrl[:6].copy(), np.radians(goal_deg)
        seconds = max(0.2, 1.5 * float(np.abs(b - a).max()) / math.radians(max(1.0, vel_deg_s)))
        n = max(2, int(seconds / (TICK * self.model.opt.timestep)))
        for k in range(1, n + 1):
            s = k / n
            self._drive(a + (b - a) * s * s * (3 - 2 * s))
        self._settle()

    def move_line(self, target, vel_mm_s):
        """직선 이동. 중간 자세의 역기구학이 안 되면 False (움직이지 않음)."""
        self.stop_flag.clear()
        start, q = self.fk(np.degrees(self.data.ctrl[:6])), np.degrees(self.data.ctrl[:6]).copy()
        dist = float(np.linalg.norm(target[:3, 3] - start[:3, 3]))
        quat, w = np.empty(4), np.empty(3)
        mujoco.mju_mat2Quat(quat, (start[:3, :3].T @ target[:3, :3]).ravel())
        mujoco.mju_quat2Vel(w, quat, 1.0)
        seconds = max(0.2, 1.5 * dist / max(1.0, vel_mm_s), 1.5 * math.degrees(float(np.linalg.norm(w))) / 60.0)
        n, path = max(2, int(seconds / (TICK * self.model.opt.timestep))), []
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)
            t = np.eye(4)
            r, qk = np.empty(9), np.empty(4)
            angle = float(np.linalg.norm(w)) * s
            mujoco.mju_axisAngle2Quat(qk, w / max(1e-9, np.linalg.norm(w)), angle)
            mujoco.mju_quat2Mat(r, qk)
            t[:3, :3] = start[:3, :3] @ r.reshape(3, 3)
            t[:3, 3] = start[:3, 3] + (target[:3, 3] - start[:3, 3]) * s
            q2 = self.ik(t, q, 60)
            if q2 is None or np.abs(q2 - q).max() > 15:
                return False
            path.append(q2)
            q = q2
        for q in path:
            self._drive(np.radians(q))
        self._settle()
        return True

    def _drive(self, q):
        if self.stop_flag.is_set():
            self.data.ctrl[:6] = self.data.qpos[self.qadr]
            raise Stopped()
        self.data.ctrl[:6] = q
        self.advance()

    def _settle(self, limit=1.0):
        n = int(limit / (TICK * self.model.opt.timestep))
        for _ in range(n):
            self._drive(self.data.ctrl[:6].copy())
            if np.abs(self.data.qpos[self.qadr] - self.data.ctrl[:6]).max() < 5e-4 and np.abs(self.data.qvel[self.vadr]).max() < 5e-3:
                break

    # ------------------------------------------------ 그리퍼
    def touching(self):
        """두 손가락이 함께 닿은 물건."""
        hit = {}
        for c in self.data.contact[:self.data.ncon]:
            b1, b2 = self.model.geom_bodyid[c.geom1], self.model.geom_bodyid[c.geom2]
            for f, o in ((b1, b2), (b2, b1)):
                if f in self.fingers:
                    hit.setdefault(int(o), set()).add(int(f))
        return [k for k, b in self.item_body.items() if len(hit.get(b, ())) == 2]

    def grip_to(self, width_mm, seconds=0.8):
        goal, a = width_to_rad(width_mm), float(self.data.ctrl[self.rg2])
        n = int(seconds / (TICK * self.model.opt.timestep))
        for k in range(1, n + 1):
            self.data.ctrl[self.rg2] = a + (goal - a) * k / n
            self._drive(self.data.ctrl[:6].copy())

    def open(self, width_mm):
        for e in self.hold.values():
            self.data.eq_active[e] = 0
        self.grip_to(width_mm)

    def close(self, width_mm):
        """닫는다. 두 손가락에 닿은 물건이 있으면 쥔 것. 반환: 손가락 간격(mm)."""
        mu = self.faults.grip_mu()                     # 고장 주입: 쥘 때마다 마찰이 다름, 가끔 미끄러움
        self.model.geom_friction[self.finger_geoms, 0] = mu
        self.grip_to(max(0.0, width_mm - 6.0), 1.0)
        got = self.touching()
        if got and self.grasp == "assist":             # 미끄러짐만 막는다. 손가락에 안 닿았으면 붙이지 않음
            for k in got[:1]:
                self._weld(k)
        self.log(f"[시뮬 그리퍼] 닫음 폭 {self.width():.1f} mm, 쥔 물건 {got or '없음'}")
        return self.width()

    def _weld(self, key):
        e, b, d = self.hold[key], self.item_body[key], self.data
        r6 = d.xmat[self.link6].reshape(3, 3)
        rel_pos = r6.T @ (d.xpos[b] - d.xpos[self.link6])
        rel_quat = np.empty(4)
        mujoco.mju_mat2Quat(rel_quat, (r6.T @ d.xmat[b].reshape(3, 3)).ravel())
        self.model.eq_data[e, 0:3] = 0                 # 물건 쪽 기준점 = 물건 원점
        self.model.eq_data[e, 3:6] = rel_pos
        self.model.eq_data[e, 6:10] = rel_quat
        d.eq_active[e] = 1

    def held(self):
        return [k for k, e in self.hold.items() if self.data.eq_active[e]]

    # ------------------------------------------------ 장면
    def _place_free(self, key, xyz, yaw):
        a = self.model.joint(f"free_{key}").qposadr[0]
        v = self.model.joint(f"free_{key}").dofadr[0]
        self.data.qpos[a:a + 7] = [*xyz, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.data.qvel[v:v + 6] = 0

    def remove(self, product_ids):
        """작업대 위 물건 중 이 상품들만 밖으로 치운다 (2026-12-03: YOLO 가 못 본 물건 → 장면을 주문과 같게). 치운 키 목록."""
        out = []
        for i, k in enumerate(self.items):
            p, _ = self.item_pose(k)
            if k.split("_")[0] in product_ids and p[0] < 1500:
                self._place_free(k, (PARK_X, -1 + .3 * i, self.products[k.split("_")[0]]["height"] / 2000 + .001), 0)
                out.append(k)
        mujoco.mj_forward(self.model, self.data)
        self.advance(20)
        return out

    def park(self):
        """상자를 치우고 물건을 모두 밖으로."""
        for e in self.hold.values():
            self.data.eq_active[e] = 0
        for i, k in enumerate(self.items):
            self._place_free(k, (PARK_X, -1 + .3 * i, self.products[k.split("_")[0]]["height"] / 2000 + .001), 0)
        for n, bid in enumerate(self.boxes):
            self.data.mocap_pos[self.model.body(f"box_{bid}").mocapid[0]] = [PARK_X, 2 + n, .5]
        self.box_on = ""

    def put_box(self, box_id, xyz_m, yaw):
        if self.box_on == box_id:
            return
        for n, bid in enumerate(self.boxes):
            i = self.model.body(f"box_{bid}").mocapid[0]
            on = bid == box_id
            self.data.mocap_pos[i] = xyz_m if on else [PARK_X, 2 + n, .5]
            self.data.mocap_quat[i] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)] if on else [1, 0, 0, 0]
        self.box_on = box_id
        self.log(f"[시뮬] 상자 {box_id} 를 자리에 놓음")

    def spawn(self, poses):
        """poses: [(product_id, x_mm, y_mm, yaw_deg)]. 작업대에 놓고 가라앉힌다."""
        self.unghost()
        self.plan_picks = []
        self.park()
        used = {}
        for pid, x, y, yaw in poses:
            k = used.get(pid, 0)
            if pid not in POOL or k >= POOL[pid]:
                raise ValueError(f"{pid} 는 최대 {POOL.get(pid, 0)}개")
            used[pid] = k + 1
            self._place_free(f"{pid}_{k}", (x / 1000, y / 1000, TABLE_Z + self.products[pid]["height"] / 2000 + .002), math.radians(yaw))
        mujoco.mj_forward(self.model, self.data)
        self.advance(40)

    def ghost_except(self, key):
        """집기 도움: key 가 아닌 물건은 그리퍼와 닿지 않게 (물리 스레드에서)."""
        for k, gs in self.item_geoms.items():
            for g in gs:
                self.model.geom_conaffinity[g] = 3 if k == key else 1
        self.ghosted = key

    def unghost(self):
        for gs in self.item_geoms.values():
            for g in gs:
                self.model.geom_conaffinity[g] = 3
        self.ghosted = None

    def nearest_item(self, xy_mm, product_id=None):
        """작업대 위 물건 중 수평 거리가 가장 가까운 것 (집으려는 물건). product_id 를 주면 그 상품 중에서 (없으면 전체)."""
        keys = [k for k in self.items if product_id and k.split("_")[0] == product_id] or list(self.items)
        best = None
        for k in keys:
            p, _ = self.item_pose(k)
            if p[0] > 1500:                            # 치워 둔 물건
                continue
            d = float(np.hypot(p[0] - xy_mm[0], p[1] - xy_mm[1]))
            best = min(best, (d, k)) if best else (d, k)
        return best[1] if best else None

    def neighbor_top(self, exclude_key):
        """작업대 위 다른 물건 중 가장 높은 윗면 z (mm). 집기 도움을 끌 때 그리퍼가 그 위에 있는지 본다."""
        top = 0.0
        for k in self.items:
            if k == exclude_key:
                continue
            p, _ = self.item_pose(k)
            if p[0] > 1500:
                continue
            top = max(top, float(p[2]) + self.products[k.split("_")[0]]["height"] / 2.0)
        return top

    def pick_target(self, tcp_xy_mm):
        """집기 도움의 집는 물건 (두 단계): ① 계획의 집는 자리 중 그리퍼에 가장 가까운 것 → ② 그 자리에 가장 가까운 같은 상품.
        계획이 없으면 그리퍼에 가장 가까운 물건. 눕히기 자리(멈춤턱)에서 다시 집을 때는 그리퍼에 가장 가까운 물건 (2026-12-02)."""
        from .layout import in_station
        if self.plan_picks and not in_station(*tcp_xy_mm):
            x, y, pid = min(self.plan_picks, key=lambda p: np.hypot(p[0] - tcp_xy_mm[0], p[1] - tcp_xy_mm[1]))
            return self.nearest_item((x, y), pid)
        return self.nearest_item(tcp_xy_mm)

    def item_pose(self, key):
        b = self.item_body[key]
        return self.data.xpos[b] * 1000, self.data.xmat[b].reshape(3, 3).copy()

    # ------------------------------------------------ 카메라
    def render(self):
        """(RGB uint8, 깊이 mm uint16)."""
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, height=CAMERA[1], width=CAMERA[0])
        r = self.renderer
        r.disable_depth_rendering()
        r.update_scene(self.data, camera="wrist")
        rgb = r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(self.data, camera="wrist")
        depth = r.render() * 1000
        depth = np.where((depth > 100) & (depth < 3000), depth, 0)
        r.disable_depth_rendering()
        return rgb, depth.astype(np.uint16)

    def labels(self):
        """화소마다 물건 번호 (0 = 물건 아님). 인식 정답용."""
        r = self.renderer
        r.enable_segmentation_rendering()
        r.update_scene(self.data, camera="wrist")
        seg = r.render()
        r.disable_segmentation_rendering()
        geom = np.where(seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg[:, :, 0], -1)
        body = np.where(geom >= 0, self.model.geom_bodyid[np.maximum(geom, 0)], -1)
        out = np.zeros(body.shape, np.uint8)
        for i, k in enumerate(self.items):
            out[body == self.item_body[k]] = i + 1
        return out
