"""계획 확인 팝업 (2026-11-28): 계획이 정한 상자 · 적재 위치 · 순서를 보여 주고 "작업을 수행하시겠습니까?" 네 / 아니오.

  ros2 run packing_planner confirm_popup
  (robot_test.launch.py 가 같이 띄움. RViz 의 /plan/markers 에도 로봇과 함께 3D 로 나옴)

흐름: 계획 노드가 /plan/preview (PackingPlan) 를 내보냄 → 이 창이 3D 적재 그림(마우스로 돌려 보기) · 물건 표를 띄움
     → 네: /plan/confirm(order_id, confirm=true) → 계획 노드가 상자 운반 · 물건 적재 시작
     → 아니오: confirm=false → 계획 노드가 작업 취소 (/alert USER_CANCELLED)
재계획 미리 보기(is_replan)와 상자 운반 goal 은 묻지 않는다 (처음 계획만).
"""
from __future__ import annotations

import queue
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from packing_interfaces.msg import PackingPlan
from packing_interfaces.srv import PlanConfirm

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
NAMES = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸",
         "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}      # DB 2026-11-29
COLORS = ["#2f6fd6", "#c77a12", "#1e8a4c", "#9b3fb5", "#c2372f", "#0e6a72"]
METHOD = {"": "", "push_down": "밀어 놓기", "tool_push": "도구로 밀기"}


def plan_summary(msg) -> dict:
    """PackingPlan → 화면에 쓸 값 (ROS · Tk 없이 시험 가능)."""
    items = []
    for it in msg.items:
        c, s = it.placement_min_corner_mm, it.placed_size_mm
        items.append({"seq": int(it.sequence), "id": it.instance_id, "pid": it.product_id,
                      "name": NAMES.get(it.product_id, it.product_id),
                      "corner": (c.x, c.y, c.z), "size": (s.x, s.y, s.z),
                      "method": METHOD.get(it.place_method, it.place_method) + (" · 세움" if it.tipped else ""),
                      "orient": orientation_text(it.placed_size_mm, it.tipped, getattr(it, "tip_axis", ""),
                                                 it.place_method),
                      "open": it.gripper_open_width_mm, "grip": it.gripper_grip_width_mm})
    return {"order_id": msg.order_id, "box_id": msg.box_id,
            "inner": (msg.box_inner_mm.x, msg.box_inner_mm.y, msg.box_inner_mm.z),
            "box_pose": (msg.box_pose.position.x, msg.box_pose.position.y, msg.box_pose.position.z),
            "items": items, "util": msg.space_utilization, "warnings": list(msg.warnings)}


def orientation_text(size, tipped: bool, tip_axis: str = "", place_method: str = "") -> str:
    """놓는 방향: 가로 = 긴 변이 상자 x(긴 변) 방향, 세로 = 상자 y 방향, 세움 = 원래 높이가 아닌 면이 바닥."""
    sx, sy = (size.x, size.y) if hasattr(size, "x") else (size[0], size[1])
    turn = "가로" if sx >= sy else "세로"
    if place_method == "push_down":
        return f"눕힘 · {turn} (밀어 눕힘)"
    if tipped:
        up = {"length": "긴 변", "width": "짧은 변"}.get(tip_axis, tip_axis or "옆면")
        return f"세움 ({up}↑) · {turn}"
    return f"눕힘 · {turn}"


def should_ask(msg, asked: set) -> bool:
    return bool(msg.order_id) and msg.order_id not in asked and not msg.is_replan and len(msg.items) > 0 \
        and msg.pack_mode != "box_transfer"


YES_WAIT_S = 9          # 계획 노드 confirm.min_wait_s(8초) 보다 조금 길게


class ConfirmNode(Node):
    def __init__(self, q: queue.Queue):
        super().__init__("plan_confirm_popup")
        self._q = q
        self._asked: set[str] = set()
        self.create_subscription(PackingPlan, "/plan/preview", self._on_plan, LATCHED)
        self.cli = self.create_client(PlanConfirm, "/plan/confirm")

    def _on_plan(self, msg) -> None:
        if should_ask(msg, self._asked):
            self._asked.add(msg.order_id)
            self._q.put(plan_summary(msg))

    def answer(self, order_id: str, yes: bool) -> str:
        if not self.cli.wait_for_service(timeout_sec=3.0):
            return "/plan/confirm 없음 (계획 노드 확인)"
        req = PlanConfirm.Request()
        req.order_id, req.confirm = order_id, bool(yes)
        for _ in range(10):                                 # 계획 노드가 확인 대기에 들어가기 전이면 잠깐 기다려 다시
            fut = self.cli.call_async(req)
            ev = threading.Event()
            fut.add_done_callback(lambda _f: ev.set())
            ev.wait(3.0)
            r = fut.result() if fut.done() else None
            if r is not None and r.accepted:
                return r.message
            if r is not None and "안내가 끝나기 전" in r.message:
                return r.message                           # 기다렸다가 대신 누르지 않는다
            threading.Event().wait(0.5)
        return "계획 노드가 응답하지 않음"


def _cuboid_faces(x, y, z, dx, dy, dz):
    v = [(x, y, z), (x + dx, y, z), (x + dx, y + dy, z), (x, y + dy, z),
         (x, y, z + dz), (x + dx, y, z + dz), (x + dx, y + dy, z + dz), (x, y + dy, z + dz)]
    return [[v[i] for i in f] for f in ((0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))]


def _draw_3d(win, s: dict, L: float, W: float, H: float) -> None:
    """상자(점선 틀) 안에 물건을 색깔 직육면체로. matplotlib 3D 를 Tk 창에 넣어 마우스로 돌려 볼 수 있게."""
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib import font_manager
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure
    from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection
    fam = next((f for f in ("Noto Sans CJK KR", "NanumGothic", "NanumSquare", "Noto Sans CJK JP")
                if any(f in x.name for x in font_manager.fontManager.ttflist)), None)
    fig = Figure(figsize=(6.4, 4.2), dpi=90)
    ax = fig.add_subplot(111, projection="3d")
    c = [(0, 0, 0), (L, 0, 0), (L, W, 0), (0, W, 0), (0, 0, H), (L, 0, H), (L, W, H), (0, W, H)]
    edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
    ax.add_collection3d(Line3DCollection([[c[a], c[b]] for a, b in edges], colors="#8a97a5", linewidths=1,
                                         linestyles="--"))
    ax.add_collection3d(Poly3DCollection([[c[0], c[1], c[2], c[3]]], facecolor="#e7ecf1", alpha=0.6))
    faces, cols = [], []
    for it in s["items"]:
        x, y, z = it["corner"]
        dx, dy, dz = it["size"]
        col = COLORS[it["seq"] % len(COLORS)]
        for f in _cuboid_faces(x, y, z, dx, dy, dz):
            faces.append(f)
            cols.append(col)
    ax.computed_zorder = False                       # 번호가 상자 뒤에 가려지지 않게 (그리는 순서대로)
    if faces:
        ax.add_collection3d(Poly3DCollection(faces, facecolors=cols, edgecolors="white", linewidths=0.6, alpha=0.9,
                                             zorder=1))
    for it in s["items"]:
        x, y, z = it["corner"]
        dx, dy, dz = it["size"]
        ax.text(x + dx / 2, y + dy / 2, z + dz + 4, str(it["seq"]), ha="center", fontsize=11, fontweight="bold",
                fontfamily=fam, zorder=10, bbox=dict(boxstyle="circle,pad=0.15", fc="white", ec="#17202a", lw=0.8))
    m = max(L, W, H)
    ax.set_xlim(0, m); ax.set_ylim(0, m); ax.set_zlim(0, m * 0.6)
    ax.set_box_aspect((1, 1, 0.6))
    ax.set_xlabel("x (긴 변) mm", fontfamily=fam); ax.set_ylabel("y mm", fontfamily=fam); ax.set_zlabel("z mm")
    ax.view_init(elev=28, azim=-58)
    fig.tight_layout()
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.draw()
    canvas.get_tk_widget().pack(padx=12, pady=6)


def _box_label(bid: str) -> str:
    return {"B001": "1호 (B001)", "B002": "2호 (B002)", "B003": "2-1호 (B003)"}.get(bid, bid)


def _show(root, node: ConfirmNode, s: dict) -> None:
    import tkinter as tk
    from tkinter import ttk
    win = tk.Toplevel(root)
    win.title(f"계획 확인 · {s['order_id']}")
    win.attributes("-topmost", True)
    L, W, H = s["inner"]
    tk.Label(win, text=f"상자 {_box_label(s['box_id'])}  안쪽 {L:.0f} × {W:.0f} × {H:.0f} mm   채움률 {s['util'] * 100:.0f}%   "
                       f"물건 {len(s['items'])}개", font=("", 12, "bold")).pack(padx=12, pady=(12, 4), anchor="w")
    tk.Label(win, text="3D 적재 미리 보기 (숫자 = 넣는 순서, 마우스로 돌려 보기). RViz 에는 로봇과 함께 나옴",
             fg="#5a6775").pack(padx=12, anchor="w")
    _draw_3d(win, s, L, W, H)
    tree = ttk.Treeview(win, columns=("seq", "name", "orient", "corner", "size", "grip", "method"), show="headings",
                        height=6)
    for col, txt, w in (("seq", "순서", 40), ("name", "물건", 70), ("orient", "놓는 방향", 150),
                        ("corner", "자리 x, y, z (mm)", 130), ("size", "놓인 크기 (mm)", 120),
                        ("grip", "쥐기 / 벌림", 80), ("method", "방법", 80)):
        tree.heading(col, text=txt)
        tree.column(col, width=w, anchor="center")
    for it in s["items"]:
        tree.insert("", "end", values=(it["seq"], it["name"], it.get("orient", ""),
                                       ", ".join(f"{v:.0f}" for v in it["corner"]),
                                       " × ".join(f"{v:.0f}" for v in it["size"]),
                                       f"{it['grip']:.0f} / {it['open']:.0f}", it["method"]))
    tree.pack(padx=12, pady=6, fill="x")
    for w in s["warnings"][:4]:
        tk.Label(win, text=f"· {w}", fg="#a87300", wraplength=560, justify="left").pack(padx=12, anchor="w")
    label = {"B001": "1호 (소)", "B002": "2호 (중)", "B003": "2-1호 (대)"}.get(s["box_id"], s["box_id"])
    tk.Label(win, text=f"▶ {label} 상자를 빨간 테이프 자리에 놓아 주세요", font=("", 13, "bold"),
             fg="#c2372f").pack(pady=(10, 2))
    tk.Label(win, text="상자를 놓았으면, 작업을 수행하시겠습니까?", font=("", 13, "bold")).pack(pady=(2, 4))
    status = tk.Label(win, text="", fg="#0e6a72")
    status.pack()
    btns = tk.Frame(win)
    btns.pack(pady=(4, 12))

    sent = []

    def reply(yes: bool):
        sent.append(1)
        for b in btns.winfo_children():
            b.configure(state="disabled")
        status.configure(text="보내는 중…")
        win.update_idletasks()
        msg = node.answer(s["order_id"], yes)
        status.configure(text=f"{'네' if yes else '아니오'} → {msg}")
        if "안내가 끝나기 전" in msg:
            for b in btns.winfo_children():
                b.configure(state="normal")
            return
        win.after(1200, win.destroy)
    yes = tk.Button(btns, text="네", width=10, command=lambda: reply(True), bg="#0e6a72", fg="white", state="disabled")
    yes.pack(side="left", padx=8)

    def count(left):
        """상자 안내가 끝날 때까지 [네] 를 막는다 (2026-12-01)."""
        if not yes.winfo_exists() or sent:
            return
        if left <= 0:
            yes.configure(text="네", state="normal")
            return
        yes.configure(text=f"네 ({left})")
        win.after(1000, lambda: count(left - 1))
    count(YES_WAIT_S)
    tk.Button(btns, text="아니오", width=10, command=lambda: reply(False)).pack(side="left", padx=8)
    win.protocol("WM_DELETE_WINDOW", lambda: reply(False))


def main(args=None) -> None:
    import tkinter as tk
    rclpy.init(args=args)
    q: queue.Queue = queue.Queue()
    node = ConfirmNode(q)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    root = tk.Tk()
    root.withdraw()                                          # 확인 창만 띄운다

    def poll():
        try:
            while True:
                _show(root, node, q.get_nowait())
        except queue.Empty:
            pass
        root.after(200, poll)
    root.after(200, poll)
    node.get_logger().info("계획 확인 팝업 대기 (/plan/preview)")
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
