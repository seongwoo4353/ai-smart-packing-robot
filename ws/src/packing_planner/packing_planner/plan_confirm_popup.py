"""계획 확인 팝업 (2026-11-28): 계획이 정한 상자 · 적재 위치 · 순서를 보여 주고 "작업을 수행하시겠습니까?" 네 / 아니오.

  ros2 run packing_planner confirm_popup
  (robot_test.launch.py 가 같이 띄움. 3D 는 RViz 의 /plan/markers — 상자 · 놓을 자리 · 물건)

흐름: 계획 노드가 /plan/preview (PackingPlan) 를 내보냄 → 이 창이 위에서 본 상자 그림 · 물건 표를 띄움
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
NAMES = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "몽쉘"}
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
                      "open": it.gripper_open_width_mm, "grip": it.gripper_grip_width_mm})
    return {"order_id": msg.order_id, "box_id": msg.box_id,
            "inner": (msg.box_inner_mm.x, msg.box_inner_mm.y, msg.box_inner_mm.z),
            "box_pose": (msg.box_pose.position.x, msg.box_pose.position.y, msg.box_pose.position.z),
            "items": items, "util": msg.space_utilization, "warnings": list(msg.warnings)}


def should_ask(msg, asked: set) -> bool:
    return bool(msg.order_id) and msg.order_id not in asked and not msg.is_replan and len(msg.items) > 0 \
        and msg.pack_mode != "box_transfer"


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
            threading.Event().wait(0.5)
        return "계획 노드가 응답하지 않음"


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
    tk.Label(win, text="위에서 본 적재 위치 (숫자 = 넣는 순서). 3D 는 RViz 화면", fg="#5a6775").pack(padx=12, anchor="w")
    scale = min(420 / max(L, 1), 260 / max(W, 1))
    cw, ch = L * scale + 40, W * scale + 40
    cv = tk.Canvas(win, width=cw, height=ch, bg="white", highlightthickness=0)
    cv.pack(padx=12, pady=6)
    cv.create_rectangle(20, 20, 20 + L * scale, 20 + W * scale, outline="#8a97a5", width=2, dash=(4, 3))
    for k, it in enumerate(sorted(s["items"], key=lambda i: (i["corner"][2], i["seq"]))):
        x, y, _ = it["corner"]
        sx, sy, _ = it["size"]
        x0, y0 = 20 + x * scale, 20 + (W - y - sy) * scale          # 상자 y 가 위쪽
        col = COLORS[it["seq"] % len(COLORS)]
        cv.create_rectangle(x0, y0, x0 + sx * scale, y0 + sy * scale, fill=col, outline="white", stipple="" if it["corner"][2] < 1 else "gray50")
        cv.create_text(x0 + sx * scale / 2, y0 + sy * scale / 2, text=f"{it['seq']} {it['name']}", fill="white",
                       font=("", 10, "bold"))
    cv.create_text(cw / 2, ch - 8, text="x (긴 변) →", fill="#5a6775")
    tree = ttk.Treeview(win, columns=("seq", "name", "corner", "size", "grip", "method"), show="headings", height=6)
    for col, txt, w in (("seq", "순서", 40), ("name", "물건", 80), ("corner", "자리 x, y, z (mm)", 150),
                        ("size", "크기 (mm)", 120), ("grip", "쥐기 / 벌림", 90), ("method", "방법", 90)):
        tree.heading(col, text=txt)
        tree.column(col, width=w, anchor="center")
    for it in s["items"]:
        tree.insert("", "end", values=(it["seq"], it["name"], ", ".join(f"{v:.0f}" for v in it["corner"]),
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

    def reply(yes: bool):
        for b in btns.winfo_children():
            b.configure(state="disabled")
        status.configure(text="보내는 중…")
        win.update_idletasks()
        msg = node.answer(s["order_id"], yes)
        status.configure(text=f"{'네' if yes else '아니오'} → {msg}")
        win.after(1200, win.destroy)
    tk.Button(btns, text="네", width=10, command=lambda: reply(True), bg="#0e6a72", fg="white").pack(side="left", padx=8)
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
