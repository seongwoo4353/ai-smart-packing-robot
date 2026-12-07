"""M0609 실행 기록 → 그림 (계획 경유점 vs 실제 TCP, 상자 · 물건 배치, 관절 각도).

  python3 draw_run.py run.json robot_test.log run.png
  robot_test.log = `ros2 launch pack_control_sim robot_test.launch.py ... 2>&1 | tee robot_test.log` 로 남긴 로그
"""
import json
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

fam = next((f for f in ("Noto Sans CJK KR", "NanumSquare", "Noto Sans CJK JP")
            if any(f in x.name for x in font_manager.fontManager.ttflist)), None)
if fam:
    plt.rcParams["font.family"] = fam
plt.rcParams["axes.unicode_minus"] = False

rec = json.load(open(sys.argv[1], encoding="utf-8"))
log = open(sys.argv[2], encoding="utf-8").read()
out = sys.argv[3]
NAME = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "몽쉘"}
COL = {"P001": "#2f6fd6", "P004": "#6b9cec", "P002": "#c77a12", "P003": "#e3a54c"}

plan = rec["plans"][-1]
bx, by, bz = (v * 1000 for v in plan["box_pose"])           # 상자 원점 (로봇 베이스 mm, 선반 = 베이스)
L, W, H = plan["inner"]

# 계획 경유점 (pack_sim_server 로그: "   SIM-k step posx [x, y, z, a, b, c]")
wps = []
for m in re.finditer(r"\]: +(\S+) (\S+) posx \[([^\]]+)\]", log):
    v = [float(x) for x in m.group(3).split(",")]
    wps.append((m.group(1), m.group(2), v))
res = re.findall(r"결과: (.+)", log)

t0 = None
pos = [p for p in rec["posx"]]
# 움직이기 시작한 뒤만 (처음 정지 구간 제외)
moving = [p for k, p in enumerate(pos) if k and any(abs(p[i] - pos[k - 1][i]) > 0.5 for i in (1, 2, 3))]
start = moving[0][0] - 2 if moving else 0
pos = [p for p in pos if p[0] >= start]
ts = [p[0] - start for p in pos]
X, Y, Z = [p[1] for p in pos], [p[2] for p in pos], [p[3] for p in pos]


def cuboid(x, y, z, dx, dy, dz):
    v = [(x, y, z), (x + dx, y, z), (x + dx, y + dy, z), (x, y + dy, z),
         (x, y, z + dz), (x + dx, y, z + dz), (x + dx, y + dy, z + dz), (x, y + dy, z + dz)]
    f = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return [[v[i] for i in q] for q in f]


fig = plt.figure(figsize=(18, 11), dpi=120)
title = f"M0609 (두산 + ROS 2) 실행 결과 — 주문 {plan['order_id']}, 상자 {plan['box_id']} ({L:.0f}×{W:.0f}×{H:.0f})"
fig.suptitle(title + (f"\n/pack 결과: {res[-1]}" if res else ""), fontsize=14, fontweight="bold")

# ① 3D: 실제 TCP 경로 + 계획 경유점 + 상자 · 물건
ax = fig.add_subplot(2, 2, 1, projection="3d")
ax.add_collection3d(Poly3DCollection(cuboid(bx, by, bz, L, W, H), facecolor=(0.6, 0.65, 0.7, 0.06),
                                     edgecolor="#8a97a5", linewidths=0.8))
for it in plan["items"]:
    c, s = it["corner"], it["size"]
    ax.add_collection3d(Poly3DCollection(cuboid(bx + c[0], by + c[1], bz + c[2], *s),
                                         facecolor=COL.get(it["pid"], "#999"), alpha=0.75, edgecolor="white",
                                         linewidths=0.6))
    ax.text(bx + c[0] + s[0] / 2, by + c[1] + s[1] / 2, bz + c[2] + s[2] + 6, str(it["seq"]), fontsize=10,
            fontweight="bold", ha="center")
    p = it["pick"]
    ax.scatter([p[0] * 1000], [p[1] * 1000], [p[2] * 1000], color=COL.get(it["pid"], "#999"), s=40, marker="s")
if wps:
    ax.plot([w[2][0] for w in wps], [w[2][1] for w in wps], [w[2][2] for w in wps], color="#c2372f", lw=1.0,
            ls="--", marker="o", ms=3, label="계획 경유점 순서 (movel 명령)")
ax.scatter(X, Y, Z, color="#17202a", s=6, label="로봇 실제 TCP (약 1초 간격 기록)")
ax.scatter([0], [0], [0], color="k", marker="^", s=60, label="로봇 베이스")
ax.set_xlabel("X mm"); ax.set_ylabel("Y mm"); ax.set_zlabel("Z mm")
ax.view_init(elev=28, azim=-60)
ax.legend(loc="upper left", fontsize=8)
ax.set_title("① 3D: 집기(■) → 상자, 실제 경로와 경유점", fontsize=11, loc="left")

# ② 위에서 (x · y)
ax2 = fig.add_subplot(2, 2, 2)
ax2.add_patch(plt.Rectangle((bx, by), L, W, fill=False, ec="#8a97a5", lw=1.5, ls="--"))
for it in plan["items"]:
    c, s = it["corner"], it["size"]
    ax2.add_patch(plt.Rectangle((bx + c[0], by + c[1]), s[0], s[1], fc=COL.get(it["pid"], "#999"), alpha=0.7, ec="white"))
    tag = f"{it['seq']} {NAME.get(it['pid'], it['pid'])}" + (" (밀어 놓기)" if it["method"] == "push_down" else "") \
        + (" (도구 밀기)" if it["tool"] else "")
    ax2.text(bx + c[0] + s[0] / 2, by + c[1] + s[1] / 2, tag, ha="center", va="center", fontsize=8.5, color="white",
             fontweight="bold")
    p = it["pick"]
    ax2.plot(p[0] * 1000, p[1] * 1000, "s", color=COL.get(it["pid"], "#999"), ms=9)
    ax2.annotate(NAME.get(it["pid"], ""), (p[0] * 1000, p[1] * 1000), textcoords="offset points", xytext=(6, -10),
                 fontsize=8)
sc = ax2.scatter(X, Y, c=ts, cmap="viridis", s=4)
fig.colorbar(sc, ax=ax2, label="시간 (s)", shrink=0.8)
if wps:
    ax2.plot([w[2][0] for w in wps], [w[2][1] for w in wps], "--", color="#c2372f", lw=0.8, marker="x", ms=4,
             label="계획 경유점 순서")
ax2.plot(0, 0, "k^", ms=10, label="로봇 베이스")
ax2.set_aspect("equal"); ax2.grid(alpha=0.3); ax2.legend(fontsize=8, loc="lower left")
ax2.set_xlabel("X mm"); ax2.set_ylabel("Y mm")
ax2.set_title("② 위에서: 작업대(■) → 상자 안 자리, 색 = 시간", fontsize=11, loc="left")

# ③ TCP 높이 · 그리퍼 단계
ax3 = fig.add_subplot(2, 2, 3)
ax3.plot(ts, Z, "o", color="#17202a", ms=3, label="실제 TCP Z (약 1초 간격)")
if wps:
    import numpy as np
    wz = [w[2][2] for w in wps]
    ax3b = ax3.twiny()
    ax3b.plot(range(len(wz)), wz, "--", color="#c2372f", marker=".", lw=0.8, label="계획 경유점 Z (순번)")
    ax3b.set_xlabel("계획 경유점 순번", color="#c2372f", fontsize=9)
    ax3b.legend(fontsize=8, loc="upper center")
ax3.axhline(bz, color="#8a97a5", ls="--", lw=1, label=f"상자 바닥 {bz:.0f}mm")
ax3.axhline(bz + H, color="#8a97a5", ls=":", lw=1, label=f"상자 윗면 {bz + H:.0f}mm")
ax3.set_xlabel("시간 (s)"); ax3.set_ylabel("Z mm"); ax3.grid(alpha=0.3); ax3.legend(fontsize=8)
ax3.set_title("③ 높이: 집기 · 들기 · 상자 위 · 내려놓기 반복 (아래 축 = 시간, 위 축 = 경유점 순번)", fontsize=11, loc="left")

# ④ 관절 각도
ax4 = fig.add_subplot(2, 2, 4)
js = [j for j in rec["joints"] if j[0] >= start]
if js:
    names = js[0][1]
    import math
    for k, nm in enumerate(names):
        ax4.plot([j[0] - start for j in js], [math.degrees(j[2][k]) for j in js], lw=1, label=nm)
ax4.set_xlabel("시간 (s)"); ax4.set_ylabel("deg"); ax4.grid(alpha=0.3); ax4.legend(fontsize=8, ncol=3)
ax4.set_title("④ 관절 각도 (/dsr01/joint_states)", fontsize=11, loc="left")

plt.tight_layout(rect=(0, 0, 1, 0.94))
plt.savefig(out, facecolor="white")
print("saved", out, "posx", len(pos), "waypoints", len(wps), "result", res[-1:] )
