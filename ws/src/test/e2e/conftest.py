"""소스 트리의 최신 코드를 먼저 쓰게 경로를 넣는다 (메시지 · 서비스 타입은 설치본)."""
import os
import sys

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for pkg in ("packing_planner", "pack_control_sim", "integration_mock", "voice_processing", "ui"):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)
