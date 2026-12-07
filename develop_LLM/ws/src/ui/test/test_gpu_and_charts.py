"""개발자 화면 (2026-12-01): GPU 읽기 · 그래프 ①②③ 데이터 (pack_ui 소식에서)."""
import subprocess
from types import SimpleNamespace

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("rclpy")
from ui.web_ui import flow_charts, read_gpu  # noqa: E402

FlowBus = pytest.importorskip("pack_ui.feeds").FlowBus


def test_read_gpu_parses_first_line():
    fake = lambda *a, **k: SimpleNamespace(returncode=0, stdout="12, 1400, 8188\n3, 10, 8188\n")  # noqa: E731
    assert read_gpu(fake) == {"util": 12.0, "mem_used_mb": 1400.0, "mem_total_mb": 8188.0,
                              "mem_pct": pytest.approx(17.1, abs=0.1)}


@pytest.mark.parametrize("fake", [
    lambda *a, **k: (_ for _ in ()).throw(FileNotFoundError()),
    lambda *a, **k: (_ for _ in ()).throw(subprocess.TimeoutExpired("nvidia-smi", 1.0)),
    lambda *a, **k: SimpleNamespace(returncode=0, stdout="[N/A], x\n"),
    lambda *a, **k: SimpleNamespace(returncode=9, stdout="")])
def test_read_gpu_none_on_failure(fake):
    assert read_gpu(fake) is None


def test_flow_charts_from_bus():
    bus = FlowBus()
    bus.publish("struct", stage="scan", impl=["obsn"], sub={})
    bus.publish("residual", data={"item": "A#1", "dx": 1.0, "dy": 0.0, "tol_xy": 4.0, "within": True, "fix": 0})
    bus.publish("order_done", data={"stage_s": {"scan": 10, "plan": 1, "pick_place": 80, "fix": 0}})
    c = flow_charts(bus)
    assert len(c["residual"]) == 1 and c["stages"][-1]["pick_place"] == 80 and c["loop"] == []


def test_flow_charts_new_order_clears_residual_and_keeps_10_stages():
    bus = FlowBus()
    for i in range(12):
        bus.publish("struct", stage="scan", impl=["obsn"], sub={})
        bus.publish("residual", data={"item": f"A#{i}", "dxy_mm": 1.0, "tol_xy": 4.0, "within": True})
        bus.publish("order_done", data={"stage_s": {"scan": i, "plan": 0, "pick_place": 1, "fix": 0}})
    bus.publish("loop", data={"dt_ms": 20.1, "lat_ms": 9.0})
    c = flow_charts(bus)
    assert [r["item"] for r in c["residual"]] == ["A#11"]
    assert len(c["stages"]) == 10 and c["stages"][-1]["scan"] == 11
    assert c["loop"] == [{"dt_ms": 20.1, "lat_ms": 9.0, "t": pytest.approx(c["loop"][0]["t"])}]
    assert flow_charts(None) == {"residual": [], "stages": [], "loop": []}


class _FakeBridge:
    def __init__(self, mode):
        self.run = {"mode": mode}
        self.flow_bus = None

    def create_subscription(self, *a, **k):
        return None


@pytest.mark.parametrize("mode,allowed", [("mock", True), ("sim", True), ("real", False), ("emulator", False)])
def test_mount_flow_demo_only_in_mock_sim(tmp_path, mode, allowed):
    from argparse import Namespace

    from fastapi import FastAPI
    from ui.web_ui import mount_flow
    app, br = FastAPI(), _FakeBridge(mode)
    args = Namespace(flow="on", robot_yaml="", robot="none", arm="false", vel="30", model_path="",
                     flow_json=str(tmp_path / "p.json"), repo_root="")
    assert mount_flow(app, br, args)["enabled"]
    assert app.state.flow_app.state.allow_demo is allowed and br.flow_bus is app.state.flow_app.state.bus
