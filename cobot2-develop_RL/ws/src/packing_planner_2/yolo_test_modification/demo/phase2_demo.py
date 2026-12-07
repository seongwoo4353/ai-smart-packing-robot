#!/usr/bin/env python3
"""Launch the complete cobot2 demonstration using the existing ROS2 nodes."""
import argparse
from ipaddress import ip_address
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import yaml


def load_settings(path):
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError("settings YAML must be a mapping")
    return value


def resolve_path(value, base):
    path = Path(value).expanduser()
    return path if path.is_absolute() else (base / path).absolute()


def require_file(value, base, label):
    path = resolve_path(value, base)
    if not path.is_file():
        raise ValueError(f"{label} 파일을 찾을 수 없습니다: {path}")
    return path


def launch_args(settings, base, profile, arm):
    mock = profile == "mock"
    live = profile == "live"
    if live != arm:
        raise ValueError("live 프로필에만 --arm이 필요합니다")
    if arm and settings.get("confirm") not in ("popup", "ui"):
        raise ValueError("실물 시연은 사용자 확인이 필요합니다")
    if settings.get("confirm", "popup") not in ("popup", "ui"):
        raise ValueError("confirm은 popup 또는 ui여야 합니다")
    grid = settings.get("grid_mm", 5)
    if grid not in (5, 10):
        raise ValueError("grid_mm은 5 또는 10이어야 합니다")
    weights = require_file(Path(settings["checkpoints"]) / f"ppo_{grid}mm.pt", base, "PPO")
    python = require_file(settings["python"], base, "Python")
    voice = settings.get("voice", False)
    if not isinstance(voice, bool):
        raise ValueError("voice는 true 또는 false여야 합니다")
    if voice and not os.environ.get("OPENAI_API_KEY"):
        raise ValueError("음성 시연에는 OPENAI_API_KEY 환경변수가 필요합니다")
    port = int(settings.get("ui_port", 8000))
    if not 1 <= port <= 65535:
        raise ValueError("ui_port 범위를 확인하세요")
    values = {
        "mode": "mock" if mock else "real", "arm": "true" if live else "false",
        "ppo_execute": "false" if profile == "preview" else "true",
        "ppo_checkpoint": str(weights), "ppo_grid_mm": str(grid),
        "planner_python": str(python), "voice_python": str(python),
        "voice": "on" if voice else "off", "voice_auto_listen": "false",
        "confirm": settings.get("confirm", "popup"), "port": str(port),
    }
    if not mock:
        model = settings["transformer"]
        factory = model.get("factory", "")
        if not isinstance(factory, str) or not re.fullmatch(r"[\w.]+:\w+", factory):
            raise ValueError("transformer.factory에 실제 추론 로더 module:function을 지정하세요")
        checkpoint = require_file(model["checkpoint"], base, "Transformer")
        if checkpoint.name != "checkpoint_best_total.pth":
            raise ValueError("시연용 Transformer는 checkpoint_best_total.pth를 사용합니다")
        detector_python = require_file(model["python"], base, "검출용 Python")
        host = ip_address(settings.get("robot_host", ""))
        values.update(host=str(host), model_path=str(checkpoint), detector_factory=factory,
                      yolo_python=str(detector_python), perception_observe="false")
    return [f"{key}:={value}" for key, value in values.items()]


def main():
    demo = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, default=demo / "settings.yaml")
    sub = parser.add_subparsers(dest="command", required=True)
    t = sub.add_parser("train", help="train offline and write both checkpoints")
    t.add_argument("--orders", type=Path)
    t.add_argument("--updates", type=int, default=10)
    t.add_argument("--batch", type=int, default=4)
    r = sub.add_parser("run", help="launch the full ROS2 demonstration")
    r.add_argument("profile", choices=("mock", "preview", "dry-run", "live"))
    r.add_argument("--arm", action="store_true")
    r.add_argument("--print-command", action="store_true")
    args = parser.parse_args()
    base = args.settings.resolve().parent
    try:
        settings = load_settings(args.settings)
        if args.command == "train":
            python = require_file(settings["python"], base, "Python")
            output = resolve_path(settings["checkpoints"], base)
            command = [str(python), "-m", "packing_planner.phase2_cli", "--train-only",
                       "--output", str(output), "--updates", str(args.updates), "--batch", str(args.batch)]
            if args.orders:
                command += ["--train-orders", str(args.orders.resolve())]
            env = dict(os.environ)
            sources = demo.parent / "ws/src/packing_planner"
            env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(sources), env.get("PYTHONPATH"))))
            return subprocess.run(command, env=env).returncode
        command = ["ros2", "launch", "cobot2_bringup", "system.launch.py",
                   *launch_args(settings, base, args.profile, args.arm),
                   f"repo_root:={demo.parent}"]
        if args.print_command:
            import shlex
            print(shlex.join(command))
            return 0
        if not shutil.which("ros2"):
            raise ValueError("ROS2 Jazzy와 빌드한 ws/install/setup.bash를 먼저 source 하세요")
        return subprocess.run(command).returncode
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    sys.exit(main())
