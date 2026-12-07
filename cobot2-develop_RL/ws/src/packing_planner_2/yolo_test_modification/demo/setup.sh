#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS2 Jazzy를 설치한 뒤 다시 실행하세요." >&2
  exit 1
fi
set +u
source /opt/ros/jazzy/setup.bash
if [[ -n ${DOOSAN_SETUP:-} ]]; then source "$DOOSAN_SETUP"; fi
set -u
if ! ros2 pkg prefix dsr_msgs2 >/dev/null || ! ros2 pkg prefix dsr_common2 >/dev/null; then
  echo "Jazzy용 두산 드라이버를 빌드하고 DOOSAN_SETUP을 지정하세요." >&2
  exit 1
fi
rosdep install --from-paths "$root/ws/src" --ignore-src -r -y --rosdistro jazzy \
  --skip-keys "dsr_msgs2 dsr_common2"
python3 -m venv --system-site-packages "$root/.phase2-venv"
"$root/.phase2-venv/bin/python" -m pip install -r "$root/demo/requirements.txt"
cd "$root/ws"
colcon build --symlink-install
