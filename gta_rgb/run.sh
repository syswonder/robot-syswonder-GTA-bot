#!/usr/bin/env bash
set -euo pipefail

package_dir="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")" && pwd)}"
python_env="$package_dir/rbnx-build/venv"
python_bin="${GTA_ROS_PYTHON:-$python_env/bin/python}"
api_dir="$(rbnx path robonix-api)"

set +u
source "$package_dir/../scripts/ros-env.sh"
set -u
export PYTHONPATH="$api_dir${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1

case "${1:-}" in
    build)
        if [[ -z "${GTA_ROS_PYTHON:-}" && ! -x "$python_bin" ]]; then
            uv venv --system-site-packages --python "$(command -v python3)" "$python_env"
        fi
        uv pip install --python "$python_bin" -r "$api_dir/pyproject.toml" --extra codegen Pillow
        "$python_bin" -c 'from PIL import Image; from sensor_msgs.msg import Image'
        for tool in xwininfo xprop import; do
            command -v "$tool" >/dev/null || { echo "Missing X11 capture tool: $tool" >&2; exit 1; }
        done
        rbnx codegen -p "$package_dir" --python "$python_bin"
        ;;
    start)
        exec "$python_bin" -u "$package_dir/driver.py"
        ;;
    *)
        echo 'Usage: run.sh build|start' >&2
        exit 2
        ;;
esac
