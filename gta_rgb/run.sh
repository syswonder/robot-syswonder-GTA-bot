#!/usr/bin/env bash
set -euo pipefail

package_dir="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")" && pwd)}"
python_bin="${GTA_ROS_PYTHON:-$package_dir/../gta_primitive/rbnx-build/venv/bin/python}"
api_dir="$(rbnx path robonix-api)"

set +u
source "$package_dir/../scripts/ros-env.sh"
set -u
export PYTHONPATH="$api_dir${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1

case "${1:-}" in
    build)
        "$python_bin" -c 'from PIL import ImageGrab, features; from sensor_msgs.msg import Image; assert features.check_feature("xcb"), "Pillow must have X11/XCB support"'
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
