#!/usr/bin/env bash
set -euo pipefail

package_dir="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")" && pwd)}"
repo_dir="$(cd "$package_dir/.." && pwd)"
cd "$package_dir"
python_env="$package_dir/rbnx-build/venv"
python_bin="${GTA_ROS_PYTHON:-$python_env/bin/python}"
api_dir="$(rbnx path robonix-api)"

case "${1:-}" in
    build)
        if [[ -z "${GTA_ROS_PYTHON:-}" && ! -x "$python_bin" ]]; then
            uv venv --system-site-packages --python "$(command -v python3)" "$python_env"
        fi
        uv pip install --python "$python_bin" -r "$api_dir/pyproject.toml" --extra codegen
        rbnx codegen -p "$package_dir" --python "$python_bin"
        ;;
    start)
        # Keep headless simulation and already-running games independent of Steam.
        if [[ "${GTA_LAUNCH_GAME:-0}" == 1 ]] && ! pgrep -u "$UID" -x GTA5.exe >/dev/null; then
            "$repo_dir/scripts/gta-offscreen" launch
        fi
        set +u
        source "$package_dir/../scripts/ros-env.sh"
        set -u
        export PYTHONPATH="$api_dir:$repo_dir/bridge${PYTHONPATH:+:$PYTHONPATH}"
        export PYTHONDONTWRITEBYTECODE=1
        exec "$python_bin" -u driver.py
        ;;
    *)
        echo 'Usage: run.sh build|start' >&2
        exit 2
        ;;
esac
