# Source from a Bash entry point. Prefer an explicit setup or an active overlay.
if [[ -z "${GTA_ROS_SETUP:-}" ]] && command -v ros2 >/dev/null; then
    return 0
fi
if [[ -z "${GTA_ROS_SETUP:-}" ]] && command -v dpkg-query >/dev/null; then
    GTA_ROS_SETUP="$(dpkg-query -L "ros-${ROS_DISTRO:-lyrical}-ros-workspace" 2>/dev/null |
        awk '/\/setup\.bash$/ {print; exit}')" || true
fi
if [[ ! -r "${GTA_ROS_SETUP:-}" ]]; then
    echo "Source ROS 2 first or set GTA_ROS_SETUP to its setup.bash." >&2
    return 1
fi
export GTA_ROS_SETUP
source "$GTA_ROS_SETUP"
