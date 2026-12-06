"""Publish the GTA game window as a view-only ROS 2 RGB stream."""

import os
from pathlib import Path
import re
import subprocess
import time

from PIL import ImageGrab
from robonix_api import Err, Ok, Primitive
from robonix_api.ros import RosBackend
from sensor_msgs.msg import Image


gta_rgb = Primitive(id="gta_rgb", namespace="robonix/primitive")

_timer = None
_game_window = None
_last_warning = -10.0
_window_entry = re.compile(
    r'^\s*(0x[0-9a-f]+) "Grand Theft Auto V": \("steam_app_271590" "steam_app_271590"\)',
    re.MULTILINE,
)
_window_pid = re.compile(r"^_NET_WM_PID\(CARDINAL\) = ([0-9]+)$", re.MULTILINE)


def run_x11(display, *args):
    return subprocess.check_output(
        [args[0], "-display", display, *args[1:]],
        text=True, stderr=subprocess.DEVNULL, timeout=0.75,
    )


def is_gta_window(display, window):
    properties = run_x11(display, "xprop", "-id", hex(window), "WM_NAME", "_NET_WM_PID")
    if 'WM_NAME(STRING) = "Grand Theft Auto V"' not in properties:
        return False
    pid = _window_pid.search(properties)
    if pid is None:
        return False
    process_name = Path("/proc") / pid.group(1) / "comm"
    return process_name.read_text().strip() == "GTA5.exe"


def capture(display):
    global _game_window
    if _game_window is None:
        windows = run_x11(display, "xwininfo", "-root", "-tree")
        entry = _window_entry.search(windows)
        if entry is None:
            raise OSError("No GTA V game window on the background display")
        _game_window = int(entry.group(1), 16)
    if not is_gta_window(display, _game_window):
        raise OSError("The captured window does not belong to GTA5.exe")
    return ImageGrab.grab(xdisplay=display, window=_game_window)


@gta_rgb.on_init
def init(config):
    global _timer, _game_window, _last_warning
    display = str(config.get("display", ":52"))
    # Work exclusively on the isolated Xvnc display with its own authority.
    # Never inherit the physical desktop's DISPLAY or XAUTHORITY.
    if display != ":52":
        return Err("GTA RGB requires its isolated display :52")
    runtime_dir = Path(os.getenv("XDG_RUNTIME_DIR") or os.getenv("XDG_CACHE_HOME") or Path.home() / ".cache")
    xauth = Path(config.get("xauthority", runtime_dir / "gta-robonix/xvnc-xauth-52"))
    if not xauth.is_file():
        return Err(f"Missing GTA display authority: {xauth}")
    os.environ["XAUTHORITY"] = str(xauth)

    node = RosBackend.get().node
    publisher = gta_rgb.create_publisher(
        "robonix/primitive/camera/rgb", topic="/gta/camera/rgb", msg_type=Image,
        qos="best_effort",
    )
    _game_window = None
    _last_warning = -10.0

    def tick():
        global _game_window, _last_warning
        try:
            frame = capture(display)
        except (OSError, subprocess.SubprocessError) as exc:
            _game_window = None
            now = time.monotonic()
            if now - _last_warning >= 10:
                print(f"[gta_rgb] Waiting for GTA game view: {exc}", flush=True)
                _last_warning = now
            return
        stamp = node.get_clock().now().to_msg()
        frame.thumbnail((640, 400))
        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = "gta_game_view"
        message.width, message.height = frame.size
        message.encoding = "rgb8"
        message.step = 3 * message.width
        message.data = frame.tobytes()
        publisher.publish(message)

    _timer = node.create_timer(0.2, tick)
    return Ok()


@gta_rgb.on_shutdown
def shutdown():
    global _timer
    if _timer is not None:
        _timer.cancel()
        _timer = None
    return Ok()


if __name__ == "__main__":
    gta_rgb.run()
