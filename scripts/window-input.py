"""Send a click or key to a verified window on the GTA test display."""

import ctypes as c
import os
import subprocess
import sys
import time

window, expected_title, action, *args = sys.argv[1:]
if os.environ.get("DISPLAY") != ":52":
    raise SystemExit("GTA test input requires DISPLAY=:52")
window_id = int(window, 0)
info = subprocess.check_output(["xwininfo", "-id", window], text=True)
if expected_title not in info or "Map State: IsViewable" not in info:
    raise SystemExit("The requested window does not match a visible GTA window")

x11 = c.CDLL("libX11.so.6")
xtest = c.CDLL("libXtst.so.6")


def bind(lib, name, result, *arguments):
    function = getattr(lib, name)
    function.restype = result
    function.argtypes = arguments
    return function


dpy = bind(x11, "XOpenDisplay", c.c_void_p, c.c_char_p)(None)
if not dpy:
    raise SystemExit("Unable to open the GTA test display")

ptr, wid, integer = c.c_void_p, c.c_ulong, c.c_int
sync = bind(x11, "XSync", integer, ptr, integer)
bind(x11, "XRaiseWindow", integer, ptr, wid)(dpy, window_id)
bind(x11, "XSetInputFocus", integer, ptr, wid, integer, wid)(dpy, window_id, 2, 0)
sync(dpy, 0)
if action == "click":
    left = int(next(line.split(":")[1] for line in info.splitlines() if "Absolute upper-left X:" in line))
    top = int(next(line.split(":")[1] for line in info.splitlines() if "Absolute upper-left Y:" in line))
    x, y = map(int, args)
    bind(xtest, "XTestFakeMotionEvent", integer, ptr, integer, integer, integer, wid)(dpy, -1, left + x, top + y, 0)
    press = bind(xtest, "XTestFakeButtonEvent", integer, ptr, c.c_uint, integer, wid)
    code = 1
elif action == "key":
    symbol = bind(x11, "XStringToKeysym", wid, c.c_char_p)(args[0].encode())
    code = bind(x11, "XKeysymToKeycode", c.c_uint, ptr, wid)(dpy, symbol)
    if not code:
        raise SystemExit("Unknown X11 key")
    press = bind(xtest, "XTestFakeKeyEvent", integer, ptr, c.c_uint, integer, wid)
elif action == "focus":
    sys.exit()
else:
    raise SystemExit("Use click, key, or focus")

press(dpy, code, 1, 0)
sync(dpy, 0)
time.sleep(0.1)
press(dpy, code, 0, 0)
sync(dpy, 0)
