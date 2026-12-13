"""Window selection and capture checks. No X server or running game needed."""

import subprocess
import unittest
from unittest.mock import patch

import driver

WINDOW = '   0x123 "Grand Theft Auto V": ("steam_app_271590" "steam_app_271590")'
PROPERTIES = 'WM_NAME(STRING) = "Grand Theft Auto V"\n_NET_WM_PID(CARDINAL) = 123\n'


class CaptureTest(unittest.TestCase):
    def setUp(self):
        driver._game_window = None
        self.addCleanup(setattr, driver, "_game_window", None)
        self.commands = self.enterContext(patch.object(subprocess, "check_output"))
        self.comm = self.enterContext(patch.object(driver.Path, "read_text", return_value="GTA5.exe\n"))

    def test_rgb_from_verified_window(self):
        self.commands.side_effect = [WINDOW, PROPERTIES, b"P6\n2 1\n255\n\xff\0\0\0\0\xff"]
        frame = driver.capture(":52")
        self.assertEqual(frame.getpixel((0, 0)), (255, 0, 0))
        self.assertEqual(frame.getpixel((1, 0)), (0, 0, 255))
        command = self.commands.call_args.args[0]
        self.assertEqual(command[:6], ["import", "-display", ":52", "-silent", "-window", "0x123"])

    def test_no_matching_class_never_falls_back_to_root(self):
        self.commands.return_value = WINDOW.replace("steam_app_271590", "other")
        with self.assertRaises(OSError):
            driver.capture(":52")
        self.assertEqual(self.commands.call_count, 1)

    def test_cached_window_rechecks_process(self):
        driver._game_window = 0x123
        self.commands.return_value = PROPERTIES
        self.comm.return_value = "other\n"
        with self.assertRaises(OSError):
            driver.capture(":52")
        self.assertEqual(self.commands.call_count, 1)

    def test_wait_for_authority_and_subscriber(self):
        with patch.object(driver, "RosBackend") as backend, \
                patch.object(driver.gta_rgb, "create_publisher") as create, \
                patch.dict(driver.os.environ), patch.object(driver.Path, "is_file") as exists:
            self.addCleanup(driver.shutdown)
            driver.init({"display": ":52"})
            tick = backend.get.return_value.node.create_timer.call_args.args[1]
            create.return_value.get_subscription_count.return_value = 0
            tick()
            exists.assert_not_called()
            create.return_value.get_subscription_count.return_value = 1
            exists.return_value = False
            tick()
            self.commands.assert_not_called()
            create.return_value.publish.assert_not_called()
