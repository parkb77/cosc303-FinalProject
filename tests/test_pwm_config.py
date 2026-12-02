import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


# PwmConfigTests
class PwmConfigTests(unittest.TestCase):

    # check rejects unsafe or invalid duties and ramp
    def test_rejects_unsafe_or_invalid_duties_and_ramp(self):
        for text in ("max_duty = 0.9", "left_duty = 0.7", "right_duty = nan",
                     "ramp_s = 0.01", "sync_max_trim = 0.9"):
            with self.subTest(text=text), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / "bad.conf"
                path.write_text(text + "\n")
                result = subprocess.run([str(ROOT / "build/motion_api"),
                                         "--config", str(path)], input="", text=True,
                                        capture_output=True, timeout=2)
                self.assertEqual(result.returncode, 2)
                self.assertEqual(result.stdout, "")

    # check check mode rejects motor enable
    def test_check_mode_rejects_motor_enable(self):
        result = subprocess.run([str(ROOT / "build/motion_api"), "--backend", "gpio",
                                 "--pwm-check", "--encoders-verified", "--enable-motors"],
                                input="", text=True, capture_output=True, timeout=2)
        self.assertEqual(result.returncode, 2)
        self.assertIn("pwm_check_requires_gpio_without", result.stderr)
