"""
Tes simulasi logika navigasi - TANPA hardware, TANPA kamera, TANPA YOLO.

Memakai GPIO mock, kamera palsu, dan "vision" palsu yang menjalankan skenario
deteksi yang sudah ditentukan. Jalankan dari folder root proyek:

    ROBOT_MOCK_GPIO=1 python -m unittest discover -s tests -v
"""

import os
import sys
import threading
import time
import unittest
from pathlib import Path

os.environ["ROBOT_MOCK_GPIO"] = "1"
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import numpy as np

import config
from src.gpio_compat import GPIO
from src.line_sensor import LineGuard, LineSensor
from src.motor_control import RobotDrive
from src.navigator import Navigator, NavResult
from src.vision import Detection, normalize_label

FRAME_W, FRAME_H = 320, 240


def det(center_x, conf=0.9):
    return Detection("loker 1", 0, conf, center_x - 30, 60, center_x + 30, 180)


class RecordingDrive(RobotDrive):
    """RobotDrive asli (di atas GPIO mock) yang mencatat perintah gerak."""

    def __init__(self):
        super().__init__()
        self.commands = []

    def _set_sides(self, left, right):
        if not self._locked:
            self.commands.append((left, right))
        super()._set_sides(left, right)


class FakeCamera:
    def read(self, newer_than=0.0, timeout=None):
        return np.zeros((FRAME_H, FRAME_W, 3), dtype=np.uint8), time.monotonic()


class FakeVision:
    """Setiap find_target() mengambil satu item skenario: (deteksi|None, efek_samping|None)."""

    def __init__(self, script):
        self._script = list(script)

    def resolve_class_id(self, label):
        return 0

    def find_target(self, frame, label):
        if not self._script:
            raise AssertionError("Skenario habis: robot tidak berhenti seperti yang diharapkan")
        item = self._script.pop(0)
        detection, side_effect = item if isinstance(item, tuple) else (item, None)
        if side_effect:
            side_effect()
        return detection


def line_on():
    GPIO.set_input(config.LINE_SENSOR_PIN, config.LINE_DETECTED_STATE)


def line_off():
    GPIO.set_input(config.LINE_SENSOR_PIN, 1 - config.LINE_DETECTED_STATE)


class NavigationSimTest(unittest.TestCase):
    def setUp(self):
        self._saved = {k: getattr(config, k) for k in dir(config) if k.isupper()}
        # Parameter dipercepat & dibedakan agar mudah dibedakan di log perintah
        config.FORWARD_SPEED, config.TURN_SPEED = 60, 55
        config.SCAN_SPEED, config.BACKUP_SPEED = 40, 45
        config.SCAN_PULSE_S = 0.02
        config.TURN_PULSE_MIN_S, config.TURN_PULSE_MAX_S = 0.01, 0.02
        config.FORWARD_PULSE_S = 0.02
        config.SETTLE_TIME_S = 0.01
        config.START_ON_LINE_EXTRA_BACKUP_S = 0.01
        config.START_ON_LINE_BACKUP_MAX_S = 0.5
        config.NAVIGATION_TIMEOUT_S = 5
        config.LINE_DETECTED_STATE = 1
        config.LINE_DEBOUNCE_SAMPLES = 1
        config.TARGET_LOST_FRAMES = 3

        line_off()
        self.drive = RecordingDrive()
        self.sensor = LineSensor()
        self.guard = LineGuard(self.sensor, on_detect=self.drive.emergency_stop)
        self.guard.start()

    def tearDown(self):
        self.guard.shutdown()
        self.drive.cleanup()
        for key, value in self._saved.items():
            setattr(config, key, value)

    def navigate(self, script):
        nav = Navigator(self.drive, self.sensor, self.guard, FakeCamera(), FakeVision(script))
        return nav.go_to("loker 1")

    def assert_motors_off(self):
        self.assertTrue(GPIO.pwms, "PWM belum dibuat")
        for pin, pwm in GPIO.pwms.items():
            self.assertEqual(pwm.duty, 0.0, f"PWM GPIO {pin} belum 0")

    # ------------------------------------------------------------------ tes
    def test_scan_align_forward_then_stop_on_line(self):
        result = self.navigate([
            None, None,                  # belum terlihat -> scanning
            det(40),                     # di kiri  -> belok kiri
            det(290),                    # di kanan -> belok kanan
            det(160),                    # sejajar  -> maju
            (det(160), line_on),         # garis muncul -> berhenti total
        ])
        self.assertIs(result, NavResult.REACHED)

        cmds = self.drive.commands
        self.assertIn((-40, 40), cmds, "harus scanning (putar kiri pelan)")
        self.assertIn((-55, 55), cmds, "harus belok kiri saat target di kiri")
        self.assertIn((55, -55), cmds, "harus belok kanan saat target di kanan")
        self.assertIn((60, 60), cmds, "harus maju saat target sejajar")
        self.assertLess(cmds.index((-40, 40)), cmds.index((-55, 55)))
        self.assertLess(cmds.index((55, -55)), cmds.index((60, 60)))
        self.assertTrue(self.drive.locked)
        self.assert_motors_off()

    def test_target_lost_briefly_does_not_scan_immediately(self):
        result = self.navigate([
            det(160),                    # maju
            None, None,                  # hilang 2 frame -> hanya berhenti & lihat ulang
            None,                        # frame ke-3 -> scanning
            (det(160), line_on),
        ])
        self.assertIs(result, NavResult.REACHED)
        cmds = self.drive.commands
        self.assertEqual(cmds[0], (60, 60))
        self.assertEqual(cmds[1], (-40, 40), "scanning baru boleh dimulai pada kehilangan ke-3")

    def test_line_guard_stops_motors_during_forward_pulse(self):
        config.FORWARD_PULSE_S = 2.0     # pulsa panjang: hanya thread pengaman yang bisa menolong
        timer = threading.Timer(0.15, line_on)
        script = [det(160)]

        t0 = time.monotonic()
        timer.start()
        result = self.navigate(script)
        elapsed = time.monotonic() - t0
        timer.cancel()

        self.assertIs(result, NavResult.REACHED)
        self.assertLess(elapsed, 0.6, "robot harus berhenti seketika, bukan menunggu pulsa selesai")
        self.assert_motors_off()

    def test_start_on_line_backs_off_first(self):
        line_on()
        threading.Timer(0.1, line_off).start()   # robot mundur -> sensor bebas garis
        result = self.navigate([(det(160), line_on)])
        self.assertIs(result, NavResult.REACHED)
        self.assertEqual(self.drive.commands[0], (-45, -45), "harus mundur dulu")
        self.assert_motors_off()

    def test_blocked_if_never_leaves_line(self):
        line_on()
        config.START_ON_LINE_BACKUP_MAX_S = 0.15
        result = self.navigate([])
        self.assertIs(result, NavResult.BLOCKED)
        self.assert_motors_off()

    def test_active_low_sensor(self):
        config.LINE_DETECTED_STATE = 0
        GPIO.set_input(config.LINE_SENSOR_PIN, 1)    # 1 = tidak ada garis
        self.assertFalse(self.sensor.is_detected())
        GPIO.set_input(config.LINE_SENSOR_PIN, 0)    # 0 = garis
        self.assertTrue(self.sensor.is_detected())

    def test_timeout(self):
        config.NAVIGATION_TIMEOUT_S = 0.2
        result = self.navigate([None] * 1000)
        self.assertIs(result, NavResult.TIMEOUT)
        self.assert_motors_off()


class MotorPinTest(unittest.TestCase):
    """Skema driver tanpa EN: PWM di pin IN, arah ditentukan pin mana yang aktif."""

    def setUp(self):
        self._saved_invert = dict(config.MOTOR_INVERT)
        self.drive = RobotDrive()
        self.front, self.rear = config.FRONT_DRIVER, config.REAR_DRIVER

    def tearDown(self):
        self.drive.cleanup()
        config.MOTOR_INVERT.update(self._saved_invert)

    def duty(self, pin):
        return GPIO.pwms[pin].duty

    def test_delapan_kanal_pwm_pada_pin_in(self):
        expected = set(self.front.values()) | set(self.rear.values())
        self.assertEqual(set(GPIO.pwms), expected)
        self.assertEqual(len(GPIO.pwms), 8)

    def test_maju_pwm_di_pin_a_pin_b_low(self):
        self.drive.drive_motor("front_left", 50)
        self.assertEqual(self.duty(self.front["IN1"]), 50)
        self.assertEqual(self.duty(self.front["IN2"]), 0)

    def test_mundur_pwm_di_pin_b_pin_a_low(self):
        self.drive.drive_motor("front_right", -70)
        self.assertEqual(self.duty(self.front["IN3"]), 0)
        self.assertEqual(self.duty(self.front["IN4"]), 70)

    def test_ganti_arah_tidak_menyisakan_pwm_di_pin_lama(self):
        self.drive.drive_motor("rear_left", 60)
        self.drive.drive_motor("rear_left", -40)
        self.assertEqual(self.duty(self.rear["IN1"]), 0)
        self.assertEqual(self.duty(self.rear["IN2"]), 40)

    def test_invert_membalik_arah(self):
        config.MOTOR_INVERT["rear_right"] = True
        self.drive.cleanup()
        self.drive = RobotDrive()
        self.drive.drive_motor("rear_right", 50)       # "maju" tetapi dibalik
        self.assertEqual(self.duty(self.rear["IN3"]), 0)
        self.assertEqual(self.duty(self.rear["IN4"]), 50)

    def test_spin_kiri_sisi_kiri_mundur_sisi_kanan_maju(self):
        self.drive.spin_left(55)
        for drv in (self.front, self.rear):
            self.assertEqual(self.duty(drv["IN1"]), 0)    # kiri: maju = 0
            self.assertEqual(self.duty(drv["IN2"]), 55)   # kiri: mundur
            self.assertEqual(self.duty(drv["IN3"]), 55)   # kanan: maju
            self.assertEqual(self.duty(drv["IN4"]), 0)

    def test_stop_dan_emergency_stop_mengunci(self):
        self.drive.forward(60)
        self.drive.emergency_stop()
        self.assertTrue(all(p.duty == 0 for p in GPIO.pwms.values()))
        self.drive.forward(60)                          # diabaikan karena terkunci
        self.assertTrue(all(p.duty == 0 for p in GPIO.pwms.values()))
        self.drive.unlock()
        self.drive.forward(60)
        self.assertEqual(self.duty(self.front["IN1"]), 60)


class UtilityTest(unittest.TestCase):
    def test_normalize_label(self):
        self.assertEqual(normalize_label("Loker_1"), "loker 1")
        self.assertEqual(normalize_label("  LOKER   2 "), "loker 2")
        self.assertEqual(normalize_label("loker-2"), "loker 2")

    def test_detection_geometry(self):
        d = Detection("loker 1", 0, 0.9, 100, 50, 200, 150)
        self.assertEqual(d.center_x, 150)
        self.assertEqual(d.center_y, 100)
        self.assertEqual(d.width, 100)

    def test_default_config_is_valid(self):
        self.assertEqual(config.validate(), [])


if __name__ == "__main__":
    unittest.main()
