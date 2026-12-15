"""
motor_control.py - Kontrol 4 motor DC lewat 2 modul driver mini dual H-bridge
(tipe MX1508 / sejenis, tanpa pin ENA/ENB) dengan RPi.GPIO + PWM.

Robot memakai penggerak skid-steer 4WD: dua motor kiri (depan+belakang) selalu
berputar bersama, begitu pula dua motor kanan. Berbelok dilakukan dengan
memutar sisi kiri dan kanan ke arah berlawanan (putar di tempat).

Kecepatan dinyatakan sebagai duty cycle -100..100 (negatif = mundur).
"""

import logging
import threading
import time

import config
from src.gpio_compat import GPIO

log = logging.getLogger("motor")


def _clamp(value, low=-100.0, high=100.0):
    return max(low, min(high, float(value)))


class _Motor:
    """
    Satu motor DC pada driver tanpa pin EN: dua pin IN, PWM langsung di pin IN.

        maju   : pin A = PWM(duty), pin B = LOW
        mundur : pin A = LOW,       pin B = PWM(duty)
        berhenti: kedua duty = 0

    Kedua pin memakai objek PWM yang dinyalakan SEKALI saat init dan tidak
    pernah di-stop selama robot berjalan; arah diganti hanya dengan mengubah
    duty cycle. (PWM.stop() di RPi.GPIO berjalan asinkron dan objeknya tidak
    bisa di-start ulang, sehingga tidak aman dipakai untuk ganti arah.)
    """

    def __init__(self, name, pin_a, pin_b, invert, pwm_hz):
        self.name = name
        self._invert = invert

        GPIO.setup(pin_a, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(pin_b, GPIO.OUT, initial=GPIO.LOW)
        self._pwm_a = GPIO.PWM(pin_a, pwm_hz)
        self._pwm_b = GPIO.PWM(pin_b, pwm_hz)
        self._pwm_a.start(0)
        self._pwm_b.start(0)

    def drive(self, speed):
        speed = _clamp(speed)
        if self._invert:
            speed = -speed
        duty = abs(speed)

        # Matikan sisi yang keluar DULU, baru nyalakan sisi yang masuk,
        # supaya kedua pin tidak sempat HIGH bersamaan (itu = rem).
        if speed > 0:
            self._pwm_b.ChangeDutyCycle(0)
            self._pwm_a.ChangeDutyCycle(duty)
        elif speed < 0:
            self._pwm_a.ChangeDutyCycle(0)
            self._pwm_b.ChangeDutyCycle(duty)
        else:
            self.stop()

    def stop(self):
        self._pwm_a.ChangeDutyCycle(0)
        self._pwm_b.ChangeDutyCycle(0)

    def cleanup(self):
        for pwm in (self._pwm_a, self._pwm_b):
            try:
                pwm.stop()
            except Exception:  # pragma: no cover - pembersihan sebisanya
                pass


class RobotDrive:
    """Penggerak 4 roda. Aman dipakai dari beberapa thread."""

    def __init__(self):
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        self._lock = threading.RLock()
        self._locked = False  # True setelah emergency_stop(): perintah gerak diabaikan

        front, rear = config.FRONT_DRIVER, config.REAR_DRIVER
        invert = config.MOTOR_INVERT
        hz = config.PWM_FREQUENCY_HZ
        self.motors = {
            "front_left": _Motor("front_left", front["IN1"], front["IN2"],
                                 invert["front_left"], hz),
            "front_right": _Motor("front_right", front["IN3"], front["IN4"],
                                  invert["front_right"], hz),
            "rear_left": _Motor("rear_left", rear["IN1"], rear["IN2"],
                                invert["rear_left"], hz),
            "rear_right": _Motor("rear_right", rear["IN3"], rear["IN4"],
                                 invert["rear_right"], hz),
        }
        log.info("Motor siap (4 motor, 8 kanal PWM @ %d Hz)", hz)

    # ------------------------------------------------------------------ dasar
    def _set_sides(self, left, right):
        with self._lock:
            if self._locked:
                return
            for name, motor in self.motors.items():
                motor.drive(left if name.endswith("left") else right)

    def drive_motor(self, name, speed):
        """Gerakkan satu motor saja (dipakai oleh hardware_test)."""
        with self._lock:
            if self._locked:
                return
            self.motors[name].drive(speed)

    # ------------------------------------------------------------- gerakan
    def forward(self, speed=None):
        speed = config.FORWARD_SPEED if speed is None else speed
        self._set_sides(speed, speed)

    def backward(self, speed=None):
        speed = config.BACKUP_SPEED if speed is None else speed
        self._set_sides(-speed, -speed)

    def spin_left(self, speed=None):
        """Putar di tempat berlawanan arah jarum jam."""
        speed = config.TURN_SPEED if speed is None else speed
        self._set_sides(-speed, speed)

    def spin_right(self, speed=None):
        """Putar di tempat searah jarum jam."""
        speed = config.TURN_SPEED if speed is None else speed
        self._set_sides(speed, -speed)

    # --------------------------------------------------------------- berhenti
    def stop(self):
        """Matikan semua motor (selalu dijalankan, walau sedang terkunci)."""
        with self._lock:
            for motor in self.motors.values():
                motor.stop()

    def emergency_stop(self):
        """Berhenti total + kunci: perintah gerak berikutnya diabaikan sampai unlock()."""
        with self._lock:
            self._locked = True
            for motor in self.motors.values():
                motor.stop()

    def unlock(self):
        with self._lock:
            self._locked = False

    @property
    def locked(self):
        return self._locked

    def cleanup(self):
        """Matikan motor lalu hentikan PWM. Panggil sebelum GPIO.cleanup()."""
        self.emergency_stop()
        for motor in self.motors.values():
            motor.cleanup()
        # PWM.stop() asinkron: beri waktu thread PWM menurunkan pin ke LOW
        # sebelum GPIO.cleanup() dipanggil.
        time.sleep(0.01)
