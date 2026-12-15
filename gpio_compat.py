"""
gpio_compat.py - Satu pintu impor untuk RPi.GPIO.

Di Raspberry Pi: memakai RPi.GPIO asli.
Di PC/laptop (hanya untuk uji logika, TANPA hardware): jalankan dengan
environment variable ROBOT_MOCK_GPIO=1 (atau argumen --mock-gpio pada main.py)
dan modul ini menyediakan GPIO palsu yang hanya mencatat status pin.

Mock TIDAK pernah dipakai otomatis; kalau RPi.GPIO gagal di-import pada Pi,
program berhenti dengan pesan error yang jelas agar masalahnya tidak tersembunyi.
"""

import os


class _MockPWM:
    def __init__(self, pin, frequency):
        self.pin = pin
        self.frequency = frequency
        self.duty = 0.0
        self.running = False

    def start(self, duty):
        self.duty = float(duty)
        self.running = True

    def ChangeDutyCycle(self, duty):  # noqa: N802 (mengikuti API RPi.GPIO)
        self.duty = float(duty)

    def stop(self):
        self.duty = 0.0
        self.running = False


class _MockGPIO:
    """Tiruan minimal API RPi.GPIO yang dipakai proyek ini."""

    BOARD = 10
    BCM = 11
    OUT = 0
    IN = 1
    LOW = 0
    HIGH = 1
    PUD_OFF = 20
    PUD_DOWN = 21
    PUD_UP = 22

    def __init__(self):
        self.mode = None
        self.directions = {}
        self.levels = {}   # level output per pin
        self.inputs = {}   # level input per pin (diatur oleh uji via set_input)
        self.pwms = {}

    def setmode(self, mode):
        self.mode = mode

    def setwarnings(self, flag):
        pass

    def setup(self, pin, direction, pull_up_down=None, initial=None):
        self.directions[pin] = direction
        if direction == self.OUT:
            self.levels[pin] = initial if initial is not None else self.LOW

    def output(self, pin, value):
        self.levels[pin] = value

    def input(self, pin):
        return self.inputs.get(pin, self.LOW)

    def PWM(self, pin, frequency):  # noqa: N802
        pwm = _MockPWM(pin, frequency)
        self.pwms[pin] = pwm
        return pwm

    def cleanup(self, pin=None):
        if pin is None:
            self.directions.clear()
            self.levels.clear()
        else:
            self.directions.pop(pin, None)
            self.levels.pop(pin, None)

    # --- helper khusus mock (tidak ada di RPi.GPIO asli) ---
    def set_input(self, pin, value):
        self.inputs[pin] = value


if os.environ.get("ROBOT_MOCK_GPIO") == "1":
    GPIO = _MockGPIO()
    IS_MOCK = True
else:
    try:
        import RPi.GPIO as GPIO  # type: ignore
        IS_MOCK = False
    except (ImportError, RuntimeError) as exc:
        raise RuntimeError(
            "RPi.GPIO tidak dapat dimuat. Pastikan program dijalankan di Raspberry Pi "
            "dan paket RPi.GPIO terpasang di virtual environment "
            "(pip install -r requirements.txt). Untuk uji logika di PC tanpa hardware, "
            "jalankan dengan --mock-gpio."
        ) from exc
