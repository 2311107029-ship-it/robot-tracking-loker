"""
line_sensor.py - Sensor line follower 1-channel + pengaman garis batas.

LineSensor : membaca pin DO dan menerjemahkannya menjadi "garis terdeteksi / tidak".
LineGuard  : thread latar belakang yang memolling sensor setiap beberapa milidetik.
             Begitu garis terdeteksi, callback (mematikan motor) dipanggil SEKETIKA,
             tidak peduli seberapa lambat inferensi YOLO di loop utama.
"""

import logging
import threading
import time

import config
from src.gpio_compat import GPIO

log = logging.getLogger("line")

_PULL_MAP = {
    "OFF": "PUD_OFF",
    "UP": "PUD_UP",
    "DOWN": "PUD_DOWN",
}


class LineSensor:
    def __init__(self):
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        self._pin = config.LINE_SENSOR_PIN
        pull = getattr(GPIO, _PULL_MAP[config.LINE_SENSOR_PULL])
        GPIO.setup(self._pin, GPIO.IN, pull_up_down=pull)
        log.info("Sensor garis siap (GPIO %d, deteksi saat level=%d)",
                 self._pin, config.LINE_DETECTED_STATE)

    def raw(self):
        """Level mentah pin DO (0 atau 1)."""
        return GPIO.input(self._pin)

    def is_detected(self):
        """True jika garis terdeteksi (konsisten selama LINE_DEBOUNCE_SAMPLES pembacaan)."""
        target = config.LINE_DETECTED_STATE
        if self.raw() != target:
            return False
        for _ in range(config.LINE_DEBOUNCE_SAMPLES - 1):
            time.sleep(0.001)
            if self.raw() != target:
                return False
        return True


class LineGuard:
    """Thread pemantau garis. Setelah arm(), memicu callback satu kali saat garis terlihat."""

    def __init__(self, sensor, on_detect):
        self._sensor = sensor
        self._on_detect = on_detect
        self._armed = threading.Event()
        self._triggered = threading.Event()
        self._quit = threading.Event()
        self._thread = threading.Thread(target=self._run, name="line-guard", daemon=True)

    def start(self):
        self._thread.start()

    def arm(self):
        """Aktifkan pemantauan (dan hapus status 'terpicu' sebelumnya)."""
        self._triggered.clear()
        self._armed.set()

    def disarm(self):
        self._armed.clear()

    @property
    def triggered(self):
        return self._triggered.is_set()

    def wait_triggered(self, timeout):
        """Tidur sampai `timeout` detik, tetapi bangun seketika saat garis terdeteksi."""
        return self._triggered.wait(timeout)

    def shutdown(self):
        self._quit.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def _run(self):
        poll = config.LINE_POLL_INTERVAL_S
        while not self._quit.is_set():
            if self._armed.is_set() and self._sensor.is_detected():
                self._armed.clear()          # picu sekali saja
                try:
                    self._on_detect()        # matikan motor dulu...
                except Exception:            # noqa: BLE001
                    log.exception("Callback garis gagal")
                finally:
                    self._triggered.set()    # ...baru beri tahu loop utama
            self._quit.wait(poll)
