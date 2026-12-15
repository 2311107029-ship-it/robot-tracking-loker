"""
navigator.py - Logika navigasi robot menuju loker target.

Alur satu perintah (go_to):
  0. Jika sensor masih di atas garis (sisa perjalanan sebelumnya) -> mundur dulu.
  1. Loop:
       a. Garis terdeteksi?            -> berhenti total, selesai (PRIORITAS UTAMA)
       b. Ambil frame baru + deteksi YOLO untuk label target
       c. Target tak terlihat          -> putar pelan (scanning)
       d. Target di kiri/kanan tengah  -> belok ke arah target
       e. Target sejajar di tengah     -> maju

Garis dipantau dua lapis: (1) dicek langsung di setiap iterasi loop, dan
(2) thread LineGuard mematikan motor seketika walau inferensi sedang berjalan.
"""

import enum
import logging
import time

import config

log = logging.getLogger("nav")


class NavResult(enum.Enum):
    REACHED = "reached"   # garis batas terdeteksi, robot berhenti
    TIMEOUT = "timeout"   # melewati NAVIGATION_TIMEOUT_S
    BLOCKED = "blocked"   # tidak bisa mulai (masih di atas garis setelah mundur)


class Navigator:
    def __init__(self, drive, line_sensor, line_guard, camera, vision):
        self._drive = drive
        self._sensor = line_sensor
        self._guard = line_guard
        self._camera = camera
        self._vision = vision
        self._state = None
        self._fresh_after = 0.0  # frame berikutnya harus diambil setelah waktu ini

    # ============================================================ publik
    def go_to(self, target_label):
        """Navigasi ke loker `target_label`. Mengembalikan NavResult."""
        self._vision.resolve_class_id(target_label)  # ValueError jika label tidak ada

        self._drive.unlock()
        self._drive.stop()
        self._state = None

        if not self._ensure_off_line():
            return NavResult.BLOCKED

        started = time.monotonic()
        misses = 0
        tracking = False
        last_dir = config.SCAN_DIRECTION
        self._fresh_after = time.monotonic()
        self._guard.arm()

        try:
            while True:
                # (a) PRIORITAS UTAMA: cek garis di setiap iterasi
                if self._line_hit():
                    return self._reached()

                if config.NAVIGATION_TIMEOUT_S and \
                        time.monotonic() - started > config.NAVIGATION_TIMEOUT_S:
                    log.warning("Waktu navigasi habis (%.0f dtk)", config.NAVIGATION_TIMEOUT_S)
                    return NavResult.TIMEOUT

                # (b) frame baru + deteksi
                frame, _ = self._camera.read(newer_than=self._fresh_after)
                det = self._vision.find_target(frame, target_label)

                if self._line_hit():  # inferensi bisa memakan waktu: cek lagi
                    return self._reached()

                # (c) target belum terlihat
                if det is None:
                    misses += 1
                    if tracking and misses < config.TARGET_LOST_FRAMES:
                        self._set_state("LOST", "target hilang sesaat, berhenti & lihat ulang")
                        self._drive.stop()
                        if self._settle():
                            return self._reached()
                    else:
                        tracking = False
                        self._set_state("SCAN", f"mencari {target_label} (putar {last_dir})")
                        spin = self._drive.spin_left if last_dir == "left" else self._drive.spin_right
                        if self._pulse(spin, config.SCAN_SPEED, config.SCAN_PULSE_S) \
                                or self._settle():
                            return self._reached()
                    continue

                # target terlihat
                misses = 0
                tracking = True
                frame_w = frame.shape[1]
                error = det.center_x - frame_w / 2.0
                last_dir = "right" if error > 0 else "left"
                log.debug("%s conf=%.2f center_x=%.0f error=%+.0fpx",
                          det.label, det.confidence, det.center_x, error)

                if abs(error) > config.CENTER_TOLERANCE_PX:
                    # (d) belum sejajar -> belok ke arah target
                    ratio = min(1.0, abs(error) / (frame_w / 2.0))
                    duration = config.TURN_PULSE_MIN_S + \
                        (config.TURN_PULSE_MAX_S - config.TURN_PULSE_MIN_S) * ratio
                    self._set_state(f"TURN_{last_dir.upper()}",
                                    f"{target_label} di {last_dir} tengah (error {error:+.0f}px)")
                    spin = self._drive.spin_left if last_dir == "left" else self._drive.spin_right
                    if self._pulse(spin, config.TURN_SPEED, duration) or self._settle():
                        return self._reached()
                else:
                    # (e) sejajar -> maju
                    self._set_state("FORWARD", f"{target_label} sejajar, maju menghampiri")
                    if config.FORWARD_PULSE_S > 0:
                        if self._pulse(self._drive.forward, config.FORWARD_SPEED,
                                       config.FORWARD_PULSE_S) or self._settle():
                            return self._reached()
                    else:
                        self._drive.forward(config.FORWARD_SPEED)
                        self._fresh_after = time.monotonic()
        finally:
            self._guard.disarm()
            self._drive.stop()

    # ========================================================== internal
    def _line_hit(self):
        """True jika garis terdeteksi. Memastikan motor mati & terkunci."""
        if self._guard.triggered:
            self._drive.emergency_stop()
            return True
        if self._sensor.is_detected():
            self._drive.emergency_stop()
            return True
        return False

    def _reached(self):
        self._drive.emergency_stop()
        self._guard.disarm()
        log.info("Garis batas terdeteksi -> robot berhenti total")
        return NavResult.REACHED

    def _pulse(self, action, speed, duration):
        """
        Jalankan `action(speed)` selama `duration` detik lalu berhenti.
        Selama menunggu, thread LineGuard tetap memantau garis.
        Mengembalikan True jika garis terdeteksi.
        """
        action(speed)
        if self._guard.wait_triggered(duration):
            return True
        self._drive.stop()
        return False

    def _settle(self):
        """Diam sebentar agar kamera stabil. True jika garis terdeteksi selama jeda."""
        hit = self._guard.wait_triggered(config.SETTLE_TIME_S)
        self._fresh_after = time.monotonic()
        return hit

    def _set_state(self, state, message):
        if state != self._state:
            self._state = state
            log.info("[%s] %s", state, message)

    def _ensure_off_line(self):
        """Pastikan sensor tidak di atas garis sebelum mulai. Mundur jika perlu."""
        if not self._sensor.is_detected():
            return True

        log.info("Sensor masih di atas garis (sisa perjalanan sebelumnya) -> mundur dulu")
        deadline = time.monotonic() + config.START_ON_LINE_BACKUP_MAX_S
        self._drive.backward(config.BACKUP_SPEED)
        try:
            while self._sensor.is_detected():
                if time.monotonic() > deadline:
                    log.error("Sensor tetap mendeteksi garis setelah mundur %.1f dtk. "
                              "Periksa sensor / LINE_DETECTED_STATE.",
                              config.START_ON_LINE_BACKUP_MAX_S)
                    return False
                time.sleep(0.01)
            time.sleep(config.START_ON_LINE_EXTRA_BACKUP_S)
        finally:
            self._drive.stop()
        time.sleep(config.SETTLE_TIME_S)
        return True
