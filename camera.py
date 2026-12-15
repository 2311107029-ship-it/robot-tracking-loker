"""
camera.py - USB Webcam dengan thread capture.

Webcam USB menyimpan beberapa frame di buffer driver, sehingga cap.read()
biasa sering mengembalikan frame LAMA (robot sudah bergerak, gambar belum).
Kelas ini membaca kamera terus-menerus di thread terpisah dan hanya menyimpan
frame terbaru. read(newer_than=t) menunggu sampai ada frame yang diambil
SETELAH waktu t (mis. setelah robot selesai berhenti).
"""

import logging
import sys
import threading
import time

import cv2

import config

log = logging.getLogger("camera")


class Camera:
    def __init__(self):
        self._cap = self._open()
        self._cond = threading.Condition()
        self._frame = None
        self._stamp = 0.0
        self._running = True
        self._error = None

        self._thread = threading.Thread(target=self._loop, name="camera", daemon=True)
        self._thread.start()

        try:
            self.read(timeout=config.CAMERA_STARTUP_TIMEOUT_S)  # tunggu frame pertama
        except TimeoutError:
            self.release()
            raise RuntimeError(
                f"Webcam (index {config.CAMERA_INDEX}) terbuka tetapi tidak mengirim frame. "
                "Periksa kabel USB / daya Raspberry Pi."
            )
        frame_h, frame_w = self._frame.shape[:2]
        log.info("Kamera siap: %dx%d (diminta %dx%d)",
                 frame_w, frame_h, config.CAMERA_WIDTH, config.CAMERA_HEIGHT)

    # ----------------------------------------------------------------- buka
    @staticmethod
    def _open():
        cap = None
        if sys.platform.startswith("linux"):
            cap = cv2.VideoCapture(config.CAMERA_INDEX, cv2.CAP_V4L2)
        if cap is None or not cap.isOpened():
            cap = cv2.VideoCapture(config.CAMERA_INDEX)
        if not cap.isOpened():
            raise RuntimeError(
                f"Webcam index {config.CAMERA_INDEX} tidak bisa dibuka. "
                "Cek koneksi USB, `ls /dev/video*`, dan keanggotaan grup 'video'."
            )

        if config.CAMERA_FOURCC:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*config.CAMERA_FOURCC))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, config.CAMERA_FPS)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    # --------------------------------------------------------------- thread
    def _loop(self):
        failures = 0
        while self._running:
            ok, frame = self._cap.read()
            if not ok or frame is None:
                failures += 1
                if failures >= 50:
                    self._error = "Kamera berhenti mengirim frame"
                    log.error(self._error)
                    with self._cond:
                        self._cond.notify_all()
                    return
                time.sleep(0.02)
                continue
            failures = 0
            with self._cond:
                self._frame = frame
                self._stamp = time.monotonic()
                self._cond.notify_all()

    # ----------------------------------------------------------------- baca
    def read(self, newer_than=0.0, timeout=None):
        """
        Kembalikan (frame_bgr, timestamp). Menunggu frame yang timestamp-nya
        lebih baru dari `newer_than` (waktu time.monotonic()).
        """
        timeout = config.CAMERA_READ_TIMEOUT_S if timeout is None else timeout
        deadline = time.monotonic() + timeout
        with self._cond:
            while self._frame is None or self._stamp <= newer_than:
                if self._error:
                    raise RuntimeError(self._error)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Tidak ada frame baru dari kamera")
                self._cond.wait(remaining)
            return self._frame.copy(), self._stamp

    def release(self):
        self._running = False
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
        try:
            self._cap.release()
        except Exception:  # pragma: no cover
            pass
