"""
hardware_test.py - Uji komponen satu per satu SEBELUM menjalankan robot penuh.

    python src/hardware_test.py motors   # uji tiap motor & arah putar (ANGKAT roda dari lantai!)
    python src/hardware_test.py line     # tampilkan pembacaan sensor garis selama 15 detik
    python src/hardware_test.py vision   # ambil 1 frame, jalankan YOLO, simpan debug_frame.jpg

Opsi --mock-gpio tersedia untuk uji di PC tanpa hardware.
"""

import argparse
import os
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))


def test_motors(config):
    from src.gpio_compat import GPIO
    from src.motor_control import RobotDrive

    print("PERINGATAN: angkat roda robot dari lantai dulu. Mulai dalam 3 detik...")
    time.sleep(3)
    drive = RobotDrive()
    try:
        for name in drive.motors:
            print(f"- {name}: MAJU 1 dtk (roda harus berputar maju)")
            drive.drive_motor(name, 50)
            time.sleep(1)
            drive.stop()
            print(f"- {name}: MUNDUR 1 dtk")
            drive.drive_motor(name, -50)
            time.sleep(1)
            drive.stop()
            time.sleep(0.5)

        for label, action in (("MAJU", drive.forward), ("MUNDUR", drive.backward),
                              ("PUTAR KIRI", drive.spin_left), ("PUTAR KANAN", drive.spin_right)):
            print(f"- Semua motor: {label} 1,5 dtk")
            action(50)
            time.sleep(1.5)
            drive.stop()
            time.sleep(0.5)
        print("Selesai. Jika ada roda yang arahnya terbalik, ubah MOTOR_INVERT di config.py.")
    finally:
        drive.cleanup()
        GPIO.cleanup()


def test_line(config):
    from src.gpio_compat import GPIO
    from src.line_sensor import LineSensor

    sensor = LineSensor()
    print(f"Membaca GPIO {config.LINE_SENSOR_PIN} selama 15 detik. "
          f"Gerakkan sensor di atas lantai & garis. "
          f"LINE_DETECTED_STATE={config.LINE_DETECTED_STATE}")
    try:
        end = time.monotonic() + 15
        last = None
        while time.monotonic() < end:
            state = (sensor.raw(), sensor.is_detected())
            if state != last:
                print(f"  raw={state[0]}  ->  {'GARIS TERDETEKSI' if state[1] else 'tidak ada garis'}")
                last = state
            time.sleep(0.05)
        print("Jika hasilnya terbalik (garis terbaca sebagai 'tidak ada'), "
              "ubah LINE_DETECTED_STATE di config.py (1 <-> 0).")
    finally:
        GPIO.cleanup()


def test_vision(config):
    import cv2
    from src.camera import Camera
    from src.vision import Vision

    camera = Camera()
    try:
        vision = Vision()
        frame, _ = camera.read()
        start = time.monotonic()
        detections = vision.detect(frame)
        elapsed = time.monotonic() - start
        print(f"Inferensi: {elapsed * 1000:.0f} ms | {len(detections)} deteksi | "
              f"frame {frame.shape[1]}x{frame.shape[0]}")
        for d in detections:
            print(f"  {d.label}: conf={d.confidence:.2f} center_x={d.center_x:.0f}")
            cv2.rectangle(frame, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (0, 255, 0), 2)
            cv2.putText(frame, f"{d.label} {d.confidence:.2f}", (int(d.x1), max(12, int(d.y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        out = ROOT_DIR / "debug_frame.jpg"
        cv2.imwrite(str(out), frame)
        print(f"Disimpan: {out}  (unduh via scp untuk melihat hasilnya)")
    finally:
        camera.release()


def main():
    parser = argparse.ArgumentParser(description="Uji hardware robot pencari loker")
    parser.add_argument("target", choices=["motors", "line", "vision"])
    parser.add_argument("--mock-gpio", action="store_true")
    args = parser.parse_args()
    if args.mock_gpio:
        os.environ["ROBOT_MOCK_GPIO"] = "1"

    import config
    {"motors": test_motors, "line": test_line, "vision": test_vision}[args.target](config)


if __name__ == "__main__":
    main()
