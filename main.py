"""
main.py - Program utama Robot Pencari Loker.

Jalankan dari folder root proyek:
    python src/main.py            (di Raspberry Pi)
    python src/main.py --mock-gpio   (uji logika di PC, tanpa hardware)

Alur: inisialisasi -> menu terminal -> navigasi ke loker -> berhenti di garis
batas -> kembali ke menu. Ctrl+C atau error APA PUN selalu berakhir dengan
motor mati, kamera dilepas, dan GPIO dibersihkan (blok finally).
"""

import argparse
import logging
import os
import signal
import sys
from pathlib import Path

# Agar `import config` dan `import src.xxx` bekerja dari mana pun skrip dijalankan.
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))


def parse_args():
    parser = argparse.ArgumentParser(description="Robot otonom pencari loker (Raspberry Pi 3)")
    parser.add_argument("--mock-gpio", action="store_true",
                        help="Pakai GPIO palsu (uji logika di PC tanpa hardware)")
    parser.add_argument("--log-level", default=None,
                        help="DEBUG / INFO / WARNING (menimpa LOG_LEVEL di config.py)")
    return parser.parse_args()


def print_menu(config):
    print()
    print("=" * 46)
    print("   ROBOT PENCARI LOKER - MENU")
    print("=" * 46)
    for key, label in config.LOKER_MENU.items():
        print(f"  [{key}]  Menuju {label.title()}")
    print("  [q]  Keluar")
    print("-" * 46)


def cleanup(drive, guard, camera, gpio):
    """Bersihkan semua resource. Tiap langkah dibungkus sendiri agar satu kegagalan
    tidak menghalangi langkah lainnya."""
    log = logging.getLogger("main")
    steps = [
        ("matikan motor", (lambda: drive.cleanup()) if drive else None),
        ("hentikan thread garis", (lambda: guard.shutdown()) if guard else None),
        ("lepas kamera", (lambda: camera.release()) if camera else None),
        ("bersihkan GPIO", (lambda: gpio.cleanup()) if gpio else None),
    ]
    for name, action in steps:
        if action is None:
            continue
        try:
            action()
        except Exception as exc:  # noqa: BLE001
            log.error("Gagal %s: %s", name, exc)
    print("[SISTEM] Motor mati, kamera dilepas, GPIO dibersihkan.")


def main():
    args = parse_args()
    if args.mock_gpio:
        os.environ["ROBOT_MOCK_GPIO"] = "1"

    # Import setelah argumen dibaca, karena gpio_compat membaca ROBOT_MOCK_GPIO.
    import config

    logging.basicConfig(
        level=getattr(logging, (args.log_level or config.LOG_LEVEL).upper(), logging.INFO),
        format="%(asctime)s [%(name)s] %(message)s",
        datefmt="%H:%M:%S",
    )
    log = logging.getLogger("main")

    problems = config.validate()
    if problems:
        print("[ERROR] Konfigurasi bermasalah:")
        for item in problems:
            print("  -", item)
        return 1

    try:
        from src.gpio_compat import GPIO, IS_MOCK
    except RuntimeError as exc:
        print(f"[ERROR] {exc}")
        return 1
    from src.motor_control import RobotDrive
    from src.line_sensor import LineSensor, LineGuard
    from src.camera import Camera
    from src.vision import Vision
    from src.navigator import Navigator, NavResult

    # SIGTERM (mis. `kill` / systemd stop) diperlakukan seperti keluar normal
    # supaya blok finally tetap berjalan.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    drive = guard = camera = None
    exit_code = 0

    try:
        # ---------------------------------------------------------- 1. Inisialisasi
        print("[SISTEM] Inisialisasi...")
        if IS_MOCK:
            print("[SISTEM] MODE MOCK GPIO: tidak ada hardware yang digerakkan.")

        drive = RobotDrive()
        sensor = LineSensor()
        guard = LineGuard(sensor, on_detect=drive.emergency_stop)
        guard.start()
        camera = Camera()
        vision = Vision()

        for key, label in config.LOKER_MENU.items():
            try:
                vision.resolve_class_id(label)
            except ValueError as exc:
                print(f"[PERINGATAN] Menu [{key}]: {exc}")

        navigator = Navigator(drive, sensor, guard, camera, vision)
        print("[SISTEM] Siap.")

        # ------------------------------------------------------- 2. Loop menu
        while True:
            print_menu(config)
            try:
                choice = input("Masukkan perintah: ").strip().lower()
            except EOFError:
                break

            if choice == "q":
                print("[SISTEM] Keluar...")
                break
            if choice not in config.LOKER_MENU:
                print(f"[!] Perintah '{choice}' tidak dikenal.")
                continue

            label = config.LOKER_MENU[choice]
            print(f"[TARGET] {label.title()} dipilih. Memulai pencarian... (Ctrl+C untuk berhenti)")

            try:
                result = navigator.go_to(label)
            except (ValueError, TimeoutError, RuntimeError) as exc:
                drive.stop()
                print(f"[ERROR] Navigasi dibatalkan: {exc}")
                continue

            if result is NavResult.REACHED:
                print(f"[SELESAI] Garis batas terdeteksi. Tujuan tercapai: {label.title()}!")
            elif result is NavResult.TIMEOUT:
                print(f"[GAGAL] Waktu habis, {label.title()} belum tercapai.")
            elif result is NavResult.BLOCKED:
                print("[GAGAL] Robot tidak bisa mulai: sensor tetap membaca garis "
                      "(cek posisi robot / LINE_DETECTED_STATE).")

    except KeyboardInterrupt:
        print("\n[SISTEM] Dihentikan pengguna (Ctrl+C).")
    except FileNotFoundError as exc:
        log.error("%s", exc)
        exit_code = 1
    except Exception:  # noqa: BLE001
        log.exception("Error tak terduga - mematikan robot")
        exit_code = 1
    finally:
        cleanup(drive, guard, camera, GPIO)

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
