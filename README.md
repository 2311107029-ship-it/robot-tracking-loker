# Robot Otonom Pencari Loker (Raspberry Pi 3 + YOLOv11)

Robot 4WD berbasis **Raspberry Pi 3** yang menerima perintah dari terminal ("menuju Loker 1" / "menuju Loker 2"), mencari loker tersebut dengan kamera + **YOLOv11**, menghampirinya (visual servoing), lalu **berhenti total begitu sensor line follower mendeteksi garis batas**.

## Alur kerja

1. **Inisialisasi** - GPIO untuk 2 modul driver motor mini (tanpa pin EN), sensor garis, webcam USB, dan model YOLOv11 (`models/best.pt`).
2. **Menu terminal** - ketik `1` (Loker 1), `2` (Loker 2), atau `q` (keluar).
3. **Scanning** - jika target belum terlihat, robot berputar pelan di tempat sampai target ditemukan.
4. **Penyelarasan & pendekatan** - hitung `center_x` bounding box target:
   target di kiri tengah (di luar toleransi) -> belok kiri; di kanan -> belok kanan; sejajar -> maju.
5. **Garis batas (prioritas utama)** - sensor dicek di setiap iterasi loop **dan** oleh thread pengaman terpisah yang mematikan motor dalam hitungan milidetik, walau inferensi YOLO sedang berjalan. Begitu garis terdeteksi: motor berhenti total, terminal menampilkan "Tujuan tercapai", lalu kembali ke menu.
6. **Failsafe** - seluruh program dibungkus `try / except KeyboardInterrupt / finally`: saat `Ctrl+C` atau error apa pun, motor dimatikan, PWM dihentikan, kamera dilepas, dan GPIO dibersihkan.

> **Catatan perilaku:** jika robot masih berada di atas garis saat Anda memberi perintah berikutnya (misalnya baru tiba di Loker 1 lalu memilih Loker 2), robot **mundur dulu** sampai sensor bebas garis, baru mulai mencari. Tanpa ini robot akan langsung "tercapai" tanpa bergerak.

## Struktur proyek

```
robot-pencari-loker/
├── config.py                 # SEMUA pengaturan: pin, kecepatan, label, parameter navigasi
├── requirements.txt
├── .gitignore
├── README.md
├── models/
│   └── best.pt               # model YOLOv11 (2 class: "loker 1", "loker 2")
├── src/
│   ├── __init__.py
│   ├── main.py               # menu CLI, inisialisasi, failsafe
│   ├── navigator.py          # logika scanning -> align -> maju -> stop di garis
│   ├── vision.py             # YOLOv11: deteksi & pemilihan target
│   ├── camera.py             # webcam dengan thread capture (frame selalu terbaru)
│   ├── motor_control.py      # 2 modul driver mini, 4 motor, PWM 1000 Hz
│   ├── line_sensor.py        # sensor garis + thread pengaman (LineGuard)
│   ├── gpio_compat.py        # impor RPi.GPIO (+ mock untuk uji di PC)
│   └── hardware_test.py      # uji motor / sensor garis / kamera satu per satu
└── tests/
    └── test_navigation_sim.py  # tes logika tanpa hardware
```

Model yang disertakan: **YOLO11n**, 2 class (`loker 1` = id 0, `loker 2` = id 1), dilatih 100 epoch pada `imgsz=640` dengan Ultralytics 8.4.236.

## Wiring

**Mode BCM.** Nomor fisik = nomor pin di header 40-pin Raspberry Pi 3.

### Driver motor: 2 modul dual H-bridge mini (tipe MX1508 / sejenis)

Modul ini **tidak punya pin ENA/ENB**. Setiap motor memakai 2 pin IN, dan PWM diberikan langsung ke pin IN:
maju = `IN_a` PWM + `IN_b` LOW, mundur = `IN_a` LOW + `IN_b` PWM, berhenti = keduanya LOW.
Tiap modul menggerakkan 2 motor: **MOTOR-A** (dikendalikan IN1/IN2) dan **MOTOR-B** (IN3/IN4).

**Modul 1 - depan**

| Pin modul | GPIO (BCM) | Pin fisik Pi | Terminal motor |
|---|---|---|---|
| IN1 | GPIO 5  | 29 | MOTOR-A = motor depan **kiri** |
| IN2 | GPIO 6  | 31 | MOTOR-A = motor depan **kiri** |
| IN3 | GPIO 16 | 36 | MOTOR-B = motor depan **kanan** |
| IN4 | GPIO 20 | 38 | MOTOR-B = motor depan **kanan** |

**Modul 2 - belakang**

| Pin modul | GPIO (BCM) | Pin fisik Pi | Terminal motor |
|---|---|---|---|
| IN1 | GPIO 17 | 11 | MOTOR-A = motor belakang **kiri** |
| IN2 | GPIO 27 | 13 | MOTOR-A = motor belakang **kiri** |
| IN3 | GPIO 22 | 15 | MOTOR-B = motor belakang **kanan** |
| IN4 | GPIO 23 | 16 | MOTOR-B = motor belakang **kanan** |

### Sensor line follower 1-channel

| Pin modul | GPIO (BCM) | Pin fisik Pi | Catatan |
|---|---|---|---|
| DO | GPIO 24 | 18 | Output digital |
| VCC | 3V3 | 1 (atau 17) | **Pakai 3,3 V, bukan 5 V** (lihat peringatan) |
| GND | GND | 14 (atau 20, 25, 30, 34, 39) | |

Total pin GPIO yang dipakai: **9** (8 untuk driver + 1 untuk sensor).

### Daya dan ground bersama (PENTING)

| Sambungan | Keterangan |
|---|---|
| Terminal `+` dan `-` pada tiap modul driver | Ke baterai motor. Modul ini umumnya hanya tahan **sekitar 2-10 V** (periksa tulisan pada chip/penjualnya). Baterai 2S Li-ion (7,4 V) aman; **jangan 12 V**. |
| GND baterai motor, `-` modul #1, `-` modul #2, GND Pi (mis. pin 6/9) | **Wajib disatukan (common ground).** Tanpa ini sinyal IN tidak punya referensi dan motor bisa liar atau diam. |
| Webcam USB | Ke port USB Pi. |
| Daya Raspberry Pi | Power bank / adaptor 5 V >= 2,5 A **terpisah**. Modul driver ini tidak punya keluaran 5 V. |

Peringatan:

- Modul jenis ini biasanya kuat sekitar **1,5 A per kanal**. Jika motor Anda berat atau sering stall, modul bisa panas atau masuk proteksi. Pastikan kabel + dan - baterai ke tiap modul cukup tebal.
- Pin DO sensor memberi level sesuai tegangan suplai sensor. GPIO Pi **tidak toleran 5 V**, jadi beri daya sensor dari **3V3**. Jika modul Anda hanya bekerja di 5 V, gunakan pembagi tegangan / level shifter pada jalur DO.
- Software PWM `RPi.GPIO` memakai satu thread per pin, jadi ada 8 thread PWM (pin yang tidak aktif ber-duty 0). Itu masih wajar untuk Pi 3, tetapi bisa sedikit bergetar saat CPU sibuk; `pigpio` adalah alternatif jika mengganggu.

## Instalasi di Raspberry Pi 3

Direkomendasikan **Raspberry Pi OS 64-bit** (PyTorch yang dibutuhkan Ultralytics tidak tersedia untuk OS 32-bit). Raspberry Pi 3 hanya punya 1 GB RAM, jadi tambahkan swap sebelum instalasi.

```bash
# 1. Paket sistem
sudo apt update
sudo apt install -y git python3-venv python3-dev python3-pip build-essential

# 2. Hak akses kamera & GPIO (logout/login ulang atau reboot setelahnya)
sudo usermod -aG video,gpio $USER

# 3. Swap 1 GB (jika memakai dphys-swapfile) - disarankan agar instalasi & load model tidak kehabisan RAM
sudo sed -i 's/^CONF_SWAPSIZE=.*/CONF_SWAPSIZE=1024/' /etc/dphys-swapfile
sudo systemctl restart dphys-swapfile

# 4. Ambil proyek
git clone https://github.com/USERNAME_ANDA/robot-pencari-loker.git
cd robot-pencari-loker

# 5. Virtual environment + dependensi
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt

# 6. Ganti opencv-python (GUI, ikut terpasang oleh ultralytics) dengan versi headless
pip uninstall -y opencv-python
pip install --force-reinstall --no-deps opencv-python-headless
```

Instalasi pertama bisa memakan waktu lama di Pi 3 (PyTorch cukup besar). Itu normal.

## Mengekspor model ke NCNN (sangat disarankan)

Inferensi `best.pt` (PyTorch) di CPU Pi 3 lambat. Format **NCNN** dioptimalkan untuk CPU ARM dan biasanya jauh lebih cepat.

```bash
# Lebih mudah dilakukan di PC/laptop, lalu salin/commit folder hasilnya ke Pi
pip install ultralytics ncnn
yolo export model=models/best.pt format=ncnn imgsz=320
```

Hasilnya folder `models/best_ncnn_model/`. Karena `PREFER_NCNN = True` di `config.py`, robot otomatis memakai folder itu jika ada, dan kembali ke `best.pt` jika tidak ada. Di Pi, instal juga runtime-nya: `pip install ncnn`.

Catatan: Ultralytics tetap meng-import PyTorch walau model berformat NCNN, jadi PyTorch tetap harus terpasang.

> **Akurasi pada `imgsz=320`:** model ini dilatih pada 640 piksel, sedangkan inferensi di Pi memakai 320 agar ringan. Loker yang jauh/kecil bisa lebih sulit terdeteksi. Jika deteksi kurang stabil, coba naikkan `YOLO_IMGSZ` (mis. 416) di `config.py` **dan** ekspor ulang NCNN dengan `imgsz` yang sama, atau latih ulang model pada `imgsz=320`.

## Menjalankan

Selalu dari folder root proyek, dengan virtual environment aktif:

```bash
source .venv/bin/activate
```

### 1. Uji hardware dulu (urutan disarankan)

```bash
python src/hardware_test.py line     # cek sensor garis & LINE_DETECTED_STATE
python src/hardware_test.py motors   # ANGKAT roda dari lantai! Cek arah tiap motor
python src/hardware_test.py vision   # cek webcam + nama class + kecepatan inferensi
```

- `motors`: jika ada roda yang berputar terbalik, set `True` pada motor itu di `MOTOR_INVERT` (`config.py`).
- `line`: jika garis terbaca sebagai "tidak ada", ubah `LINE_DETECTED_STATE` (1 <-> 0).
- `vision`: menyimpan `debug_frame.jpg` berisi kotak deteksi. Unduh dengan `scp pi@IP_PI:~/robot-pencari-loker/debug_frame.jpg .` untuk melihatnya tanpa layar.

### 2. Jalankan robot

```bash
python src/main.py
```

```
==============================================
   ROBOT PENCARI LOKER - MENU
==============================================
  [1]  Menuju Loker 1
  [2]  Menuju Loker 2
  [q]  Keluar
----------------------------------------------
Masukkan perintah: 1
```

Opsi: `--log-level DEBUG` menampilkan error piksel dan confidence tiap frame.
Hentikan kapan saja dengan `Ctrl+C` (semua motor langsung mati).

## Menyesuaikan nama class model

Nama class dibaca dari model. Jika Anda melatih ulang dengan nama lain, ubah `LABEL_LOKER_1` dan `LABEL_LOKER_2` di `config.py`. Pencocokan tidak sensitif huruf besar/kecil dan menganggap `_`/`-` sama dengan spasi. Saat start, program memberi peringatan jika label tidak ada di model dan menampilkan daftar class yang tersedia.

## Tuning (semua di `config.py`)

| Parameter | Fungsi | Jika masalahnya... |
|---|---|---|
| `FORWARD_SPEED`, `TURN_SPEED`, `SCAN_SPEED` | Duty PWM 0-100 | Robot tidak bergerak saat berbelok/scanning -> naikkan; terlalu kencang -> turunkan |
| `CENTER_TOLERANCE_PX` | Toleransi "sejajar" (piksel) | Robot terus bolak-balik kiri-kanan -> perbesar |
| `TURN_PULSE_MIN_S` / `TURN_PULSE_MAX_S` | Lama dorongan belok | Belok kebablasan -> perkecil; terlalu lambat -> perbesar |
| `SCAN_PULSE_S`, `SCAN_DIRECTION` | Langkah & arah putar saat mencari | Target terlewat saat scanning -> perkecil `SCAN_PULSE_S` |
| `FORWARD_PULSE_S` | Maju per langkah (0 = terus-menerus) | Ingin lebih cepat -> naikkan atau set 0 |
| `YOLO_CONF` | Ambang confidence | Banyak salah deteksi -> naikkan; target tak terdeteksi -> turunkan |
| `TARGET_LOST_FRAMES` | Frame hilang sebelum scanning ulang | Robot terlalu cepat "kehilangan" target -> naikkan |
| `LINE_DEBOUNCE_SAMPLES` | Penyaring noise sensor | Berhenti sendiri tanpa garis -> naikkan ke 3 |
| `NAVIGATION_TIMEOUT_S` | Batas waktu per perintah (0 = tanpa batas) | Tidak ingin robot mencari selamanya -> isi mis. 120 |

## Pemecahan masalah

| Gejala | Kemungkinan penyebab / solusi |
|---|---|
| `ModuleNotFoundError: config` | Jalankan dari root proyek: `python src/main.py` (bukan dari dalam `src/`). |
| `RPi.GPIO tidak dapat dimuat` | Venv belum terpasang RPi.GPIO atau Anda tidak di Pi. Jalankan `pip install -r requirements.txt` di Pi. |
| `Webcam index 0 tidak bisa dibuka` | `ls /dev/video*`, pastikan user di grup `video`, coba ganti `CAMERA_INDEX`. |
| Motor tidak berputar sama sekali | Common ground belum tersambung, polaritas `+`/`-` baterai terbalik, baterai lemah/di bawah tegangan minimum modul, atau `*_SPEED` terlalu kecil. |
| Robot langsung "tercapai" tanpa bergerak | `LINE_DETECTED_STATE` terbalik. Cek dengan `hardware_test.py line`. |
| FPS rendah / Pi hang | Ekspor ke NCNN, tambah swap, pastikan pendingin & catu daya Pi cukup (cek `vcgencmd get_throttled`). |
| Loker tidak terdeteksi | Cek `hardware_test.py vision`; turunkan `YOLO_CONF`, perbaiki pencahayaan, lihat catatan `imgsz` di atas. |

## Uji logika tanpa hardware (di PC)

Tes memakai GPIO palsu, kamera palsu, dan deteksi YOLO palsu untuk memverifikasi alur scanning -> belok -> maju -> berhenti di garis, termasuk thread pengaman garis:

```bash
ROBOT_MOCK_GPIO=1 python -m unittest discover -s tests -v
```

Tes ini hanya memeriksa logika program. Perilaku fisik (arah motor, kecepatan, respons sensor, akurasi deteksi) tetap harus diuji di robot sungguhan.

## Batasan yang perlu diketahui

- Robot **tidak punya penghindar halangan**; satu-satunya sensor jarak/keselamatan adalah garis batas dan Anda (`Ctrl+C`).
- Navigasi hanya memakai posisi horizontal target di frame, tanpa estimasi jarak.

## Upload ke GitHub

```bash
cd robot-pencari-loker
git init
git config user.name  "Nama Anda"          # sekali saja jika belum diatur
git config user.email "email@anda.com"
git add .
git commit -m "Initial commit: robot pencari loker Raspberry Pi 3 + YOLOv11"
git branch -M main
git remote add origin https://github.com/USERNAME_ANDA/robot-pencari-loker.git
git push -u origin main
```

Buat repositori kosong `robot-pencari-loker` di GitHub terlebih dahulu (tanpa README/.gitignore bawaan agar tidak bentrok). Saat `git push` meminta password, gunakan **Personal Access Token** (bukan password akun), atau gunakan URL SSH.

Pembaruan berikutnya:

```bash
git add .
git commit -m "Deskripsi perubahan"
git push
```

## Lisensi

Kode di repositori ini milik Anda; tentukan lisensinya sendiri. Perhatikan bahwa **Ultralytics YOLO berlisensi AGPL-3.0**, yang berlaku juga untuk bobot model hasil training dan penggunaan library-nya. Jika repositori dipublikasikan atau robot didistribusikan, pastikan Anda memahami konsekuensinya (atau pertimbangkan lisensi enterprise Ultralytics).
