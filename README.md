# Robot Kendali Suara Berbasis ESP32-S3 CAM

Dokumentasi proyek UAS Magister Teknik Informatika (S2), Universitas Pamulang, 2026.

## Gambaran proyek

Proyek ini mengembangkan robot bergerak dua roda (2WD) yang dikendalikan melalui perintah suara dari aplikasi Android berbasis MIT App Inventor. ESP32-S3 CAM menjadi pengendali utama dan berkomunikasi dengan aplikasi melalui Wi-Fi lokal.

Fitur yang didokumentasikan:
- Kendali gerak: maju, mundur, kiri, kanan, dan berhenti.
- Kendali sudut belok menggunakan pembacaan giroskop MPU6500/MPU-kompatibel.
- Deteksi halangan menggunakan sensor jarak VL53L0X.
- Pemantauan visual menggunakan kamera OV3660.
- Informasi jarak dan status melalui OLED SSD1306.

## Struktur folder

```text
Robot-Kendali-Suara-ESP32S3/
├── README.md
├── firmware/
│   └── Robot_ESP32S3_Full_Gyro_Robot_MPU6500_FlexibleVoice.ino
├── android-app/
│   └── project.properties
├── docs/
│   └── Buku_Petunjuk_Penggunaan_Robot_ESP32S3_CAM.docx
└── media/
    ├── robot-demo.mp4
    └── robot-photo-original.webp
```

## Perangkat keras

- ESP32-S3 CAM dengan kamera OV3660
- Driver motor MX1508 dan dua motor DC
- Sensor jarak VL53L0X
- Sensor giroskop MPU6500/MPU-kompatibel
- OLED SSD1306 0,96 inci
- Rangkaian catu daya dan chassis robot 2WD

## Konfigurasi pin dari sketch

| Fungsi | Pin ESP32-S3 |
|---|---|
| Motor kiri IN1/IN2 | GPIO 1 / GPIO 2 |
| Motor kanan IN3/IN4 | GPIO 41 / GPIO 42 |
| I2C SDA / SCL | GPIO 14 / GPIO 21 |
| MPU-kompatibel | alamat I2C 0x68 |
| OLED SSD1306 | alamat I2C 0x3C |
| VL53L0X | alamat I2C 0x29 |

Pastikan pin dan tegangan sesuai dengan varian board serta modul yang benar-benar digunakan.

## Library dan kebutuhan pengembangan

Sketch mencantumkan kebutuhan berikut:
- WiFiManager
- Pololu VL53L0X
- Adafruit GFX Library
- Adafruit SSD1306
- Dukungan board ESP32 untuk Arduino IDE

Kamera menggunakan dukungan ESP32 Camera dari paket board ESP32.

## Catatan penting sebelum kompilasi

Berkas `.ino` yang tersedia merujuk pada komponen server kamera eksternal melalui `startCameraServer()` dan `cameraFrameCachePublish()`. Berkas pendukung server kamera (termasuk implementasi `app_httpd.cpp` dan file terkait) belum disertakan dalam arsip sumber ini. Karena itu, repositori ini adalah dokumentasi dan snapshot berkas yang tersedia, belum merupakan paket firmware mandiri yang dijamin dapat dikompilasi. Tambahkan file pendukung kamera yang cocok dengan sketch sebelum mencoba build.

Folder `android-app` saat ini hanya berisi `project.properties`, bukan keseluruhan project MIT App Inventor (`.aia` atau source blocks). Ekspor dan tambahkan project `.aia` jika ingin membagikan aplikasi Android secara lengkap.

## Keamanan

Sketch awal memakai teks contoh `GantiPasswordAP` untuk kata sandi access point konfigurasi. Ganti dengan kata sandi yang kuat sebelum digunakan. Jangan unggah kata sandi Wi-Fi pribadi, token, atau kredensial lain ke repository publik.

## Dokumentasi

- Panduan penggunaan tersedia di `docs/`.
- Video demonstrasi dan foto asli tersedia di `media/`.

## Tim proyek

- Aditya Prichi Rahmadani
- Agung Sutopo
- Tomi Tegara Sumendap
- Yayan Noviansyah

Program Studi Magister Teknik Informatika (S2) – Universitas Pamulang, 2026.
