# 🔐 Alarm Intrusi dengan Verifikasi Ganda (Suara + Gerak)

**Final Project – Mikroprosesor dan Mikrokontroler (CCE61307)**

Sistem alarm intrusi berbasis dua ESP32 DevKit dengan mekanisme verifikasi ganda menggunakan sensor suara dan sensor gerak untuk meningkatkan keandalan deteksi serta mengurangi false alarm.

![Platform](https://img.shields.io/badge/Platform-ESP32-blue)
![Language](https://img.shields.io/badge/Language-C%2B%2B-00599C)
![IDE](https://img.shields.io/badge/IDE-Arduino%20IDE-00979D)
![Project](https://img.shields.io/badge/Project-Microcontroller-orange)

---

## 📌 Overview

Sistem keamanan konvensional yang hanya mengandalkan satu jenis sensor berpotensi menghasilkan alarm palsu akibat gangguan lingkungan. Untuk mengatasi permasalahan tersebut, proyek ini mengembangkan sistem alarm intrusi yang menerapkan **verifikasi ganda antara suara dan gerakan**.

Sistem menggunakan dua mikrokontroler ESP32 yang bekerja secara terpisah, yaitu Sensor Node dan Alarm Panel. Kedua node berkomunikasi menggunakan UART untuk mengirimkan informasi hasil deteksi dan mengelola respons alarm.

Alarm utama hanya aktif apabila sensor suara dan sensor gerak mendeteksi kejadian yang berbeda dalam rentang waktu verifikasi yang telah ditentukan.

## ✨ Key Features

- **Dual Sensor Verification:** Menggabungkan deteksi suara dan gerakan untuk mengurangi false alarm.
- **Multiple Detection Modes:** Menyediakan mode DUAL, SUARA, dan GERAK untuk pengujian dan perbandingan.
- **Automatic Sound Calibration:** Melakukan kalibrasi kebisingan lingkungan sebelum sistem aktif.
- **Finite State Machine (FSM):** Mengelola kondisi dan transisi sistem alarm secara terstruktur.
- **UART Communication:** Memungkinkan pertukaran informasi antara Sensor Node dan Alarm Panel.
- **Alarm Latching:** Mempertahankan kondisi alarm sampai pengguna memberikan acknowledge.
- **Failure Detection:** Mendeteksi gangguan komunikasi dan kondisi sensor offline.
- **Non-Volatile Storage (NVS):** Menyimpan konfigurasi dan catatan kejadian agar tetap tersedia setelah perangkat mengalami reset.
- **Watchdog Timer:** Mendukung pemulihan sistem ketika terjadi kondisi program hang.

## ⚙️ System Architecture

Sistem terdiri dari dua node utama yang saling terhubung melalui komunikasi UART.

| Node | Mikrokontroler | Fungsi |
|---|---|---|
| Sensor Node | ESP32 #1 | Membaca sensor suara dan gerak, melakukan pemrosesan serta mengirimkan data deteksi. |
| Alarm Panel | ESP32 #2 | Mengelola verifikasi kejadian, status alarm, tampilan LCD, indikator LED, buzzer, dan penyimpanan data. |

### Block Diagram

```text
       INPUT SENSORS
       ┌───────────────┐
       │ KY-037        │
       │ Sound Sensor  │
       └───────┬───────┘
               │
       ┌───────▼───────┐
       │               │
       │    ESP32 #1   │
       │  Sensor Node  │
       │               │
       └───────┬───────┘
               │
          UART SERIAL
               │
       ┌───────▼───────┐
       │               │
       │    ESP32 #2   │
       │  Alarm Panel  │
       │               │
       └───────┬───────┘
               │
       ┌───────▼──────────────┐
       │      OUTPUT          │
       │                      │
       │  LCD 16x2            │
       │  LED Indicators      │
       │  Buzzer              │
       └──────────────────────┘
```

Sensor PIR HC-SR501 juga terhubung ke Sensor Node sebagai masukan pendeteksi gerakan.

## 🔄 System Workflow

Sistem menggunakan tujuh kondisi utama dalam pengelolaan alarm.

| State | Description |
|---|---|
| DISARMED | Sistem belum aktif melakukan pendeteksian. |
| EXIT | Memberikan waktu keluar selama 20 detik sebelum sistem aktif. |
| ARMED | Sistem siap melakukan pendeteksian. |
| VERIFY | Menunggu konfirmasi dari sensor berbeda selama 10 detik. |
| ALARM | Mengaktifkan peringatan dan mempertahankan kondisi alarm. |
| COOLDOWN | Memberikan jeda 5 detik setelah alarm diakui. |
| ERROR | Menunjukkan adanya gangguan komunikasi dengan Sensor Node. |

### Detection Modes

| Mode | Detection Mechanism |
|---|---|
| DUAL | Membutuhkan deteksi suara dan gerakan. |
| SUARA | Alarm dipicu oleh deteksi suara. |
| GERAK | Alarm dipicu oleh deteksi gerakan. |

Pada mode DUAL, apabila hanya satu jenis sensor yang mendeteksi kejadian hingga waktu verifikasi berakhir, kejadian dicatat sebagai *suspect* tanpa mengaktifkan alarm.

## 🔩 Hardware Components

| Component | Quantity |
|---|---:|
| ESP32 DevKit | 2 |
| KY-037 Sound Sensor | 1 |
| PIR HC-SR501 | 1 |
| LCD 16x2 with I2C Module | 1 |
| Red, Yellow, Green LED | 3 |
| 220 Ω Resistor | 3 |
| Active Buzzer | 1 |
| Push Button | 1 |
| Breadboard and Jumper Wires | As needed |

## 💻 Software & Technologies

- Arduino IDE
- C/C++ (Arduino Framework)
- ESP32 by Espressif Systems
- UART Serial Communication
- I2C Communication
- Analog-to-Digital Converter (ADC)
- External Interrupt
- Hardware Timer
- Finite State Machine (FSM)
- Non-Volatile Storage (NVS)
- Watchdog Timer

**Library:**
- LiquidCrystal_I2C (Frank de Brabander)

## 📂 Repository Structure

```text
final-project-MNM/
│
├── mnm_alarm.ino
│
├── mnm_sensor.ino
│
└── README.md
```

| File | Description |
|---|---|
| `mnm_alarm.ino` | Program utama Alarm Panel. |
| `mnm_sensor.ino` | Program utama Sensor Node. |
| `README.md` | Dokumentasi proyek. |

## 🚀 Installation & Setup

1. Install Arduino IDE.
2. Install board package **ESP32 by Espressif Systems** melalui Boards Manager.
3. Install library **LiquidCrystal_I2C** melalui Library Manager.
4. Hubungkan komponen sesuai konfigurasi pin pada masing-masing program.
5. Upload `mnm_sensor.ino` ke ESP32 yang digunakan sebagai Sensor Node.
6. Upload `mnm_alarm.ino` ke ESP32 yang digunakan sebagai Alarm Panel.
7. Hubungkan kedua ESP32 menggunakan komunikasi UART dengan konfigurasi TX, RX, dan GND yang sesuai.
8. Nyalakan kedua perangkat dan lakukan pengujian sistem.

**Catatan:** Kedua program digunakan pada mikrokontroler yang berbeda dan harus diunggah secara terpisah.

## 🎯 Project Objectives

1. Mengimplementasikan sistem keamanan berbasis mikrokontroler.
2. Mengintegrasikan dua jenis sensor sebagai mekanisme verifikasi kejadian.
3. Menerapkan komunikasi serial antar-mikrokontroler menggunakan UART.
4. Mengimplementasikan FSM untuk pengelolaan kondisi sistem.
5. Menerapkan fitur internal mikrokontroler untuk meningkatkan keandalan dan responsivitas sistem.

**Course:** CCE61307 – Mikroprosesor dan Mikrokontroler  
**Project:** Integrated Microcontroller-Based Intrusion Alarm System  
**Platform:** ESP32 DevKit  
**Development Environment:** Arduino IDE
