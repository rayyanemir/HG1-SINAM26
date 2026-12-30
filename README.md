# HG1 Smart Leak Guard Ruang Server

Sistem tertanam dua node ESP32 yang mendeteksi tetesan dan genangan air di ruang server, lalu menutup penutup pelindung rak secara otomatis tanpa membahayakan petugas di jalur geraknya. Proyek akhir mata kuliah Sistem Tertanam, Semester Gasal 2026/2027.

**Anggota**
- Ahmad Fatih Faizi (2206819344)
- Rayyan Emir Muhammad (2406345375)

## Fitur

- Deteksi tetesan (raindrop module) dan genangan (water level sensor) dengan debounce, histeresis, dan filter kondensasi.
- Komunikasi Node Sensor ke Node Mekanik lewat ESP-NOW terenkripsi (PMK/LMK) dengan heartbeat.
- State machine enam state: `IDLE`, `DRIP_PROTECT`, `FLOOD_ALERT`, `SAFETY_OVERRIDE`, `FAIL_SAFE_SENSOR`, `COMM_LOST`.
- PIR menghentikan stepper dan servo seketika bila ada petugas di jalur gerak.
- Fail-safe saat sensor di luar rentang atau komunikasi putus: aktuator ke posisi aman, buzzer, LCD.
- Status ditampilkan secara lokal di LCD 16x2, buzzer, dan Serial Monitor.

## Arsitektur

```
[Raindrop] --\                                   /-- PIR
              >-- ESP32 NS ==ESP-NOW(enkripsi)== ESP32 NM --+-- LCD 16x2 (I2C)
[Water]    --/                                              +-- Buzzer
                                                            +-- Servo (flap)
                                                            +-- ULN2003 -> Stepper (penutup)
```

## Struktur Repository

```
.
├── HG1_SENSOR.ino                # firmware ESP32 #1 (Node Sensor)
├── sketch_node_mekanik.ino       # firmware ESP32 #2 (Node Mekanik)
└── README.md
```

## Versi Firmware

| Node | Versi | Catatan |
|---|---|---|
| Sensor | 1.0.0 | Implementasi awal; sampling ADC 12-bit (averaging 16x) di FreeRTOS task (`SensorTask`); validasi rentang, debounce, histeresis, dan filter false trigger (`ERR-03`); opsi power gating; ESP-NOW terenkripsi (data 500 ms, heartbeat 1 s) |
| Mekanik | 1.1.0 | Stepper berhenti seketika saat PIR aktif; genangan diutamakan saat sensor tetesan error (TC-20); nama sensor error di LCD; log waktu `[T]` |

## Perangkat Keras

| Komponen | Node | Pin / Catatan |
|---|---|---|
| ESP32 | NS, NM | Dua papan |
| Raindrop module | NS | GPIO 34 (ADC1_CH6, input only; kering 4095, basah penuh 1500; valid 100–4095); VCC ke 3V3 atau GPIO 25 bila `USE_POWER_GATING true` |
| Water level sensor | NS | GPIO 35 (ADC1_CH7, input only; kering 0, basah penuh 1660; valid 0–4095); VCC ke 3V3 atau GPIO 26 bila `USE_POWER_GATING true` |
| LCD 16x2 I2C | NM | SDA 25, SCL 26, alamat 0x27 (atau 0x3F) |
| Servo (flap) | NM | GPIO 33 |
| Buzzer 2 kaki | NM | GPIO 32 (langsung, aktif HIGH, `BUZZER_ACTIVE_LOW 0`) |
| PIR HC-SR501 | NM | GPIO 34 (butuh pemanasan 30-60 s) |
| Stepper 28BYJ-48 + ULN2003 | NM | IN1=13, IN2=27, IN3=14, IN4=12 |
| Limit switch (opsional) | NM | GPIO 35 (home), 39 (tertutup); belum dipasang |
| Catu daya | NM | 5V 2A (adaptor/USB). Baterai kecil tidak cukup untuk stepper + servo |

Semua GND (ESP32, servo, ULN2003, sensor) harus disatukan.

## Library

Node Sensor hanya memakai library bawaan core ESP32 (`WiFi`, `esp_now`, `esp_wifi`).

Untuk Node Mekanik, pasang lewat Library Manager Arduino IDE:

- LiquidCrystal I2C (Frank de Brabander)
- ESP32Servo
- AccelStepper
- PubSubClient (diperlukan untuk kompilasi node mekanik walau MQTT tidak dipakai)

Board: ESP32 (kode kedua node kompatibel core 2.x dan 3.x).

## Cara Build dan Menjalankan

Di Arduino IDE: pasang paket board **esp32 (Espressif Systems)**, pilih board ESP32 yang digunakan, lalu pasang library di atas untuk node mekanik.

1. Buka `HG1_SENSOR.ino`, upload ke ESP32 #1, buka Serial Monitor (115200), catat MAC address Node Sensor.
2. Buka `sketch_node_mekanik.ino`, isi `NS_MAC` dengan MAC Node Sensor, upload ke ESP32 #2, lalu catat MAC address Node Mekanik dan isikan ke `PEER_MAC` pada `HG1_SENSOR.ino` (upload ulang jika berbeda).
3. Pastikan kunci enkripsi (`PMK_KEY_STR`/`LMK_KEY_STR` di node sensor dan `PMK_KEY`/`LMK_KEY` di node mekanik, tepat 16 karakter) serta channel (`WIFI_CHANNEL` / `ESPNOW_FALLBACK_CHANNEL` = 1) sama di kedua node.
4. Geser penutup ke posisi home (terbuka), lalu nyalakan kedua node.
5. `WIFI_SSID` pada node mekanik boleh dibiarkan bila MQTT tidak dipakai; setelah 15 s node mengunci ke channel 1.
6. Tunggu PIR selesai pemanasan (30-60 s) sebelum menguji.

### Flag Konfigurasi (node sensor)

| Flag / Konstanta | Nilai Default | Arti |
|---|---|---|
| `USE_POWER_GATING` | `false` | `true` = VCC sensor disuplai lewat GPIO 25 & 26 hanya saat pembacaan ADC (anti korosi); `false` = VCC langsung ke 3V3 |
| `WIFI_CHANNEL` | `1` | Channel ESP-NOW (wajib sama dengan Node Mekanik) |
| `PEER_MAC` | `{0x94, ...}` | MAC address ESP32 Node Mekanik |
| `ADC_SAMPLES_AVG` | `16` | Jumlah sampel averaging per pembacaan ADC |

### Flag Konfigurasi (node mekanik)

| Flag | Nilai | Arti |
|---|---|---|
| `USE_STEPPER` | 1 | 0 = stepper dinonaktifkan |
| `USE_LIMIT_SWITCH` | 0 | 1 = homing dan berhenti dengan limit switch |
| `USE_ESPNOW_ENCRYPT` | 1 | 0 = tanpa enkripsi |
| `ESPNOW_FALLBACK_CHANNEL` | 1 | Channel ESP-NOW |
| `BUZZER_ACTIVE_LOW` | 0 | Sesuai wiring buzzer langsung ke GPIO |
| `COMM_LOST_GO_SAFE` | 1 | Saat COMM_LOST penutup menuju posisi aman (tertutup) |

## Parameter Utama

| ID | Nilai |
|---|---|
| P-01 | Ambang tetesan: aktif ≥ 30%, nonaktif < 15% |
| P-02 | Ambang genangan: aktif ≥ 40%, nonaktif < 20% |
| P-03 | Debounce error sensor (out-of-range) 1,5 s (3 sampel) |
| P-04 | Sampling sensor 500 ms (averaging 16 sampel ADC 12-bit) |
| P-05 | Debounce aktivasi: tetesan 1,5 s (3 sampel), genangan 1 s (2 sampel) |
| P-06 | Kering 10 s (20 sampel) sebelum turun state |
| P-07 | Data 500 ms, heartbeat 1 s |
| P-08 | Timeout ESP-NOW 3 s |
| P-11 | Respons PIR <= 200 ms |
| P-12 | PIR clear delay 5 s |
| P-14 | Pulih setelah stabil 10 s (20 sampel valid) |

## Prioritas State

1. `SAFETY_OVERRIDE` (PIR aktif dan aktuator bergerak/akan bergerak)
2. `COMM_LOST`
3. `FAIL_SAFE_SENSOR`
4. `FLOOD_ALERT`
5. `DRIP_PROTECT`
6. `IDLE`

| State | Penutup/flap | Buzzer | LCD |
|---|---|---|---|
| IDLE | Home | OFF | Aman |
| DRIP_PROTECT | Tertutup | OFF | Tetesan |
| FLOOD_ALERT | Tertutup | ON | Genangan |
| SAFETY_OVERRIDE | Berhenti | ON | Petugas di jalur |
| FAIL_SAFE_SENSOR | Posisi aman | ON | Error sensor |
| COMM_LOST | Posisi aman | ON | Lost Conn |

## Paket ESP-NOW

Struktur `SensorPacket` (`packed`) wajib identik di kedua node. Lihat definisi di kode dan bagian 3.3 laporan.

## Keterbatasan yang Diketahui

- Rentang valid water level sensor mencakup seluruh rentang ADC, sehingga sensor yang rusak atau tercabut tidak dapat dideteksi.
- PIR tidak mendeteksi petugas yang diam.
- Kunci ESP-NOW tertulis di repository (hanya untuk prototipe).
- Limit switch belum dipasang; posisi stepper hanya hasil hitungan dan bisa tidak sinkron setelah reset.
- Buzzer langsung ke GPIO tanpa transistor (hanya untuk prototipe).
- Reset manual (latch) `FLOOD_ALERT` belum diimplementasikan.
- Tidak ada pemantauan jarak jauh (publikasi MQTT dan dashboard tidak dipakai); status hanya tampil lokal.
- Penghentian PIR hanya lewat perangkat lunak (tanpa pemutus daya motor secara perangkat keras).
- Rentang valid water level sensor diubah menjadi >= 0 karena sensor membaca 0 saat kering.