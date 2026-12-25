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
├── node-sensor/node-sensor.ino       # firmware ESP32 #1
├── node-mekanik/node-mekanik.ino     # firmware ESP32 #2
└── README.md
```

## Versi Firmware

| Node | Versi | Catatan |
|---|---|---|
| Sensor | [ISI] | [ISI] |
| Mekanik | 1.1.0 | Stepper berhenti seketika saat PIR aktif; genangan diutamakan saat sensor tetesan error (TC-20); nama sensor error di LCD; log waktu `[T]` |

## Perangkat Keras

| Komponen | Node | Pin / Catatan |
|---|---|---|
| ESP32 | NS, NM | Dua papan |
| Raindrop module | NS | ADC (kering 4095, basah penuh 1500) |
| Water level sensor | NS | ADC (kering 0, basah penuh 1660) |
| LCD 16x2 I2C | NM | SDA 25, SCL 26, alamat 0x27 (atau 0x3F) |
| Servo (flap) | NM | GPIO 33 |
| Buzzer 2 kaki | NM | GPIO 32 (langsung, aktif HIGH, `BUZZER_ACTIVE_LOW 0`) |
| PIR HC-SR501 | NM | GPIO 34 (butuh pemanasan 30-60 s) |
| Stepper 28BYJ-48 + ULN2003 | NM | IN1=13, IN2=27, IN3=14, IN4=12 |
| Limit switch (opsional) | NM | GPIO 35 (home), 39 (tertutup); belum dipasang |
| Catu daya | NM | 5V 2A (adaptor/USB). Baterai kecil tidak cukup untuk stepper + servo |

Semua GND (ESP32, servo, ULN2003, sensor) harus disatukan.

## Library

Pasang lewat Library Manager Arduino IDE:

- LiquidCrystal I2C (Frank de Brabander)
- ESP32Servo
- AccelStepper
- PubSubClient (diperlukan untuk kompilasi node mekanik walau MQTT tidak dipakai)

Board: ESP32 (kode kompatibel core 2.x dan 3.x).

## Cara Build dan Menjalankan

Di Arduino IDE: pasang paket board **esp32 (Espressif Systems)** versi [ISI versi yang dipakai], pilih board [ISI], lalu pasang library di atas.

1. Buka `node-sensor/node-sensor.ino`, upload ke ESP32 #1, buka Serial Monitor (115200), catat MAC address.
2. Buka `node-mekanik/node-mekanik.ino`, isi `NS_MAC` dengan MAC tersebut.
3. Pastikan `PMK_KEY`, `LMK_KEY` (tepat 16 karakter), dan channel (1) sama di kedua node.
4. Geser penutup ke posisi home (terbuka), lalu upload atau nyalakan node mekanik.
5. `WIFI_SSID` boleh dibiarkan bila MQTT tidak dipakai; setelah 15 s node mengunci ke channel 1.
6. Tunggu PIR selesai pemanasan (30-60 s) sebelum menguji.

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
| P-04 | Sampling sensor 500 ms |
| P-05 | Debounce: tetesan 1,5 s, genangan 1 s |
| P-06 | Kering 10 s sebelum turun state |
| P-07 | Data 500 ms, heartbeat 1 s |
| P-08 | Timeout ESP-NOW 3 s |
| P-11 | Respons PIR <= 200 ms |
| P-12 | PIR clear delay 5 s |
| P-14 | Pulih setelah stabil 10 s |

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