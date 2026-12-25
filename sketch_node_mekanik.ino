/*
  HG1 Smart Leak Guard Ruang Server
  NODE MEKANIK (ESP32 #2)

  Fungsi:
  - Menerima status dari node sensor lewat ESP-NOW terenkripsi
  - Menjalankan state machine (IDLE, DRIP_PROTECT, FLOOD_ALERT, SAFETY_OVERRIDE,
    FAIL_SAFE_SENSOR, COMM_LOST) dengan urutan prioritas sama seperti flowchart
  - Menggerakkan servo (flap), buzzer, LCD 16x2
  - Kode publikasi MQTT ada, tetapi tidak dipakai pada pengujian prototipe
  - Stepper aktif (USE_STEPPER 1)
  - Log waktu berawalan [T] untuk P-08 sampai P-11

  Library (Library Manager):
  - LiquidCrystal I2C (Frank de Brabander)
  - ESP32Servo
  - PubSubClient
  - AccelStepper (hanya bila USE_STEPPER 1)

  Catatan: validasi rentang, debounce, dan histeresis dikerjakan di node sensor.
  Node ini hanya membaca flag dari paket.
*/

// ======================= KONFIGURASI =======================
#define USE_STEPPER              1   // 0 = bagian stepper dikomen/nonaktif, 1 = aktif
#define USE_LIMIT_SWITCH         0   // 0 = abaikan limit switch dulu (pin 35/39), 1 = pakai limit switch
#define USE_ESPNOW_ENCRYPT       1   // 0 = tanpa enkripsi, 1 = ESP-NOW terenkripsi (sesuai kontrak)
#define ESPNOW_FALLBACK_CHANNEL  1   // channel sementara jika belum terhubung ke AP Wi-Fi
#define BUZZER_ACTIVE_LOW        0   
#define COMM_LOST_GO_SAFE  1   
#define FW_VERSION "1.1.0"
#include <Arduino.h>

//dipakai jika ingin menggunakan MQTT
const char*    WIFI_SSID  = "ISI_SSID";
const char*    WIFI_PASS  = "ISI_PASSWORD";
const char*    MQTT_HOST  = "ISI_ALAMAT_BROKER";
const uint16_t MQTT_PORT  = 1883;
const char*    MQTT_TOPIC = "building/zone1/floor1/room101/leak";

// MAC address node sensor (lihat Serial Monitor node sensor, ganti nilainya)
uint8_t NS_MAC[6] = {0x88, 0x57, 0x21, 0x95, 0x30, 0xB4};

#if USE_ESPNOW_ENCRYPT
// Kunci ESP-NOW, harus persis 16 karakter dan SAMA dengan di node sensor
static const char PMK_KEY[] = "HG1_PMK_KEY_2026";
static const char LMK_KEY[] = "HG1_LMK_KEY_2026";
#endif

// ======================= PIN (sisi VIN) =======================
#define PIN_SDA          25   // LCD I2C
#define PIN_SCL          26
#define PIN_SERVO        33
#define PIN_BUZZER       32
#define PIN_PIR          34   // input saja
#define PIN_STEP_IN1     13   // ULN2003 (dipakai bila USE_STEPPER 1)
#define PIN_STEP_IN2     27
#define PIN_STEP_IN3     14
#define PIN_STEP_IN4     12
#define PIN_LIMIT_HOME   35   // pull-up eksternal 10k ke 3V3, ditekan = LOW
#define PIN_LIMIT_CLOSED 39   // sama seperti di atas

// ======================= PARAMETER (merujuk tabel parameter) =======================
const uint32_t COMM_TIMEOUT_MS = 3000;    // P-08  3 heartbeat hilang
const uint32_t STABLE_MS       = 10000;   // P-14  pulih stabil sebelum kembali normal
const uint32_t PIR_CLEAR_MS    = 5000;    // P-12  PIR bebas sebelum keluar dari SAFETY_OVERRIDE
const uint32_t PUBLISH_MS      = 10000;   // P-13  publish periodik

const int      SERVO_OPEN_DEG   = 0;      // posisi home / flap terbuka (sesuaikan)
const int      SERVO_CLOSED_DEG = 90;     // flap tertutup (sesuaikan)
const int      SERVO_STEP_DEG   = 2;      // servo digerakkan bertahap agar bisa dihentikan seketika
const uint32_t COVER_TRAVEL_MS = 4000;  
const uint32_t SERVO_STEP_MS_SYNC = COVER_TRAVEL_MS / (abs(SERVO_CLOSED_DEG - SERVO_OPEN_DEG) / SERVO_STEP_DEG);

// ======================= LIBRARY =======================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <PubSubClient.h>
#include <time.h>
#if USE_STEPPER
#include <AccelStepper.h>
#endif

// ======================= PAKET ESP-NOW (wajib identik dengan node sensor) =======================
enum PacketType : uint8_t {
  PKT_DATA = 1,
  PKT_HEARTBEAT = 2
};

typedef struct __attribute__((packed)) {
  uint8_t  type;
  uint32_t seq;
  bool     dripActive;
  bool     floodActive;
  bool     rainError;
  bool     waterError;
  uint16_t rainAdc;
  uint16_t waterAdc;
  uint16_t rejectedRainCount;
  uint16_t rejectedWaterCount;
} SensorPacket;

// ======================= STATE =======================
enum State { ST_IDLE, ST_DRIP, ST_FLOOD, ST_SAFETY, ST_FAILSAFE, ST_COMMLOST };
const char* STATE_NAME[] = {"IDLE", "DRIP_PROTECT", "FLOOD_ALERT", "SAFETY_OVERRIDE",
                            "FAIL_SAFE_SENSOR", "COMM_LOST"};

State state = ST_IDLE;
volatile int gState = ST_IDLE;          // dibaca task jaringan
volatile bool publishNow = false;

// data dari ESP-NOW
volatile uint32_t lastHb = 0;
volatile bool     rxDrip = false, rxFlood = false, rxErrRain = false, rxErrWater = false;
volatile uint32_t rxSeq = 0;
volatile uint32_t rxTrigMs = 0;          // saat flag tetesan/genangan pertama kali diterima (P-09)
volatile uint16_t rxRainAdc = 0, rxWaterAdc = 0;
volatile uint16_t rxRejRain = 0, rxRejWater = 0;

// kesehatan komunikasi dan sensor
bool     commOk = true;
bool     sensorOk = true;
uint32_t commGoodSince = 0;

// PIR
uint32_t lastPirActive = 0;

// pengukuran waktu
uint32_t p09Start = 0;                   // 0 = tidak sedang mengukur
uint32_t p10Start = 0;
long     p09Pos = 0;

// ======================= PERANGKAT =======================
LiquidCrystal_I2C lcd(0x27, 16, 2);     // alamat bisa 0x3F, cek dengan I2C scanner
Servo flap;
int servoPos = SERVO_OPEN_DEG;
int servoTarget = SERVO_OPEN_DEG;
uint32_t servoLastStep = 0;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// ======================= BUZZER =======================
void buzzer(bool on) {
  bool level = BUZZER_ACTIVE_LOW ? !on : on;
  digitalWrite(PIN_BUZZER, level ? HIGH : LOW);
}

// ======================= LCD =======================
void lcdShow(const char* a, const char* b) {
  char l1[17], l2[17];
  snprintf(l1, sizeof(l1), "%-16s", a);
  snprintf(l2, sizeof(l2), "%-16s", b);
  lcd.setCursor(0, 0); lcd.print(l1);
  lcd.setCursor(0, 1); lcd.print(l2);
}

// ======================= STEPPER (nonaktif bila USE_STEPPER 0) =======================
#if USE_STEPPER
// Urutan pin untuk AccelStepper + ULN2003 + 28BYJ-48: IN1, IN3, IN2, IN4
AccelStepper stepper(AccelStepper::HALF4WIRE, PIN_STEP_IN1, PIN_STEP_IN3, PIN_STEP_IN2, PIN_STEP_IN4);
const long STEPS_CLOSE = 1024;          // jarak geser penutup dalam langkah
bool coverTargetClosed = false;

void coverInit() {
  stepper.setMaxSpeed(600);
  stepper.setAcceleration(300);
#if USE_LIMIT_SWITCH
  pinMode(PIN_LIMIT_HOME, INPUT);       // pull-up eksternal
  pinMode(PIN_LIMIT_CLOSED, INPUT);
  // Homing: mundur sampai limit switch home tertekan (maksimal 15 s)
  uint32_t t0 = millis();
  stepper.setSpeed(-300);
  while (digitalRead(PIN_LIMIT_HOME) == HIGH && millis() - t0 < 15000) {
    stepper.runSpeed();
  }
#endif
  stepper.setCurrentPosition(0);
}
void coverMove(bool closed) {
  long t = closed ? STEPS_CLOSE : 0;
  if (stepper.targetPosition() == t) return;  
  coverTargetClosed = closed;
  stepper.moveTo(t);
}
void coverRun() {
#if USE_LIMIT_SWITCH
  // berhenti bila limit switch tertutup tersentuh saat menutup
  if (coverTargetClosed && digitalRead(PIN_LIMIT_CLOSED) == LOW) {
    stepper.setCurrentPosition(STEPS_CLOSE);
    stepper.moveTo(STEPS_CLOSE);
  }
#endif
  stepper.run();
}
// setCurrentPosition() menolkan kecepatan sehingga motor berhenti seketika.
// moveTo(currentPosition()) tidak cukup: AccelStepper masih melangkah saat deselerasi.
void coverStop()       { stepper.setCurrentPosition(stepper.currentPosition()); }
long coverPos()        { return stepper.currentPosition(); }
bool coverBusy()       { return stepper.distanceToGo() != 0; }
bool coverIs(bool c)   { return stepper.distanceToGo() == 0 && stepper.currentPosition() == (c ? STEPS_CLOSE : 0); }
#else
// Stepper dinonaktifkan: semua fungsi kosong, penutup dianggap selalu "sudah di target".
void coverInit() {}
void coverMove(bool) {}
void coverRun() {}
void coverStop() {}
bool coverBusy() { return false; }
bool coverIs(bool) { return true; }
long coverPos() { return 0; }
#endif

// ======================= AKTUATOR =======================
void servoUpdate() {
  if (servoPos == servoTarget) return;
  if (millis() - servoLastStep < SERVO_STEP_MS_SYNC) return;
  servoLastStep = millis();
  if (abs(servoTarget - servoPos) <= SERVO_STEP_DEG) servoPos = servoTarget;
  else servoPos += (servoTarget > servoPos) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;
  flap.write(servoPos);
}

int servoDeg(bool closed) { return closed ? SERVO_CLOSED_DEG : SERVO_OPEN_DEG; }

void setCoverTarget(bool closed) {
  servoTarget = servoDeg(closed);
  coverMove(closed);
}
bool actuatorsAtTarget(bool closed) { return servoPos == servoDeg(closed) && coverIs(closed); }
bool actuatorsBusy()                { return servoPos != servoTarget || coverBusy(); }
void actuatorsStop()                { servoTarget = servoPos; coverStop(); }

// ======================= ESP-NOW =======================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len)
#else
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len)
#endif
{
  if (len != (int)sizeof(SensorPacket)) return;
  SensorPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.type == PKT_HEARTBEAT) {
    lastHb = millis();                  // timeout COMM_LOST dihitung khusus dari PKT_HEARTBEAT
  } else if (p.type == PKT_DATA) {
    if ((p.dripActive && !rxDrip) || (p.floodActive && !rxFlood)) rxTrigMs = millis();
    rxSeq      = p.seq;
    rxDrip     = p.dripActive;
    rxFlood    = p.floodActive;
    rxErrRain  = p.rainError;
    rxErrWater = p.waterError;
    rxRainAdc  = p.rainAdc;
    rxWaterAdc = p.waterAdc;
    rxRejRain  = p.rejectedRainCount;
    rxRejWater = p.rejectedWaterCount;
  }
}

void espnowInit() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init gagal");
    return;
  }
#if USE_ESPNOW_ENCRYPT
  esp_now_set_pmk((const uint8_t*)PMK_KEY);
#endif
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, NS_MAC, 6);
  peer.channel = 0;                     // 0 = pakai channel WiFi saat ini
  peer.ifidx = WIFI_IF_STA;
#if USE_ESPNOW_ENCRYPT
  peer.encrypt = true;
  memcpy(peer.lmk, LMK_KEY, 16);
#else
  peer.encrypt = false;
#endif
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("Tambah peer gagal");
  esp_now_register_recv_cb(onEspNowRecv);
}

// ======================= LOGIKA STATE =======================
void updateHealth(uint32_t now) {
  // komunikasi: hilang bila tidak ada heartbeat > COMM_TIMEOUT_MS, pulih setelah stabil STABLE_MS
  if (now - lastHb > COMM_TIMEOUT_MS) {
    if (commOk) Serial.printf("[T] P-08 comm_lost t=%lu sejak_heartbeat=%lu ms\n",
                              (unsigned long)now, (unsigned long)(now - lastHb));
    commOk = false;
    commGoodSince = 0;
  } else if (!commOk) {
    if (commGoodSince == 0) commGoodSince = now;
    if (now - commGoodSince >= STABLE_MS) commOk = true;
  }
  // sensor: deteksi & recovery ERR-01 (10 s) sudah dikerjakan di node sensor
  sensorOk = !(rxErrRain || rxErrWater);
}

// Urutan cek = urutan prioritas (tanpa PIR, PIR dicek terpisah)
State computeState() {
  if (!commOk)   return ST_COMMLOST;
  // ERR-04: genangan valid tetap diutamakan walau sensor tetesan error
  if (rxFlood && !rxErrWater) return ST_FLOOD;
  if (!sensorOk) return ST_FAILSAFE;
  if (rxFlood)   return ST_FLOOD;
  if (rxDrip)    return ST_DRIP;
  return ST_IDLE;
}

bool desiredCoverClosed(State s) {
  switch (s) {
    case ST_IDLE:     return false;
    case ST_DRIP:
    case ST_FLOOD:
    case ST_FAILSAFE: return true;
    case ST_COMMLOST:
#if COMM_LOST_GO_SAFE
      return true;
#else
      return servoTarget == SERVO_CLOSED_DEG;   // tahan posisi terakhir
#endif
    default:          return servoTarget == SERVO_CLOSED_DEG;
  }
}

bool needMove(bool desiredClosed) {
  return !actuatorsAtTarget(desiredClosed) || actuatorsBusy();
}

const char* sensorErrName() {
  if (rxErrRain && rxErrWater) return "RAIN+WATER";
  if (rxErrRain) return "RAINDROP";
  if (rxErrWater) return "WATER";
  return "";
}

// Gambar ulang LCD bila state, status komunikasi, atau sensor error berubah
void lcdUpdate() {
  static int last = -1;
  int errBits = (rxErrRain ? 1 : 0) | (rxErrWater ? 2 : 0);
  int key = (int)state * 8 + errBits + (commOk ? 0 : 4);
  if (key == last) return;
  last = key;
  if (errBits) Serial.printf("[SENSOR] error: %s\n", sensorErrName());

  char err[17];
  snprintf(err, sizeof(err), "ERR:%s", sensorErrName());
  switch (state) {
    case ST_IDLE:     lcdShow("HG1 LeakGuard",  "Status: AMAN");                      break;
    case ST_DRIP:     lcdShow("TETESAN",        "Penutup: TUTUP");                    break;
    case ST_FLOOD:    lcdShow("!! GENANGAN !!", errBits ? err : "Penutup: TUTUP");    break;
    case ST_SAFETY:   lcdShow("PETUGAS DI JALUR",
                              !commOk ? "STOP, LOST CONN" : errBits ? err : "Gerak DIHENTIKAN"); break;
    case ST_FAILSAFE: lcdShow("ERROR SENSOR",   err);                                 break;
    case ST_COMMLOST: lcdShow("LOST CONN",      "Node sensor off");                   break;
  }
}

void enterState(State s) {
  Serial.printf("[STATE] t=%lu %s -> %s\n", (unsigned long)millis(), STATE_NAME[state], STATE_NAME[s]);
  state = s;
  gState = s;
  buzzer(s == ST_FLOOD || s == ST_SAFETY || s == ST_FAILSAFE || s == ST_COMMLOST);
  publishNow = true;
}

// ======================= MQTT (jalan di task terpisah agar tidak mengganggu PIR) =======================
const char* errorString() {
  if (!commOk) return "comm_lost";
  if (rxErrRain && rxErrWater) return "raindrop+water";
  if (rxErrRain) return "raindrop";
  if (rxErrWater) return "water";
  return "none";
}

uint32_t nowTs() {
  time_t t = time(nullptr);
  if (t > 1700000000) return (uint32_t)t;   // NTP sudah sinkron
  return millis() / 1000;                   // cadangan: uptime
}

void publishStatus() {
  const char* cover = (servoPos == SERVO_CLOSED_DEG) ? "closed" : (servoPos == SERVO_OPEN_DEG ? "open" : "moving");
  char buf[280];
  snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"drip\":%s,\"flood\":%s,\"cover\":\"%s\",\"error\":\"%s\","
           "\"rainAdc\":%u,\"waterAdc\":%u,\"rejRain\":%u,\"rejWater\":%u,\"seq\":%lu,\"ts\":%lu}",
           STATE_NAME[gState], rxDrip ? "true" : "false", rxFlood ? "true" : "false",
           cover, errorString(),
           (unsigned)rxRainAdc, (unsigned)rxWaterAdc,
           (unsigned)rxRejRain, (unsigned)rxRejWater,
           (unsigned long)rxSeq, (unsigned long)nowTs());
  mqtt.publish(MQTT_TOPIC, buf);
  Serial.printf("[MQTT] %s\n", buf);
}

void netTask(void*) {
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setSocketTimeout(2);
  uint32_t lastTry = 0, lastPub = 0;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      if (!mqtt.connected() && millis() - lastTry > 5000) {
        lastTry = millis();
        mqtt.connect("hg1-node-mekanik");
      }
      if (mqtt.connected()) {
        mqtt.loop();
        if (publishNow || millis() - lastPub >= PUBLISH_MS) {
          publishNow = false;
          lastPub = millis();
          publishStatus();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================= SETUP dan LOOP =======================
void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  buzzer(false);                        // matikan buzzer secepat mungkin

  Serial.begin(115200);
  pinMode(PIN_PIR, INPUT);              // HC-SR501 butuh pemanasan sekitar 30 sampai 60 s

  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();
  lcdShow("HG1 LeakGuard", "Menyalakan...");

  ESP32PWM::allocateTimer(0);
  flap.setPeriodHertz(50);
  flap.attach(PIN_SERVO, 500, 2400);
  flap.write(servoPos);

  coverInit();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(200);
  if (WiFi.status() != WL_CONNECTED) {
    // Belum konek AP Wi-Fi: hentikan scan dan kunci ke channel sementara node sensor
    WiFi.disconnect(false);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_FALLBACK_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
  }
  Serial.printf("HG1 node mekanik FW %s\n", FW_VERSION);
  Serial.printf("MAC node mekanik: %s\n", WiFi.macAddress().c_str());
  Serial.printf("Channel WiFi: %d (node sensor harus memakai channel yang sama)\n", WiFi.channel());

  espnowInit();
  configTime(7 * 3600, 0, "pool.ntp.org");   // WIB

  lastHb = millis();                    // masa tenggang sebelum heartbeat pertama
  enterState(ST_IDLE);
  lcdUpdate();
  xTaskCreatePinnedToCore(netTask, "net", 8192, NULL, 1, NULL, 0);
}

void loop() {
  uint32_t now = millis();

  // 1. PIR
  bool pirNow = (digitalRead(PIN_PIR) == HIGH);
  if (pirNow) lastPirActive = now;
  bool pirHold = pirNow || (lastPirActive != 0 && now - lastPirActive < PIR_CLEAR_MS);

  // 2. Kesehatan komunikasi dan sensor, lalu state sesuai prioritas
  updateHealth(now);
  State base = computeState();
  bool desiredClosed = desiredCoverClosed(base);

  // 3. PIR menang bila aktuator sedang atau akan bergerak
  State next = base;
  if (pirHold && needMove(desiredClosed)) next = ST_SAFETY;

  if (next != state) {
    State prev = state;
    enterState(next);
    // P-09: mulai ukur saat keluar dari IDLE karena tetesan/genangan
    if (prev == ST_IDLE && (next == ST_DRIP || next == ST_FLOOD)) {
      p09Start = rxTrigMs;
      p09Pos = coverPos();
    }
  }

  // 4. Aktuator
  if (state == ST_SAFETY) {
    bool moving = actuatorsBusy();
    uint32_t t0 = micros();
    actuatorsStop();
    // P-11 (bagian software): PIR terbaca sampai perintah gerak dibatalkan
    if (moving) Serial.printf("[T] P-11 stop t=%lu durasi_sw=%lu us pos=%ld servo=%d\n",
                              (unsigned long)millis(), (unsigned long)(micros() - t0),
                              coverPos(), servoPos);
    p09Start = 0;
    p10Start = 0;                        // pengukuran terputus, jangan dipakai
  } else {
    // P-10: mulai saat target berubah dari terbuka ke tertutup
    if (desiredClosed && servoTarget != SERVO_CLOSED_DEG && servoPos == SERVO_OPEN_DEG) p10Start = millis();
    if (!desiredClosed) p10Start = 0;
    setCoverTarget(desiredClosed);
  }
  servoUpdate();
  coverRun();
  lcdUpdate();

  if (p09Start && coverPos() != p09Pos) {
    Serial.printf("[T] P-09 mulai_gerak=%lu ms sejak paket diterima\n", (unsigned long)(millis() - p09Start));
    p09Start = 0;
  }
  if (p10Start && actuatorsAtTarget(true)) {
    Serial.printf("[T] P-10 durasi_tutup=%lu ms\n", (unsigned long)(millis() - p10Start));
    p10Start = 0;
  }

  delay(1);
}