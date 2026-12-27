#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Set true kalau VCC sensor disambung ke GPIO (anti korosi).
// Set false kalau VCC sensor langsung dicolok ke pin 3V3 ESP32.
#define USE_POWER_GATING false

// --- Konfigurasi Pin Hardware ---
const int PIN_RAINDROP     = 34; // ADC1_CH6 (Input Only)
const int PIN_WATER        = 35; // ADC1_CH7 (Input Only)
const int PIN_PWR_RAINDROP = 25; // Opsional jika USE_POWER_GATING = true
const int PIN_PWR_WATER    = 26; // Opsional jika USE_POWER_GATING = true

// --- Parameter Spek HG-01 ---
const uint32_t SAMPLE_PERIOD_MS = 500; // P-04: 500 ms
const int ADC_SAMPLES_AVG       = 16;  // Averaging untuk meredam noise ADC asli

// Rentang valid ADC 12-bit
const int RAIN_ADC_MIN_VALID  = 100;
const int WATER_ADC_MIN_VALID = 0;    // Pull-down sensor kering terbaca 0
const int ADC_MAX_VALID       = 4095;

// Baseline kalibrasi final
const float RAIN_DRY_BASELINE  = 4095.0f; // Kering
const float RAIN_WET_MIN       = 1500.0f; // Basah penuh (terendam)
const float WATER_DRY_BASELINE = 0.0f;    // Kering
const float WATER_WET_MAX      = 1660.0f; // Basah penuh (terendam)

// Ambang batas (%)
const float RAIN_ON_PCT   = 30.0f; // P-01
const float RAIN_OFF_PCT  = 15.0f;
const float WATER_ON_PCT  = 40.0f; // P-02
const float WATER_OFF_PCT = 20.0f;

// Batas sampel (1 sampel = 500 ms)
const int ERR_DEBOUNCE_SAMPLES = 3;  // 1.5 s (P-03)
const int ERR_RECOVERY_SAMPLES = 20; // 10 s  (P-14)
const int RAIN_ON_SAMPLES      = 3;  // 1.5 s (P-05)
const int WATER_ON_SAMPLES     = 2;  // 1.0 s (P-05)
const int DRY_RECOVERY_SAMPLES = 20; // 10 s  (P-06)

// --- Konfigurasi ESP-NOW Terenkripsi ---
const uint8_t WIFI_CHANNEL = 1; // WAJIB sama dengan channel Wi-Fi Router/AP di Node Mekanik
uint8_t PEER_MAC[] = {0x94, 0x51, 0xDC, 0x4C, 0x77, 0x38}; // MAC Node Mekanik
static const char PMK_KEY_STR[] = "HG1_PMK_KEY_2026";       // Tepat 16 karakter
static const char LMK_KEY_STR[] = "HG1_LMK_KEY_2026";       // Tepat 16 karakter

// --- Struktur Paket ESP-NOW ---
enum PacketType : uint8_t {
  PKT_DATA = 1,
  PKT_HEARTBEAT = 2
};

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint32_t seq;
  bool dripActive;
  bool floodActive;
  bool rainError;
  bool waterError;
  uint16_t rainAdc;
  uint16_t waterAdc;
  uint16_t rejectedRainCount;
  uint16_t rejectedWaterCount;
} SensorPacket;

// --- State Internal Sensor ---
struct SensorTracker {
  const char* name;
  int minValidAdc;
  bool active = false;
  bool error = false;
  int errCount = 0;
  int validRecCount = 0;
  int onCount = 0;
  int offCount = 0;
  uint16_t rejectedCount = 0;
};

SensorTracker rainTracker  = {"RAINDROP", RAIN_ADC_MIN_VALID};
SensorTracker waterTracker = {"WATER_LEVEL", WATER_ADC_MIN_VALID};
uint32_t packetSeq = 0;

// --- Callback Status Kirim ESP-NOW (Kompatibel ESP32 Core v2 & v3) ---
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) {
    Serial.printf("[%lu ms] [ESP-NOW] Delivery gagal ke peer\n", millis());
  }
}
#else
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) {
    Serial.printf("[%lu ms] [ESP-NOW] Delivery gagal ke peer\n", millis());
  }
}
#endif

// --- Baca ADC dengan Averaging ---
int readAdcAveraged(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_SAMPLES_AVG; i++) {
    sum += analogRead(pin);
    delayMicroseconds(200);
  }
  return (int)(sum / ADC_SAMPLES_AVG);
}

// --- Fungsi Pemrosesan Logika Sensor ---
void updateSensorLogic(SensorTracker &s, int adc, float wetPct,
                       float onThresh, float offThresh, int onReqSamples,
                       int minValidAdc) {
  bool outOfRange = (adc < minValidAdc || adc > ADC_MAX_VALID);
  
  // 1. Cek Out-of-Range & Recovery Error (ERR-01)
  if (outOfRange) {
    s.validRecCount = 0;
    if (!s.error) {
      s.errCount++;
      if (s.errCount >= ERR_DEBOUNCE_SAMPLES) {
        s.error = true;
        s.active = false; // Reset agar evaluasi ulang bersih saat pulih
        s.onCount = 0;
        s.offCount = 0;
        Serial.printf("[%lu ms] [ERR-01] %s OUT OF RANGE (ADC=%d)\n", millis(), s.name, adc);
      }
    }
    return;
  } else {
    s.errCount = 0;
    if (s.error) {
      s.validRecCount++;
      if (s.validRecCount >= ERR_RECOVERY_SAMPLES) {
        s.error = false;
        s.validRecCount = 0;
        Serial.printf("[%lu ms] [RECOVER] %s kembali valid stabil 10s\n", millis(), s.name);
      } else {
        return; // Masih tunggu stabilitas 10 detik
      }
    }
  }

  // 2. Cek Debounce Aktivasi & Histeresis (P-01, P-02, P-05, P-06, ERR-03)
  if (!s.active) {
    if (wetPct >= onThresh) {
      s.onCount++;
      if (s.onCount >= onReqSamples) {
        s.active = true;
        s.onCount = 0;
        s.offCount = 0;
        Serial.printf("[%lu ms] [TRIGGER] %s AKTIF (%.1f%% | ADC=%d)\n", millis(), s.name, wetPct, adc);
      }
    } else {
      if (s.onCount > 0) {
        s.rejectedCount++;
        Serial.printf("[%lu ms] [ERR-03] False trigger ditolak pada %s (total: %u)\n",
                      millis(), s.name, s.rejectedCount);
        s.onCount = 0;
      }
    }
  } else {
    if (wetPct < offThresh) {
      s.offCount++;
      if (s.offCount >= DRY_RECOVERY_SAMPLES) {
        s.active = false;
        s.offCount = 0;
        Serial.printf("[%lu ms] [NORMAL] %s kembali kering 10s (%.1f%% | ADC=%d)\n", millis(), s.name, wetPct, adc);
      }
    } else {
      s.offCount = 0;
    }
  }
}

// --- Kirim Paket ESP-NOW ---
void sendPacket(const SensorPacket &pkt) {
  esp_err_t res = esp_now_send(PEER_MAC, (const uint8_t *)&pkt, sizeof(pkt));
  if (res != ESP_OK) {
    Serial.printf("[%lu ms] [ESP-NOW] Gagal antre kirim paket #%lu (err=0x%X)\n", millis(), pkt.seq, res);
  }
}

// --- Inisialisasi ESP-NOW Terenkripsi ---
bool initEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Kunci channel Wi-Fi agar cocok dengan AP yang dipakai Node Mekanik
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  Serial.print("[INIT] MAC Node Sensor: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] Gagal init ESP-NOW!");
    return false;
  }

  esp_now_register_send_cb(onDataSent);

  if (esp_now_set_pmk((const uint8_t *)PMK_KEY_STR) != ESP_OK) {
    Serial.println("[ERR] Gagal set PMK!");
    return false;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, PEER_MAC, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.ifidx   = WIFI_IF_STA;
  peerInfo.encrypt = true;
  memcpy(peerInfo.lmk, LMK_KEY_STR, 16);

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ERR] Gagal tambah peer Node Mekanik!");
    return false;
  }

  Serial.printf("[INIT] ESP-NOW terenkripsi siap di Channel %u\n", WIFI_CHANNEL);
  return true;
}

// --- Task FreeRTOS Utama Node Sensor ---
void sensorTask(void *pvParameters) {
  TickType_t lastWakeTime = xTaskGetTickCount();
  uint32_t cycleCount = 0;

  while (true) {
#if USE_POWER_GATING
    digitalWrite(PIN_PWR_RAINDROP, HIGH);
    digitalWrite(PIN_PWR_WATER, HIGH);
    vTaskDelay(pdMS_TO_TICKS(15)); // Tunggu tegangan sensor stabil
#endif

    // 1. Baca ADC dengan averaging
    int rainAdc  = readAdcAveraged(PIN_RAINDROP);
    int waterAdc = readAdcAveraged(PIN_WATER);

#if USE_POWER_GATING
    digitalWrite(PIN_PWR_RAINDROP, LOW);
    digitalWrite(PIN_PWR_WATER, LOW);
#endif

    // 2. Konversi ke persentase kebasahan
    float rainRange = max(1.0f, RAIN_DRY_BASELINE - RAIN_WET_MIN);
    float rainWetPct = ((RAIN_DRY_BASELINE - rainAdc) / rainRange) * 100.0f;
    rainWetPct = constrain(rainWetPct, 0.0f, 100.0f);

    float waterRange = max(1.0f, WATER_WET_MAX - WATER_DRY_BASELINE);
    float waterWetPct = ((waterAdc - WATER_DRY_BASELINE) / waterRange) * 100.0f;
    waterWetPct = constrain(waterWetPct, 0.0f, 100.0f);

    // 3. Evaluasi logika sensor
    updateSensorLogic(rainTracker, rainAdc, rainWetPct, RAIN_ON_PCT, RAIN_OFF_PCT, RAIN_ON_SAMPLES, RAIN_ADC_MIN_VALID);
    updateSensorLogic(waterTracker, waterAdc, waterWetPct, WATER_ON_PCT, WATER_OFF_PCT, WATER_ON_SAMPLES, WATER_ADC_MIN_VALID);

    // 4. Susun & kirim paket DATA tiap 500 ms
    SensorPacket pkt = {};
    pkt.type               = PKT_DATA;
    pkt.seq                = ++packetSeq;
    pkt.dripActive         = rainTracker.active;
    pkt.floodActive        = waterTracker.active;
    pkt.rainError          = rainTracker.error;
    pkt.waterError         = waterTracker.error;
    pkt.rainAdc            = (uint16_t)rainAdc;
    pkt.waterAdc           = (uint16_t)waterAdc;
    pkt.rejectedRainCount  = rainTracker.rejectedCount;
    pkt.rejectedWaterCount = waterTracker.rejectedCount;
    sendPacket(pkt);

    Serial.printf("[%lu ms] Rain:%d (%.1f%%) Drip:%d ErrR:%d | Water:%d (%.1f%%) Flood:%d ErrW:%d\n",
                  millis(), rainAdc, rainWetPct, pkt.dripActive, pkt.rainError,
                  waterAdc, waterWetPct, pkt.floodActive, pkt.waterError);

    // 5. Kirim paket HEARTBEAT tiap 1 detik (setiap 2 siklus)
    cycleCount++;
    if (cycleCount % 2 == 0) {
      pkt.type = PKT_HEARTBEAT;
      pkt.seq  = ++packetSeq;
      sendPacket(pkt);
    }

    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Setup ADC 12-bit dan rentang penuh 0 - 3.3V
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_RAINDROP, ADC_11db);
  analogSetPinAttenuation(PIN_WATER, ADC_11db);

#if USE_POWER_GATING
  pinMode(PIN_PWR_RAINDROP, OUTPUT);
  pinMode(PIN_PWR_WATER, OUTPUT);
  digitalWrite(PIN_PWR_RAINDROP, LOW);
  digitalWrite(PIN_PWR_WATER, LOW);
#endif

  initEspNow();

  xTaskCreatePinnedToCore(
    sensorTask,
    "SensorTask",
    4096,
    NULL,
    2,
    NULL,
    1
  );
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}