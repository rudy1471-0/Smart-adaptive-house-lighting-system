// ╔══════════════════════════════════════════════════════════════════════════╗
// ║   SMART ROOM v9.2 — BUG FIX RELEASE                                     ║
// ║                                                                          ║
// ║  FIXES vs v9.0 (your current code):                                      ║
// ║                                                                          ║
// ║  FIX-1  Lux stuck at 54612 during full system run                       ║
// ║         Root cause: BH1750 was not read during the 10s WiFi connect     ║
// ║         loop. First read after WiFi returns a stale saturated value.    ║
// ║         EMA (α=0.12) then takes 38 cycles (~19s) to recover.           ║
// ║         Fix: read and discard BH1750 3× before WiFi starts, use        ║
// ║         α=0.35 EMA, reject readings > 60000 lux, and keep reading      ║
// ║         BH1750 inside the WiFi connect loop every 500ms.               ║
// ║                                                                          ║
// ║  FIX-2  US variance 372 at boot (not a real person)                     ║
// ║         Root cause: buffer fills with mixed timeout/real values at      ║
// ║         boot. Cap variance: if all readings = US_MAX_CM, var = 0.      ║
// ║         Also raise US_STILL_VAR_MAX — real still-person variance is    ║
// ║         1-8 cm², not 5.5.                                              ║
// ║                                                                          ║
// ║  FIX-3  Model prior corrupted to 0.86 occ, Vac samples stuck at 0      ║
// ║         Root cause: 39 occupied self-labels fired during boot because   ║
// ║         corrupt lux fed wrong features. On startup, if prior > 0.70    ║
// ║         and occ_count > 10 and vac_count == 0, reset to init priors.  ║
// ║         Also added RESET_ML serial command to force a clean model.     ║
// ║                                                                          ║
// ║  FIX-4  Light never turns on despite 99% confidence                     ║
// ║         Direct consequence of FIX-1 (luxSmart=54612 > 500 threshold). ║
// ║         Fixed automatically when FIX-1 is resolved.                    ║
// ║                                                                          ║
// ╠══════════════════════════════════════════════════════════════════════════╣
// ║  IoT SETUP GUIDE — read before flashing                                  ║
// ║                                                                          ║
// ║  STEP 1: Fill in your WiFi credentials below (WIFI_SSID / PASSWORD)    ║
// ║                                                                          ║
// ║  STEP 2: MQTT — no account needed, uses free public broker              ║
// ║    Broker: broker.hivemq.com  Port: 1883  (already configured)         ║
// ║    To monitor from phone: install "MQTT Explorer" (iOS/Android, free)  ║
// ║    Connect to: broker.hivemq.com  port 1883  no username/password      ║
// ║    Subscribe to: smartroom/001/#  to see all messages                  ║
// ║    Publish to:   smartroom/001/cmd  body: {"cmd":"ON"}                 ║
// ║                                                                          ║
// ║  STEP 3: HTTP REST — phone and ESP32 must be on SAME WiFi network      ║
// ║    After flashing, Serial Monitor shows the ESP32 IP address           ║
// ║    Open phone browser: http://<esp32-ip>/status                        ║
// ║    Control:            http://<esp32-ip>/cmd  (POST, see curl below)   ║


// ║    From computer terminal:                                              ║
// ║      curl http://192.168.x.x/status                                    ║
// ║      curl -X POST http://192.168.x.x/cmd -d '{"cmd":"ON"}'            ║
// ║      curl -X POST http://192.168.x.x/cmd -d '{"cmd":"OFF"}'           ║
// ║      curl -X POST http://192.168.x.x/cmd -d '{"cmd":"AUTO"}'          ║
// ║      curl -X POST http://192.168.x.x/cmd -d '{"cmd":"RESET_ML"}'      ║
// ║                                                                          ║
// ║  STEP 4: BLE — no WiFi needed, works within ~10m                       ║
// ║    Install "nRF Connect" (Nordic Semiconductor, free, iOS/Android)     ║
// ║    Scan → find "SmartRoom_v92" → Connect                              ║
// ║    Find service: aaaabbbb-1234-1234-1234-aabbccddeeff                  ║
// ║    Status characteristic (notify): ends ...ee01 → tap bell to subscribe║
// ║    Command characteristic (write): ends ...ee02 → tap up-arrow        ║
// ║      Write UTF-8: {"cmd":"ON"}   or   {"cmd":"OFF"}                   ║
// ║                                                                          ║
// ║  STEP 5: Quick phone control without any app                            ║
// ║    Install "HTTP Request Shortcuts" (Android) or "HTTP Bot" (iOS)      ║
// ║    Create shortcuts pointing to http://<esp32-ip>/cmd                  ║
// ║    Body: {"cmd":"ON"} or {"cmd":"OFF"} or {"cmd":"AUTO"}              ║
// ║    Add to home screen — one tap to control the light                   ║
// ╚══════════════════════════════════════════════════════════════════════════╝


#include <Wire.h>//for i2c comm enable
#include <BH1750.h>
#include <WiFi.h>
#include <PubSubClient.h>// for mqtt client
#include <ArduinoJson.h>// for json messages parsing 
#include <BLEDevice.h>
#include <BLEServer.h>// all ble
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ESPAsyncWebServer.h>// for web server creation
#include <AsyncTCP.h>// non-blocking for real time data

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 1: USER CONFIGURATION  ← EDIT THESE TWO LINES
// ══════════════════════════════════════════════════════════════════════════

const char* WIFI_SSID     = "IITP-WiFi";      // ← your WiFi name
const char* WIFI_PASSWORD = "";  // ← your WiFi password
const char* MQTT_BROKER   = "broker.hivemq.com";
const int   MQTT_PORT     = 1883;
const char* MQTT_CLIENT   = "SmartRoom_ESP32_v92"; // unique per device

#define TOPIC_STATUS   "smartroom/001/status"
#define TOPIC_CMD      "smartroom/001/cmd"
#define TOPIC_COMPARE  "smartroom/001/compare"
#define TOPIC_ALERT    "smartroom/001/alert"

#define BLE_SVC  "aaaabbbb-1234-1234-1234-aabbccddeeff"
#define BLE_STAT "aaaabbbb-1234-1234-1234-aabbccddee01"
#define BLE_CMD  "aaaabbbb-1234-1234-1234-aabbccddee02"

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 2: PIN DEFINITIONS
// ══════════════════════════════════════════════════════════════════════════

#define SMART_GATE   16
#define PIR_SMART    19
#define HC_TRIG       5
#define HC_ECHO      23
#define I2C_SDA      21
#define I2C_SCL      22
#define STATUS_LED    2

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 3: CONSTANTS
// ══════════════════════════════════════════════════════════════════════════

#define BH1750_ADDR   0x23

#define LOOP_DELAY_MS        20UL
#define US_INTERVAL         160UL
#define LUX_INTERVAL        500UL
#define MQTT_INTERVAL      2000UL
#define BLE_INTERVAL       1500UL
#define SERIAL_INTERVAL    5000UL
#define COMPARE_LOG_INTERVAL 30000UL

#define PIR_HOLD_MS       18000UL
#define VACANT_TIMEOUT_MS 420000UL
#define CONFIDENCE_ON         40
#define CONFIDENCE_OFF        18

// Lux — FIX-1
#define LUX_MAX_VALID     50000.0f  // BH1750 saturates at 65535 — reject above this
#define LUX_EMA_ALPHA     0.35f     // FIX-1: was 0.12. Settles in ~7 cycles (3.5s)
#define LUX_WARMUP_READS  5         // discard this many reads at boot before trusting

// Ultrasonic — FIX-2
#define US_SAMPLES          5
#define US_VAR_WINDOW      20
#define US_STILL_VAR_MAX   8.0f    // FIX-2: was 5.5. Real still-person ~1-8 cm²
#define US_STILL_VAR_MIN   0.15f
#define US_MIN_CM          4.0f
#define US_MAX_CM        380.0f

// ML
#define NB_FEATURES    4
#define NB_CLASSES     2
#define NB_LR          0.08f       // slightly faster than original 0.04
#define NB_PRIOR_OCC   0.30f
#define SELF_OCC_MS   12000UL      // 12s confident → label occupied
#define SELF_VAC_MS   50000UL      // 50s quiet → label vacant

// FIX-3: if model looks corrupted at startup, reset it
// Corrupted = occ_count > 10 AND vac_count == 0 AND prior_occ > 0.65
#define CORRUPT_OCC_MIN   10
#define CORRUPT_PRIOR_MAX 0.65f

#define STRIP_WATTS  3.6f

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 4: ML MODEL
// ══════════════════════════════════════════════════════════════════════════

struct GaussianNB {
  float mean[NB_CLASSES][NB_FEATURES];
  float var [NB_CLASSES][NB_FEATURES];
  float prior[NB_CLASSES];
  uint32_t count[NB_CLASSES];
  bool trained;

  void init() {
    float m0[NB_FEATURES] = { 0.02f, 0.01f, 0.01f, 0.20f };
    float v0[NB_FEATURES] = { 0.02f, 0.01f, 0.01f, 0.10f };
    float m1[NB_FEATURES] = { 0.55f, 0.30f, 0.35f, 0.55f };
    float v1[NB_FEATURES] = { 0.22f, 0.18f, 0.20f, 0.15f };
    for (int f = 0; f < NB_FEATURES; f++) {
      mean[0][f] = m0[f]; var[0][f] = v0[f];
      mean[1][f] = m1[f]; var[1][f] = v1[f];
    }
    prior[0] = 1.0f - NB_PRIOR_OCC;
    prior[1] = NB_PRIOR_OCC;
    count[0] = count[1] = 0;
    trained = false;
  }

  // FIX-3: detect and reset a corrupted model
  bool isCorrupted() {
    return (count[1] > CORRUPT_OCC_MIN &&
            count[0] == 0 &&
            prior[1] > CORRUPT_PRIOR_MAX);
  }

  float logGauss(float x, float mu, float s2) {
    if (s2 < 1e-7f) s2 = 1e-7f;
    float d = x - mu;
    return -0.5f * ((d * d / s2) + logf(s2 * 6.28318f));
  }

  float predictOccupied(float f[NB_FEATURES]) {
    float lp[2];
    for (int c = 0; c < 2; c++) {
      lp[c] = logf(prior[c] + 1e-9f);
      for (int i = 0; i < NB_FEATURES; i++)
        lp[c] += logGauss(f[i], mean[c][i], var[c][i]);
    }
    float base = max(lp[0], lp[1]);
    float e1 = expf(lp[1] - base);
    float e0 = expf(lp[0] - base);
    return e1 / (e0 + e1 + 1e-9f);
  }

  void update(float f[NB_FEATURES], int cls) {
    trained = true;
    count[cls]++;
    for (int i = 0; i < NB_FEATURES; i++) {
      float d      = f[i] - mean[cls][i];
      mean[cls][i] += NB_LR * d;
      var[cls][i]  += NB_LR * (d * (f[i] - mean[cls][i]) - var[cls][i]);
      var[cls][i]   = constrain(var[cls][i], 0.003f, 1.2f);
    }
    prior[cls]     += NB_LR * (1.0f - prior[cls]);
    prior[1 - cls] *= (1.0f - NB_LR);
    float t = prior[0] + prior[1];
    prior[0] /= t; prior[1] /= t;
  }
};

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 5: ULTRASONIC VARIANCE TRACKER
// ══════════════════════════════════════════════════════════════════════════

struct USTracker {
  float buf[US_VAR_WINDOW];
  uint8_t idx = 0;
  bool full = false;

  void push(float v) {
    buf[idx] = v;
    idx = (idx + 1) % US_VAR_WINDOW;
    if (!idx) full = true;
  }

  int count() { return full ? US_VAR_WINDOW : idx; }

  float variance() {
    int n = count();
    if (n < 4) return 0.0f; // FIX-2: was 999 — return 0 at boot, not 999

    // FIX-2: if every sample is the timeout value, variance is genuinely 0
    // (no target in range) — don't treat it as micro-movement
    bool allTimeout = true;
    for (int i = 0; i < n; i++) {
      if (buf[i] < US_MAX_CM - 1.0f) { allTimeout = false; break; }
    }
    if (allTimeout) return 0.0f;

    float s = 0, s2 = 0;
    for (int i = 0; i < n; i++) { s += buf[i]; s2 += buf[i] * buf[i]; }
    float m = s / n;
    return max(0.0f, s2 / n - m * m);
  }
};

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 6: GLOBAL STATE
// ══════════════════════════════════════════════════════════════════════════

GaussianNB nbModel;
USTracker  usTracker;
BH1750     luxSensor;

WiFiClient    wifiClient;
PubSubClient  mqttClient(wifiClient);
AsyncWebServer httpServer(80);

BLEServer*         bleServer  = nullptr;
BLECharacteristic* bleStatus  = nullptr;
BLECharacteristic* bleCmdChar = nullptr;
bool bleConnected = false;

volatile bool     pirISR  = false;
volatile uint32_t pirTime = 0;
bool     pirActive = false;
uint32_t pirEnd    = 0;

float luxSmart   = -1.0f;  // FIX-1: -1 = not yet valid (show "--" in status)
float distCm     = 0.0f;
float prevDistCm = 0.0f;
uint8_t luxWarmupCount = 0; // FIX-1: count warmup discards
bool    luxReady       = false;

float    occupancyProb = 0.0f;
uint8_t  confidence    = 0;
uint32_t lastMotionMs  = 0;

bool     smartLightOn   = false;
uint32_t lightOnStartMs = 0;

uint32_t smartLightOnMs  = 0;
uint32_t sessionStartMs  = 0;
uint32_t windowStartMs   = 0;
uint32_t windowSmartOnMs = 0;
float    wastedLuxSecTotal = 0.0f;

uint32_t lastUSRead  = 0;
uint32_t lastLuxRead = 0;
uint32_t lastMQTT    = 0;
uint32_t lastBLE     = 0;
uint32_t lastSerial  = 0;
uint32_t lastCompare = 0;

bool wifiOk = false;
bool mqttOk = false;

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 7: PIR ISR
// ══════════════════════════════════════════════════════════════════════════

void IRAM_ATTR onPIR() {
  pirISR  = true;
  pirTime = millis();
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 8: BH1750 — SAFE READ WITH WARMUP AND SATURATION GUARD (FIX-1)
// ══════════════════════════════════════════════════════════════════════════

// Call this every LUX_INTERVAL ms from the main loop AND from inside
// the WiFi connect loop so the sensor is never starved during long waits.
void updateLux() {
  float raw = luxSensor.readLightLevel();

  // Reject invalid values
  if (raw < 0.0f)           return;   // I2C error
  if (raw >= LUX_MAX_VALID) return;   // saturation — sensor in direct sunlight
  if (raw == 0.0f)          return;   // I2C fault (BH1750 never legitimately reads 0)

  // Discard first LUX_WARMUP_READS to flush the stale register
  if (!luxReady) {
    luxWarmupCount++;
    if (luxWarmupCount >= LUX_WARMUP_READS) {
      luxReady  = true;
      luxSmart  = raw;                // seed with first valid reading
      Serial.printf("[BH1750] Warmed up — first valid lux: %.1f\n", raw);
    }
    return;
  }

  // EMA — α=0.35 settles in ~7 cycles vs 38 with old α=0.12
  luxSmart = (1.0f - LUX_EMA_ALPHA) * luxSmart + LUX_EMA_ALPHA * raw;
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 9: ULTRASONIC
// ══════════════════════════════════════════════════════════════════════════

float readUltrasonic() {
  float s[US_SAMPLES];
  for (int i = 0; i < US_SAMPLES; i++) {
    digitalWrite(HC_TRIG, LOW);  delayMicroseconds(2);
    digitalWrite(HC_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(HC_TRIG, LOW);
    long d = pulseIn(HC_ECHO, HIGH, 22000UL);
    s[i] = (d > 0) ? d / 58.0f : US_MAX_CM;
    delay(4);
  }
  for (int i = 1; i < US_SAMPLES; i++) {
    float k = s[i]; int j = i - 1;
    while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
    s[j + 1] = k;
  }
  return constrain(s[US_SAMPLES / 2], US_MIN_CM, US_MAX_CM);
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 10: ML FEATURES
// ══════════════════════════════════════════════════════════════════════════

bool crossValidate(float pirDecay, float usDelta, float usVar) {
  if (pirDecay > 0.4f && usDelta < 0.02f && usVar < 0.03f) return false;
  return true;
}

void buildFeatures(float f[NB_FEATURES]) {
  uint32_t now = millis();
  f[0] = pirActive
    ? constrain(1.0f - (float)(now - pirTime) / PIR_HOLD_MS, 0.0f, 1.0f)
    : 0.0f;
  f[1] = constrain(fabsf(distCm - prevDistCm) / 55.0f, 0.0f, 1.0f);
  f[2] = constrain(usTracker.variance() / 22.0f, 0.0f, 1.0f);
  // FIX-1: only compute lux feature when sensor is warmed up
  f[3] = luxReady
    ? constrain(1.0f - (luxSmart / 600.0f), 0.0f, 1.0f)
    : 0.5f;   // neutral until sensor is ready — don't bias the model
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 11: OCCUPANCY ENGINE
// ══════════════════════════════════════════════════════════════════════════

void updateOccupancy(float f[NB_FEATURES]) {
  // Don't run ML until lux is valid — avoid corrupt labels at boot
  if (!luxReady) return;

  uint32_t now = millis();
  float rawProb = nbModel.predictOccupied(f);

  if (!crossValidate(f[0], f[1], f[2])) rawProb *= 0.35f;

  float rv = usTracker.variance();
  bool inRange   = (distCm > US_MIN_CM && distCm < 270.0f);
  bool microMove = (rv >= US_STILL_VAR_MIN && rv <= US_STILL_VAR_MAX);
  if (inRange && microMove && !pirActive)
    rawProb = max(rawProb, 0.50f);

  occupancyProb = 0.82f * occupancyProb + 0.18f * rawProb;

  bool anySensor = pirActive || (f[1] > 0.04f) || microMove;
  if (anySensor) lastMotionMs = now;

  if (lastMotionMs > 0 && (now - lastMotionMs) > VACANT_TIMEOUT_MS)
    occupancyProb = max(0.0f, occupancyProb - 0.002f);

  confidence = (uint8_t)(occupancyProb * 100.0f);
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 12: SELF-LABELLING
// ══════════════════════════════════════════════════════════════════════════

void selfLabel(float f[NB_FEATURES]) {
  if (!luxReady) return;  // FIX-1: don't self-label until sensor is valid

  static uint32_t highStart = 0, lowStart = 0;
  uint32_t now = millis();
  float p = nbModel.predictOccupied(f);

  if (p > 0.82f) {
    if (!highStart) highStart = now;
    lowStart = 0;
    if (now - highStart > SELF_OCC_MS) {
      nbModel.update(f, 1);
      highStart = now;
      Serial.println(F("[ML] Self-labelled OCCUPIED"));
    }
  } else if (p < 0.08f) {
    if (!lowStart) lowStart = now;
    highStart = 0;
    if (now - lowStart > SELF_VAC_MS) {
      nbModel.update(f, 0);
      lowStart = now;
      Serial.println(F("[ML] Self-labelled VACANT"));
    }
  } else {
    highStart = lowStart = 0;
  }
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 13: SMART LIGHT CONTROL
// ══════════════════════════════════════════════════════════════════════════

void setSmartLight(bool on, const char* reason = "") {
  if (on == smartLightOn) return;
  smartLightOn = on;
  digitalWrite(SMART_GATE, on ? LOW : HIGH);
  if (on) {
    lightOnStartMs = millis();
    Serial.print(F("[SMART] ON  — ")); Serial.println(reason);
  } else {
    smartLightOnMs += millis() - lightOnStartMs;
    Serial.print(F("[SMART] OFF — ")); Serial.println(reason);
  }
}

void updateSmartLight() {
  if (!luxReady) return;  // wait for valid lux before making light decisions
  bool shouldOn  = (confidence >= CONFIDENCE_ON)  && (luxSmart < 500.0f);
  bool shouldOff = (confidence <  CONFIDENCE_OFF) || (luxSmart > 700.0f);
  if (shouldOn  && !smartLightOn) setSmartLight(true,  "occupancy confirmed");
  if (shouldOff &&  smartLightOn) setSmartLight(false, "room vacant");
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 14: COMPARISON LOGGING
// ══════════════════════════════════════════════════════════════════════════

void logComparisonWindow() {
  uint32_t now   = millis();
  uint32_t winMs = now - windowStartMs;
  if (winMs == 0) winMs = 1;

  uint16_t smartOnPct = (uint16_t)((windowSmartOnMs * 100UL) / winMs);

  float wastedThisWindow = 0.0f;
  if (luxReady && confidence < CONFIDENCE_OFF && !pirActive) {
    wastedThisWindow   = luxSmart * (winMs / 1000.0f);
    wastedLuxSecTotal += wastedThisWindow;
  }

  float windowH  = winMs / 3600000.0f;
  float smartMWh = (smartOnPct / 100.0f) * STRIP_WATTS * 1000.0f * windowH;
  float dumbMWh  = STRIP_WATTS * 1000.0f * windowH;

  uint32_t smartTot = smartLightOnMs + (smartLightOn ? millis() - lightOnStartMs : 0);
  uint32_t dumbTot  = millis() - sessionStartMs;
  float savedPct    = dumbTot > 0 ? 100.0f * (1.0f - (float)smartTot / dumbTot) : 0.0f;

  Serial.printf("[COMPARE] Smart: %d%% on | Smart: %.1f mWh | Dumb: %.1f mWh | Saved: %.1f%%\n",
                smartOnPct, smartMWh, dumbMWh, savedPct);
  Serial.printf("          Wasted: %.0f lux·s | ML prior: %.2f | Occ: %lu | Vac: %lu\n",
                wastedThisWindow, nbModel.prior[1], nbModel.count[1], nbModel.count[0]);

  if (mqttOk) {
    StaticJsonDocument<448> doc;
    doc["window_ms"]    = winMs;
    doc["smart_on_pct"] = smartOnPct;
    doc["smart_mwh"]    = smartMWh;
    doc["dumb_mwh"]     = dumbMWh;
    doc["saved_pct"]    = savedPct;
    doc["wasted_lux_s"] = wastedThisWindow;
    doc["total_wasted"] = wastedLuxSecTotal;
    doc["lux_smart"]    = luxReady ? luxSmart : -1.0f;
    doc["lux_ready"]    = luxReady;
    doc["confidence"]   = confidence;
    doc["prior_occ"]    = nbModel.prior[1];
    doc["ml_trained"]   = nbModel.trained;
    doc["occ_count"]    = nbModel.count[1];
    doc["vac_count"]    = nbModel.count[0];
    String out; serializeJson(doc, out);
    mqttClient.publish(TOPIC_COMPARE, out.c_str());
  }

  windowStartMs   = now;
  windowSmartOnMs = smartLightOn ? 1 : 0;
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 15: TELEMETRY JSON
// ══════════════════════════════════════════════════════════════════════════

String buildStatusJSON() {
  uint32_t smartTot = smartLightOnMs + (smartLightOn ? millis() - lightOnStartMs : 0);
  uint32_t dumbTot  = millis() - sessionStartMs;
  float savedPct    = dumbTot > 0 ? 100.0f * (1.0f - (float)smartTot / dumbTot) : 0.0f;

  StaticJsonDocument<512> doc;
  doc["lux_smart"]    = luxReady ? luxSmart : -1.0f;
  doc["lux_ready"]    = luxReady;
  doc["distance_cm"]  = distCm;
  doc["us_variance"]  = usTracker.variance();
  doc["pir_active"]   = pirActive;
  doc["confidence"]   = confidence;
  doc["occ_prob"]     = occupancyProb;
  doc["smart_on"]     = smartLightOn;
  doc["smart_on_s"]   = smartTot / 1000;
  doc["dumb_on_s"]    = dumbTot / 1000;
  doc["saved_pct"]    = savedPct;
  doc["wasted_lux_s"] = wastedLuxSecTotal;
  doc["ml_trained"]   = nbModel.trained;
  doc["prior_occ"]    = nbModel.prior[1];
  doc["occ_count"]    = nbModel.count[1];
  doc["vac_count"]    = nbModel.count[0];
  doc["wifi"]         = wifiOk;
  doc["mqtt"]         = mqttOk;
  doc["ble"]          = bleConnected;
  doc["uptime_s"]     = millis() / 1000;
  String out; serializeJson(doc, out);
  return out;
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 16: COMMAND PROCESSOR
// ══════════════════════════════════════════════════════════════════════════

void processCmdStr(const String& raw) {
  String cmd = raw; cmd.trim(); cmd.toUpperCase();
  if      (cmd == "ON")       setSmartLight(true,  "remote cmd");
  else if (cmd == "OFF")      setSmartLight(false, "remote cmd");
  else if (cmd == "AUTO")     Serial.println(F("[CMD] Auto mode active"));
  else if (cmd == "RESET") {
    wastedLuxSecTotal = 0; smartLightOnMs = 0;
    sessionStartMs = millis();
    Serial.println(F("[CMD] Stats reset"));
  }
  else if (cmd == "RESET_ML") {  // FIX-3: force model back to clean priors
    nbModel.init();
    occupancyProb = 0.0f;
    confidence    = 0;
    Serial.println(F("[CMD] ML model reset to seed priors"));
  }
  else if (cmd == "STATUS")   Serial.println(buildStatusJSON());
  else { Serial.print(F("[CMD] Unknown: ")); Serial.println(cmd); }
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 17: MQTT
// ══════════════════════════════════════════════════════════════════════════

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char buf[256];
  len = min(len, (unsigned int)255);
  memcpy(buf, payload, len); buf[len] = '\0';
  StaticJsonDocument<256> doc;
  if (!deserializeJson(doc, buf) && doc.containsKey("cmd"))
    processCmdStr(String((const char*)doc["cmd"]));
}

void reconnectMQTT() {
  if (!wifiOk || mqttClient.connected()) return;
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);
  if (mqttClient.connect(MQTT_CLIENT)) {
    mqttOk = true;
    mqttClient.subscribe(TOPIC_CMD);
    Serial.println(F("[MQTT] Connected — broker.hivemq.com"));
    Serial.println(F("[MQTT] Subscribed to smartroom/001/cmd"));
    Serial.println(F("[MQTT] Publishing to smartroom/001/status every 2s"));
  } else {
    mqttOk = false;
    Serial.printf("[MQTT] Failed rc=%d — will retry\n", mqttClient.state());
  }
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 18: BLE CALLBACKS
// ══════════════════════════════════════════════════════════════════════════

class BLEServCB : public BLEServerCallbacks {
  void onConnect(BLEServer*)    override {
    bleConnected = true;
    Serial.println(F("[BLE] Phone connected"));
    BLEDevice::startAdvertising();
  }
  void onDisconnect(BLEServer*) override {
    bleConnected = false;
    Serial.println(F("[BLE] Phone disconnected — re-advertising"));
    BLEDevice::startAdvertising();
  }
};

class BLECmdCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String val = String(c->getValue().c_str());
    Serial.print(F("[BLE] Received: ")); Serial.println(val);
    // Accept plain text: ON, OFF, AUTO, RESET_ML
    // OR JSON: {"cmd":"ON"}
    if (val.startsWith("{")) {
      StaticJsonDocument<64> doc;
      if (!deserializeJson(doc, val) && doc.containsKey("cmd"))
        processCmdStr(String((const char*)doc["cmd"]));
    } else {
      processCmdStr(val);
    }
  }
};

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 19: SERIAL STATUS PRINT
// ══════════════════════════════════════════════════════════════════════════

void printStatus() {
  uint32_t smartTot = smartLightOnMs + (smartLightOn ? millis() - lightOnStartMs : 0);
  uint32_t dumbTot  = millis() - sessionStartMs;
  float savedPct    = dumbTot > 0 ? 100.0f * (1.0f - (float)smartTot / dumbTot) : 0.0f;
  const char* occState =
    confidence >= 80 ? "DEFINITELY OCCUPIED" :
    confidence >= 60 ? "PROBABLY OCCUPIED"   :
    confidence >= 40 ? "UNCERTAIN"           :
    confidence >= 20 ? "PROBABLY VACANT"     : "VACANT";

  Serial.println(F("\n╔════════════════════════════════════════════════════╗"));
  Serial.println(F("║   SMART ROOM v9.2                                  ║"));
  Serial.println(F("╠═══ SENSORS ════════════════════════════════════════╣"));
  if (luxReady)
    Serial.printf("║  Lux: %8.1f lux                                ║\n", luxSmart);
  else
    Serial.printf("║  Lux: WARMING UP (%d/%d reads done)              ║\n",
                  luxWarmupCount, LUX_WARMUP_READS);
  Serial.printf( "║  Distance: %5.1f cm  |  US var: %.2f cm²         ║\n",
                 distCm, usTracker.variance());
  Serial.printf( "║  PIR: %-6s                                        ║\n",
                 pirActive ? "ACTIVE" : "quiet");
  Serial.println(F("╠═══ ML OCCUPANCY ════════════════════════════════════╣"));
  if (!luxReady)
    Serial.println(F("║  ML paused — waiting for valid lux reading         ║"));
  else
    Serial.printf("║  Confidence: %3d%%  (%s)\n", confidence, occState);
  Serial.printf( "║  Trained: %-3s  Occ: %lu  Vac: %lu  Prior: %.2f    ║\n",
                 nbModel.trained ? "YES" : "NO",
                 nbModel.count[1], nbModel.count[0], nbModel.prior[1]);
  Serial.println(F("╠═══ LIGHT ════════════════════════════════════════════╣"));
  Serial.printf( "║  Smart: %-3s  |  Dumb: ON (always)                 ║\n",
                 smartLightOn ? "ON " : "OFF");
  Serial.println(F("╠═══ ENERGY ══════════════════════════════════════════╣"));
  Serial.printf( "║  Smart on: %lus  |  Dumb on: %lus                  ║\n",
                 smartTot / 1000, dumbTot / 1000);
  Serial.printf( "║  Saved: %.1f%%  |  Wasted lux·s: %.0f              ║\n",
                 savedPct, wastedLuxSecTotal);
  Serial.println(F("╠═══ IoT ═════════════════════════════════════════════╣"));
  Serial.printf( "║  WiFi: %-3s  |  MQTT: %-3s  |  BLE: %-3s           ║\n",
                 wifiOk ? "OK" : "NO", mqttOk ? "OK" : "NO",
                 bleConnected ? "OK" : "NO");
  if (wifiOk) {
    Serial.print(F("║  IP: "));
    Serial.print(WiFi.localIP());
    Serial.println(F("                              ║"));
  }
  Serial.println(F("╚════════════════════════════════════════════════════╝"));
  Serial.println(F("Cmds: ON  OFF  AUTO  RESET  RESET_ML  STATUS"));
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 20: SETUP
// ══════════════════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F("\n╔════════════════════════════════════════════════════╗"));
  Serial.println(F("║  SMART ROOM v9.2 — BOOTING                        ║"));
  Serial.println(F("╚════════════════════════════════════════════════════╝\n"));

  // GPIO
  pinMode(SMART_GATE, OUTPUT);
  digitalWrite(SMART_GATE, HIGH);   // light OFF at boot
  pinMode(PIR_SMART,  INPUT);
  pinMode(HC_TRIG,    OUTPUT); digitalWrite(HC_TRIG, LOW);
  pinMode(HC_ECHO,    INPUT);
  pinMode(STATUS_LED, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(PIR_SMART), onPIR, RISING);

  // ── FIX-1: BH1750 warmup BEFORE WiFi starts ─────────────────────────
  // Read and discard several BH1750 readings now so the register is fresh.
  // BH1750 in CONTINUOUS mode updates its register every ~120ms (high res).
  // After the WiFi connect loop (up to 10s), the register would be stale
  // without these pre-reads.
  Wire.begin(I2C_SDA, I2C_SCL);
  if (luxSensor.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH1750_ADDR, &Wire)) {
    Serial.println(F("[BH1750] Found — warming up sensor before WiFi init"));
    // Discard reads for 1.5s — ensures fresh measurement register
    for (int i = 0; i < 12; i++) {
      luxSensor.readLightLevel();  // discard
      delay(130);                  // BH1750 integration time
    }
    Serial.println(F("[BH1750] Pre-warm complete — sensor ready"));
  } else {
    Serial.println(F("[BH1750] NOT FOUND — check: ADDR→GND, VCC→3.3V, SDA→21, SCL→22"));
  }

  // ML init
  nbModel.init();
  Serial.println(F("[ML] Gaussian Naive Bayes initialised"));

  // ── WiFi — keep reading BH1750 inside the connect loop (FIX-1) ──────
  Serial.print(F("[WiFi] Connecting to: "));
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint32_t wStart = millis();
  uint32_t lastLuxDuringWifi = 0;
  while (WiFi.status() != WL_CONNECTED && millis() - wStart < 15000UL) {
    uint32_t now = millis();
    // Keep reading lux every 500ms even while waiting for WiFi
    // This prevents the stale-register problem
    if (now - lastLuxDuringWifi >= 500) {
      lastLuxDuringWifi = now;
      updateLux();   // FIX-1: read during WiFi wait
    }
    delay(200);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiOk = true;
    Serial.print(F("[WiFi] Connected! IP address: "));
    Serial.println(WiFi.localIP());
    Serial.println(F("[WiFi] Open browser on phone: http://"));
    Serial.print(F("       http://")); Serial.print(WiFi.localIP()); Serial.println(F("/status"));
  } else {
    Serial.println(F("[WiFi] FAILED — check SSID and password in Section 1"));
    Serial.println(F("[WiFi] Running offline — BLE still works"));
  }

  // MQTT
  reconnectMQTT();

  // HTTP REST
  if (wifiOk) {
    httpServer.on("/status", HTTP_GET, [](AsyncWebServerRequest* r) {
      r->send(200, "application/json", buildStatusJSON());
    });
    httpServer.on("/compare", HTTP_GET, [](AsyncWebServerRequest* r) {
      uint32_t st = smartLightOnMs + (smartLightOn ? millis()-lightOnStartMs : 0);
      uint32_t dt = millis() - sessionStartMs;
      float sp = dt > 0 ? 100.0f*(1.0f-(float)st/dt) : 0.0f;
      StaticJsonDocument<256> doc;
      doc["smart_on_s"]  = st/1000; doc["dumb_on_s"] = dt/1000;
      doc["saved_pct"]   = sp; doc["wasted_lux_s"] = wastedLuxSecTotal;
      doc["lux_ready"]   = luxReady; doc["ml_trained"] = nbModel.trained;
      doc["occ_count"]   = nbModel.count[1]; doc["vac_count"] = nbModel.count[0];
      String o; serializeJson(doc,o); r->send(200,"application/json",o);
    });
    httpServer.on("/cmd", HTTP_POST, [](AsyncWebServerRequest*){},
      nullptr,
      [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t, size_t) {
        char buf[200]; memcpy(buf,data,min(len,(size_t)199)); buf[min(len,(size_t)199)]='\0';
        StaticJsonDocument<128> doc;
        if (!deserializeJson(doc,buf) && doc.containsKey("cmd"))
          processCmdStr(String((const char*)doc["cmd"]));
        r->send(200,"application/json","{\"ok\":true}");
      });
    httpServer.begin();
    Serial.println(F("[HTTP] REST API started on port 80"));
    Serial.println(F("[HTTP] GET  /status  — full sensor + ML telemetry"));
    Serial.println(F("[HTTP] GET  /compare — energy comparison"));
    Serial.println(F("[HTTP] POST /cmd     — body: {\"cmd\":\"ON\"}"));
  }

  // BLE
  BLEDevice::init("SmartRoom_v92");
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new BLEServCB());
  BLEService* svc = bleServer->createService(BLE_SVC);
  bleStatus = svc->createCharacteristic(BLE_STAT,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  bleStatus->addDescriptor(new BLE2902());
  bleCmdChar = svc->createCharacteristic(BLE_CMD,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  bleCmdChar->setCallbacks(new BLECmdCB());
  svc->start();
  BLEDevice::getAdvertising()->addServiceUUID(BLE_SVC);
  BLEDevice::getAdvertising()->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println(F("[BLE] Advertising as 'SmartRoom_v92'"));
  Serial.println(F("[BLE] Use 'nRF Connect' app → scan → SmartRoom_v92"));

  // FIX-3: check if the model loaded from a previous bad run
  // (can't happen here on fresh boot but good to have for future EEPROM use)
  if (nbModel.isCorrupted()) {
    nbModel.init();
    Serial.println(F("[ML] WARNING: corrupt model detected — reset to seed priors"));
  }

  sessionStartMs = windowStartMs = millis();
  lastMotionMs   = millis();  // prevent instant vacant decay before first PIR

  Serial.println(F("\n[SYS] Ready."));
  Serial.println(F("[SYS] Commands (Serial / MQTT / BLE): ON OFF AUTO RESET RESET_ML STATUS\n"));
}

// ══════════════════════════════════════════════════════════════════════════
//  SECTION 21: MAIN LOOP
// ══════════════════════════════════════════════════════════════════════════

void loop() {
  uint32_t now = millis();

  // ── 1. Lux — FIX-1 ───────────────────────────────────────────────────
  if (now - lastLuxRead >= LUX_INTERVAL) {
    lastLuxRead = now;
    updateLux();
  }

  // ── 2. Ultrasonic ────────────────────────────────────────────────────
  if (now - lastUSRead >= US_INTERVAL) {
    lastUSRead = now;
    prevDistCm = distCm;
    distCm     = readUltrasonic();
    usTracker.push(distCm);
  }

  // ── 3. PIR ────────────────────────────────────────────────────────────
  if (pirISR) {
    pirISR    = false;
    pirActive = true;
    pirEnd    = pirTime + PIR_HOLD_MS;
    if (mqttOk)
      mqttClient.publish(TOPIC_ALERT, "{\"motion\":true,\"room\":\"smart\"}");
  }
  if (pirActive && now > pirEnd) pirActive = false;

  // ── 4. ML ─────────────────────────────────────────────────────────────
  float features[NB_FEATURES];
  buildFeatures(features);
  updateOccupancy(features);
  selfLabel(features);

  // ── 5. Light ─────────────────────────────────────────────────────────
  updateSmartLight();

  // ── 6. Window accounting ─────────────────────────────────────────────
  if (smartLightOn) windowSmartOnMs += LOOP_DELAY_MS;

  // ── 7. MQTT ──────────────────────────────────────────────────────────
  if (wifiOk) {
    if (!mqttClient.connected()) reconnectMQTT();
    mqttClient.loop();
  }
  if (now - lastMQTT >= MQTT_INTERVAL) {
    lastMQTT = now;
    if (mqttOk) mqttClient.publish(TOPIC_STATUS, buildStatusJSON().c_str());
  }

  // ── 8. BLE ────────────────────────────────────────────────────────────
  if (now - lastBLE >= BLE_INTERVAL && bleConnected && bleStatus) {
    lastBLE = now;
    String s = buildStatusJSON();
    bleStatus->setValue(s.c_str());
    bleStatus->notify();
  }

  // ── 9. Compare log ───────────────────────────────────────────────────
  if (now - lastCompare >= COMPARE_LOG_INTERVAL) {
    lastCompare = now;
    logComparisonWindow();
  }

  // ── 10. Serial ───────────────────────────────────────────────────────
  if (now - lastSerial >= SERIAL_INTERVAL) { lastSerial = now; printStatus(); }
  if (Serial.available()) processCmdStr(Serial.readStringUntil('\n'));

  // ── 11. Status LED ───────────────────────────────────────────────────
  uint32_t rate = wifiOk ? 250UL : (bleConnected ? 700UL : 1500UL);
  digitalWrite(STATUS_LED, (now / rate) % 2);

  delay(LOOP_DELAY_MS);
}
