#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <TM1637Display.h>
#include "HX711.h"

enum ObjectType {
  OBJECT_UNKNOWN,
  OBJECT_PLASTIC,
  OBJECT_ALUMINUM,
  OBJECT_PAPER
};

enum RewardMode {
  REWARD_WIFI,
  REWARD_CHARGING
};

struct SensorSample {
  bool photoBlocked;
  bool inductiveMetal;
  float weightGrams;
  uint32_t photoBlockMs;
};

struct RewardResult {
  ObjectType objectType;
  int points;
  int wifiMinutes;
  int chargingMinutes;
  bool accepted;
};

struct PhoneWallet {
  String phone;
  int availableMinutes;
  bool sessionActive;
  unsigned long sessionEndAtMs;
};

struct ChargingSlot {
  int relayPin;
  int occupiedSensePin;
  bool active;
  bool reserved;
  unsigned long endAtMs;
  unsigned long reservedUntilMs;
  unsigned long endAtEpochSec;
  unsigned long reservedUntilEpochSec;
  int sessionMinutes;
  String ownerPhone;
};

// -------------------- Pins --------------------
static const int PIN_PHOTOELECTRIC = 25;   // Digital input
static const int PIN_INDUCTIVE = 26;       // Digital input
static const int PIN_SERVO = 27;           // PWM output
static const bool PHOTO_SENSOR_ACTIVE_LOW = true;
static const bool PHOTO_USE_INTERNAL_PULLUP = false;
static const bool INDUCTIVE_SENSOR_ACTIVE_LOW = true;
static const bool INDUCTIVE_USE_INTERNAL_PULLUP = true;
static const bool INDUCTIVE_USE_DYNAMIC_IDLE_DETECT = true;

static const int PIN_RELAY_SLOT_1 = 14;
static const int PIN_RELAY_SLOT_2 = 12;
static const int PIN_RELAY_SLOT_3 = 13;

// Optional occupancy sensors (HIGH means occupied in this sample wiring).
static const int PIN_OCC_SLOT_1 = 34;
static const int PIN_OCC_SLOT_2 = 35;
static const int PIN_OCC_SLOT_3 = 39;

static const int HX711_DOUT = 32;
static const int HX711_SCK = 33;
static const int PIN_TM1637_CLK = 18;
static const int PIN_TM1637_DIO = 19;

// -------------------- Servo Angles --------------------
static const int SERVO_CENTER_ANGLE = 90;
static const int SERVO_ALUMINUM_ANGLE = 0;
static const int SERVO_PLASTIC_ANGLE = 180;
static const unsigned long SERVO_RETURN_DELAY_MS = 3000;

// -------------------- Rules --------------------
// Reward points per accepted object
static const int POINTS_PLASTIC = 5;
static const int POINTS_ALUMINUM = 10;

// Time conversion for each reward mode
static const int WIFI_MIN_PER_POINT = 1;
static const int CHARGING_MIN_PER_POINT = 1;

// Classification thresholds (tune from real calibration data)
static const float MIN_WEIGHT_ACCEPT = 2.0f;
static const float MAX_WEIGHT_ACCEPT = 120.0f;
static const float PAPER_MAX_WEIGHT = 8.0f;
static const uint32_t PAPER_MAX_BLOCK_MS = 200;

static const unsigned long ITEM_DEBOUNCE_MS    = 1200;
static const unsigned long ITEM_BEAM_TIMEOUT_MS = 5000UL;  // safety: reset if blocked > 5s
static const unsigned long ACTIVE_BIND_TTL_MS = 3UL * 60UL * 1000UL;
static const unsigned long CHARGING_RESERVE_MS = 5UL * 60UL * 1000UL;

static const int MAX_USERS = 24;
static const byte DNS_PORT = 53;
static const char *AP_SSID = "RVM-FreeWiFi";
static const char *AP_PASSWORD = nullptr;  // Open WiFi (no password)
static const int PORTAL_AUTO_REFRESH_SEC = 2;

HX711 scale;
Servo gateServo;
WebServer server(80);
DNSServer dnsServer;

ChargingSlot chargingSlots[3] = {
  {PIN_RELAY_SLOT_1, PIN_OCC_SLOT_1, false, false, 0, 0, 0, 0, 0, ""},
  {PIN_RELAY_SLOT_2, PIN_OCC_SLOT_2, false, false, 0, 0, 0, 0, 0, ""},
  {PIN_RELAY_SLOT_3, PIN_OCC_SLOT_3, false, false, 0, 0, 0, 0, 0, ""},
};

TM1637Display tmDisplay(PIN_TM1637_CLK, PIN_TM1637_DIO);

PhoneWallet wallets[MAX_USERS];
int walletCount = 0;

RewardMode selectedMode = REWARD_WIFI;
unsigned long lastItemHandledAtMs = 0;

String activeCollectorPhone    = "";
unsigned long activeCollectorSetAtMs = 0;

int currentServoAngle = SERVO_CENTER_ANGLE;

// -------------------- Sensor State Machine --------------------
enum SensorState {
  SENSOR_IDLE,
  SENSOR_BEAM_BLOCKED,   // beam just blocked: item entering
  SENSOR_BEAM_RELEASED,  // beam unblocked: item passed, ready to classify
  SENSOR_DEBOUNCE        // post-classification cooldown
};

static SensorState sensorState      = SENSOR_IDLE;
static unsigned long beamBlockStartMs = 0;
static unsigned long beamBlockEndMs   = 0;
static float   capturedWeight         = 0.0f;
static bool    capturedMetal          = false;
static int     lastPhotoRawLevel      = HIGH;
static int     lastInductiveRawLevel  = HIGH;
static int     inductiveIdleRawLevel  = HIGH;

unsigned long plasticCount = 0;
unsigned long aluminumCount = 0;
unsigned long rejectCount = 0;
unsigned long lastTmRefreshMs = 0;

unsigned long nowEpochSec() {
  // HW-069 module in this project is TM1637 display (not RTC), so
  // charging timing source stays on millis() converted to seconds.
  return millis() / 1000UL;
}

unsigned long getChargingCounterSec() {
  unsigned long nowSec = nowEpochSec();

  // Prefer showing an active charging session timer.
  for (int i = 0; i < 3; i++) {
    if (chargingSlots[i].active && chargingSlots[i].endAtEpochSec > nowSec) {
      return chargingSlots[i].endAtEpochSec - nowSec;
    }
  }

  return 0;
}

void updateTm1637Counter() {
  if (millis() - lastTmRefreshMs < 250) {
    return;
  }
  lastTmRefreshMs = millis();

  unsigned long sec = getChargingCounterSec();
  unsigned int mm = (unsigned int)(sec / 60UL);
  unsigned int ss = (unsigned int)(sec % 60UL);

  if (mm > 99) {
    mm = 99;
    ss = 59;
  }

  int mmss = (int)(mm * 100U + ss);
  tmDisplay.showNumberDecEx(mmss, 0x40, true);
}

void tallyItemResult(const RewardResult &r) {
  if (r.objectType == OBJECT_PLASTIC) {
    plasticCount++;
  } else if (r.objectType == OBJECT_ALUMINUM) {
    aluminumCount++;
  } else {
    rejectCount++;
  }
}

void setServoAngle(int angle) {
  gateServo.write(angle);
  currentServoAngle = angle;
  Serial.print("[SERVO] angle=");
  Serial.println(currentServoAngle);
}

String rewardModeToText(RewardMode mode) {
  return (mode == REWARD_WIFI) ? "wifi" : "charging";
}

String sensorStateToText(SensorState state) {
  if (state == SENSOR_IDLE) {
    return "IDLE";
  }
  if (state == SENSOR_BEAM_BLOCKED) {
    return "BEAM_BLOCKED";
  }
  if (state == SENSOR_BEAM_RELEASED) {
    return "BEAM_RELEASED";
  }
  if (state == SENSOR_DEBOUNCE) {
    return "DEBOUNCE";
  }
  return "UNKNOWN";
}

bool isDigitsOnly(const String &s) {
  if (s.length() == 0) {
    return false;
  }
  for (size_t i = 0; i < s.length(); i++) {
    if (!isDigit(s.charAt(i))) {
      return false;
    }
  }
  return true;
}

bool isValidPhone(const String &phone) {
  return isDigitsOnly(phone) && phone.length() >= 10 && phone.length() <= 13;
}

String maskPhone(const String &phone) {
  if (phone.length() < 6) {
    return "***";
  }
  return phone.substring(0, 3) + "****" + phone.substring(phone.length() - 2);
}

void clearActiveCollector() {
  activeCollectorPhone = "";
  activeCollectorSetAtMs = 0;
}

bool hasActiveCollector() {
  if (activeCollectorPhone.length() == 0) {
    return false;
  }
  if ((millis() - activeCollectorSetAtMs) > ACTIVE_BIND_TTL_MS) {
    clearActiveCollector();
    return false;
  }
  return true;
}

int findWalletIndexByPhone(const String &phone) {
  for (int i = 0; i < walletCount; i++) {
    if (wallets[i].phone == phone) {
      return i;
    }
  }
  return -1;
}

int getOrCreateWalletIndex(const String &phone) {
  int idx = findWalletIndexByPhone(phone);
  if (idx >= 0) {
    return idx;
  }
  if (walletCount >= MAX_USERS) {
    return -1;
  }
  wallets[walletCount].phone = phone;
  wallets[walletCount].availableMinutes = 0;
  wallets[walletCount].sessionActive = false;
  wallets[walletCount].sessionEndAtMs = 0;
  walletCount++;
  return walletCount - 1;
}

void setInternetForPhone(const String &phone, bool enabled) {
  // Integration hook: connect this to router/firewall/captive portal backend.
  // Example action: allow/deny internet ACL for this phone identity.
  Serial.print("[WIFI] Internet ");
  Serial.print(enabled ? "ENABLED" : "DISABLED");
  Serial.print(" for ");
  Serial.println(maskPhone(phone));
}

void creditPhoneWifiMinutes(const String &phone, int minutes) {
  int idx = getOrCreateWalletIndex(phone);
  if (idx < 0) {
    Serial.println("[WIFI] Wallet storage full, cannot credit phone.");
    return;
  }
  wallets[idx].availableMinutes += minutes;
  Serial.print("[WIFI] Credited ");
  Serial.print(minutes);
  Serial.print(" minutes to ");
  Serial.print(maskPhone(phone));
  Serial.print(". Balance=");
  Serial.println(wallets[idx].availableMinutes);
}

bool startWifiSessionForPhone(const String &phone, String &messageOut) {
  int idx = findWalletIndexByPhone(phone);
  if (idx < 0) {
    messageOut = "No credits for this phone number";
    return false;
  }

  if (wallets[idx].sessionActive && wallets[idx].sessionEndAtMs > millis()) {
    messageOut = "Session already active for this phone";
    return false;
  }

  if (wallets[idx].availableMinutes <= 0) {
    messageOut = "No available incentive minutes";
    return false;
  }

  // Use the exact earned incentive minutes with no hard cap.
  int grantMinutes = wallets[idx].availableMinutes;

  wallets[idx].availableMinutes -= grantMinutes;
  wallets[idx].sessionActive = true;
  wallets[idx].sessionEndAtMs = millis() + ((unsigned long)grantMinutes * 60UL * 1000UL);

  setInternetForPhone(phone, true);
  messageOut = "WiFi started for " + String(grantMinutes) + " minutes";
  return true;
}

void stopWifiSession(int idx) {
  if (idx < 0 || idx >= walletCount) {
    return;
  }
  wallets[idx].sessionActive = false;
  wallets[idx].sessionEndAtMs = 0;
  setInternetForPhone(wallets[idx].phone, false);
}

void updateWifiSessions() {
  unsigned long now = millis();
  for (int i = 0; i < walletCount; i++) {
    if (wallets[i].sessionActive && now >= wallets[i].sessionEndAtMs) {
      Serial.print("[WIFI] Session expired for ");
      Serial.println(maskPhone(wallets[i].phone));
      stopWifiSession(i);
    }
  }
}

bool isSlotPhysicallyOccupied(int i) {
  // Change logic if your sensor outputs LOW when occupied.
  return digitalRead(chargingSlots[i].occupiedSensePin) == HIGH;
}

String slotStatusText(int i) {
  if (chargingSlots[i].active) {
    return "IN_USE";
  }
  if (isSlotPhysicallyOccupied(i)) {
    return "OCCUPIED_NO_SESSION";
  }
  return "AVAILABLE";
}

int findAvailableChargingSlot() {
  for (int i = 0; i < 3; i++) {
    if (!chargingSlots[i].active && !isSlotPhysicallyOccupied(i)) {
      return i;
    }
  }
  return -1;
}

void clearSlotOwnership(int i) {
  chargingSlots[i].ownerPhone = "";
  chargingSlots[i].sessionMinutes = 0;
  chargingSlots[i].endAtEpochSec = 0;
  chargingSlots[i].reservedUntilMs = 0;
  chargingSlots[i].reservedUntilEpochSec = 0;
}

void updateChargingSlots() {
  unsigned long nowSec = nowEpochSec();
  for (int i = 0; i < 3; i++) {
    if (chargingSlots[i].active && nowSec >= chargingSlots[i].endAtEpochSec) {
      chargingSlots[i].active = false;
      chargingSlots[i].reserved = false;
      chargingSlots[i].endAtMs = 0;
      chargingSlots[i].endAtEpochSec = 0;
      clearSlotOwnership(i);
      digitalWrite(chargingSlots[i].relayPin, LOW);
      Serial.print("[CHARGING] Slot ");
      Serial.print(i + 1);
      Serial.println(" session ended");
    }
  }
}

// Sample metal and weight at this instant (called repeatedly while beam is blocked)
// Inductive sensor is NPN type: signal goes LOW when metal is detected.
void sampleSensorsWhileBlocked() {
  if (isInductiveMetalDetected()) {
    capturedMetal = true;
  }
  // Weight: track the peak reading during transit
  if (scale.is_ready()) {
    float w = abs(scale.get_units(3));  // abs() handles uncalibrated/drifted scale
    if (w > capturedWeight) {
      capturedWeight = w;
    }
  }
}

bool isPhotoBeamBlocked() {
  int raw = digitalRead(PIN_PHOTOELECTRIC);
  return PHOTO_SENSOR_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
}

bool isInductiveMetalDetected() {
  int raw = digitalRead(PIN_INDUCTIVE);
  if (INDUCTIVE_USE_DYNAMIC_IDLE_DETECT) {
    // Treat any deviation from idle baseline as a detection event.
    return raw != inductiveIdleRawLevel;
  }
  return INDUCTIVE_SENSOR_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
}

void logPhotoSensorEdge() {
  int raw = digitalRead(PIN_PHOTOELECTRIC);
  if (raw != lastPhotoRawLevel) {
    lastPhotoRawLevel = raw;
    Serial.print("[SENSOR] Photo raw changed=");
    Serial.print(raw == HIGH ? "HIGH" : "LOW");
    Serial.print(" blocked=");
    Serial.println(isPhotoBeamBlocked() ? "YES" : "NO");
  }
}

void logInductiveSensorEdge() {
  int raw = digitalRead(PIN_INDUCTIVE);
  if (raw != lastInductiveRawLevel) {
    lastInductiveRawLevel = raw;
    Serial.print("[SENSOR] Inductive raw changed=");
    Serial.print(raw == HIGH ? "HIGH" : "LOW");
    Serial.print(" idle=");
    Serial.print(inductiveIdleRawLevel == HIGH ? "HIGH" : "LOW");
    Serial.print(" metal=");
    Serial.println(isInductiveMetalDetected() ? "YES" : "NO");
  }
}

// Build a SensorSample from captured state machine data
SensorSample buildSampleFromCapture(uint32_t blockMs) {
  SensorSample s;
  s.photoBlocked  = false;          // item has already passed
  s.inductiveMetal = capturedMetal;
  s.weightGrams   = capturedWeight;
  s.photoBlockMs  = blockMs;
  return s;
}

ObjectType classifyObject(const SensorSample &s) {
  if (s.weightGrams < MIN_WEIGHT_ACCEPT || s.weightGrams > MAX_WEIGHT_ACCEPT) {
    return OBJECT_UNKNOWN;
  }

  // Strong metal signal plus valid weight -> aluminum can.
  if (s.inductiveMetal && s.weightGrams >= 8.0f && s.weightGrams <= 30.0f) {
    return OBJECT_ALUMINUM;
  }

  // Light object with very short optical interruption and no metal -> paper (reject).
  if (!s.inductiveMetal && s.weightGrams <= PAPER_MAX_WEIGHT && s.photoBlockMs <= PAPER_MAX_BLOCK_MS) {
    return OBJECT_PAPER;
  }

  // No metal and acceptable weight profile -> plastic bottle.
  if (!s.inductiveMetal && s.weightGrams > PAPER_MAX_WEIGHT) {
    return OBJECT_PLASTIC;
  }

  return OBJECT_UNKNOWN;
}

RewardResult computeReward(ObjectType type) {
  RewardResult r;
  r.objectType = type;
  r.points = 0;
  r.wifiMinutes = 0;
  r.chargingMinutes = 0;
  r.accepted = false;

  if (type == OBJECT_PLASTIC) {
    r.points = POINTS_PLASTIC;
    r.accepted = true;
  } else if (type == OBJECT_ALUMINUM) {
    r.points = POINTS_ALUMINUM;
    r.accepted = true;
  } else {
    r.points = 0;
    r.accepted = false;
  }

  r.wifiMinutes = r.points * WIFI_MIN_PER_POINT;
  r.chargingMinutes = r.points * CHARGING_MIN_PER_POINT;
  return r;
}

void applySorting(ObjectType type) {
  if (type == OBJECT_ALUMINUM) {
    setServoAngle(SERVO_ALUMINUM_ANGLE);
    delay(SERVO_RETURN_DELAY_MS);
    setServoAngle(SERVO_CENTER_ANGLE);
    return;
  }

  if (type == OBJECT_PLASTIC) {
    setServoAngle(SERVO_PLASTIC_ANGLE);
    delay(SERVO_RETURN_DELAY_MS);
    setServoAngle(SERVO_CENTER_ANGLE);
    return;
  }

  // Route rejected/unknown items to the same path as plastic.
  setServoAngle(SERVO_PLASTIC_ANGLE);
  delay(SERVO_RETURN_DELAY_MS);
  setServoAngle(SERVO_CENTER_ANGLE);
}

void grantWifiAccess(int minutes, const String &phone) {
  creditPhoneWifiMinutes(phone, minutes);
  Serial.print("[REWARD] WiFi minutes credited=");
  Serial.println(minutes);
}

void grantChargingAccess(int minutes, const String &phone) {
  int slotIndex = findAvailableChargingSlot();
  if (slotIndex < 0) {
    Serial.println("[REWARD] No available charging slot. Try again later.");
    return;
  }

  unsigned long nowSec = nowEpochSec();

  chargingSlots[slotIndex].reserved = false;
  chargingSlots[slotIndex].active = true;
  chargingSlots[slotIndex].sessionMinutes = minutes;
  chargingSlots[slotIndex].reservedUntilMs = 0;
  chargingSlots[slotIndex].reservedUntilEpochSec = 0;
  chargingSlots[slotIndex].endAtEpochSec = nowSec + ((unsigned long)minutes * 60UL);
  chargingSlots[slotIndex].endAtMs = millis() + ((unsigned long)minutes * 60UL * 1000UL);
  chargingSlots[slotIndex].ownerPhone = phone;
  digitalWrite(chargingSlots[slotIndex].relayPin, HIGH);

  Serial.print("[CHARGING] Slot ");
  Serial.print(slotIndex + 1);
  Serial.print(" started for ");
  Serial.print(maskPhone(phone));
  Serial.print(" minutes=");
  Serial.println(minutes);
}

void applyRewardMode(const RewardResult &r, RewardMode mode, const String &phone) {
  if (!r.accepted || r.points <= 0) {
    return;
  }

  if (mode == REWARD_WIFI) {
    grantWifiAccess(r.wifiMinutes, phone);
  } else {
    grantChargingAccess(r.chargingMinutes, phone);
  }
}

// -------------------- Sensor State Machine Handler --------------------
void handleSensorStateMachine() {
  logPhotoSensorEdge();
  logInductiveSensorEdge();
  unsigned long now = millis();
  bool beamBlocked = isPhotoBeamBlocked();

  switch (sensorState) {

    case SENSOR_IDLE:
      if (beamBlocked && (now - lastItemHandledAtMs) > ITEM_DEBOUNCE_MS) {
        // Item entering — reset capture state and start timing
        beamBlockStartMs = now;
        capturedWeight   = 0.0f;
        capturedMetal    = false;
        sensorState      = SENSOR_BEAM_BLOCKED;
        Serial.println("[SENSOR] Beam blocked — item entering");
      }
      break;

    case SENSOR_BEAM_BLOCKED:
      // Continuously sample while item is in the sensing zone
      sampleSensorsWhileBlocked();

      if (!beamBlocked) {
        // Item has fully passed through
        beamBlockEndMs = now;
        sensorState    = SENSOR_BEAM_RELEASED;
        Serial.print("[SENSOR] Beam released — block duration ms=");
        Serial.println(beamBlockEndMs - beamBlockStartMs);
      } else if ((now - beamBlockStartMs) > ITEM_BEAM_TIMEOUT_MS) {
        // Stuck object or hand covering sensor — abort
        Serial.println("[SENSOR] Beam blocked too long — resetting");
        sensorState = SENSOR_IDLE;
      }
      break;

    case SENSOR_BEAM_RELEASED:
      {
        uint32_t blockMs = (uint32_t)(beamBlockEndMs - beamBlockStartMs);
        SensorSample sample = buildSampleFromCapture(blockMs);
        ObjectType   type   = classifyObject(sample);
        RewardResult reward = computeReward(type);
        tallyItemResult(reward);

        applySorting(type);

        if (reward.accepted) {
          if (hasActiveCollector()) {
            // Sensor input only credits incentives. Users claim WiFi/Charging later.
            creditPhoneWifiMinutes(activeCollectorPhone, reward.wifiMinutes);
          } else {
            Serial.println("[REWARD] No phone bound — reward skipped");
          }
        }

        printDecision(sample, reward);
        lastItemHandledAtMs = now;
        sensorState = SENSOR_DEBOUNCE;
      }
      break;

    case SENSOR_DEBOUNCE:
      if ((now - lastItemHandledAtMs) > ITEM_DEBOUNCE_MS) {
        sensorState = SENSOR_IDLE;
      }
      break;
  }
}

void printDecision(const SensorSample &s, const RewardResult &r) {
  Serial.println("----- ITEM RESULT -----");
  Serial.print("weight_g=");
  Serial.println(s.weightGrams, 2);
  Serial.print("inductive_metal=");
  Serial.println(s.inductiveMetal ? "YES" : "NO");
  Serial.print("photo_block_ms=");
  Serial.println(s.photoBlockMs);

  Serial.print("accepted=");
  Serial.println(r.accepted ? "YES" : "NO");
  Serial.print("points=");
  Serial.println(r.points);
  Serial.print("wifi_minutes=");
  Serial.println(r.wifiMinutes);
  Serial.print("charging_minutes=");
  Serial.println(r.chargingMinutes);
}

String buildPortalPage() {
  String html;
  html.reserve(22000);
  html += "<!doctype html><html><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<title>RVM Incentives</title>";
  html += "<style>";
  html += ":root{--bg1:#5b7be0;--bg2:#7653bd;--card:#ffffff;--ink:#1c2431;--muted:#7b8597;--line:#ebedf2;--brand1:#f6a00b;--brand2:#eb4d35;--accent:#5f7cf5;--ok:#0d8a45;--busy:#b35d00;}";
  html += "*{box-sizing:border-box;}";
  html += "body{margin:0;font-family:'Segoe UI',Tahoma,Verdana,sans-serif;background:linear-gradient(115deg,var(--bg1),var(--bg2));min-height:100vh;padding:24px 14px;color:var(--ink);}";
  html += ".app{max-width:620px;margin:0 auto;}";
  html += ".card{background:var(--card);border-radius:16px;padding:16px 16px;box-shadow:0 10px 25px rgba(9,20,54,.16);margin-bottom:14px;}";
  html += ".welcomeWrap{display:flex;align-items:center;justify-content:center;min-height:78vh;}";
  html += ".welcomeCard{max-width:520px;width:100%;padding:34px 28px;border-radius:18px;background:#fff;box-shadow:0 18px 35px rgba(16,27,68,.22);}";
  html += ".welcomeCard h1{font-size:52px;line-height:1;margin:0 0 10px;text-align:center;font-weight:800;}";
  html += ".welcomeCard p{text-align:center;color:var(--muted);font-size:24px;margin:0 0 28px;}";
  html += ".welcomeCard label{display:block;font-size:22px;font-weight:700;margin-bottom:8px;}";
  html += ".welcomeCard input{width:100%;font-size:28px;padding:18px 16px;border-radius:14px;border:3px solid #8fa5ef;}";
  html += ".continueBtn{width:100%;margin-top:20px;border-radius:14px;padding:16px;border:0;color:#fff;font-weight:800;font-size:30px;background:linear-gradient(90deg,#5f7dea,#7a46b0);}";
  html += ".note{margin-top:22px;text-align:center;color:#9aa2b3;font-size:18px;}";
  html += ".top{display:flex;justify-content:space-between;align-items:center;gap:12px;}";
  html += ".title{font-size:34px;line-height:1;font-weight:800;margin:0 0 6px;}";
  html += ".h{font-size:30px;line-height:1.1;font-weight:800;margin:0 0 4px;}";
  html += ".muted{color:var(--muted);font-size:14px;}";
  html += ".chip{display:inline-flex;align-items:center;gap:6px;font-size:12px;color:#5d6679;background:#f3f4f8;border-radius:10px;padding:5px 9px;}";
  html += ".hero{padding:18px;background:linear-gradient(135deg,#5d86fb,#6a4fb7);color:#fff;border-radius:16px;display:flex;gap:16px;align-items:flex-end;}";
  html += ".hero .num{font-size:60px;line-height:.9;font-weight:800;}";
  html += ".hero .label{font-size:22px;font-weight:700;}";
  html += ".hero small{display:block;color:#e4eaff;font-size:14px;margin-top:5px;}";
  html += ".sectionTitle{font-size:30px;font-weight:800;margin:0 0 7px;}";
  html += "form{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-top:8px;}";
  html += "input{flex:1;min-width:150px;padding:10px 12px;border:1px solid #d4d8e2;border-radius:10px;font-size:14px;}";
  html += "button{border:0;border-radius:10px;padding:10px 13px;font-weight:700;background:#1f3564;color:#fff;cursor:pointer;}";
  html += ".btn{display:inline-flex;align-items:center;justify-content:center;border-radius:10px;padding:10px 13px;font-weight:700;text-decoration:none;color:#fff;background:#1f3564;}";
  html += ".insertBtn{display:block;text-align:center;margin-top:10px;border-radius:12px;padding:12px;background:linear-gradient(90deg,var(--brand1),var(--brand2));color:#fff;font-weight:800;text-decoration:none;font-size:22px;}";
  html += ".tabs{display:flex;gap:10px;background:#f2f4fa;border-radius:14px;padding:10px;}";
  html += ".tab{flex:1;text-align:center;padding:10px 8px;border-radius:10px;font-weight:700;text-decoration:none;color:#556074;}";
  html += ".tab.active{background:#fff;color:#2f4368;box-shadow:0 2px 12px rgba(0,0,0,.08);}";
  html += ".rewardGrid{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:10px;}";
  html += ".rewardCard{border:1px solid #d9deec;border-radius:14px;padding:14px;background:#eef2fb;}";
  html += ".rewardCard.alt{background:#f7eef3;}";
  html += ".rewardIcon{font-size:28px;text-align:center;}";
  html += ".rewardCard h3{margin:6px 0 4px;font-size:20px;text-align:center;}";
  html += ".rewardCard p{margin:0 0 10px;text-align:center;color:#6c7285;font-size:13px;}";
  html += ".statusCard{background:#f5f6fa;border-radius:14px;padding:12px;margin-top:12px;}";
  html += ".statusRow{display:flex;justify-content:space-between;padding:8px 0;border-bottom:1px solid #e2e6ef;}";
  html += ".statusRow:last-child{border-bottom:0;}";
  html += "table{width:100%;border-collapse:collapse;margin-top:8px;}";
  html += "th,td{padding:9px 6px;border-bottom:1px solid var(--line);text-align:left;font-size:13px;}";
  html += "th{color:#6b7487;font-weight:700;}";
  html += ".ok{color:var(--ok);font-weight:700;} .busy{color:var(--busy);font-weight:700;}";
  html += "@media (max-width:520px){.hero{flex-direction:column;align-items:flex-start;}.hero .num{font-size:48px;}.title{font-size:28px;}.h{font-size:25px;}.rewardGrid{grid-template-columns:1fr;}.welcomeCard h1{font-size:40px;}.welcomeCard p{font-size:20px;}.welcomeCard label{font-size:18px;}.welcomeCard input{font-size:22px;}.continueBtn{font-size:24px;}}";
  html += "</style></head><body>";

  if (!hasActiveCollector()) {
    html += "<div class='welcomeWrap'><div class='welcomeCard'>";
    html += "<h1>Welcome!</h1>";
    html += "<p>Enter your mobile number to continue</p>";
    html += "<form action='/bind' method='get'>";
    html += "<label>Mobile Number</label>";
    html += "<input name='phone' placeholder='Enter 10-15 digits' minlength='10' maxlength='13' required>";
    html += "<button class='continueBtn' type='submit'>Continue</button></form>";
    html += "<div class='note'>Your number will be used to track your incentives</div>";
    html += "</div></div></body></html>";
    return html;
  }

  html += "<div class='app'>";

  html += "<div class='card'><div class='top'><div><p class='title'>My Incentives</p>";
  html += "<span class='chip'>📱 " + maskPhone(activeCollectorPhone) + "</span>";
  html += "</div><a class='btn' href='/clear_bind'>Exit</a></div></div>";

  int sessionInsertCount = 0;
  int currentPoints = 0;
  int collectorIdx = -1;
  collectorIdx = findWalletIndexByPhone(activeCollectorPhone);
  if (collectorIdx >= 0) {
    currentPoints = wallets[collectorIdx].availableMinutes;
    sessionInsertCount = currentPoints / 5;
  }

  String wifiStatusText = "OFFLINE";
  String wifiRemain = "0m 0s";
  if (collectorIdx >= 0 && wallets[collectorIdx].sessionActive && wallets[collectorIdx].sessionEndAtMs > millis()) {
    unsigned long remSec = (wallets[collectorIdx].sessionEndAtMs - millis()) / 1000UL;
    wifiStatusText = "ONLINE";
    wifiRemain = String(remSec / 60UL) + "m " + String(remSec % 60UL) + "s";
  }

  html += "<div class='hero card'><div><div class='num'>" + String(currentPoints) + "</div><small>Points</small></div>";
  html += "<div><div class='label'>Insert bottles/cans to earn more points</div>";
  html += "<small>Inserted in session: " + String(sessionInsertCount) + "</small>";
  html += "<small>Use incentives for WiFi or Charging</small></div></div>";

  html += "<div class='card'><p class='h'>Insert Bottle / Can</p>";
  html += "<p class='muted'>Place item in the machine. The sensor will detect and classify it automatically.</p>";

  // Show current sensor state
  const char* stateLabel = "Idle";
  if (sensorState == SENSOR_BEAM_BLOCKED)   stateLabel = "Item detected \u2014 reading...";
  if (sensorState == SENSOR_BEAM_RELEASED)  stateLabel = "Classifying...";
  if (sensorState == SENSOR_DEBOUNCE)       stateLabel = "Processing...";
  html += "<p style='margin:8px 0 4px;font-size:13px;color:#555;'>Sensor status: <strong>" + String(stateLabel) + "</strong></p>";

  html += "<p class='muted' style='margin-top:12px;'>Incentives are earned from real sensor triggers only.</p></div>";

  html += "<div class='card'><div class='tabs'>";
  html += "<a class='tab active' href='/'>Overview</a>";
  html += "<a class='tab" + String(selectedMode == REWARD_WIFI ? " active" : "") + "' href='/select?mode=wifi'>WiFi</a>";
  html += "<a class='tab" + String(selectedMode == REWARD_CHARGING ? " active" : "") + "' href='/select?mode=charging'>Charging</a>";
  html += "</div>";

  html += "<p class='sectionTitle' style='margin-top:16px;'>Available Rewards</p>";
  html += "<p class='muted'>Timer is based on incentives. At 0 time, session disconnects automatically.</p>";

  html += "<div class='rewardGrid'>";
  html += "<div class='rewardCard'><div class='rewardIcon'>🌐</div><h3>WiFi Access</h3>";
  html += "<p>Use earned incentive minutes</p>";
  html += "<form action='/start_wifi' method='get'>";
  html += "<input type='hidden' name='phone' value='" + activeCollectorPhone + "'>";
  html += "<button type='submit'>Claim WiFi</button></form></div>";
  html += "<div class='rewardCard alt'><div class='rewardIcon'>🔌</div><h3>Phone Charging</h3>";
  html += "<p>Use earned incentive minutes</p>";
  html += "<form action='/start_charge_mine' method='get'>";
  html += "<input type='hidden' name='phone' value='" + activeCollectorPhone + "'>";
  html += "<button type='submit'>Claim Charging</button></form></div>";
  html += "</div>";

  html += "<div class='statusCard'><div class='h' style='font-size:22px;'>Status</div>";
  html += "<div class='statusRow'><span>Total Incentive Minutes</span><strong>" + String(currentPoints) + "</strong></div>";
  html += "<div class='statusRow'><span>Items Inserted (estimated)</span><strong>" + String(sessionInsertCount) + "</strong></div>";
  html += "<div class='statusRow'><span>Plastic Bottles</span><strong>" + String(plasticCount) + "</strong></div>";
  html += "<div class='statusRow'><span>Aluminum Cans</span><strong>" + String(aluminumCount) + "</strong></div>";
  html += "<div class='statusRow'><span>Rejected Items</span><strong>" + String(rejectCount) + "</strong></div>";
  html += "<div class='statusRow'><span>WiFi Session</span><strong>" + wifiStatusText + " (" + wifiRemain + ")</strong></div></div>";

  html += "<table><tr><th>Phone</th><th>Credit Minutes</th><th>Status</th><th>Remaining</th></tr>";
  unsigned long now = millis();
  unsigned long nowSec = nowEpochSec();
  for (int i = 0; i < walletCount; i++) {
    html += "<tr><td>" + maskPhone(wallets[i].phone) + "</td>";
    html += "<td>" + String(wallets[i].availableMinutes) + "</td>";
    if (wallets[i].sessionActive && wallets[i].sessionEndAtMs > now) {
      unsigned long remSec = (wallets[i].sessionEndAtMs - now) / 1000UL;
      html += "<td class='busy'>ONLINE</td><td>" + String(remSec / 60UL) + "m " + String(remSec % 60UL) + "s</td></tr>";
    } else {
      html += "<td class='ok'>OFFLINE</td><td>0m 0s</td></tr>";
    }
  }
  html += "</table></div>";

  html += "<div class='card'><p class='h' style='font-size:24px;'>Charging Stations</p>";
  html += "<p class='muted'>Claim charging the same way as WiFi. Session ends automatically when minutes are consumed.</p>";
  html += "<table><tr><th>Station</th><th>Status</th><th>Owner</th><th>Remaining</th><th>Action</th></tr>";
  for (int i = 0; i < 3; i++) {
    String status = slotStatusText(i);
    bool isBusy = (status != "AVAILABLE");

    html += "<tr><td>Station " + String(i + 1) + "</td>";
    html += "<td class='" + String(isBusy ? "busy" : "ok") + "'>" + status + "</td>";
    if (chargingSlots[i].ownerPhone.length() > 0) {
      html += "<td>" + maskPhone(chargingSlots[i].ownerPhone) + "</td>";
    } else {
      html += "<td>-</td>";
    }

    if (chargingSlots[i].active && chargingSlots[i].endAtEpochSec > nowSec) {
      unsigned long remSec = chargingSlots[i].endAtEpochSec - nowSec;
      html += "<td>" + String(remSec / 60UL) + "m " + String(remSec % 60UL) + "s</td><td>-</td></tr>";
    } else if (status == "AVAILABLE") {
      html += "<td>0m 0s</td>";
      html += "<td><form action='/start_charge' method='get'>";
      html += "<input type='hidden' name='slot' value='" + String(i + 1) + "'>";
      html += "<input type='hidden' name='phone' value='" + activeCollectorPhone + "'>";
      html += "<button type='submit'>Start</button></form></td></tr>";
    } else {
      html += "<td>0m 0s</td><td>-</td></tr>";
    }
  }
  html += "</table></div>";

  html += "</div>";
  html += "<script>setTimeout(function(){location.reload();}," + String(PORTAL_AUTO_REFRESH_SEC * 1000) + ");</script>";
  html += "</body></html>";
  return html;
}

void handlePortalRoot() {
  server.send(200, "text/html", buildPortalPage());
}

void handleBindCollector() {
  if (!server.hasArg("phone")) {
    server.send(400, "text/plain", "Missing phone");
    return;
  }

  String phone = server.arg("phone");
  if (!isValidPhone(phone)) {
    server.send(400, "text/plain", "Invalid phone format");
    return;
  }

  activeCollectorPhone = phone;
  activeCollectorSetAtMs = millis();

  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleClearBind() {
  clearActiveCollector();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleModeSelect() {
  if (server.hasArg("mode")) {
    String m = server.arg("mode");
    if (m == "wifi") {
      selectedMode = REWARD_WIFI;
    } else if (m == "charging") {
      selectedMode = REWARD_CHARGING;
    }
  }
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleStartWifi() {
  if (!server.hasArg("phone")) {
    server.send(400, "text/plain", "Missing phone");
    return;
  }

  String phone = server.arg("phone");
  if (!isValidPhone(phone)) {
    server.send(400, "text/plain", "Invalid phone format");
    return;
  }

  String message;
  bool ok = startWifiSessionForPhone(phone, message);
  server.send(ok ? 200 : 409, "text/plain", message);
}

void handleStartCharge() {
  if (!server.hasArg("slot") || !server.hasArg("phone")) {
    server.send(400, "text/plain", "Missing slot or phone");
    return;
  }

  int slotNumber = server.arg("slot").toInt();
  if (slotNumber < 1 || slotNumber > 3) {
    server.send(400, "text/plain", "Invalid slot number");
    return;
  }

  int i = slotNumber - 1;
  String phone = server.arg("phone");

  if (!isValidPhone(phone)) {
    server.send(400, "text/plain", "Invalid phone format");
    return;
  }

  int idx = findWalletIndexByPhone(phone);
  if (idx < 0 || wallets[idx].availableMinutes <= 0) {
    server.send(409, "text/plain", "No available incentive minutes for charging");
    return;
  }

  if (chargingSlots[i].active || isSlotPhysicallyOccupied(i)) {
    server.send(409, "text/plain", "Slot is not available");
    return;
  }

  int grantMinutes = wallets[idx].availableMinutes;
  wallets[idx].availableMinutes = 0;

  chargingSlots[i].active = true;
  chargingSlots[i].reserved = false;
  chargingSlots[i].sessionMinutes = grantMinutes;
  chargingSlots[i].ownerPhone = phone;
  chargingSlots[i].endAtMs = millis() + ((unsigned long)grantMinutes * 60UL * 1000UL);
  chargingSlots[i].endAtEpochSec = nowEpochSec() + ((unsigned long)grantMinutes * 60UL);
  digitalWrite(chargingSlots[i].relayPin, HIGH);

  server.send(200, "text/plain", "Charging session started for " + String(grantMinutes) + " minutes");
}

void handleStartChargeMine() {
  if (!server.hasArg("phone")) {
    server.send(400, "text/plain", "Missing phone");
    return;
  }

  String phone = server.arg("phone");
  if (!isValidPhone(phone)) {
    server.send(400, "text/plain", "Invalid phone format");
    return;
  }

  int slot = findAvailableChargingSlot();
  if (slot < 0) {
    server.send(409, "text/plain", "No available charging slot");
    return;
  }

  int idx = findWalletIndexByPhone(phone);
  if (idx < 0 || wallets[idx].availableMinutes <= 0) {
    server.send(409, "text/plain", "No available incentive minutes for charging");
    return;
  }

  int grantMinutes = wallets[idx].availableMinutes;
  wallets[idx].availableMinutes = 0;

  chargingSlots[slot].active = true;
  chargingSlots[slot].reserved = false;
  chargingSlots[slot].sessionMinutes = grantMinutes;
  chargingSlots[slot].ownerPhone = phone;
  chargingSlots[slot].endAtMs = millis() + ((unsigned long)grantMinutes * 60UL * 1000UL);
  chargingSlots[slot].endAtEpochSec = nowEpochSec() + ((unsigned long)grantMinutes * 60UL);
  digitalWrite(chargingSlots[slot].relayPin, HIGH);

  server.send(200, "text/plain", "Charging session started for " + String(grantMinutes) + " minutes");
}

void handleStatusJson() {
  String json = "{";
  json += "\"mode\":\"" + rewardModeToText(selectedMode) + "\",";
  json += "\"activeCollector\":\"" + String(hasActiveCollector() ? maskPhone(activeCollectorPhone) : "NONE") + "\",";
  json += "\"counts\":{";
  json += "\"plastic\":" + String(plasticCount) + ",";
  json += "\"aluminum\":" + String(aluminumCount) + ",";
  json += "\"reject\":" + String(rejectCount);
  json += "},";

  json += "\"wifi\":[";
  unsigned long now = millis();
  unsigned long nowSec = nowEpochSec();
  for (int i = 0; i < walletCount; i++) {
    if (i > 0) {
      json += ",";
    }
    unsigned long remainingSec = 0;
    if (wallets[i].sessionActive && wallets[i].sessionEndAtMs > now) {
      remainingSec = (wallets[i].sessionEndAtMs - now) / 1000UL;
    }
    json += "{";
    json += "\"phone\":\"" + maskPhone(wallets[i].phone) + "\",";
    json += "\"creditMinutes\":" + String(wallets[i].availableMinutes) + ",";
    json += "\"online\":" + String(wallets[i].sessionActive ? "true" : "false") + ",";
    json += "\"remainingSec\":" + String(remainingSec);
    json += "}";
  }
  json += "],";

  json += "\"stations\":[";
  for (int i = 0; i < 3; i++) {
    if (i > 0) {
      json += ",";
    }
    unsigned long remainingSec = 0;
    if (chargingSlots[i].active && chargingSlots[i].endAtEpochSec > nowSec) {
      remainingSec = chargingSlots[i].endAtEpochSec - nowSec;
    }
    json += "{";
    json += "\"station\":" + String(i + 1) + ",";
    json += "\"status\":\"" + slotStatusText(i) + "\",";
    json += "\"owner\":\"" + (chargingSlots[i].ownerPhone.length() ? maskPhone(chargingSlots[i].ownerPhone) : String("-")) + "\",";
    json += "\"remainingSec\":" + String(remainingSec);
    json += "}";
  }
  json += "]";
  json += "}";

  server.send(200, "application/json", json);
}

void handleDebugSensorsJson() {
  int photoRaw = digitalRead(PIN_PHOTOELECTRIC);
  int inductiveRaw = digitalRead(PIN_INDUCTIVE);
  bool photoBlocked = isPhotoBeamBlocked();
  bool inductiveMetal = isInductiveMetalDetected();

  String json = "{";
  json += "\"uptimeMs\":" + String(millis()) + ",";
  json += "\"sensorState\":\"" + sensorStateToText(sensorState) + "\",";
  json += "\"photo\":{";
  json += "\"raw\":" + String(photoRaw) + ",";
  json += "\"activeLow\":" + String(PHOTO_SENSOR_ACTIVE_LOW ? "true" : "false") + ",";
  json += "\"pullup\":" + String(PHOTO_USE_INTERNAL_PULLUP ? "true" : "false") + ",";
  json += "\"blocked\":" + String(photoBlocked ? "true" : "false");
  json += "},";
  json += "\"inductive\":{";
  json += "\"raw\":" + String(inductiveRaw) + ",";
  json += "\"activeLow\":" + String(INDUCTIVE_SENSOR_ACTIVE_LOW ? "true" : "false") + ",";
  json += "\"pullup\":" + String(INDUCTIVE_USE_INTERNAL_PULLUP ? "true" : "false") + ",";
  json += "\"dynamicIdle\":" + String(INDUCTIVE_USE_DYNAMIC_IDLE_DETECT ? "true" : "false") + ",";
  json += "\"idleRaw\":" + String(inductiveIdleRawLevel) + ",";
  json += "\"metal\":" + String(inductiveMetal ? "true" : "false");
  json += "},";
  json += "\"capture\":{";
  json += "\"capturedMetal\":" + String(capturedMetal ? "true" : "false") + ",";
  json += "\"capturedWeight\":" + String(capturedWeight, 2);
  json += "}";
  json += "}";

  server.send(200, "application/json", json);
}

void setupCaptivePortal() {
  WiFi.mode(WIFI_AP);
  if (AP_PASSWORD && strlen(AP_PASSWORD) >= 8) {
    WiFi.softAP(AP_SSID, AP_PASSWORD);
  } else {
    WiFi.softAP(AP_SSID);
  }
  IPAddress apIP = WiFi.softAPIP();

  dnsServer.start(DNS_PORT, "*", apIP);

  server.on("/", HTTP_GET, handlePortalRoot);
  server.on("/generate_204", HTTP_GET, handlePortalRoot);
  server.on("/hotspot-detect.html", HTTP_GET, handlePortalRoot);
  server.on("/ncsi.txt", HTTP_GET, handlePortalRoot);

  server.on("/bind", HTTP_GET, handleBindCollector);
  server.on("/clear_bind", HTTP_GET, handleClearBind);
  server.on("/select", HTTP_GET, handleModeSelect);
  server.on("/start_wifi", HTTP_GET, handleStartWifi);
  server.on("/start_charge", HTTP_GET, handleStartCharge);
  server.on("/start_charge_mine", HTTP_GET, handleStartChargeMine);
  server.on("/status",            HTTP_GET, handleStatusJson);
  server.on("/debug_sensors",     HTTP_GET, handleDebugSensorsJson);

  server.onNotFound(handlePortalRoot);
  server.begin();

  Serial.print("[WIFI] Captive portal AP started at ");
  Serial.println(apIP);
}

void setup() {
  Serial.begin(115200);

  Wire.begin();

  tmDisplay.setBrightness(0x0f, true);
  tmDisplay.showNumberDecEx(0, 0x40, true);
  Serial.println("[TM1637] HW-069 display ready");

  pinMode(PIN_PHOTOELECTRIC, PHOTO_USE_INTERNAL_PULLUP ? INPUT_PULLUP : INPUT);
  pinMode(PIN_INDUCTIVE, INDUCTIVE_USE_INTERNAL_PULLUP ? INPUT_PULLUP : INPUT);
  lastPhotoRawLevel = digitalRead(PIN_PHOTOELECTRIC);
  lastInductiveRawLevel = digitalRead(PIN_INDUCTIVE);
  inductiveIdleRawLevel = lastInductiveRawLevel;
  Serial.print("[SENSOR] Photo config active=");
  Serial.print(PHOTO_SENSOR_ACTIVE_LOW ? "LOW" : "HIGH");
  Serial.print(", pullup=");
  Serial.println(PHOTO_USE_INTERNAL_PULLUP ? "ON" : "OFF");
  Serial.print("[SENSOR] Inductive config active=");
  Serial.print(INDUCTIVE_SENSOR_ACTIVE_LOW ? "LOW" : "HIGH");
  Serial.print(", pullup=");
  Serial.println(INDUCTIVE_USE_INTERNAL_PULLUP ? "ON" : "OFF");
  Serial.print("[SENSOR] Inductive dynamic idle detect=");
  Serial.println(INDUCTIVE_USE_DYNAMIC_IDLE_DETECT ? "ON" : "OFF");
  Serial.print("[SENSOR] Inductive idle baseline=");
  Serial.println(inductiveIdleRawLevel == HIGH ? "HIGH" : "LOW");

  for (int i = 0; i < 3; i++) {
    pinMode(chargingSlots[i].relayPin, OUTPUT);
    digitalWrite(chargingSlots[i].relayPin, LOW);
    pinMode(chargingSlots[i].occupiedSensePin, INPUT);
  }

  scale.begin(HX711_DOUT, HX711_SCK);
  // Calibration: replace 2280.f with your measured calibration factor.
  // Steps: (1) tare empty scale, (2) place known weight, (3) adjust factor
  // until scale.get_units() matches the known weight in grams.
  // scale.set_scale(2280.f);
  // scale.tare();

  gateServo.attach(PIN_SERVO);
  setServoAngle(SERVO_CENTER_ANGLE);

  setupCaptivePortal();
  Serial.println("RVM controller initialized.");
}

void loop() {
  dnsServer.processNextRequest();
  server.handleClient();
  updateWifiSessions();
  updateChargingSlots();
  handleSensorStateMachine();
  updateTm1637Counter();
}
