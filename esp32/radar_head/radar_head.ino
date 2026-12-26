/*
 * IoT Radar - ESP32-S3 sensor head
 * EE250 Final Project
 *
 * Sweeps an HC-SR04 on an SG90 servo and publishes every reading over MQTT
 * to the Raspberry Pi base station.
 *
 * An LD2410C mmWave sensor reports presence, which the Pi uses to confirm
 * targets. Set HAS_MMWAVE false to run without it (the Pi then skips fusion),
 * or USE_MOCK_MMWAVE true to simulate it.
 * USE_MOCK_ULTRASONIC true simulates the HC-SR04 for testing without hardware.
 *
 * Libraries (Arduino Library Manager):
 *   - PubSubClient  by Nick O'Leary
 *   - ESP32Servo    by Kevin Harrington / John K. Bennett
 * Board: "ESP32S3 Dev Module" (esp32 by Espressif Systems, Boards Manager)
 *
 * AI-use note: starter code drafted with an AI assistant (Claude); reviewed and
 * modified by the team.
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>

// ===================== CONFIG: edit these =====================
const char* WIFI_SSID = "YOUR_WIFI";
const char* WIFI_PASS = "YOUR_PASSWORD";
const char* MQTT_HOST = "192.168.1.50";   // Raspberry Pi IP address (run `hostname -I` on the Pi)
const int   MQTT_PORT = 1883;

#define USE_MOCK_ULTRASONIC false  // HC-SR04 wired (true = simulated distances, no sensor needed)
#define HAS_MMWAVE          true   // LD2410C wired (false = publish no presence data, Pi skips fusion)
#define USE_MOCK_MMWAVE     false  // true = simulated presence, no sensor needed

// Pins (ESP32-S3 DevKitC-1). Avoid GPIO 0, 3, 19, 20, 26-37, 43-46.
const int PIN_SERVO     = 4;
const int PIN_US_TRIG   = 5;
const int PIN_US_ECHO   = 6;    // through 1k / 2k voltage divider!
const int PIN_LD_OUT    = 7;    // LD2410C OUT (HIGH = person present)
const int PIN_LD_RX     = 17;   // ESP32 RX  <- LD2410C TX
const int PIN_LD_TX     = 18;   // ESP32 TX  -> LD2410C RX
const long LD_BAUD      = 256000;
// ===============================================================

// Topics
const char* T_RAW      = "radar/raw";
const char* T_PRESENCE = "radar/presence";
const char* T_CMD      = "radar/cmd";
const char* T_ENV      = "radar/env";
const char* T_STATUS   = "radar/head/status";

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
Servo servo;
HardwareSerial LD(1);

// Sweep state (changeable from the dashboard via radar/cmd)
int   minAngle = 10;
int   maxAngle = 170;
int   stepDeg  = 2;
int   settleMs = 40;          // time for the servo to arrive before pinging
bool  paused   = false;
bool  locked   = false;
int   lockAngle = 90;

int   angle = 10;
int   dir   = 1;
unsigned long sweepId = 0;

float speedOfSound = 343.0;    // m/s, updated from the Pi's DHT11 via radar/env

// mmWave state
struct Presence {
  uint8_t state = 0;          // 0 none, 1 moving, 2 still, 3 both
  uint16_t movDist = 0;       // cm
  uint8_t  movEnergy = 0;     // 0-100
  uint16_t stillDist = 0;     // cm
  uint8_t  stillEnergy = 0;   // 0-100
  bool valid = false;
} presence;
unsigned long lastPresencePub = 0;

// ---------------------------------------------------------------
// Tiny JSON helpers (enough for our flat command messages)
// ---------------------------------------------------------------
bool jsonGetString(const char* json, const char* key, char* out, size_t n) {
  char pat[32];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  p = strchr(p, '"');
  if (!p) return false;
  p++;
  size_t i = 0;
  while (*p && *p != '"' && i < n - 1) out[i++] = *p++;
  out[i] = 0;
  return true;
}

bool jsonGetNumber(const char* json, const char* key, float* out) {
  char pat[32];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  *out = atof(p + 1);
  return true;
}

// ---------------------------------------------------------------
// Ultrasonic: real and mock
// ---------------------------------------------------------------
float readUltrasonicReal() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  // 25 ms timeout ~ 4.3 m round trip
  unsigned long us = pulseIn(PIN_US_ECHO, HIGH, 25000);
  if (us == 0) return -1;                       // no echo
  return us * (speedOfSound / 10000.0) / 2.0;   // cm
}

// Simulated room: sensor at (0,0) facing +y. Walls at x=-200, x=+220, y=320 (cm).
// A person (radius 20 cm) walks a figure-eight for 25 s, then leaves for 15 s.
bool personPresent(unsigned long t) { return (t / 1000) % 40 < 25; }

void personPos(unsigned long t, float* px, float* py) {
  float s = t / 1000.0;
  *px = 120.0 * sin(s * 0.35);
  *py = 170.0 + 60.0 * sin(s * 0.7);
}

float rayToWalls(float dx, float dy) {
  float best = 1e9;
  if (dx < -1e-6) best = min(best, -200.0f / dx);
  if (dx >  1e-6) best = min(best,  220.0f / dx);
  if (dy >  1e-6) best = min(best,  320.0f / dy);
  return best;
}

float rayToCircle(float dx, float dy, float cx, float cy, float r) {
  float b = dx * cx + dy * cy;              // projection of centre on ray
  float c = cx * cx + cy * cy - r * r;
  float disc = b * b - c;
  if (disc < 0 || b < 0) return 1e9;
  return b - sqrt(disc);
}

float readUltrasonicMock(int angleDeg) {
  unsigned long t = millis();
  float a = radians(angleDeg);
  float dx = cos(a), dy = sin(a);           // 0 deg = right, 90 deg = straight ahead
  float d = rayToWalls(dx, dy);
  if (personPresent(t)) {
    float px, py;
    personPos(t, &px, &py);
    d = min(d, rayToCircle(dx, dy, px, py, 20.0));
  }
  if (d > 400) return -1;                   // out of range, like the real sensor
  d += random(-20, 21) / 10.0;              // +/- 2 cm noise
  if (random(100) < 4) return random(2) ? 2.0 : 399.0;   // occasional spike
  return d;
}

float readDistanceCm(int angleDeg) {
  return USE_MOCK_ULTRASONIC ? readUltrasonicMock(angleDeg) : readUltrasonicReal();
}

// ---------------------------------------------------------------
// mmWave: real (LD2410C basic report frames) and mock
// Frame: F4 F3 F2 F1 | len(2) | 02 AA | state | movDist(2) movE | stillDist(2) stillE | detDist(2) | 55 00 | F8 F7 F6 F5
// ---------------------------------------------------------------
uint8_t ldBuf[64];
int ldLen = 0;

void pollMmwaveReal() {
  while (LD.available()) {
    uint8_t b = LD.read();
    if (ldLen < (int)sizeof(ldBuf)) ldBuf[ldLen++] = b; else ldLen = 0;
    // resync on header
    if (ldLen >= 4 && !(ldBuf[0] == 0xF4 && ldBuf[1] == 0xF3 && ldBuf[2] == 0xF2 && ldBuf[3] == 0xF1)) {
      memmove(ldBuf, ldBuf + 1, --ldLen);
      continue;
    }
    if (ldLen >= 6) {
      int payload = ldBuf[4] | (ldBuf[5] << 8);
      int total = 4 + 2 + payload + 4;
      if (total > (int)sizeof(ldBuf)) { ldLen = 0; continue; }
      if (ldLen >= total) {
        uint8_t* d = ldBuf + 6;
        bool tailOk = ldBuf[total - 4] == 0xF8 && ldBuf[total - 1] == 0xF5;
        if (tailOk && d[1] == 0xAA && payload >= 13) {
          presence.state       = d[2];
          presence.movDist     = d[3] | (d[4] << 8);
          presence.movEnergy   = d[5];
          presence.stillDist   = d[6] | (d[7] << 8);
          presence.stillEnergy = d[8];
          presence.valid = true;
        }
        ldLen = 0;
      }
    }
  }
}

void pollMmwaveMock() {
  unsigned long t = millis();
  if (personPresent(t)) {
    float px, py;
    personPos(t, &px, &py);
    uint16_t dist = (uint16_t)sqrt(px * px + py * py);
    presence.state = 1;
    presence.movDist = dist;
    presence.movEnergy = 60 + random(30);
    presence.stillDist = dist;
    presence.stillEnergy = 20 + random(20);
  } else {
    presence.state = 0;
    presence.movEnergy = random(5);
    presence.stillEnergy = random(5);
  }
  presence.valid = true;
}

void publishPresence() {
  char msg[160];
  snprintf(msg, sizeof(msg),
           "{\"state\":%u,\"mov_d\":%u,\"mov_e\":%u,\"still_d\":%u,\"still_e\":%u,\"out\":%d,\"t\":%lu}",
           presence.state, presence.movDist, presence.movEnergy,
           presence.stillDist, presence.stillEnergy,
           USE_MOCK_MMWAVE ? (presence.state > 0) : digitalRead(PIN_LD_OUT), millis());
  mqtt.publish(T_PRESENCE, msg);
}

// ---------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------
void onMessage(char* topic, byte* payload, unsigned int len) {
  char msg[256];
  len = min(len, (unsigned int)sizeof(msg) - 1);
  memcpy(msg, payload, len);
  msg[len] = 0;

  if (strcmp(topic, T_ENV) == 0) {
    float temp;
    if (jsonGetNumber(msg, "temp_c", &temp)) {
      speedOfSound = 331.3 + 0.606 * temp;     // temperature compensation from the Pi's DHT11
    }
    return;
  }

  char cmd[24];
  if (!jsonGetString(msg, "cmd", cmd, sizeof(cmd))) return;
  float v;
  if (!strcmp(cmd, "pause"))  paused = true;
  else if (!strcmp(cmd, "resume")) paused = false;
  else if (!strcmp(cmd, "unlock")) locked = false;
  else if (!strcmp(cmd, "lock") && jsonGetNumber(msg, "angle", &v)) {
    locked = true;
    lockAngle = constrain((int)v, 0, 180);
  }
  else if (!strcmp(cmd, "speed") && jsonGetNumber(msg, "settle_ms", &v)) settleMs = constrain((int)v, 15, 300);
  else if (!strcmp(cmd, "step") && jsonGetNumber(msg, "deg", &v)) stepDeg = constrain((int)v, 1, 10);
  else if (!strcmp(cmd, "range")) {
    float lo, hi;
    if (jsonGetNumber(msg, "min", &lo) && jsonGetNumber(msg, "max", &hi) && lo < hi) {
      minAngle = constrain((int)lo, 0, 180);
      maxAngle = constrain((int)hi, 0, 180);
      angle = constrain(angle, minAngle, maxAngle);
    }
  }
  Serial.printf("cmd: %s\n", msg);
}

void connectWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.printf("WiFi: connecting to %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(300);
    Serial.print(".");
  }
  Serial.printf("\nWiFi: %s\n", WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "FAILED");
}

void connectMqtt() {
  if (mqtt.connected()) return;
  String id = "radar-head-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  // Last will: broker announces we are offline if we drop
  if (mqtt.connect(id.c_str(), nullptr, nullptr, T_STATUS, 1, true, "{\"online\":false}")) {
    mqtt.publish(T_STATUS, "{\"online\":true}", true);
    mqtt.subscribe(T_CMD);
    mqtt.subscribe(T_ENV);
    Serial.println("MQTT: connected");
  } else {
    Serial.printf("MQTT: failed rc=%d\n", mqtt.state());
  }
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  randomSeed(esp_random());

  pinMode(PIN_US_TRIG, OUTPUT);
  pinMode(PIN_US_ECHO, INPUT);
  if (HAS_MMWAVE) {
    pinMode(PIN_LD_OUT, INPUT);
    LD.begin(LD_BAUD, SERIAL_8N1, PIN_LD_RX, PIN_LD_TX);
  }

  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);   // SG90 pulse range
  servo.write(angle);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(512);
}

unsigned long lastReconnect = 0;

void loop() {
  if (WiFi.status() != WL_CONNECTED || !mqtt.connected()) {
    if (millis() - lastReconnect > 3000) {
      lastReconnect = millis();
      connectWifi();
      if (WiFi.status() == WL_CONNECTED) connectMqtt();
    }
  }
  mqtt.loop();

  // mmWave (only if fitted) every loop, publish at 5 Hz
  if (HAS_MMWAVE) {
    if (USE_MOCK_MMWAVE) pollMmwaveMock(); else pollMmwaveReal();
    if (mqtt.connected() && millis() - lastPresencePub > 200) {
      lastPresencePub = millis();
      publishPresence();
    }
  }

  if (paused) { delay(20); return; }

  int target = locked ? lockAngle : angle;
  servo.write(target);
  delay(settleMs);

  float d = readDistanceCm(target);
  if (mqtt.connected()) {
    char msg[128];
    snprintf(msg, sizeof(msg), "{\"a\":%d,\"d\":%.1f,\"sweep\":%lu,\"lock\":%d,\"t\":%lu}",
             target, d, sweepId, locked ? 1 : 0, millis());
    mqtt.publish(T_RAW, msg);
  }

  if (!locked) {
    angle += dir * stepDeg;
    if (angle >= maxAngle) { angle = maxAngle; dir = -1; sweepId++; }
    if (angle <= minAngle) { angle = minAngle; dir = 1;  sweepId++; }
  }
}
