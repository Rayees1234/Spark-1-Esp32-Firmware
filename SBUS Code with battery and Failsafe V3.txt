/*
  ESP32 WiFi to SBUS Receiver - ULTRA-STABLE v3.1
  ================================================
  OPTIMIZED FOR ANDROID 10-15 STABILITY
  
  WiFi AP:       "DroneAP"
  Password:      "drone1234"
  WebSocket IP:  192.168.4.1
  Output Pin:    GPIO 17 (TX2) → FC SBUS/RX Pin
  Telemetry:     GPIO 16 (RX2) ← FC T2 (MSP Battery Data)
  
  STABILITY OPTIMIZATIONS:
  ✅ Simple WiFi.softAP() - no advanced config
  ✅ 6-second server startup delay for Android WiFi validation
  ✅ Reduced MSP polling (1000ms)
  ✅ Reduced SBUS rate (20ms / 50Hz)
  ✅ No watchdog timer (reduces system load)
  ✅ Minimal background processing
  
  WIRING:
  ESP32 GPIO 17 (TX2) → FC UART RX
  ESP32 GPIO 16 (RX2) → FC T2 (Telemetry TX)
  ESP32 GND           → FC GND
*/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>

// ================= WIFI CONFIG =================
const char *ssid = "DroneAP";
const char *password = "drone1234";

// ================= HARDWARE PINS =================
HardwareSerial sbusSerial(2);
#define SBUS_TX_PIN 17

HardwareSerial mspSerial(1);
#define TELEMETRY_RX_PIN 16

#define LED_PIN 2

// ================= REDUCED TIMING (STABILITY) =================
#define SBUS_UPDATE_RATE 20           // 50Hz (was 14ms/70Hz)
#define TELEMETRY_REQUEST_INTERVAL 1000  // 1 second (was 500ms)
#define BATTERY_BROADCAST_INTERVAL 3000  // 3 seconds (was 2s)
#define SERVER_START_DELAY 6000       // 6 seconds for Android validation

// ================= BATTERY CONFIG =================
uint8_t LIPO_CELLS = 3;
#define LOW_VOLTAGE_WARNING 3.5
#define CRITICAL_VOLTAGE 3.3

// ================= SBUS CONFIG =================
#define SBUS_CHANNELS 16
#define SBUS_FRAME_SIZE 25
volatile uint16_t channels[SBUS_CHANNELS];
uint8_t sbusFrame[SBUS_FRAME_SIZE];

// ================= FAILSAFE =================
unsigned long lastPacketTime = 0;
uint16_t failsafeTimeout = 1500;
bool failsafeActive = false;

// ================= AUTO-LANDING =================
bool autoLandingActive = false;
uint16_t landingThrottle = 1000;
unsigned long landingStartTime = 0;
#define LANDING_DURATION 20000
#define LANDING_STEP 50

// ================= BATTERY =================
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
bool lowBatteryWarning = false;
bool criticalBattery = false;
unsigned long lastTelemetryRequest = 0;
unsigned long lastBatteryBroadcast = 0;

// ================= SERVER =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
bool serverStarted = false;
unsigned long wifiStartTime = 0;

// ================= TIMING =================
unsigned long lastSbusUpdate = 0;

// ================= MSP =================
#define MSP_ANALOG 110
#define MSP_BUFFER_SIZE 32

void sendMSPRequest(uint8_t cmd) {
  uint8_t checksum = 0;
  mspSerial.write('$');
  mspSerial.write('M');
  mspSerial.write('<');
  mspSerial.write((uint8_t)0);
  checksum ^= 0;
  mspSerial.write(cmd);
  checksum ^= cmd;
  mspSerial.write(checksum);
}

bool readMSPResponse() {
  static uint8_t state = 0;
  static uint8_t msgSize = 0;
  static uint8_t msgCmd = 0;
  static uint8_t msgBuf[MSP_BUFFER_SIZE];
  static uint8_t msgIdx = 0;
  static uint8_t checksum = 0;
  
  while (mspSerial.available()) {
    uint8_t c = mspSerial.read();
    
    switch (state) {
      case 0: if (c == '$') state = 1; break;
      case 1: state = (c == 'M') ? 2 : 0; break;
      case 2: state = (c == '>') ? 3 : 0; break;
      case 3:
        msgSize = c;
        if (msgSize > MSP_BUFFER_SIZE) { state = 0; break; }
        checksum = c;
        msgIdx = 0;
        state = 4;
        break;
      case 4:
        msgCmd = c;
        checksum ^= c;
        state = (msgSize > 0) ? 5 : 6;
        break;
      case 5:
        if (msgIdx < MSP_BUFFER_SIZE) {
          msgBuf[msgIdx++] = c;
          checksum ^= c;
        }
        if (msgIdx >= msgSize) state = 6;
        break;
      case 6:
        state = 0;
        if (checksum == c && msgCmd == MSP_ANALOG && msgSize >= 7) {
          // Little-endian voltage
          batteryVoltage = (msgBuf[0] | (msgBuf[1] << 8)) / 10.0;
          
          float minV = CRITICAL_VOLTAGE * LIPO_CELLS;
          float maxV = 4.2 * LIPO_CELLS;
          batteryPercentage = constrain(
            ((batteryVoltage - minV) / (maxV - minV)) * 100.0, 0.0, 100.0
          );
          
          checkBattery();
          return true;
        }
        break;
    }
  }
  return false;
}

void checkBattery() {
  float vpc = batteryVoltage / LIPO_CELLS;
  
  if (vpc <= CRITICAL_VOLTAGE && !criticalBattery) {
    criticalBattery = true;
    Serial.println("\n🔋 CRITICAL - AUTO LANDING!");
    if (!autoLandingActive) {
      autoLandingActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
  } else if (vpc <= LOW_VOLTAGE_WARNING && !lowBatteryWarning) {
    lowBatteryWarning = true;
    Serial.println("\n⚠️ LOW BATTERY");
  } else if (vpc > LOW_VOLTAGE_WARNING) {
    lowBatteryWarning = false;
  }
}

void sendBatteryData() {
  if (ws.count() == 0) return;
  
  StaticJsonDocument<128> doc;
  doc["voltage"] = batteryVoltage;
  doc["percentage"] = batteryPercentage;
  doc["cells"] = LIPO_CELLS;
  doc["lowBattery"] = lowBatteryWarning;
  doc["critical"] = criticalBattery;
  
  String json;
  serializeJson(doc, json);
  ws.textAll(json);
}

// ================= SBUS =================
uint16_t toSbus(uint16_t v) {
  return map(constrain(v, 1000, 2000), 1000, 2000, 172, 1811);
}

void buildSbus() {
  uint16_t s[SBUS_CHANNELS];
  for (int i = 0; i < SBUS_CHANNELS; i++) s[i] = toSbus(channels[i]);

  sbusFrame[0] = 0x0F;
  sbusFrame[1]  = (uint8_t)(s[0]);
  sbusFrame[2]  = (uint8_t)(s[0] >> 8 | s[1] << 3);
  sbusFrame[3]  = (uint8_t)(s[1] >> 5 | s[2] << 6);
  sbusFrame[4]  = (uint8_t)(s[2] >> 2);
  sbusFrame[5]  = (uint8_t)(s[2] >> 10 | s[3] << 1);
  sbusFrame[6]  = (uint8_t)(s[3] >> 7 | s[4] << 4);
  sbusFrame[7]  = (uint8_t)(s[4] >> 4 | s[5] << 7);
  sbusFrame[8]  = (uint8_t)(s[5] >> 1);
  sbusFrame[9]  = (uint8_t)(s[5] >> 9 | s[6] << 2);
  sbusFrame[10] = (uint8_t)(s[6] >> 6 | s[7] << 5);
  sbusFrame[11] = (uint8_t)(s[7] >> 3);
  sbusFrame[12] = (uint8_t)(s[8]);
  sbusFrame[13] = (uint8_t)(s[8] >> 8 | s[9] << 3);
  sbusFrame[14] = (uint8_t)(s[9] >> 5 | s[10] << 6);
  sbusFrame[15] = (uint8_t)(s[10] >> 2);
  sbusFrame[16] = (uint8_t)(s[10] >> 10 | s[11] << 1);
  sbusFrame[17] = (uint8_t)(s[11] >> 7 | s[12] << 4);
  sbusFrame[18] = (uint8_t)(s[12] >> 4 | s[13] << 7);
  sbusFrame[19] = (uint8_t)(s[13] >> 1);
  sbusFrame[20] = (uint8_t)(s[13] >> 9 | s[14] << 2);
  sbusFrame[21] = (uint8_t)(s[14] >> 6 | s[15] << 5);
  sbusFrame[22] = (uint8_t)(s[15] >> 3);
  sbusFrame[23] = 0x00;
  sbusFrame[24] = 0x00;
}

void sendSbus() {
  buildSbus();
  sbusSerial.write(sbusFrame, SBUS_FRAME_SIZE);
}

// ================= AUTO-LANDING =================
void handleLanding() {
  unsigned long elapsed = millis() - landingStartTime;
  
  if (elapsed < LANDING_DURATION) {
    int32_t range = (int32_t)landingThrottle - 1000;
    if (range < 0) range = 0;
    
    uint16_t steps = max((uint16_t)1, (uint16_t)((range + LANDING_STEP - 1) / LANDING_STEP));
    unsigned long stepDur = LANDING_DURATION / steps;
    uint16_t curStep = min((uint16_t)(elapsed / stepDur), steps);
    int32_t throttle = (int32_t)landingThrottle - (int32_t)curStep * LANDING_STEP;
    
    channels[2] = (uint16_t)constrain(throttle, 1000, 2000);
    channels[0] = 1500;
    channels[1] = 1500;
    channels[3] = 1500;
  } else {
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;
    channels[3] = 1500;
    channels[4] = 1000;  // Disarm
    
    if (autoLandingActive) {
      Serial.println("✓ LANDED\n");
      autoLandingActive = false;
    }
  }
}

// ================= WEBSOCKET =================
void handleWS(uint8_t *data, size_t len) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, data, len)) return;
  
  if (!failsafeActive && !autoLandingActive) {
    if (doc.containsKey("roll"))     channels[0] = constrain(doc["roll"].as<int>(), 1000, 2000);
    if (doc.containsKey("pitch"))    channels[1] = constrain(doc["pitch"].as<int>(), 1000, 2000);
    if (doc.containsKey("throttle")) channels[2] = constrain(doc["throttle"].as<int>(), 1000, 2000);
    if (doc.containsKey("yaw"))      channels[3] = constrain(doc["yaw"].as<int>(), 1000, 2000);
    if (doc.containsKey("aux1"))     channels[4] = constrain(doc["aux1"].as<int>(), 1000, 2000);
    if (doc.containsKey("arm"))      channels[4] = constrain(doc["arm"].as<int>(), 1000, 2000);
  }
  
  if (doc.containsKey("setBatteryCells")) {
    LIPO_CELLS = constrain(doc["setBatteryCells"].as<int>(), 1, 6);
  }

  lastPacketTime = millis();
  
  if (autoLandingActive && !criticalBattery) {
    autoLandingActive = false;
    failsafeActive = false;
    Serial.println("✓ Signal Restored\n");
  }
}

void onWSEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client, 
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWS(data, len);
  } else if (type == WS_EVT_CONNECT) {
    digitalWrite(LED_PIN, HIGH);
    Serial.printf("✓ Connected (ID: %u)\n", client->id());
    sendBatteryData();
  } else if (type == WS_EVT_DISCONNECT) {
    digitalWrite(LED_PIN, LOW);
    Serial.printf("✗ Disconnected (ID: %u)\n", client->id());
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  sbusSerial.begin(100000, SERIAL_8E2, -1, SBUS_TX_PIN, true);
  mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN, -1);

  // Initialize channels
  channels[0] = 1500;
  channels[1] = 1500;
  channels[2] = 1000;
  channels[3] = 1500;
  for (int i = 4; i < SBUS_CHANNELS; i++) channels[i] = 1000;

  Serial.println("\n╔══════════════════════════════════╗");
  Serial.println("║  SPARK1 RECEIVER v3.1 STABLE     ║");
  Serial.println("║  Android 10-15 Optimized         ║");
  Serial.println("╚══════════════════════════════════╝\n");
  
  // ============= SIMPLE WIFI (MAXIMUM STABILITY) =============
  WiFi.softAP(ssid, password);
  wifiStartTime = millis();
  
  Serial.println("✓ WiFi AP Active");
  Serial.printf("  SSID: %s\n", ssid);
  Serial.printf("  IP:   %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("  Server starts in %d seconds...\n\n", SERVER_START_DELAY / 1000);
  
  // Server NOT started here - delayed for Android stability
  
  lastPacketTime = millis();
}

// ================= LOOP =================
void loop() {
  // DELAYED SERVER START (6 seconds after WiFi)
  if (!serverStarted && millis() - wifiStartTime >= SERVER_START_DELAY) {
    ws.onEvent(onWSEvent);
    server.addHandler(&ws);
    server.begin();
    serverStarted = true;
    Serial.println("✓ WebSocket Server Started\n");
    Serial.println("--- WAITING FOR TRANSMITTER ---\n");
  }

  // MSP Telemetry (1 second interval)
  if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();
    sendMSPRequest(MSP_ANALOG);
  }
  
  readMSPResponse();

  // Battery broadcast (3 second interval)
  if (serverStarted && millis() - lastBatteryBroadcast >= BATTERY_BROADCAST_INTERVAL) {
    lastBatteryBroadcast = millis();
    if (batteryVoltage > 0) {
      sendBatteryData();
    }
  }

  // FAILSAFE
  if ((millis() - lastPacketTime > failsafeTimeout && lastPacketTime > 0) || criticalBattery) {
    if (!failsafeActive) {
      Serial.println("⚠ FAILSAFE ACTIVE\n");
      autoLandingActive = true;
      failsafeActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
    
    if (autoLandingActive) {
      handleLanding();
    }
  } else if (failsafeActive && millis() - lastPacketTime <= failsafeTimeout && !criticalBattery) {
    Serial.println("✓ Signal Restored\n");
    failsafeActive = false;
    autoLandingActive = false;
  }

  // SBUS (50Hz - reduced from 70Hz for stability)
  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  // WebSocket cleanup (only if server started)
  if (serverStarted) {
    ws.cleanupClients();
  }

  delay(1);
}
