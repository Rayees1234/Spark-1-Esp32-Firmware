/*
  ESP32 WiFi to SBUS Receiver - FIXED CONTROL v3.2
  ==================================================
  MOTOR CONTROL BUGS FIXED:
  ✅ ARM channel NEVER modified by firmware (transmitter-only)
  ✅ Throttle always resyncs to transmitter after failsafe cancel
  ✅ Auto-landing controls ONLY throttle/roll/pitch/yaw
  ✅ Critical battery latches permanently (no voltage spike issues)
  
  WiFi AP:       "DroneAP"
  Password:      "drone1234"
  WebSocket IP:  192.168.4.1
  Output Pin:    GPIO 17 (TX2) → FC SBUS/RX Pin
  Telemetry:     GPIO 16 (RX2) ← FC T2 (MSP Battery Data)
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

// ================= TIMING =================
#define SBUS_UPDATE_RATE 20
#define TELEMETRY_REQUEST_INTERVAL 1000
#define BATTERY_BROADCAST_INTERVAL 3000
#define SERVER_START_DELAY 6000

// ================= BATTERY CONFIG =================
uint8_t LIPO_CELLS = 3;
#define LOW_VOLTAGE_WARNING 3.5
#define CRITICAL_VOLTAGE 3.3

// ================= SBUS CONFIG =================
#define SBUS_CHANNELS 16
#define SBUS_FRAME_SIZE 25
volatile uint16_t channels[SBUS_CHANNELS];
uint8_t sbusFrame[SBUS_FRAME_SIZE];

// ================= TRANSMITTER INPUT BUFFER =================
// Stores LIVE transmitter values - never modified by firmware
// This is the "source of truth" for what the pilot wants
struct {
  uint16_t roll = 1500;
  uint16_t pitch = 1500;
  uint16_t throttle = 1000;
  uint16_t yaw = 1500;
  uint16_t arm = 1000;      // ARM is SACRED - only transmitter can change
  uint16_t aux1 = 1000;
  uint16_t aux3 = 1000;
} txInput;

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

// Critical battery is LATCHED - once true, never cleared until reboot
// This prevents voltage spikes from cancelling emergency landing
bool criticalBatteryLatched = false;

// ================= BATTERY =================
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
bool lowBatteryWarning = false;
unsigned long lastTelemetryRequest = 0;
unsigned long lastBatteryBroadcast = 0;

// ================= SERVER =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
bool serverStarted = false;
unsigned long wifiStartTime = 0;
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
  
  // CRITICAL BATTERY - LATCH permanently until reboot
  // Once triggered, cannot be cancelled by voltage recovery
  if (vpc <= CRITICAL_VOLTAGE && !criticalBatteryLatched) {
    criticalBatteryLatched = true;
    Serial.println("\n🔋 CRITICAL BATTERY - LATCHED!");
    Serial.println("   Auto-landing will complete regardless of voltage recovery.");
    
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
  doc["critical"] = criticalBatteryLatched;
  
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
// CRITICAL: This function ONLY modifies roll, pitch, throttle, yaw
// It NEVER touches ARM (channels[4]) or other AUX channels
void handleLanding() {
  unsigned long elapsed = millis() - landingStartTime;
  
  if (elapsed < LANDING_DURATION) {
    // Gradual throttle reduction
    int32_t range = (int32_t)landingThrottle - 1000;
    if (range < 0) range = 0;
    
    uint16_t steps = max((uint16_t)1, (uint16_t)((range + LANDING_STEP - 1) / LANDING_STEP));
    unsigned long stepDur = LANDING_DURATION / steps;
    uint16_t curStep = min((uint16_t)(elapsed / stepDur), steps);
    int32_t throttle = (int32_t)landingThrottle - (int32_t)curStep * LANDING_STEP;
    
    // ONLY modify flight controls - never ARM
    channels[0] = 1500;  // Roll centered
    channels[1] = 1500;  // Pitch centered
    channels[2] = (uint16_t)constrain(throttle, 1000, 2000);  // Throttle descending
    channels[3] = 1500;  // Yaw centered
    
    // ARM channel (4) is NOT touched - remains whatever transmitter set
    // This means Betaflight may still think motors should spin
    // The throttle reduction is what actually lands the drone
    
  } else {
    // Landing complete
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;  // Throttle at minimum
    channels[3] = 1500;
    
    // CRITICAL FIX: DO NOT set channels[4] = 1000 here!
    // ARM state is transmitter's responsibility, not firmware's
    // If pilot wants to disarm, they send arm=1000 from app
    
    if (autoLandingActive) {
      Serial.println("✓ LANDED (throttle at minimum)");
      Serial.println("   ARM state unchanged - transmitter controls disarm");
      autoLandingActive = false;
    }
  }
}

// ================= CHANNEL UPDATE LOGIC =================
// This is the CORE logic that determines what channels[] contains
// Clear separation between normal operation vs. failsafe/landing
void updateChannels() {
  if (autoLandingActive) {
    // AUTO-LANDING MODE:
    // - handleLanding() controls roll/pitch/throttle/yaw
    // - ARM and AUX channels ALWAYS come from transmitter
    handleLanding();
    
    // Even during landing, ARM follows transmitter
    // (so pilot can disarm if they want)
    channels[4] = txInput.arm;
    channels[5] = txInput.aux1;
    channels[6] = txInput.aux3;
    
  } else if (failsafeActive) {
    // FAILSAFE MODE (no landing yet):
    // Center controls, but keep last known ARM state
    channels[0] = 1500;  // Roll
    channels[1] = 1500;  // Pitch
    channels[2] = 1000;  // Throttle to minimum immediately
    channels[3] = 1500;  // Yaw
    
    // ARM channel stays at last known value
    // This prevents sudden state changes
    channels[4] = txInput.arm;
    channels[5] = txInput.aux1;
    channels[6] = txInput.aux3;
    
  } else {
    // NORMAL OPERATION:
    // All channels directly from transmitter input
    channels[0] = txInput.roll;
    channels[1] = txInput.pitch;
    channels[2] = txInput.throttle;  // <-- This is why throttle returns to 1000
    channels[3] = txInput.yaw;
    channels[4] = txInput.arm;       // ARM always from transmitter
    channels[5] = txInput.aux1;
    channels[6] = txInput.aux3;
  }
}

// ================= WEBSOCKET =================
void handleWS(uint8_t *data, size_t len) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, data, len)) return;
  
  // ALWAYS update txInput buffer, regardless of failsafe state
  // This ensures we have the latest transmitter values ready
  // for when normal operation resumes
  if (doc.containsKey("roll"))     txInput.roll = constrain(doc["roll"].as<int>(), 1000, 2000);
  if (doc.containsKey("pitch"))    txInput.pitch = constrain(doc["pitch"].as<int>(), 1000, 2000);
  if (doc.containsKey("throttle")) txInput.throttle = constrain(doc["throttle"].as<int>(), 1000, 2000);
  if (doc.containsKey("yaw"))      txInput.yaw = constrain(doc["yaw"].as<int>(), 1000, 2000);
  if (doc.containsKey("aux1"))     txInput.aux1 = constrain(doc["aux1"].as<int>(), 1000, 2000);
  if (doc.containsKey("arm"))      txInput.arm = constrain(doc["arm"].as<int>(), 1000, 2000);
  if (doc.containsKey("aux3"))     txInput.aux3 = constrain(doc["aux3"].as<int>(), 1000, 2000);
  
  // Runtime configuration
  if (doc.containsKey("setBatteryCells")) {
    LIPO_CELLS = constrain(doc["setBatteryCells"].as<int>(), 1, 6);
  }

  // Signal received - update heartbeat
  lastPacketTime = millis();
  
  // Check if we can cancel failsafe/landing
  // CRITICAL: Never cancel if battery is critically low (latched)
  if ((failsafeActive || autoLandingActive) && !criticalBatteryLatched) {
    Serial.println("✓ Signal Restored - Returning to normal control");
    // txInput already has latest values, updateChannels() will use them
    failsafeActive = false;
    autoLandingActive = false;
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

  // Initialize channels to safe defaults
  channels[0] = 1500;  // Roll
  channels[1] = 1500;  // Pitch
  channels[2] = 1000;  // Throttle
  channels[3] = 1500;  // Yaw
  for (int i = 4; i < SBUS_CHANNELS; i++) channels[i] = 1000;

  Serial.println("\n╔══════════════════════════════════╗");
  Serial.println("║  SPARK1 RECEIVER v3.2 FIXED     ║");
  Serial.println("║  Motor Control Bugs Resolved     ║");
  Serial.println("╚══════════════════════════════════╝\n");
  
  WiFi.softAP(ssid, password);
  wifiStartTime = millis();
  
  Serial.println("✓ WiFi AP Active");
  Serial.printf("  SSID: %s\n", ssid);
  Serial.printf("  IP:   %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("  Server starts in %d seconds...\n\n", SERVER_START_DELAY / 1000);
  
  lastPacketTime = millis();
}

// ================= LOOP =================
void loop() {
  // Delayed server start
  if (!serverStarted && millis() - wifiStartTime >= SERVER_START_DELAY) {
    ws.onEvent(onWSEvent);
    server.addHandler(&ws);
    server.begin();
    serverStarted = true;
    Serial.println("✓ WebSocket Server Started\n");
  }

  // MSP Telemetry
  if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();
    sendMSPRequest(MSP_ANALOG);
  }
  readMSPResponse();

  // Battery broadcast
  if (serverStarted && millis() - lastBatteryBroadcast >= BATTERY_BROADCAST_INTERVAL) {
    lastBatteryBroadcast = millis();
    if (batteryVoltage > 0) sendBatteryData();
  }

  // ============= FAILSAFE LOGIC =============
  bool signalLost = (millis() - lastPacketTime > failsafeTimeout) && (lastPacketTime > 0);
  
  if (signalLost || criticalBatteryLatched) {
    if (!failsafeActive && !autoLandingActive) {
      // First time entering failsafe
      if (signalLost) Serial.println("⚠ FAILSAFE - SIGNAL LOST");
      if (criticalBatteryLatched) Serial.println("🔋 FAILSAFE - CRITICAL BATTERY");
      
      autoLandingActive = true;
      failsafeActive = true;
      landingThrottle = channels[2];  // Capture current throttle
      landingStartTime = millis();
    }
  }

  // Update channels based on current mode
  updateChannels();

  // Send SBUS at 50Hz
  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  if (serverStarted) ws.cleanupClients();
  delay(1);
}
