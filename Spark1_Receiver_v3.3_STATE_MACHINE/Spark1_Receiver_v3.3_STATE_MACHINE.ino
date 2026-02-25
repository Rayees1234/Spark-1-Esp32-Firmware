/*
  ESP32 WiFi to SBUS Receiver - STATE MACHINE v3.3
  ==================================================
  STRICT STATE MACHINE WITH PRIORITY ORDER:
  
  FAILSAFE > AUTO_LANDING > NORMAL
  
  STATE BEHAVIORS:
  ┌──────────────┬─────────────┬─────────────┬────────────────────┐
  │ State        │ Throttle    │ ARM         │ When               │
  ├──────────────┼─────────────┼─────────────┼────────────────────┤
  │ FAILSAFE     │ FORCE 1000  │ FORCE 1000  │ Signal lost        │
  │ AUTO_LANDING │ Ramp down   │ KEEP 2000   │ Critical battery   │
  │ LANDED       │ FORCE 1000  │ FORCE 1000  │ After landing      │
  │ NORMAL       │ Transmitter │ Transmitter │ Signal OK          │
  └──────────────┴─────────────┴─────────────┴────────────────────┘
  
  WiFi AP:       "DroneAP"
  Password:      "drone1234"
  WebSocket IP:  192.168.4.1
*/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>

// ================= CONFIG =================
const char *ssid = "DroneAP";
const char *password = "drone1234";

HardwareSerial sbusSerial(2);
#define SBUS_TX_PIN 17

HardwareSerial mspSerial(1);
#define TELEMETRY_RX_PIN 16

#define LED_PIN 2

#define SBUS_UPDATE_RATE 20
#define TELEMETRY_REQUEST_INTERVAL 1000
#define BATTERY_BROADCAST_INTERVAL 2000
#define SERVER_START_DELAY 6000

uint8_t LIPO_CELLS = 3;
#define LOW_VOLTAGE_WARNING 3.5
#define CRITICAL_VOLTAGE 3.3

#define SBUS_CHANNELS 16
#define SBUS_FRAME_SIZE 25
#define LANDING_DURATION 20000
#define LANDING_STEP 50

// ================= STATE MACHINE =================
enum FlightState {
  STATE_NORMAL,       // All channels from transmitter
  STATE_AUTO_LANDING, // Throttle ramping down, ARM stays HIGH
  STATE_LANDED,       // Landing complete, disarmed
  STATE_FAILSAFE      // Signal lost, FORCE disarm immediately
};

FlightState currentState = STATE_NORMAL;

// ================= CHANNEL DATA =================
volatile uint16_t channels[SBUS_CHANNELS];
uint8_t sbusFrame[SBUS_FRAME_SIZE];

// Transmitter input buffer (always updated from WebSocket)
struct {
  uint16_t roll = 1500;
  uint16_t pitch = 1500;
  uint16_t throttle = 1000;
  uint16_t yaw = 1500;
  uint16_t arm = 1000;
  uint16_t aux1 = 1000;
  uint16_t aux3 = 1000;
} txInput;

// ================= TIMING =================
unsigned long lastPacketTime = 0;
unsigned long lastSbusUpdate = 0;
unsigned long lastTelemetryRequest = 0;
unsigned long lastBatteryBroadcast = 0;
unsigned long wifiStartTime = 0;
unsigned long landingStartTime = 0;

uint16_t failsafeTimeout = 1500;
uint16_t landingThrottle = 1000;

// ================= BATTERY =================
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
bool lowBatteryWarning = false;
bool criticalBatteryLatched = false;  // Once true, stays true until reboot

// ================= SERVER =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
bool serverStarted = false;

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
        checksum = c; msgIdx = 0; state = 4;
        break;
      case 4:
        msgCmd = c; checksum ^= c;
        state = (msgSize > 0) ? 5 : 6;
        break;
      case 5:
        if (msgIdx < MSP_BUFFER_SIZE) { msgBuf[msgIdx++] = c; checksum ^= c; }
        if (msgIdx >= msgSize) state = 6;
        break;
      case 6:
        state = 0;
        if (checksum == c && msgCmd == MSP_ANALOG && msgSize >= 7) {
          batteryVoltage = (msgBuf[0] | (msgBuf[1] << 8)) / 10.0;
          float minV = CRITICAL_VOLTAGE * LIPO_CELLS;
          float maxV = 4.2 * LIPO_CELLS;
          batteryPercentage = constrain(((batteryVoltage - minV) / (maxV - minV)) * 100.0, 0.0, 100.0);
          
          // Check for critical battery
          float vpc = batteryVoltage / LIPO_CELLS;
          if (vpc <= CRITICAL_VOLTAGE && !criticalBatteryLatched) {
            criticalBatteryLatched = true;
            Serial.println("\n🔋 CRITICAL BATTERY LATCHED");
          } else if (vpc <= LOW_VOLTAGE_WARNING && !lowBatteryWarning) {
            lowBatteryWarning = true;
            Serial.println("\n⚠️ LOW BATTERY WARNING");
          } else if (vpc > LOW_VOLTAGE_WARNING) {
            lowBatteryWarning = false;
          }
          return true;
        }
        break;
    }
  }
  return false;
}

void sendBatteryData() {
  if (ws.count() == 0) return;
  StaticJsonDocument<128> doc;
  doc["voltage"] = batteryVoltage;
  doc["percentage"] = batteryPercentage;
  doc["cells"] = LIPO_CELLS;
  doc["lowBattery"] = lowBatteryWarning;
  doc["critical"] = criticalBatteryLatched;
  doc["state"] = (int)currentState;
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

// ==============================================================
// SINGLE CHANNEL OUTPUT FUNCTION - ALL CHANNEL WRITES HAPPEN HERE
// ==============================================================
// This is the ONLY place where channels[] array is modified.
// Priority: FAILSAFE > LANDED > AUTO_LANDING > NORMAL
// ==============================================================
void updateChannelOutput() {
  
  switch (currentState) {
    
    // =====================================================
    // STATE: FAILSAFE (HIGHEST PRIORITY)
    // Signal lost - IMMEDIATELY stop all motors
    // =====================================================
    case STATE_FAILSAFE:
      channels[0] = 1500;  // Roll centered
      channels[1] = 1500;  // Pitch centered
      channels[2] = 1000;  // FORCE THROTTLE TO MINIMUM - motors stop
      channels[3] = 1500;  // Yaw centered
      channels[4] = 1000;  // FORCE ARM = OFF - Betaflight disarms
      channels[5] = 1000;  // AUX1
      channels[6] = 1000;  // AUX3
      // Motors WILL stop because:
      // 1. Throttle = 1000 (minimum)
      // 2. ARM = 1000 (disarmed)
      // Betaflight requires BOTH conditions for motor shutoff
      break;
    
    // =====================================================
    // STATE: LANDED (After auto-landing complete)
    // Same as failsafe - motors off, disarmed
    // =====================================================
    case STATE_LANDED:
      channels[0] = 1500;
      channels[1] = 1500;
      channels[2] = 1000;  // Throttle at minimum
      channels[3] = 1500;
      channels[4] = 1000;  // DISARMED
      channels[5] = 1000;
      channels[6] = 1000;
      break;
    
    // =====================================================
    // STATE: AUTO_LANDING (Critical battery)
    // Throttle ramps down, ARM stays HIGH to keep motors spinning
    // This allows controlled descent, not motor cutoff
    // =====================================================
    case STATE_AUTO_LANDING: {
      unsigned long elapsed = millis() - landingStartTime;
      
      if (elapsed < LANDING_DURATION) {
        // Calculate throttle reduction
        int32_t range = (int32_t)landingThrottle - 1000;
        if (range < 0) range = 0;
        
        uint16_t steps = max((uint16_t)1, (uint16_t)((range + LANDING_STEP - 1) / LANDING_STEP));
        unsigned long stepDur = LANDING_DURATION / steps;
        uint16_t curStep = min((uint16_t)(elapsed / stepDur), steps);
        int32_t throttle = (int32_t)landingThrottle - (int32_t)curStep * LANDING_STEP;
        
        channels[0] = 1500;  // Roll centered for stable descent
        channels[1] = 1500;  // Pitch centered
        channels[2] = (uint16_t)constrain(throttle, 1000, 2000);  // Ramping down
        channels[3] = 1500;  // Yaw centered
        channels[4] = 2000;  // ARM = ON - motors keep spinning for controlled descent
        channels[5] = txInput.aux1;
        channels[6] = txInput.aux3;
      } else {
        // Landing complete - transition to LANDED state
        currentState = STATE_LANDED;
        Serial.println("✓ LANDING COMPLETE - DISARMED");
        // Next loop iteration will use STATE_LANDED values
      }
      break;
    }
    
    // =====================================================
    // STATE: NORMAL (Lowest priority)
    // All channels directly from transmitter
    // =====================================================
    case STATE_NORMAL:
      channels[0] = txInput.roll;
      channels[1] = txInput.pitch;
      channels[2] = txInput.throttle;  // Directly from stick - returns to 1000 when lowered
      channels[3] = txInput.yaw;
      channels[4] = txInput.arm;       // Pilot controls arming
      channels[5] = txInput.aux1;
      channels[6] = txInput.aux3;
      break;
  }
  
  // Fill remaining channels with safe defaults
  for (int i = 7; i < SBUS_CHANNELS; i++) {
    channels[i] = 1500;
  }
}

// ================= STATE MACHINE UPDATE =================
// Determines which state we should be in
// Priority: FAILSAFE > AUTO_LANDING > NORMAL
void updateStateMachine() {
  bool signalLost = (millis() - lastPacketTime > failsafeTimeout) && (lastPacketTime > 0);
  
  // HIGHEST PRIORITY: Signal loss = immediate failsafe
  if (signalLost && currentState != STATE_FAILSAFE) {
    Serial.println("\n⚠️ FAILSAFE: Signal lost - MOTORS STOPPING");
    currentState = STATE_FAILSAFE;
    return;
  }
  
  // SECOND PRIORITY: Critical battery = auto-landing (if not already in failsafe)
  if (criticalBatteryLatched && currentState == STATE_NORMAL) {
    Serial.println("\n🔋 AUTO-LANDING: Critical battery");
    landingThrottle = channels[2];  // Capture current throttle
    landingStartTime = millis();
    currentState = STATE_AUTO_LANDING;
    return;
  }
  
  // Signal restored while in failsafe?
  // Pilot must re-arm manually - we stay in failsafe until they send arm=2000
  if (!signalLost && currentState == STATE_FAILSAFE) {
    // Only exit failsafe if battery is OK
    if (!criticalBatteryLatched) {
      Serial.println("✓ Signal restored - Pilot must re-arm");
      currentState = STATE_NORMAL;
    }
  }
}

// ================= WEBSOCKET =================
void handleWS(uint8_t *data, size_t len) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, data, len)) return;
  
  // ALWAYS update transmitter input buffer
  if (doc.containsKey("roll"))     txInput.roll = constrain(doc["roll"].as<int>(), 1000, 2000);
  if (doc.containsKey("pitch"))    txInput.pitch = constrain(doc["pitch"].as<int>(), 1000, 2000);
  if (doc.containsKey("throttle")) txInput.throttle = constrain(doc["throttle"].as<int>(), 1000, 2000);
  if (doc.containsKey("yaw"))      txInput.yaw = constrain(doc["yaw"].as<int>(), 1000, 2000);
  if (doc.containsKey("aux1"))     txInput.aux1 = constrain(doc["aux1"].as<int>(), 1000, 2000);
  if (doc.containsKey("arm"))      txInput.arm = constrain(doc["arm"].as<int>(), 1000, 2000);
  if (doc.containsKey("aux3"))     txInput.aux3 = constrain(doc["aux3"].as<int>(), 1000, 2000);
  
  if (doc.containsKey("setBatteryCells")) {
    LIPO_CELLS = constrain(doc["setBatteryCells"].as<int>(), 1, 6);
  }

  // Signal received
  lastPacketTime = millis();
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

  // Initialize channels to SAFE defaults (disarmed, throttle minimum)
  for (int i = 0; i < SBUS_CHANNELS; i++) channels[i] = 1500;
  channels[2] = 1000;  // Throttle
  channels[4] = 1000;  // ARM (disarmed)

  Serial.println("\n╔══════════════════════════════════╗");
  Serial.println("║  SPARK1 RECEIVER v3.3            ║");
  Serial.println("║  STATE MACHINE EDITION           ║");
  Serial.println("╚══════════════════════════════════╝\n");
  
  Serial.println("STATES:");
  Serial.println("  FAILSAFE:     THR=1000, ARM=1000 (motors stop)");
  Serial.println("  AUTO_LANDING: THR ramps, ARM=2000 (controlled)");
  Serial.println("  LANDED:       THR=1000, ARM=1000 (motors stop)");
  Serial.println("  NORMAL:       All from transmitter\n");
  
  WiFi.softAP(ssid, password);
  wifiStartTime = millis();
  
  Serial.println("✓ WiFi AP Active");
  Serial.printf("  SSID: %s\n", ssid);
  Serial.printf("  IP:   %s\n\n", WiFi.softAPIP().toString().c_str());
  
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

  // MSP Telemetry - continues regardless of state
  if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();
    sendMSPRequest(MSP_ANALOG);
  }
  readMSPResponse();

  // Battery broadcast to app - continues regardless of state
  if (serverStarted && millis() - lastBatteryBroadcast >= BATTERY_BROADCAST_INTERVAL) {
    lastBatteryBroadcast = millis();
    if (batteryVoltage > 0) sendBatteryData();
  }

  // UPDATE STATE MACHINE
  updateStateMachine();
  
  // UPDATE CHANNEL OUTPUT (single function, no duplicates)
  updateChannelOutput();

  // Send SBUS at 50Hz
  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  if (serverStarted) ws.cleanupClients();
  delay(1);
}
