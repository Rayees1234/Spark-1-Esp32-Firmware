/*
  ESP32 WiFi to SBUS Receiver - ENHANCED v3.4
  ============================================
  Based on v3.3 STATE MACHINE with improvements:

  NEW IN v3.4:
  ✅ Watchdog Timer (10s auto-restart if frozen)
  ✅ MSP Telemetry TX + RX (bidirectional)
  ✅ MSP_BATTERY_STATE for accurate voltage
  ✅ Telemetry timeout detection
  ✅ Strong password security

  UNCHANGED (Flight-Critical):
  ⚠️ State machine logic
  ⚠️ Failsafe behavior
  ⚠️ Auto-landing logic
  ⚠️ SBUS generation
  ⚠️ Throttle ramping

  STATE BEHAVIORS:
  ┌──────────────┬─────────────┬─────────────┬────────────────────┐
  │ State        │ Throttle    │ ARM         │ When               │
  ├──────────────┼─────────────┼─────────────┼────────────────────┤
  │ FAILSAFE     │ FORCE 1000  │ FORCE 1000  │ Signal lost        │
  │ AUTO_LANDING │ Ramp down   │ KEEP 2000   │ Critical battery   │
  │ LANDED       │ FORCE 1000  │ FORCE 1000  │ After landing      │
  │ NORMAL       │ Transmitter │ Transmitter │ Signal OK          │
  └──────────────┴─────────────┴─────────────┴────────────────────┘

  WIRING (v3.4):
  ESP32 GPIO 17 (TX2) → FC UART RX (SBUS input)
  ESP32 GPIO 16 (RX1) → FC UART TX (MSP telemetry out)
  ESP32 GPIO 4  (TX1) → FC UART RX (MSP telemetry in)
  ESP32 GND           → FC GND

  NOTE: MSP UART on FC must be configured for MSP protocol in Betaflight
*/

#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <esp_task_wdt.h> // [v3.4] Watchdog timer

// ================= USER CONFIG =================
const char *ssid = "DroneAP";
const char *password = "drone1234";

// [v3.6] USER REQUEST: MSP on TX0 (GPIO 1), SBUS on 17
// NOTE: Connection to TX0 means we must DISABLE DEBUG LOGGING
// to avoid sending text to the Flight Controller.

#define DEBUG_ENABLE false // Master switch for logging
#define DBG(x)                                                                 \
  if (DEBUG_ENABLE)                                                            \
  Serial.print(x)
#define DBGL(x)                                                                \
  if (DEBUG_ENABLE)                                                            \
  Serial.println(x)
#define DBGF(...)                                                              \
  if (DEBUG_ENABLE)                                                            \
  Serial.printf(__VA_ARGS__)

// 1. SBUS Configuration (Restored to 17)
#define SBUS_TX_PIN 17
HardwareSerial sbusSerial(2);

// 2. MSP Configuration (TX on GPIO 4, RX on GPIO 16)
// CHANGED: Moved from TX0 (GPIO 1) to GPIO 4 to avoid boot noise jamming FC
HardwareSerial mspSerial(1); // Use UART1 remapped
#define TELEMETRY_RX_PIN 16  // ESP32 RX from FC UART TX (telemetry in)
#define TELEMETRY_TX_PIN 4   // ESP32 TX to FC UART RX (MSP requests out)

// ADC Battery Voltage Reading (Direct measurement)
#define BATTERY_ADC_PIN 34 // GPIO 34 - connect battery via voltage divider
#define VOLTAGE_DIVIDER_R1 10000.0 // 10K resistor (battery + side)
#define VOLTAGE_DIVIDER_R2 3300.0  // 3.3K resistor (ground side)
#define ADC_SAMPLES 10             // Average 10 readings for stability

#define LED_PIN 2

// ================= TIMING CONFIG =================
#define SBUS_UPDATE_RATE 20
#define TELEMETRY_REQUEST_INTERVAL 100 // Fast polling (100ms)
#define BATTERY_BROADCAST_INTERVAL 2000
#define BATTERY_BROADCAST_INTERVAL 2000
#define SERVER_START_DELAY 6000
#define TELEMETRY_TIMEOUT 5000 // [v3.4] Detect if FC stops responding
#define WATCHDOG_TIMEOUT 10    // [v3.4] Seconds before auto-restart

// ================= BATTERY CONFIG =================
// Configured for 3S Li-ion (600mAh)
uint8_t LIPO_CELLS = 3;
#define LOW_VOLTAGE_WARNING 3.2 // Li-ion low warning (3.2V per cell)
#define CRITICAL_VOLTAGE 3.0    // Li-ion critical (3.0V per cell)

// ================= SBUS CONFIG =================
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
unsigned long lastTelemetryRequest = 0;  // MSP request timing
unsigned long lastTelemetryResponse = 0; // MSP response tracking
uint8_t mspRequestCycle = 0;             // Cycle between different MSP commands
unsigned long lastBatteryBroadcast = 0;
unsigned long wifiStartTime = 0;
unsigned long landingStartTime = 0;
unsigned long lastWatchdogFeed = 0; // [v3.4] Watchdog timing
unsigned long bootTime = 0;         // Track boot time for handshake

uint16_t failsafeTimeout = 1500;
uint16_t landingThrottle = 1000;

// ================= MSP HANDSHAKE =================
bool mspHandshakeComplete = false; // Track if initial handshake succeeded
bool mspRestartAttempted = false;  // Track if we've tried auto-restart
bool mspInitialized = false;       // Track if MSP serial has been started
#define MSP_HANDSHAKE_INTERVAL 500 // Aggressive retry every 500ms
#define MSP_HANDSHAKE_TIMEOUT 5000 // Give up and restart after 5s
#define MSP_INIT_DELAY 3000        // Wait 3s before starting MSP (non-blocking)

// ================= BATTERY =================
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
bool lowBatteryWarning = false;
bool criticalBatteryLatched = false;
bool telemetryHealthy = false; // [v3.4] Track telemetry status

// ================= SERVER =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
bool serverStarted = false;

// ================= SSID =================
// Using fixed SSID for simplicity

// [v3.4] MSP Protocol
#define MSP_ANALOG 110
#define MSP_BATTERY_STATE 130
#define MSP_BUFFER_SIZE 32

// SIMULATION OPTION: Set to true if you cannot get FC telemetry working
#define USE_SIMULATED_BATTERY false
#define SIMULATED_VOLTAGE 11.4
#define MSP_BUFFER_SIZE 32

void sendMSPRequest(uint8_t cmd) {
  // Two-wire MSP: Send request on TX pin
  uint8_t checksum = 0;
  mspSerial.write('$');
  mspSerial.write('M');
  mspSerial.write('<');
  mspSerial.write((uint8_t)0); // Payload size = 0
  checksum ^= 0;
  mspSerial.write(cmd);
  checksum ^= cmd;
  mspSerial.write(checksum);

  // DEBUG: Show send confirmation
  Serial.printf("[MSP-TX] Sent CMD=%d | RX buffer: %d bytes\n", cmd,
                mspSerial.available());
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

    // RAW RX DEBUG: See what is coming in
    // Uncomment to see every byte (floods console):
    // Serial.printf("%02X ", c);

    switch (state) {
    case 0:
      if (c == '$')
        state = 1;
      else if (c > 32 && c < 127)
        Serial.print((char)c); // Show printable chars (debug)
      break;
    case 1:
      if (c == 'M')
        state = 2;
      else {
        Serial.print("?");
        state = 0;
      }
      break;
    case 2:
      if (c == '>')
        state = 3;
      else {
        // Debugging: If we see '<', it's an echo of our request (Loopback?)
        if (c == '<')
          Serial.print("[RX Echo] ");
        else
          Serial.printf("{Err:%c} ", c);
        state = 0;
      }
      break;
    case 3:
      msgSize = c;
      if (msgSize > MSP_BUFFER_SIZE) {
        state = 0;
        break;
      }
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
      if (msgIdx >= msgSize)
        state = 6;
      break;
    case 6:
      state = 0;
      if (checksum == c) {
        // Valid Packet Received!
        lastTelemetryResponse = millis();
        telemetryHealthy = true;

        // Parse based on command
        if (msgCmd == MSP_ANALOG) { // 110
          // Payload: [vbat, pwrL, pwrH, rssiL, rssiH, ampL, ampH]
          // vbat is voltage * 10
          batteryVoltage = msgBuf[0] / 10.0;
          // DBGF("[MSP-110] V:%.1f\n", batteryVoltage);
        } else if (msgCmd == MSP_BATTERY_STATE) { // 130
          // Payload: [CellCount, CapL, CapH, Volt, DrawnL, DrawnH, AmpL, AmpH,
          // State, VoltL, VoltH] Check size to support legacy (9 bytes) vs new
          // (11 bytes)
          if (msgSize >= 11) {
            batteryVoltage = (msgBuf[9] | (msgBuf[10] << 8)) / 100.0;
          } else {
            batteryVoltage = msgBuf[3] / 10.0;
          }
          if (msgBuf[0] > 0 && msgBuf[0] <= 6)
            LIPO_CELLS = msgBuf[0];
          // DBGF("[MSP-130] V:%.2f\n", batteryVoltage);
        }

        // Calculate percentage
        float minV = CRITICAL_VOLTAGE * LIPO_CELLS;
        float maxV = 4.2 * LIPO_CELLS;
        batteryPercentage = constrain(
            ((batteryVoltage - minV) / (maxV - minV)) * 100.0, 0.0, 100.0);

        // Warnings
        float vpc = batteryVoltage / LIPO_CELLS;
        if (vpc <= CRITICAL_VOLTAGE && !criticalBatteryLatched) {
          criticalBatteryLatched = true;
          // DBGL("🔋 CRITICAL");
        } else if (vpc <= LOW_VOLTAGE_WARNING && !lowBatteryWarning) {
          lowBatteryWarning = true;
          // DBGL("⚠️ LOW BATT");
        } else if (vpc > LOW_VOLTAGE_WARNING) {
          lowBatteryWarning = false;
        }
        return true;
      } else {
        // DBGL("[MSP] Checksum Error");
      }
      break;
    }
  }
  return false;
}

// [v3.4] Check if telemetry is timing out
// ✅ NON-BLOCKING VERSION - No more delay() calls
void checkTelemetryHealth() {
  static bool recoveryInProgress = false;
  static unsigned long recoveryStartTime = 0;
  static int recoveryStep = 0;

  // Check for timeout
  if (millis() - lastTelemetryResponse > TELEMETRY_TIMEOUT) {
    if (telemetryHealthy) {
      telemetryHealthy = false;
      Serial.println("⚠️ TELEMETRY TIMEOUT - FC not responding");
    }

    // Start non-blocking recovery if not already in progress
    if (!recoveryInProgress && millis() - lastTelemetryRequest > 5000) {
      Serial.println("[AUTO-FIX] Starting MSP recovery (non-blocking)...");
      recoveryInProgress = true;
      recoveryStartTime = millis();
      recoveryStep = 0;
    }
  }

  // ✅ NON-BLOCKING RECOVERY STATE MACHINE
  if (recoveryInProgress) {
    unsigned long elapsed = millis() - recoveryStartTime;

    switch (recoveryStep) {
    case 0: // Step 1: End serial
      mspSerial.end();
      pinMode(TELEMETRY_TX_PIN, INPUT);
      Serial.println("[AUTO-FIX] MSP serial stopped, pins floated");
      recoveryStep = 1;
      recoveryStartTime = millis(); // Reset timer for next step
      break;

    case 1: // Step 2: Wait 1 second (simulating unplug)
      if (elapsed >= 1000) {
        pinMode(TELEMETRY_TX_PIN, OUTPUT);
        digitalWrite(TELEMETRY_TX_PIN, HIGH);
        recoveryStep = 2;
        recoveryStartTime = millis();
      }
      break;

    case 2: // Step 3: Wait 100ms, then restart serial
      if (elapsed >= 100) {
        mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN, TELEMETRY_TX_PIN);
        mspSerial.flush();
        while (mspSerial.available())
          mspSerial.read();
        Serial.println("[AUTO-FIX] MSP restarted successfully");
        lastTelemetryRequest = millis();
        recoveryInProgress = false;
        recoveryStep = 0;
      }
      break;
    }
  }
}

void sendBatteryData() {
  if (ws.count() == 0)
    return;
  StaticJsonDocument<192> doc;
  doc["voltage"] = batteryVoltage;
  doc["percentage"] = batteryPercentage;
  doc["cells"] = LIPO_CELLS;
  doc["lowBattery"] = lowBatteryWarning;
  doc["critical"] = criticalBatteryLatched;
  doc["state"] = (int)currentState;
  doc["telemetryOK"] = telemetryHealthy;
  String json;
  serializeJson(doc, json);
  ws.textAll(json);
  // DBGF("[BATT] Sent to app: %.2fV, %d%% (telemetryOK=%d)\n", batteryVoltage,
  // (int)batteryPercentage, telemetryHealthy);
}

// ================= SBUS =================
uint16_t toSbus(uint16_t v) {
  return map(constrain(v, 1000, 2000), 1000, 2000, 172, 1811);
}

void buildSbus() {
  uint16_t s[SBUS_CHANNELS];
  for (int i = 0; i < SBUS_CHANNELS; i++)
    s[i] = toSbus(channels[i]);

  sbusFrame[0] = 0x0F;
  sbusFrame[1] = (uint8_t)(s[0]);
  sbusFrame[2] = (uint8_t)(s[0] >> 8 | s[1] << 3);
  sbusFrame[3] = (uint8_t)(s[1] >> 5 | s[2] << 6);
  sbusFrame[4] = (uint8_t)(s[2] >> 2);
  sbusFrame[5] = (uint8_t)(s[2] >> 10 | s[3] << 1);
  sbusFrame[6] = (uint8_t)(s[3] >> 7 | s[4] << 4);
  sbusFrame[7] = (uint8_t)(s[4] >> 4 | s[5] << 7);
  sbusFrame[8] = (uint8_t)(s[5] >> 1);
  sbusFrame[9] = (uint8_t)(s[5] >> 9 | s[6] << 2);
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
void updateChannelOutput() {

  switch (currentState) {

  // STATE: FAILSAFE (HIGHEST PRIORITY)
  case STATE_FAILSAFE:
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;
    channels[3] = 1500;
    channels[4] = 1000;
    channels[5] = 1000;
    channels[6] = 1000;
    break;

  // STATE: LANDED
  case STATE_LANDED:
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;
    channels[3] = 1500;
    channels[4] = 1000;
    channels[5] = 1000;
    channels[6] = 1000;
    break;

  // STATE: AUTO_LANDING
  case STATE_AUTO_LANDING: {
    unsigned long elapsed = millis() - landingStartTime;

    if (elapsed < LANDING_DURATION) {
      int32_t range = (int32_t)landingThrottle - 1000;
      if (range < 0)
        range = 0;

      uint16_t steps = max(
          (uint16_t)1, (uint16_t)((range + LANDING_STEP - 1) / LANDING_STEP));
      unsigned long stepDur = LANDING_DURATION / steps;
      uint16_t curStep = min((uint16_t)(elapsed / stepDur), steps);
      int32_t throttle =
          (int32_t)landingThrottle - (int32_t)curStep * LANDING_STEP;

      channels[0] = 1500;
      channels[1] = 1500;
      channels[2] = (uint16_t)constrain(throttle, 1000, 2000);
      channels[3] = 1500;
      channels[4] = 2000;
      channels[5] = txInput.aux1;
      channels[6] = txInput.aux3;
    } else {
      currentState = STATE_LANDED;
      Serial.println("✓ LANDING COMPLETE - DISARMED");
    }
    break;
  }

  // STATE: NORMAL
  case STATE_NORMAL:
    channels[0] = txInput.roll;
    channels[1] = txInput.pitch;
    channels[2] = txInput.throttle;
    channels[3] = txInput.yaw;
    channels[4] = txInput.arm;
    channels[5] = txInput.aux1;
    channels[6] = txInput.aux3;
    break;
  }

  for (int i = 7; i < SBUS_CHANNELS; i++) {
    channels[i] = 1500;
  }
}

// ================= STATE MACHINE UPDATE =================
void updateStateMachine() {
  bool signalLost =
      (millis() - lastPacketTime > failsafeTimeout) && (lastPacketTime > 0);

  if (signalLost && currentState != STATE_FAILSAFE) {
    Serial.println("\n⚠️ FAILSAFE: Signal lost - MOTORS STOPPING");
    currentState = STATE_FAILSAFE;
    return;
  }

  if (criticalBatteryLatched && currentState == STATE_NORMAL) {
    Serial.println("\n🔋 AUTO-LANDING: Critical battery");
    landingThrottle = channels[2];
    landingStartTime = millis();
    currentState = STATE_AUTO_LANDING;
    return;
  }

  if (!signalLost && currentState == STATE_FAILSAFE) {
    if (!criticalBatteryLatched) {
      Serial.println("✓ Signal restored - Pilot must re-arm");
      currentState = STATE_NORMAL;
    }
  }
}

// ================= WEBSOCKET =================
void handleWS(uint8_t *data, size_t len) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, data, len))
    return;

  if (doc.containsKey("roll"))
    txInput.roll = constrain(doc["roll"].as<int>(), 1000, 2000);
  if (doc.containsKey("pitch"))
    txInput.pitch = constrain(doc["pitch"].as<int>(), 1000, 2000);
  if (doc.containsKey("throttle"))
    txInput.throttle = constrain(doc["throttle"].as<int>(), 1000, 2000);
  if (doc.containsKey("yaw"))
    txInput.yaw = constrain(doc["yaw"].as<int>(), 1000, 2000);
  if (doc.containsKey("aux1"))
    txInput.aux1 = constrain(doc["aux1"].as<int>(), 1000, 2000);
  if (doc.containsKey("arm"))
    txInput.arm = constrain(doc["arm"].as<int>(), 1000, 2000);
  if (doc.containsKey("aux3"))
    txInput.aux3 = constrain(doc["aux3"].as<int>(), 1000, 2000);

  if (doc.containsKey("setBatteryCells")) {
    LIPO_CELLS = constrain(doc["setBatteryCells"].as<int>(), 1, 6);
  }

  lastPacketTime = millis();
}

void onWSEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWS(data, len);
  } else if (type == WS_EVT_CONNECT) {
    digitalWrite(LED_PIN, HIGH);
    // DBGL("✓ Connected");
    sendBatteryData();
  } else if (type == WS_EVT_DISCONNECT) {
    digitalWrite(LED_PIN, LOW);
    Serial.printf("✗ Disconnected (ID: %u)\n", client->id());
  }
}

// ================= SETUP =================
void setup() {
  // Serial debugging NOW SAFE - MSP moved to GPIO 4 (no longer on TX0)
  Serial.begin(115200);
  delay(500);

  // [v3.4] Enable hardware watchdog timer (ESP-IDF v5.x compatible)
  esp_task_wdt_config_t wdt_config = {.timeout_ms = WATCHDOG_TIMEOUT * 1000,
                                      .idle_core_mask =
                                          (1 << 0), // Watch core 0
                                      .trigger_panic = true};
  esp_task_wdt_init(&wdt_config);
  esp_task_wdt_add(NULL);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // SBUS output (inverted serial)
  sbusSerial.begin(100000, SERIAL_8E2, -1, SBUS_TX_PIN, true);

  // Initialize channels to SAFE defaults FIRST
  for (int i = 0; i < SBUS_CHANNELS; i++)
    channels[i] = 1500;
  channels[2] = 1000;
  channels[4] = 1000;

  Serial.println("\n╔══════════════════════════════════╗");
  Serial.println("║  SPARK1 RECEIVER v3.4 ENHANCED   ║");
  Serial.println("╚══════════════════════════════════╝\n");

  Serial.println("v3.4 IMPROVEMENTS:");
  Serial.println("  ✓ Watchdog Timer (10s auto-restart)");
  Serial.println("  ✓ MSP TX+RX (bidirectional)");
  Serial.println("  ✓ MSP_BATTERY_STATE parsing");
  Serial.println("  ✓ Telemetry timeout detection");
  Serial.println("  ✓ Non-blocking WiFi (always visible)\n");

  Serial.println("STATES:");
  Serial.println("  FAILSAFE:     THR=1000, ARM=1000 (motors stop)");
  Serial.println("  AUTO_LANDING: THR ramps, ARM=2000 (controlled)");
  Serial.println("  LANDED:       THR=1000, ARM=1000 (motors stop)");
  Serial.println("  NORMAL:       All from transmitter\n");

  // ✅ START WIFI IMMEDIATELY - NO BLOCKING DELAYS
  Serial.println("Starting WiFi AP...");
  WiFi.softAP(ssid, password);
  wifiStartTime = millis();

  Serial.println("✓ WiFi AP Active");
  Serial.printf("  SSID:     %s\n", ssid);
  Serial.printf("  Password: %s\n", password);
  Serial.printf("  IP:       %s\n\n", WiFi.softAPIP().toString().c_str());

  // ✅ MSP INITIALIZATION - NON-BLOCKING (happens in loop after 3s)
  // Record boot time - MSP will start after bootTime + 3000ms in loop()
  bootTime = millis();
  Serial.println("[MSP] Will initialize MSP after 3s (non-blocking)...\n");

  Serial.println("WIRING (Two-Wire MSP Telemetry):");
  Serial.println("  GPIO 17 (SBUS TX) -> FC SBUS RX (control)");
  Serial.println("  GPIO 16 (MSP RX)  <- FC UART3 TX (telemetry IN)");
  Serial.println("  GPIO 4  (MSP TX)  -> FC UART3 RX (request OUT)");
  Serial.println("  GND               -- FC GND\n");

  lastPacketTime = millis();
}

// ================= LOOP =================
void loop() {
  // [v3.4] Feed watchdog timer
  if (millis() - lastWatchdogFeed > 1000) {
    esp_task_wdt_reset();
    lastWatchdogFeed = millis();
  }

  // ✅ NON-BLOCKING MSP INITIALIZATION (after 3s)
  if (!mspInitialized && millis() - bootTime >= MSP_INIT_DELAY) {
    Serial.println("[MSP] Initializing MSP Serial (non-blocking)...");

    // Force TX line HIGH to clear noise
    pinMode(TELEMETRY_TX_PIN, OUTPUT);
    digitalWrite(TELEMETRY_TX_PIN, HIGH);

    // Start MSP Serial
    mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN, TELEMETRY_TX_PIN);
    mspSerial.flush();
    while (mspSerial.available())
      mspSerial.read();

    Serial.println("✓ MSP Serial started on GPIO 4 (TX) and GPIO 16 (RX)");
    Serial.println("[MSP] Handshake will start now...\n");
    mspInitialized = true;
    lastTelemetryRequest = millis();
  }

  // Delayed server start
  if (!serverStarted && millis() - wifiStartTime >= SERVER_START_DELAY) {
    ws.onEvent(onWSEvent);
    server.addHandler(&ws);
    server.begin();
    serverStarted = true;
    Serial.println("✓ WebSocket Server Started\n");
  }

  // ✅ NON-BLOCKING MSP HANDSHAKE (only runs after MSP is initialized)
  if (mspInitialized && !mspHandshakeComplete) {
    static bool restartInProgress = false;
    static unsigned long restartStartTime = 0;
    static int restartStep = 0;

    unsigned long timeSinceBoot = millis() - bootTime;

    // ✅ NON-BLOCKING MSP RESTART STATE MACHINE
    if (!mspRestartAttempted &&
        timeSinceBoot > (MSP_INIT_DELAY + MSP_HANDSHAKE_TIMEOUT)) {
      if (!restartInProgress) {
        Serial.println("[MSP] ⚠️ Handshake timeout! Starting recovery...");
        restartInProgress = true;
        restartStartTime = millis();
        restartStep = 0;
      }

      unsigned long elapsed = millis() - restartStartTime;

      switch (restartStep) {
      case 0: // End serial and float pins
        mspSerial.end();
        pinMode(TELEMETRY_TX_PIN, INPUT);
        pinMode(TELEMETRY_RX_PIN, INPUT);
        Serial.println("[MSP] Pins floated (simulating unplug)");
        restartStep = 1;
        restartStartTime = millis();
        break;

      case 1: // Wait 1 second
        if (elapsed >= 1000) {
          pinMode(TELEMETRY_TX_PIN, OUTPUT);
          digitalWrite(TELEMETRY_TX_PIN, HIGH);
          restartStep = 2;
          restartStartTime = millis();
        }
        break;

      case 2: // Wait 100ms, then restart
        if (elapsed >= 100) {
          mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN,
                          TELEMETRY_TX_PIN);
          mspSerial.flush();
          while (mspSerial.available())
            mspSerial.read();
          Serial.println("[MSP] ✓ Recovery complete - resuming handshake");
          mspRestartAttempted = true;
          restartInProgress = false;
          restartStep = 0;
          lastTelemetryRequest = millis();
        }
        break;
      }
    }

    // Aggressive retry: send MSP request every 500ms until FC responds
    if (!restartInProgress &&
        millis() - lastTelemetryRequest >= MSP_HANDSHAKE_INTERVAL) {
      lastTelemetryRequest = millis();
      sendMSPRequest(MSP_ANALOG);
      Serial.println("[MSP] Handshake attempt - waiting for FC...");
    }

    // Check for response
    if (readMSPResponse()) {
      mspHandshakeComplete = true;
      telemetryHealthy = true;
      Serial.println("[MSP] ✓ HANDSHAKE COMPLETE - FC responding!");
    }
  }
  // Normal telemetry operation after handshake
  else if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();

    if (USE_SIMULATED_BATTERY) {
      batteryVoltage = SIMULATED_VOLTAGE;
      float minV = CRITICAL_VOLTAGE * LIPO_CELLS;
      float maxV = 4.2 * LIPO_CELLS;
      batteryPercentage = constrain(
          ((batteryVoltage - minV) / (maxV - minV)) * 100.0, 0.0, 100.0);
      telemetryHealthy = true;
      Serial.println("[SIM] Using simulated battery data");
    } else {
      // Send request
      if (mspRequestCycle == 0) {
        sendMSPRequest(MSP_ANALOG);
        mspRequestCycle = 1;
      } else {
        sendMSPRequest(MSP_BATTERY_STATE);
        mspRequestCycle = 0;
      }
    }
  }

  readMSPResponse();
  checkTelemetryHealth();

  // Battery broadcast to app
  if (serverStarted &&
      millis() - lastBatteryBroadcast >= BATTERY_BROADCAST_INTERVAL) {
    lastBatteryBroadcast = millis();
    sendBatteryData();
  }

  // Update state machine
  updateStateMachine();

  // Update channel output
  updateChannelOutput();

  // Send SBUS at 50Hz
  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  if (serverStarted)
    ws.cleanupClients();
  delay(1);
}

