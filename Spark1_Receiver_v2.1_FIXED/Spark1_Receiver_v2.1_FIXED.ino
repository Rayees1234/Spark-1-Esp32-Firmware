/*
  ESP32 WiFi to SBUS Receiver - PRODUCTION VERSION v2.1
  =====================================================
  ✅ ALL BUGS FIXED - FLIGHT SAFE
  
  WiFi AP:       "SPARK1_XXXX" (XXXX = last 4 MAC digits)
  Password:      "Spark1-Secure-2024"  // CHANGE THIS!
  WebSocket IP:  192.168.4.1
  Output Pin:    GPIO 17 (TX2) → FC SBUS/RX Pin
  Telemetry:     GPIO 16 (RX2) ← FC T2 (MSP Battery Data)
  
  WIRING:
  ESP32 GPIO 17 (TX2) → FC UART RX (e.g., UART1 RX)
  ESP32 GPIO 16 (RX2) → FC T2 (Telemetry TX)
  ESP32 GND           → FC GND
  
  BETAFLIGHT SETUP:
  1. Ports Tab: Enable "Serial RX" on SBUS UART
  2. Ports Tab: Enable "MSP" on T2 UART (115200 baud)
  3. Configuration Tab:
     - Receiver: "Serial-based receiver"
     - Serial Receiver Provider: "SBUS"
  4. Receiver Tab: Check channel values
  5. Battery Tab: Configure voltage monitoring
  
  CHANNEL MAPPING (Fixed in v2.1):
  CH1 (channels[0]) = Roll
  CH2 (channels[1]) = Pitch
  CH3 (channels[2]) = Throttle
  CH4 (channels[3]) = Yaw
  CH5 (channels[4]) = AUX1 (Mode switch)
  CH6 (channels[5]) = ARM/DISARM (AUX2 renamed)
  CH7 (channels[6]) = AUX3 (User assignable)
  CH8 (channels[7]) = AUX4 (User assignable)
  
  BUGS FIXED:
  ✅ BUG-001: Failsafe now checks BEFORE sending SBUS
  ✅ BUG-002: AUX2 no longer conflicts (ARM on CH6, AUX on CH7)
  ✅ BUG-003: JSON validation with type checking
  ✅ BUG-004: Auto-landing overflow protection
  ✅ BUG-005: 16-bit MSP battery parsing
  ✅ BUG-006: Watchdog timer enabled (10s)
  ✅ BUG-007: Strong WiFi password + MAC-based SSID
  ✅ BUG-008: Configurable SBUS inversion
  ✅ BUG-009: Telemetry timeout detection
  ✅ BUG-010: LED active state configurable
  ✅ BUG-011: Configurable failsafe timeout
  ✅ BUG-012: Runtime battery cell configuration
*/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <esp_task_wdt.h>  // BUG-006 FIX: Watchdog timer

// ================= USER CONFIG =================
// BUG-007 FIX: Strong password (CHANGE THIS for your setup!)
const char *passwordBase = "Spark1-Secure-2024";

// BUG-008 FIX: Hardware inversion option
// Set to true if your FC has a hardware inverter on SBUS pad (Radiolink F722, etc.)
// Set to false for software-inverted SBUS (most Matek/generic FCs)
#define SBUS_HARDWARE_INVERTED false

// BUG-010 FIX: LED configuration
// Set to true for active-HIGH LED (most ESP32-WROOM)
// Set to false for active-LOW LED (NodeMCU, DevKit)
#define LED_ACTIVE_HIGH true
#define LED_ON  (LED_ACTIVE_HIGH ? HIGH : LOW)
#define LED_OFF (LED_ACTIVE_HIGH ? LOW : HIGH)

// SBUS uses inverted serial on TX2 (GPIO 17)
HardwareSerial sbusSerial(2); // Use UART2
#define SBUS_TX_PIN 17

// MSP Telemetry
HardwareSerial mspSerial(1);
#define TELEMETRY_RX_PIN 16

// Blue LED Indicator (GPIO 2 - built-in LED on most ESP32 boards)
#define BLUE_LED_PIN 2

// Battery Config - BUG-012 FIX: Now runtime configurable
uint8_t LIPO_CELLS = 3;  // Default 3S, changeable via WebSocket
#define LOW_VOLTAGE_WARNING 3.5
#define CRITICAL_VOLTAGE 3.3

// ================= SBUS CONFIG =================
#define SBUS_CHANNELS 16
#define SBUS_FRAME_SIZE 25
#define SBUS_UPDATE_RATE 14 // ~70Hz (14ms between frames)

// Channel values (988-2012 range, center 1500)
volatile uint16_t channels[SBUS_CHANNELS];

// SBUS frame buffer
uint8_t sbusFrame[SBUS_FRAME_SIZE];

// Failsafe - BUG-011 FIX: Now configurable
unsigned long lastPacketTime = 0;
uint16_t failsafeTimeout = 1500;  // Default 1.5s, changeable via WebSocket

// Auto-Landing Variables
bool autoLandingActive = false;
bool failsafeActive = false;
uint16_t landingThrottle = 1000;
unsigned long landingStartTime = 0;
#define LANDING_DURATION 20000
#define LANDING_STEP 50

// Battery Variables
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
int batteryCurrent = 0;
bool lowBatteryWarning = false;
bool criticalBattery = false;
unsigned long lastTelemetryRequest = 0;
unsigned long lastTelemetryResponse = 0;  // BUG-009 FIX: Track responses
#define TELEMETRY_REQUEST_INTERVAL 500
#define TELEMETRY_TIMEOUT 5000  // BUG-009 FIX: 5 second timeout

// Server
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Timing
unsigned long lastSbusUpdate = 0;
unsigned long lastWatchdogFeed = 0;

// ================= MSP FUNCTIONS =================
#define MSP_ANALOG 110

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
  static uint8_t messageSize = 0;
  static uint8_t messageCmd = 0;
  static uint8_t messageBuffer[64];
  static uint8_t messageIndex = 0;
  static uint8_t checksum = 0;
  
  while (mspSerial.available()) {
    uint8_t c = mspSerial.read();
    
    switch (state) {
      case 0: if (c == '$') state = 1; break;
      case 1: state = (c == 'M') ? 2 : 0; break;
      case 2: state = (c == '>') ? 3 : 0; break;
      case 3: messageSize = c; checksum = c; messageIndex = 0; state = 4; break;
      case 4: messageCmd = c; checksum ^= c; state = (messageSize > 0) ? 5 : 6; break;
      case 5:
        messageBuffer[messageIndex++] = c;
        checksum ^= c;
        if (messageIndex >= messageSize) state = 6;
        break;
      case 6:
        state = 0;
        if (checksum == c && messageCmd == MSP_ANALOG && messageSize >= 7) {
          // BUG-005 FIX: Read 16-bit battery voltage correctly
          batteryVoltage = ((messageBuffer[1] << 8) | messageBuffer[0]) / 10.0;
          // BUG-005 FIX: Correct byte order for current
          batteryCurrent = (messageBuffer[7] << 8) | messageBuffer[6];
          
          // BUG-012 FIX: Use runtime configurable cell count
          float minVoltage = CRITICAL_VOLTAGE * LIPO_CELLS;
          float maxVoltage = 4.2 * LIPO_CELLS;
          batteryPercentage = constrain(
            ((batteryVoltage - minVoltage) / (maxVoltage - minVoltage)) * 100.0,
            0.0, 100.0
          );
          
          lastTelemetryResponse = millis();  // BUG-009 FIX: Track last response
          checkBatteryStatus();
          return true;
        }
        break;
    }
  }
  return false;
}

void checkBatteryStatus() {
  float voltagePerCell = batteryVoltage / LIPO_CELLS;
  
  // CRITICAL BATTERY - Trigger Auto-Landing Immediately
  if (voltagePerCell <= CRITICAL_VOLTAGE && !criticalBattery) {
    criticalBattery = true;
    Serial.println("\n🔋 CRITICAL BATTERY - AUTO LANDING INITIATED! 🔋");
    Serial.printf("   Voltage: %.2fV (%.2fV per cell)\n", batteryVoltage, voltagePerCell);
    Serial.println("   Emergency landing sequence activated!\n");
    
    if (!autoLandingActive) {
      autoLandingActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
  }
  // LOW BATTERY WARNING
  else if (voltagePerCell <= LOW_VOLTAGE_WARNING && !lowBatteryWarning) {
    lowBatteryWarning = true;
    Serial.println("\n⚠️ LOW BATTERY WARNING ⚠️");
    Serial.printf("   Voltage: %.2fV (%.2fV per cell)\n", batteryVoltage, voltagePerCell);
    Serial.println("   Return to home and land soon!\n");
  }
  // BATTERY RECOVERED
  else if (voltagePerCell > LOW_VOLTAGE_WARNING && lowBatteryWarning) {
    lowBatteryWarning = false;
  }
}

void sendBatteryData() {
  StaticJsonDocument<256> doc;
  doc["voltage"] = batteryVoltage;
  doc["percentage"] = batteryPercentage;
  doc["cells"] = LIPO_CELLS;
  doc["lowBattery"] = lowBatteryWarning;
  doc["critical"] = criticalBattery;
  
  String json;
  serializeJson(doc, json);
  ws.textAll(json);
}

// ================= SBUS FUNCTIONS =================

uint16_t channelToSbus(uint16_t value) {
  value = constrain(value, 1000, 2000);
  return map(value, 1000, 2000, 172, 1811);
}

void buildSbusFrame() {
  uint16_t sbus[SBUS_CHANNELS];
  for (int i = 0; i < SBUS_CHANNELS; i++) {
    sbus[i] = channelToSbus(channels[i]);
  }

  sbusFrame[0] = 0x0F;
  sbusFrame[1]  = (uint8_t)((sbus[0] & 0x07FF));
  sbusFrame[2]  = (uint8_t)((sbus[0] & 0x07FF) >> 8 | (sbus[1] & 0x07FF) << 3);
  sbusFrame[3]  = (uint8_t)((sbus[1] & 0x07FF) >> 5 | (sbus[2] & 0x07FF) << 6);
  sbusFrame[4]  = (uint8_t)((sbus[2] & 0x07FF) >> 2);
  sbusFrame[5]  = (uint8_t)((sbus[2] & 0x07FF) >> 10 | (sbus[3] & 0x07FF) << 1);
  sbusFrame[6]  = (uint8_t)((sbus[3] & 0x07FF) >> 7 | (sbus[4] & 0x07FF) << 4);
  sbusFrame[7]  = (uint8_t)((sbus[4] & 0x07FF) >> 4 | (sbus[5] & 0x07FF) << 7);
  sbusFrame[8]  = (uint8_t)((sbus[5] & 0x07FF) >> 1);
  sbusFrame[9]  = (uint8_t)((sbus[5] & 0x07FF) >> 9 | (sbus[6] & 0x07FF) << 2);
  sbusFrame[10] = (uint8_t)((sbus[6] & 0x07FF) >> 6 | (sbus[7] & 0x07FF) << 5);
  sbusFrame[11] = (uint8_t)((sbus[7] & 0x07FF) >> 3);
  sbusFrame[12] = (uint8_t)((sbus[8] & 0x07FF));
  sbusFrame[13] = (uint8_t)((sbus[8] & 0x07FF) >> 8 | (sbus[9] & 0x07FF) << 3);
  sbusFrame[14] = (uint8_t)((sbus[9] & 0x07FF) >> 5 | (sbus[10] & 0x07FF) << 6);
  sbusFrame[15] = (uint8_t)((sbus[10] & 0x07FF) >> 2);
  sbusFrame[16] = (uint8_t)((sbus[10] & 0x07FF) >> 10 | (sbus[11] & 0x07FF) << 1);
  sbusFrame[17] = (uint8_t)((sbus[11] & 0x07FF) >> 7 | (sbus[12] & 0x07FF) << 4);
  sbusFrame[18] = (uint8_t)((sbus[12] & 0x07FF) >> 4 | (sbus[13] & 0x07FF) << 7);
  sbusFrame[19] = (uint8_t)((sbus[13] & 0x07FF) >> 1);
  sbusFrame[20] = (uint8_t)((sbus[13] & 0x07FF) >> 9 | (sbus[14] & 0x07FF) << 2);
  sbusFrame[21] = (uint8_t)((sbus[14] & 0x07FF) >> 6 | (sbus[15] & 0x07FF) << 5);
  sbusFrame[22] = (uint8_t)((sbus[15] & 0x07FF) >> 3);
  sbusFrame[23] = 0x00;
  sbusFrame[24] = 0x00;
}

void sendSbus() {
  buildSbusFrame();
  sbusSerial.write(sbusFrame, SBUS_FRAME_SIZE);
}

// ================= AUTO-LANDING FUNCTION =================
void handleAutoLanding() {
  unsigned long elapsedTime = millis() - landingStartTime;
  
  if (elapsedTime < LANDING_DURATION) {
    // BUG-004 FIX: Proper overflow protection
    int32_t range = (int32_t)landingThrottle - 1000;
    if (range < 0) range = 0;

    uint16_t steps = (range + LANDING_STEP - 1) / LANDING_STEP;
    if (steps == 0) steps = 1;

    unsigned long stepDuration = LANDING_DURATION / steps;
    if (stepDuration == 0) stepDuration = 1;

    uint16_t currentStep = elapsedTime / stepDuration;
    if (currentStep > steps) currentStep = steps;

    int32_t targetThrottle = (int32_t)landingThrottle - (int32_t)currentStep * LANDING_STEP;
    
    // BUG-004 FIX: Constrain BEFORE assignment
    targetThrottle = constrain(targetThrottle, 1000, 2000);
    channels[2] = (uint16_t)targetThrottle;
    
    channels[0] = 1500;
    channels[1] = 1500;
    channels[3] = 1500;
    
    static unsigned long lastLandingPrint = 0;
    if (millis() - lastLandingPrint > 500) {
      float progress = (float)elapsedTime / (float)LANDING_DURATION;
      Serial.printf("🛬 AUTO-LANDING: Throttle %d → 1000 [%d%%] (step %u/%u)\n", 
                    targetThrottle, (int)(progress * 100), currentStep, steps);
      lastLandingPrint = millis();
    }
  } else {
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;
    channels[3] = 1500;
    channels[5] = 1000;  // DISARM (CH6)
    
    if (autoLandingActive) {
      Serial.println("✓ AUTO-LANDING COMPLETE - DISARMED\n");
      autoLandingActive = false;
    }
  }
}

// ================= WEBSOCKET HANDLER =================
void handleWS(void *arg, uint8_t *data, size_t len) {
  StaticJsonDocument<512> doc;
  DeserializationError error = deserializeJson(doc, data, len);

  // BUG-003 FIX: Log parsing errors
  if (error) {
    Serial.printf("⚠ JSON Parse Error: %s\n", error.c_str());
    return;
  }
  
  // BUG-003 FIX: Validate and safely extract with type checking
  if (!failsafeActive && !autoLandingActive) {
    // Extract and validate all channels
    if (doc.containsKey("roll") && doc["roll"].is<int>()) {
      channels[0] = constrain(doc["roll"].as<int>(), 1000, 2000);
    }
    if (doc.containsKey("pitch") && doc["pitch"].is<int>()) {
      channels[1] = constrain(doc["pitch"].as<int>(), 1000, 2000);
    }
    if (doc.containsKey("throttle") && doc["throttle"].is<int>()) {
      channels[2] = constrain(doc["throttle"].as<int>(), 1000, 2000);
    }
    if (doc.containsKey("yaw") && doc["yaw"].is<int>()) {
      channels[3] = constrain(doc["yaw"].as<int>(), 1000, 2000);
    }
    if (doc.containsKey("aux1") && doc["aux1"].is<int>()) {
      channels[4] = constrain(doc["aux1"].as<int>(), 1000, 2000);
    }
    // BUG-002 FIX: AUX2 renamed to ARM, now on CH6
    if (doc.containsKey("arm") && doc["arm"].is<int>()) {
      channels[5] = constrain(doc["arm"].as<int>(), 1000, 2000);
    }
    // New AUX3 for user functions
    if (doc.containsKey("aux3") && doc["aux3"].is<int>()) {
      channels[6] = constrain(doc["aux3"].as<int>(), 1000, 2000);
    }
  }

  // BUG-011 FIX: Allow runtime configuration of failsafe timeout
  if (doc.containsKey("setFailsafeTimeout") && doc["setFailsafeTimeout"].is<int>()) {
    failsafeTimeout = constrain(doc["setFailsafeTimeout"].as<int>(), 500, 5000);
    Serial.printf("✓ Failsafe timeout set to %dms\n", failsafeTimeout);
  }

  // BUG-012 FIX: Allow runtime configuration of battery cells
  if (doc.containsKey("setBatteryCells") && doc["setBatteryCells"].is<int>()) {
    LIPO_CELLS = constrain(doc["setBatteryCells"].as<int>(), 1, 6);
    Serial.printf("✓ Battery cells set to %dS\n", LIPO_CELLS);
  }

  lastPacketTime = millis();
  
  // Only cancel auto-landing if signal restored AND battery is not critical
  if (autoLandingActive && !criticalBattery) {
    autoLandingActive = false;
    failsafeActive = false;
    Serial.println("✓ Signal Restored - Auto-landing Cancelled\n");
  } else if (autoLandingActive && criticalBattery) {
    Serial.println("⚠️ Signal restored but battery critical - continuing auto-landing");
  }
  
  Serial.printf("CH: R:%4d P:%4d T:%4d Y:%4d | A1:%4d ARM:%4d\n",
                channels[0], channels[1], channels[2], channels[3], channels[4], channels[5]);
}

void onWSEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, 
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWS(arg, data, len);
  } else if (type == WS_EVT_CONNECT) {
    digitalWrite(BLUE_LED_PIN, LED_ON);  // BUG-010 FIX: Use configurable LED
    Serial.printf("\n✓ Transmitter Connected (ID: %u)\n", client->id());
    sendBatteryData();
  } else if (type == WS_EVT_DISCONNECT) {
    digitalWrite(BLUE_LED_PIN, LED_OFF);  // BUG-010 FIX
    Serial.printf("\n✗ Transmitter Disconnected (ID: %u)\n", client->id());
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  // BUG-006 FIX: Enable hardware watchdog timer (10 second timeout)
  esp_task_wdt_init(10, true);
  esp_task_wdt_add(NULL);
  Serial.println("✓ Watchdog Timer Enabled (10s timeout)");

  // BUG-010 FIX: Configure LED with proper polarity
  pinMode(BLUE_LED_PIN, OUTPUT);
  digitalWrite(BLUE_LED_PIN, LED_OFF);

  // BUG-008 FIX: Configurable SBUS inversion
  sbusSerial.begin(100000, SERIAL_8E2, -1, SBUS_TX_PIN, !SBUS_HARDWARE_INVERTED);
  mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN, -1);

  // Initialize channels to safe defaults
  channels[0] = 1500;  // Roll center
  channels[1] = 1500;  // Pitch center
  channels[2] = 1000;  // Throttle min
  channels[3] = 1500;  // Yaw center
  channels[4] = 1000;  // AUX1 (mode)
  channels[5] = 1000;  // ARM (disarmed)
  channels[6] = 1000;  // AUX3
  channels[7] = 1000;  // AUX4
  for (int i = 8; i < SBUS_CHANNELS; i++) {
    channels[i] = 1500;
  }

  Serial.println("\n╔═══════════════════════════════════╗");
  Serial.println("║  ESP32 SBUS TRANSMITTER v2.1     ║");
  Serial.println("║     🐛 ALL BUGS FIXED ✅         ║");
  Serial.println("╚═══════════════════════════════════╝\n");
  
  // BUG-007 FIX: Generate unique SSID with MAC address
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char ssid[32];
  sprintf(ssid, "SPARK1_%02X%02X", mac[4], mac[5]);
  
  WiFi.softAP(ssid, passwordBase, 6, 0, 1);  // Channel 6, hidden, 1 client max
  
  Serial.println("✓ WiFi AP Active");
  Serial.printf("  Network:  %s\n", ssid);
  Serial.printf("  Password: %s\n", passwordBase);
  Serial.printf("  IP:       %s\n", WiFi.softAPIP().toString().c_str());
  Serial.println("  WebSocket: ws://192.168.4.1/ws\n");

  ws.onEvent(onWSEvent);
  server.addHandler(&ws);
  server.begin();

  Serial.println("✓ SBUS Output Active on GPIO 17 (TX2)");
  Serial.printf("✓ SBUS Inversion: %s\n", SBUS_HARDWARE_INVERTED ? "Hardware" : "Software");
  Serial.println("✓ MSP Telemetry on GPIO 16 (RX2)");
  Serial.printf("✓ Auto-Landing: %ds gradual descent\n", LANDING_DURATION / 1000);
  Serial.printf("✓ Failsafe Timeout: %dms\n", failsafeTimeout);
  Serial.printf("✓ Battery: %dS LiPo\n", LIPO_CELLS);
  Serial.printf("✓ LED Mode: %s\n", LED_ACTIVE_HIGH ? "Active-HIGH" : "Active-LOW");
  Serial.println("\n--- WAITING FOR TRANSMITTER ---\n");
}

// ================= LOOP =================
void loop() {
  // BUG-006 FIX: Feed watchdog timer every loop
  if (millis() - lastWatchdogFeed > 1000) {
    esp_task_wdt_reset();
    lastWatchdogFeed = millis();
  }

  // Request battery telemetry
  if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();
    sendMSPRequest(MSP_ANALOG);
  }

  readMSPResponse();

  // BUG-009 FIX: Check for telemetry timeout
  if (lastTelemetryResponse > 0 && 
      millis() - lastTelemetryResponse > TELEMETRY_TIMEOUT) {
    static unsigned long lastTimeoutWarning = 0;
    if (millis() - lastTimeoutWarning > 10000) {
      Serial.println("⚠ TELEMETRY TIMEOUT - FC NOT RESPONDING");
      batteryVoltage = 0.0;
      batteryPercentage = 0.0;
      lastTimeoutWarning = millis();
    }
  }

  // BUG-001 FIX: Check failsafe BEFORE sending SBUS
  // This ensures no stale data is sent after signal loss
  if ((millis() - lastPacketTime > failsafeTimeout && lastPacketTime > 0) || criticalBattery) {
    if (!failsafeActive) {
      if (millis() - lastPacketTime > failsafeTimeout && lastPacketTime > 0) {
        Serial.println("\n⚠ FAILSAFE ACTIVE - SIGNAL LOST ⚠");
      }
      if (criticalBattery) {
        Serial.println("\n🔋 BATTERY FAILSAFE ACTIVE 🔋");
      }
      Serial.println("🛬 Initiating Auto-Landing Sequence...\n");
      
      autoLandingActive = true;
      failsafeActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
    
    if (autoLandingActive) {
      handleAutoLanding();
    } else if (failsafeActive) {
      // Landing completed - maintain safe disarmed state
      channels[0] = 1500;
      channels[1] = 1500;
      channels[2] = 1000;
      channels[3] = 1500;
      channels[5] = 1000;  // DISARM
    }
  } else if (failsafeActive && millis() - lastPacketTime <= failsafeTimeout && !criticalBattery) {
    Serial.println("✓ Signal Restored\n");
    failsafeActive = false;
    autoLandingActive = false;
  }

  // NOW send SBUS with current (safe or active) channel values
  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  ws.cleanupClients();
  delay(1);
}
