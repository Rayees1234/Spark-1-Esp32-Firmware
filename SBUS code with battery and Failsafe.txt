/*
  ESP32 WiFi to SBUS Receiver (Radiolink F722 Compatible)
  -------------------------------------------------------
  WiFi AP:       "DroneAP"
  Password:      "drone1234"
  WebSocket IP:  192.168.4.1
  Output Pin:    GPIO 17 (TX2) -> FC SBUS/RX Pin
  Telemetry:     GPIO 16 (RX2) <- FC T2 (MSP Battery Data)
  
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
  
  FAILSAFE FEATURE:
  - Auto-landing: Gradually lowers throttle over 5 seconds
  - Centers roll/pitch for stable descent
  - Auto-disarms when throttle reaches 1000
  - Battery critical auto-landing at 3.3V per cell
*/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>

// ================= USER CONFIG =================
const char *ssid = "DroneAP";
const char *password = "drone1234";

// SBUS uses inverted serial on TX2 (GPIO 17)
HardwareSerial sbusSerial(2); // Use UART2
#define SBUS_TX_PIN 17

// MSP Telemetry
HardwareSerial mspSerial(1);
#define TELEMETRY_RX_PIN 16

// Battery Config
#define LIPO_CELLS 3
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

// Failsafe
unsigned long lastPacketTime = 0;
#define FAILSAFE_TIMEOUT 300

// Auto-Landing Variables
bool autoLandingActive = false;
uint16_t landingThrottle = 1000;
unsigned long landingStartTime = 0;
#define LANDING_DURATION 5000  // 5 seconds to land

// Battery Variables
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
int batteryCurrent = 0;
bool lowBatteryWarning = false;
bool criticalBattery = false;
unsigned long lastTelemetryRequest = 0;
#define TELEMETRY_REQUEST_INTERVAL 500

// Server
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Timing
unsigned long lastSbusUpdate = 0;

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
          batteryVoltage = messageBuffer[0] / 10.0;
          batteryCurrent = messageBuffer[5] | (messageBuffer[6] << 8);
          batteryPercentage = constrain(((batteryVoltage - (CRITICAL_VOLTAGE * LIPO_CELLS)) / ((4.2 * LIPO_CELLS) - (CRITICAL_VOLTAGE * LIPO_CELLS))) * 100.0, 0.0, 100.0);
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
  
  if (voltagePerCell <= CRITICAL_VOLTAGE && !criticalBattery) {
    criticalBattery = true;
    Serial.println("\n🔋 CRITICAL BATTERY - AUTO LANDING! 🔋");
    Serial.printf("   Voltage: %.2fV (%.2fV per cell)\n", batteryVoltage, voltagePerCell);
    
    if (!autoLandingActive) {
      autoLandingActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
  }
  else if (voltagePerCell <= LOW_VOLTAGE_WARNING && !lowBatteryWarning) {
    lowBatteryWarning = true;
    Serial.println("\n⚠️ LOW BATTERY WARNING ⚠️");
    Serial.printf("   Voltage: %.2fV (%.2fV per cell)\n", batteryVoltage, voltagePerCell);
  }
  else if (voltagePerCell > LOW_VOLTAGE_WARNING && lowBatteryWarning) {
    lowBatteryWarning = false;
    criticalBattery = false;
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

// Convert channel value (1000-2000) to SBUS format (172-1811)
uint16_t channelToSbus(uint16_t value) {
  value = constrain(value, 1000, 2000);
  return map(value, 1000, 2000, 172, 1811);
}

// Build SBUS frame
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
    float progress = (float)elapsedTime / (float)LANDING_DURATION;
    uint16_t targetThrottle = landingThrottle - (uint16_t)((landingThrottle - 1000) * progress);
    
    channels[2] = targetThrottle;
    channels[0] = 1500;
    channels[1] = 1500;
    channels[3] = 1500;
    
    static unsigned long lastLandingPrint = 0;
    if (millis() - lastLandingPrint > 500) {
      Serial.printf("🛬 AUTO-LANDING: Throttle %d → 1000 [%d%%]\n", 
                    targetThrottle, (int)(progress * 100));
      lastLandingPrint = millis();
    }
  } else {
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;
    channels[3] = 1500;
    channels[4] = 1000;
    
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

  if (error) return;

  if (doc.containsKey("roll"))     channels[0] = doc["roll"];
  if (doc.containsKey("pitch"))    channels[1] = doc["pitch"];
  if (doc.containsKey("throttle")) channels[2] = doc["throttle"];
  if (doc.containsKey("yaw"))      channels[3] = doc["yaw"];
  if (doc.containsKey("aux1"))     channels[4] = doc["aux1"];
  if (doc.containsKey("aux2"))     channels[5] = doc["aux2"];

  for (int i = 0; i < 6; i++) {
    channels[i] = constrain(channels[i], 1000, 2000);
  }

  lastPacketTime = millis();
  
  if (autoLandingActive && !criticalBattery) {
    autoLandingActive = false;
    Serial.println("✓ Signal Restored - Auto-landing Cancelled\n");
  }
  
  Serial.printf("CH: Roll:%4d Pitch:%4d Throttle:%4d Yaw:%4d | Aux1:%4d Aux2:%4d\n",
                channels[0], channels[1], channels[2], channels[3], channels[4], channels[5]);
}

void onWSEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, 
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWS(arg, data, len);
  } else if (type == WS_EVT_CONNECT) {
    Serial.printf("\n✓ Transmitter Connected (ID: %u)\n", client->id());
    sendBatteryData();
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("\n✗ Transmitter Disconnected (ID: %u)\n", client->id());
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  sbusSerial.begin(100000, SERIAL_8E2, -1, SBUS_TX_PIN, true);
  mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN, -1);

  channels[0] = 1500;
  channels[1] = 1500;
  channels[2] = 1000;
  channels[3] = 1500;
  channels[4] = 1000;
  channels[5] = 1000;
  for (int i = 6; i < SBUS_CHANNELS; i++) {
    channels[i] = 1500;
  }

  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║   ESP32 SBUS TRANSMITTER v2.0     ║");
  Serial.println("║     AUTO-LANDING FAILSAFE         ║");
  Serial.println("╚════════════════════════════════════╝\n");
  
  WiFi.softAP(ssid, password);
  Serial.println("✓ WiFi AP Active");
  Serial.printf("  Network:  %s\n", ssid);
  Serial.printf("  Password: %s\n", password);
  Serial.printf("  IP:       %s\n", WiFi.softAPIP().toString().c_str());
  Serial.println("  WebSocket: ws://192.168.4.1/ws\n");

  ws.onEvent(onWSEvent);
  server.addHandler(&ws);
  server.begin();

  Serial.println("✓ SBUS Output Active on GPIO 17 (TX2)");
  Serial.println("✓ MSP Telemetry on GPIO 16 (RX2)");
  Serial.println("✓ Auto-Landing Failsafe: 5 second descent");
  Serial.printf("✓ Battery: %dS LiPo (Warning: %.1fV/cell)\n", LIPO_CELLS, LOW_VOLTAGE_WARNING);
  Serial.println("\n--- WIRING CHECK ---");
  Serial.println("ESP32 GPIO 17 → FC UART RX");
  Serial.println("ESP32 GPIO 16 → FC T2 (Telemetry)");
  Serial.println("ESP32 GND     → FC GND");
  Serial.println("\n--- BETAFLIGHT SETUP ---");
  Serial.println("1. Ports: Enable 'Serial RX' on connected UART");
  Serial.println("2. Ports: Enable 'MSP' on T2 UART (115200)");
  Serial.println("3. Config: Set receiver to 'SBUS'");
  Serial.println("4. Receiver: Check channel values\n");
  Serial.println("--- WAITING FOR TRANSMITTER ---\n");
}

// ================= LOOP =================
void loop() {
  static bool failsafeActive = false;

  // Request battery telemetry
  if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();
    sendMSPRequest(MSP_ANALOG);
    
    static unsigned long lastBatteryPrint = 0;
    if (millis() - lastBatteryPrint > 2000 && batteryVoltage > 0) {
      Serial.printf("🔋 Battery: %.2fV | %.0f%% | %.2fV/cell\n", 
                    batteryVoltage, batteryPercentage, batteryVoltage / LIPO_CELLS);
      lastBatteryPrint = millis();
      sendBatteryData();
    }
  }

  readMSPResponse();

  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  if (millis() - lastPacketTime > FAILSAFE_TIMEOUT && lastPacketTime > 0) {
    if (!failsafeActive) {
      Serial.println("\n⚠ FAILSAFE ACTIVE - SIGNAL LOST ⚠");
      Serial.println("🛬 Initiating Auto-Landing Sequence...\n");
      
      autoLandingActive = true;
      failsafeActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
    
    if (autoLandingActive) {
      handleAutoLanding();
    }
    
  } else if (failsafeActive && millis() - lastPacketTime <= FAILSAFE_TIMEOUT) {
    if (!criticalBattery) {
      Serial.println("✓ Signal Restored\n");
      failsafeActive = false;
      autoLandingActive = false;
    }
  }

  ws.cleanupClients();
  delay(1);
}