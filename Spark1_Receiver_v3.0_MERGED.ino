/*
  ESP32 WiFi to SBUS Receiver - PRODUCTION v3.0
  ==============================================
  ✅ Android-Compatible WiFi (Simple softAP)
  ✅ Professional Failsafe with Auto-Landing
  ✅ MSP Battery Telemetry (Little-Endian)
  ✅ Real-Time Battery Push to App
  
  WiFi AP:       "DroneAP"
  Password:      "drone1234"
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
  
  CHANNEL MAPPING:
  CH1 (channels[0]) = Roll
  CH2 (channels[1]) = Pitch
  CH3 (channels[2]) = Throttle
  CH4 (channels[3]) = Yaw
  CH5 (channels[4]) = AUX1 (Arm)
  CH6 (channels[5]) = AUX2
*/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <esp_task_wdt.h>

// ================= USER CONFIG =================
const char *ssid = "DroneAP";
const char *password = "drone1234";

// SBUS Serial (inverted on TX2)
HardwareSerial sbusSerial(2);
#define SBUS_TX_PIN 17

// MSP Telemetry
HardwareSerial mspSerial(1);
#define TELEMETRY_RX_PIN 16

// LED
#define BLUE_LED_PIN 2
#define LED_ON HIGH
#define LED_OFF LOW

// Battery Config
uint8_t LIPO_CELLS = 3;  // Runtime configurable
#define LOW_VOLTAGE_WARNING 3.5
#define CRITICAL_VOLTAGE 3.3

// ================= SBUS CONFIG =================
#define SBUS_CHANNELS 16
#define SBUS_FRAME_SIZE 25
#define SBUS_UPDATE_RATE 14  // ~70Hz

volatile uint16_t channels[SBUS_CHANNELS];
uint8_t sbusFrame[SBUS_FRAME_SIZE];

// ================= FAILSAFE CONFIG =================
unsigned long lastPacketTime = 0;
uint16_t failsafeTimeout = 1500;  // 1.5 seconds (configurable via WebSocket)
bool failsafeActive = false;

// Auto-Landing
bool autoLandingActive = false;
uint16_t landingThrottle = 1000;
unsigned long landingStartTime = 0;
#define LANDING_DURATION 20000  // 20 seconds gradual descent
#define LANDING_STEP 50         // PWM step for descent

// ================= BATTERY TELEMETRY =================
float batteryVoltage = 0.0;
float batteryPercentage = 100.0;
int batteryCurrent = 0;
bool lowBatteryWarning = false;
bool criticalBattery = false;
unsigned long lastTelemetryRequest = 0;
unsigned long lastTelemetryResponse = 0;
unsigned long lastBatteryBroadcast = 0;
#define TELEMETRY_REQUEST_INTERVAL 500
#define TELEMETRY_TIMEOUT 5000
#define BATTERY_BROADCAST_INTERVAL 2000  // Push to app every 2 seconds

// ================= SERVER =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Timing
unsigned long lastSbusUpdate = 0;

// ================= MSP FUNCTIONS =================
#define MSP_ANALOG 110
#define MSP_BUFFER_SIZE 64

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
  static uint8_t messageBuffer[MSP_BUFFER_SIZE];
  static uint8_t messageIndex = 0;
  static uint8_t checksum = 0;
  
  while (mspSerial.available()) {
    uint8_t c = mspSerial.read();
    
    switch (state) {
      case 0: if (c == '$') state = 1; break;
      case 1: state = (c == 'M') ? 2 : 0; break;
      case 2: state = (c == '>') ? 3 : 0; break;
      
      case 3:  // Buffer overflow protection
        messageSize = c;
        if (messageSize > MSP_BUFFER_SIZE) {
          state = 0;
          break;
        }
        checksum = c;
        messageIndex = 0;
        state = 4;
        break;
        
      case 4: 
        messageCmd = c; 
        checksum ^= c; 
        state = (messageSize > 0) ? 5 : 6; 
        break;
      
      case 5:
        if (messageIndex < MSP_BUFFER_SIZE) {
          messageBuffer[messageIndex++] = c;
          checksum ^= c;
        }
        if (messageIndex >= messageSize) state = 6;
        break;
        
      case 6:
        state = 0;
        if (checksum == c && messageCmd == MSP_ANALOG && messageSize >= 7) {
          // LITTLE-ENDIAN byte order (Betaflight/iNav standard)
          batteryVoltage = (messageBuffer[0] | (messageBuffer[1] << 8)) / 10.0;
          batteryCurrent = messageBuffer[6] | (messageBuffer[7] << 8);
          
          // Calculate percentage
          float minVoltage = CRITICAL_VOLTAGE * LIPO_CELLS;
          float maxVoltage = 4.2 * LIPO_CELLS;
          batteryPercentage = constrain(
            ((batteryVoltage - minVoltage) / (maxVoltage - minVoltage)) * 100.0,
            0.0, 100.0
          );
          
          lastTelemetryResponse = millis();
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
  
  // CRITICAL BATTERY - Trigger auto-landing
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
  // LOW BATTERY WARNING
  else if (voltagePerCell <= LOW_VOLTAGE_WARNING && !lowBatteryWarning) {
    lowBatteryWarning = true;
    Serial.println("\n⚠️ LOW BATTERY WARNING ⚠️");
    Serial.printf("   Voltage: %.2fV (%.2fV per cell)\n", batteryVoltage, voltagePerCell);
  }
  // BATTERY RECOVERED
  else if (voltagePerCell > LOW_VOLTAGE_WARNING && lowBatteryWarning) {
    lowBatteryWarning = false;
  }
}

// Send battery data to app via WebSocket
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

// ================= AUTO-LANDING =================
void handleAutoLanding() {
  unsigned long elapsedTime = millis() - landingStartTime;
  
  if (elapsedTime < LANDING_DURATION) {
    // Calculate throttle step-down
    int32_t range = (int32_t)landingThrottle - 1000;
    if (range < 0) range = 0;
    
    uint16_t steps = max((uint16_t)1, (uint16_t)((range + LANDING_STEP - 1) / LANDING_STEP));
    unsigned long stepDuration = LANDING_DURATION / steps;
    uint16_t currentStep = min((uint16_t)(elapsedTime / stepDuration), steps);
    int32_t targetThrottle = (int32_t)landingThrottle - (int32_t)currentStep * LANDING_STEP;
    
    targetThrottle = constrain(targetThrottle, 1000, 2000);
    channels[2] = (uint16_t)targetThrottle;
    
    // Center controls for stable descent
    channels[0] = 1500;  // Roll
    channels[1] = 1500;  // Pitch
    channels[3] = 1500;  // Yaw
    
    static unsigned long lastLandingPrint = 0;
    if (millis() - lastLandingPrint > 500) {
      Serial.printf("🛬 AUTO-LANDING: Throttle %d → 1000 [%d%%]\n", 
                    targetThrottle, (int)((float)elapsedTime / LANDING_DURATION * 100));
      lastLandingPrint = millis();
    }
  } else {
    // Landing complete - disarm
    channels[0] = 1500;
    channels[1] = 1500;
    channels[2] = 1000;
    channels[3] = 1500;
    channels[4] = 1000;  // DISARM
    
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

  if (error) {
    Serial.printf("⚠ JSON Error: %s\n", error.c_str());
    return;
  }
  
  // Only accept control input if not in auto-landing (unless battery is OK)
  if (!failsafeActive && !autoLandingActive) {
    if (doc.containsKey("roll"))     channels[0] = constrain(doc["roll"].as<int>(), 1000, 2000);
    if (doc.containsKey("pitch"))    channels[1] = constrain(doc["pitch"].as<int>(), 1000, 2000);
    if (doc.containsKey("throttle")) channels[2] = constrain(doc["throttle"].as<int>(), 1000, 2000);
    if (doc.containsKey("yaw"))      channels[3] = constrain(doc["yaw"].as<int>(), 1000, 2000);
    if (doc.containsKey("aux1"))     channels[4] = constrain(doc["aux1"].as<int>(), 1000, 2000);
    if (doc.containsKey("arm"))      channels[4] = constrain(doc["arm"].as<int>(), 1000, 2000);
    if (doc.containsKey("aux2"))     channels[5] = constrain(doc["aux2"].as<int>(), 1000, 2000);
  }

  // Runtime configuration
  if (doc.containsKey("setFailsafeTimeout")) {
    failsafeTimeout = constrain(doc["setFailsafeTimeout"].as<int>(), 500, 5000);
    Serial.printf("✓ Failsafe timeout: %dms\n", failsafeTimeout);
  }
  if (doc.containsKey("setBatteryCells")) {
    LIPO_CELLS = constrain(doc["setBatteryCells"].as<int>(), 1, 6);
    Serial.printf("✓ Battery cells: %dS\n", LIPO_CELLS);
  }

  lastPacketTime = millis();
  
  // Cancel auto-landing if signal restored (but not if critical battery)
  if (autoLandingActive && !criticalBattery) {
    autoLandingActive = false;
    failsafeActive = false;
    Serial.println("✓ Signal Restored - Auto-landing Cancelled\n");
  }
  
  Serial.printf("CH: R:%4d P:%4d T:%4d Y:%4d | A1:%4d A2:%4d\n",
                channels[0], channels[1], channels[2], channels[3], channels[4], channels[5]);
}

void onWSEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, 
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWS(arg, data, len);
  } else if (type == WS_EVT_CONNECT) {
    digitalWrite(BLUE_LED_PIN, LED_ON);
    Serial.printf("\n✓ Transmitter Connected (ID: %u)\n", client->id());
    sendBatteryData();  // Send battery on connect
  } else if (type == WS_EVT_DISCONNECT) {
    digitalWrite(BLUE_LED_PIN, LED_OFF);
    Serial.printf("\n✗ Transmitter Disconnected (ID: %u)\n", client->id());
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Watchdog timer (10 second timeout)
  #ifdef CONFIG_ESP_TASK_WDT_INIT
    esp_task_wdt_config_t wdt_config = {
      .timeout_ms = 10000,
      .idle_core_mask = 0,
      .trigger_panic = true
    };
    esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL);
  #else
    esp_task_wdt_init(10, true);
    esp_task_wdt_add(NULL);
  #endif

  // LED
  pinMode(BLUE_LED_PIN, OUTPUT);
  digitalWrite(BLUE_LED_PIN, LED_OFF);

  // SBUS Serial (inverted)
  sbusSerial.begin(100000, SERIAL_8E2, -1, SBUS_TX_PIN, true);
  mspSerial.begin(115200, SERIAL_8N1, TELEMETRY_RX_PIN, -1);

  // Initialize channels
  channels[0] = 1500;  // Roll
  channels[1] = 1500;  // Pitch
  channels[2] = 1000;  // Throttle
  channels[3] = 1500;  // Yaw
  channels[4] = 1000;  // AUX1 (disarmed)
  channels[5] = 1000;  // AUX2
  for (int i = 6; i < SBUS_CHANNELS; i++) {
    channels[i] = 1500;
  }

  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║   ESP32 SBUS RECEIVER v3.0         ║");
  Serial.println("║   Android-Safe + Pro Failsafe       ║");
  Serial.println("╚════════════════════════════════════╝\n");
  
  // ============= SIMPLE WIFI (ANDROID-COMPATIBLE) =============
  // DO NOT MODIFY - This exact pattern works reliably on Android 10-15
  WiFi.softAP(ssid, password);
  
  Serial.println("✓ WiFi AP Active");
  Serial.printf("  Network:  %s\n", ssid);
  Serial.printf("  Password: %s\n", password);
  Serial.printf("  IP:       %s\n", WiFi.softAPIP().toString().c_str());
  Serial.println("  WebSocket: ws://192.168.4.1/ws\n");

  ws.onEvent(onWSEvent);
  server.addHandler(&ws);
  server.begin();

  Serial.println("✓ SBUS Output: GPIO 17");
  Serial.println("✓ MSP Telemetry: GPIO 16");
  Serial.printf("✓ Failsafe: %dms timeout\n", failsafeTimeout);
  Serial.printf("✓ Auto-Landing: %ds descent\n", LANDING_DURATION / 1000);
  Serial.printf("✓ Battery: %dS LiPo\n", LIPO_CELLS);
  Serial.println("\n--- WAITING FOR TRANSMITTER ---\n");
  
  lastPacketTime = millis();
}

// ================= LOOP =================
void loop() {
  // Watchdog feed (every 5 seconds)
  static unsigned long lastWdtFeed = 0;
  if (millis() - lastWdtFeed > 5000) {
    esp_task_wdt_reset();
    lastWdtFeed = millis();
  }

  // Request battery telemetry from FC
  if (millis() - lastTelemetryRequest >= TELEMETRY_REQUEST_INTERVAL) {
    lastTelemetryRequest = millis();
    sendMSPRequest(MSP_ANALOG);
  }

  readMSPResponse();

  // Push battery data to app every 2 seconds
  if (millis() - lastBatteryBroadcast >= BATTERY_BROADCAST_INTERVAL) {
    lastBatteryBroadcast = millis();
    if (ws.count() > 0 && batteryVoltage > 0) {
      sendBatteryData();
      Serial.printf("🔋 Battery: %.2fV | %.0f%% | %.2fV/cell\n", 
                    batteryVoltage, batteryPercentage, batteryVoltage / LIPO_CELLS);
    }
  }

  // Telemetry timeout warning
  if (lastTelemetryResponse > 0 && millis() - lastTelemetryResponse > TELEMETRY_TIMEOUT) {
    static unsigned long lastTimeoutWarning = 0;
    if (millis() - lastTimeoutWarning > 10000) {
      Serial.println("⚠ TELEMETRY TIMEOUT - FC NOT RESPONDING");
      batteryVoltage = 0.0;
      batteryPercentage = 0.0;
      lastTimeoutWarning = millis();
    }
  }

  // ============= FAILSAFE LOGIC =============
  if ((millis() - lastPacketTime > failsafeTimeout && lastPacketTime > 0) || criticalBattery) {
    if (!failsafeActive) {
      if (millis() - lastPacketTime > failsafeTimeout) {
        Serial.println("\n⚠ FAILSAFE - SIGNAL LOST ⚠");
      }
      if (criticalBattery) {
        Serial.println("\n🔋 BATTERY FAILSAFE 🔋");
      }
      Serial.println("🛬 Auto-Landing Initiated...\n");
      
      autoLandingActive = true;
      failsafeActive = true;
      landingThrottle = channels[2];
      landingStartTime = millis();
    }
    
    if (autoLandingActive) {
      handleAutoLanding();
    } else if (failsafeActive) {
      // Static failsafe state
      channels[0] = 1500;
      channels[1] = 1500;
      channels[2] = 1000;
      channels[3] = 1500;
      channels[4] = 1000;
    }
  } else if (failsafeActive && millis() - lastPacketTime <= failsafeTimeout && !criticalBattery) {
    Serial.println("✓ Signal Restored\n");
    failsafeActive = false;
    autoLandingActive = false;
  }

  // Send SBUS frames
  if (millis() - lastSbusUpdate >= SBUS_UPDATE_RATE) {
    lastSbusUpdate = millis();
    sendSbus();
  }

  ws.cleanupClients();
  delay(1);
}
