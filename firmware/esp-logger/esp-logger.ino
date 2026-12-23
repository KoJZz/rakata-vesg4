#include <SPI.h>
#include <SD.h>
#include <math.h>
#include <VescUart.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>

// --- PIN & HARDWARE CONFIGURATION ---
#define SD_CS_PIN           5
#define TRIGGER_PIN         0
#define LED_PIN             2
#define RXD2                16
#define TXD2                17

#define COMM_GET_VALUES     4
#define COMM_SAMPLE_PRINT   19
#define COMM_TERMINAL_CMD  20
#define COMM_PRINT         21

// --- WI-FI ACCESS POINT CONFIGURATION ---
const char* ssid     = "VESC_Logger_AP";
const char* password = "supermileage";

AsyncWebServer server(80);

// --- LOGGING SESSION & TRIGGER CONTROL FLAGS ---
volatile bool sessionActive  = false; // Controlled by Wi-Fi Web UI
volatile bool startRequested = false;
volatile bool stopRequested  = false;
bool captureArmed            = false; // Controlled by Duty Cycle

// --- DUTY CYCLE TRIGGER THRESHOLDS ---
float dutyTriggerHigh = 0.50f; // Duty cycle to start high-speed sampling
float dutyTriggerLow  = 0.48f; // Duty cycle to stop high-speed sampling

int captureIndex = 1;
File focFile;
File telemetryFile;

// --- HIGH-SPEED FOC SAMPLING PARAMETERS ---
const uint16_t TOTAL_SAMPLES      = 2000;
const uint8_t  DECIMATION         = 1;
const uint8_t  SAMPLE_MODE        = 1;
const uint8_t  RAW_MODE           = 0;
const uint8_t  BURSTS_PER_CAPTURE = 5;

// --- DECOUPLED TELEMETRY TIMER ---
unsigned long lastTelemetryLogMs = 0;
const unsigned long TELEMETRY_INTERVAL_MS = 50; // Log VESC UART at 20 Hz

struct FocExtValues {
  bool  valid       = false;
  float tempFet     = 0;
  float tempMotor   = 0;
  float avgMotorCur = 0;
  float avgInputCur = 0;
  float id          = 0;   
  float iq          = 0;   
  float dutyNow     = 0;
  float rpm         = 0;   
  float vIn         = 0;
  float pidPosNow   = 0;
  float vd          = 0;   
  float vq          = 0;   
};

struct BurstSample {
  float curr0, curr1, curr2;
  float phV1, phV2, phV3, vZero;
  float currFir;
  float fSw;
  float idTarget;
  float iqTarget;
  uint8_t status;
  float phaseDeg; 
};

HardwareSerial VescSerial(2);
VescUart UART;
static uint8_t rxBuffer[256];

// --- VESC PROTOCOL HELPERS ---
uint16_t crc16(const uint8_t *buf, uint16_t len) {
  uint16_t crc = 0;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)buf[i] << 8;
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else crc <<= 1;
    }
  }
  return crc;
}

float buffer_get_float32(const uint8_t *buffer, int *index) {
  uint32_t res = ((uint32_t)buffer[*index] << 24) |
                 ((uint32_t)buffer[*index + 1] << 16) |
                 ((uint32_t)buffer[*index + 2] << 8) |
                 ((uint32_t)buffer[*index + 3]);
  *index += 4;
  float val;
  memcpy(&val, &res, sizeof(float));
  return val;
}

int16_t buffer_get_int16(const uint8_t *buffer, int *index) {
  int16_t val = ((int16_t)buffer[*index] << 8) | int16_t(buffer[*index + 1]);
  *index += 2;
  return val;
}

int32_t buffer_get_int32(const uint8_t *buffer, int *index) {
  int32_t val = ((int32_t)buffer[*index] << 24) | ((int32_t)buffer[*index + 1] << 16) |
                ((int32_t)buffer[*index + 2] << 8) | (int32_t)buffer[*index + 3];
  *index += 4;
  return val;
}

float buffer_get_float16_scaled(const uint8_t *buffer, int *index, float scale) {
  return (float)buffer_get_int16(buffer, index) / scale;
}

float buffer_get_float32_scaled(const uint8_t *buffer, int *index, float scale) {
  return (float)buffer_get_int32(buffer, index) / scale;
}

void sendVescPacket(uint8_t *payload, uint16_t len) {
  uint16_t crc = crc16(payload, len);
  if (len <= 255) {
    VescSerial.write(0x02);
    VescSerial.write((uint8_t)len);
  } else {
    VescSerial.write(0x03);
    VescSerial.write((uint8_t)(len >> 8));
    VescSerial.write((uint8_t)(len & 0xFF));
  }
  VescSerial.write(payload, len);
  VescSerial.write((uint8_t)(crc >> 8));
  VescSerial.write((uint8_t)(crc & 0xFF));
  VescSerial.write(0x03);
}

int readOneVescPacket(unsigned long overallTimeoutMs) {
  unsigned long timeout = millis() + overallTimeoutMs;
  uint8_t startByte = 0;

  while (millis() < timeout) {
    if (VescSerial.available()) {
      startByte = VescSerial.read();
      if (startByte == 0x02 || startByte == 0x03) break;
    }
  }
  if (startByte != 0x02 && startByte != 0x03) return -1;

  uint16_t packetLen = 0;
  unsigned long readTimeout = millis() + 300;

  if (startByte == 0x02) {
    while (!VescSerial.available() && millis() < readTimeout);
    if (!VescSerial.available()) return -1;
    packetLen = VescSerial.read();
  } else {
    while (VescSerial.available() < 2 && millis() < readTimeout);
    if (VescSerial.available() < 2) return -1;
    packetLen = (VescSerial.read() << 8) | VescSerial.read();
  }

  if (packetLen == 0 || packetLen > sizeof(rxBuffer) - 5) return -1;

  uint16_t expectedBytes = packetLen + 3;
  uint16_t bytesRead = 0;
  readTimeout = millis() + 300;

  while (bytesRead < expectedBytes && millis() < readTimeout) {
    if (VescSerial.available()) {
      rxBuffer[bytesRead++] = VescSerial.read();
    }
  }
  if (bytesRead < expectedBytes) return -1;

  uint16_t crcReceived = ((uint16_t)rxBuffer[packetLen] << 8) | rxBuffer[packetLen + 1];
  uint8_t  stopByte    = rxBuffer[packetLen + 2];
  uint16_t crcCalc     = crc16(rxBuffer, packetLen);

  if (stopByte != 0x03 || crcCalc != crcReceived) return -1;

  return packetLen;
}

bool requestExtendedValues(FocExtValues &out) {
  uint8_t payload[1];
  payload[0] = COMM_GET_VALUES;
  sendVescPacket(payload, 1);

  int pLen = readOneVescPacket(80);
  if (pLen <= 0 || rxBuffer[0] != COMM_GET_VALUES) {
    out.valid = false;
    return false;
  }

  int idx = 1; 
  out.tempFet     = buffer_get_float16_scaled(rxBuffer, &idx, 1e1);
  out.tempMotor   = buffer_get_float16_scaled(rxBuffer, &idx, 1e1);
  out.avgMotorCur = buffer_get_float32_scaled(rxBuffer, &idx, 1e2);
  out.avgInputCur = buffer_get_float32_scaled(rxBuffer, &idx, 1e2);
  out.id          = buffer_get_float32_scaled(rxBuffer, &idx, 1e2);
  out.iq          = buffer_get_float32_scaled(rxBuffer, &idx, 1e2);
  out.dutyNow     = buffer_get_float16_scaled(rxBuffer, &idx, 1e3);
  out.rpm         = buffer_get_float32_scaled(rxBuffer, &idx, 1e0);
  out.vIn         = buffer_get_float16_scaled(rxBuffer, &idx, 1e1);
  idx += 24; 
  out.pidPosNow   = buffer_get_float32_scaled(rxBuffer, &idx, 1e6);
  idx += 7; 
  out.vd          = buffer_get_float32_scaled(rxBuffer, &idx, 1e3);
  out.vq          = buffer_get_float32_scaled(rxBuffer, &idx, 1e3);

  out.valid = true;
  return true;
}

void triggerVescSampling() {
  uint8_t payload[6];
  payload[0] = COMM_SAMPLE_PRINT;
  payload[1] = SAMPLE_MODE;
  payload[2] = (uint8_t)(TOTAL_SAMPLES >> 8);
  payload[3] = (uint8_t)(TOTAL_SAMPLES & 0xFF);
  payload[4] = DECIMATION;
  payload[5] = RAW_MODE;
  sendVescPacket(payload, 6);
}

void parseSampleBlock(int offsetStart, BurstSample &s) {
  int offset = offsetStart;
  s.curr0    = buffer_get_float32(rxBuffer, &offset);
  s.curr1    = buffer_get_float32(rxBuffer, &offset);
  s.curr2    = buffer_get_float32(rxBuffer, &offset);
  s.phV1     = buffer_get_float32(rxBuffer, &offset);
  s.phV2     = buffer_get_float32(rxBuffer, &offset);
  s.phV3     = buffer_get_float32(rxBuffer, &offset);
  s.vZero    = buffer_get_float32(rxBuffer, &offset);
  s.currFir  = buffer_get_float32(rxBuffer, &offset);
  s.fSw      = buffer_get_float32(rxBuffer, &offset);
  s.idTarget = buffer_get_float32(rxBuffer, &offset);
  s.iqTarget = buffer_get_float32(rxBuffer, &offset);
  s.status   = rxBuffer[offset]; offset += 1;
  uint8_t phaseRaw = rxBuffer[offset]; offset += 1; 
  s.phaseDeg = (float)phaseRaw * (360.0f / 250.0f);
}

// --- DECOUPLED LOGGING FUNCTIONS ---
void logTelemetryIfDue() {
  if (!sessionActive || !telemetryFile) return;

  unsigned long now = millis();
  if (now - lastTelemetryLogMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryLogMs = now;

    FocExtValues ext;
    if (requestExtendedValues(ext)) {
      telemetryFile.printf("%lu;%.1f;%.4f;%.2f;%.2f;%.1f;%.1f;%.1f;%.2f;%.2f;%.2f;%.2f;%.4f\n",
          now,
          ext.rpm, ext.dutyNow, ext.avgMotorCur, ext.avgInputCur, ext.vIn,
          ext.tempFet, ext.tempMotor, ext.id, ext.iq, ext.vd, ext.vq, ext.pidPosNow);
      telemetryFile.flush();
    }
  }
}

int captureOneBurst(uint8_t burstId, double &tSampleUs) {
  triggerVescSampling();

  unsigned long startTime = millis();
  int packetsSaved = 0;

  while (packetsSaved < TOTAL_SAMPLES && (millis() - startTime < 3000)) {
    // Interleave telemetry logging so UART data is recorded continuously
    logTelemetryIfDue();

    if (stopRequested || !sessionActive) break;

    int pLen = readOneVescPacket(80);

    if (pLen > 0 && rxBuffer[0] == COMM_SAMPLE_PRINT) {
      BurstSample s;
      parseSampleBlock(3, s); 

      if (s.fSw > 1.0f) {
        tSampleUs += 1.0e6 / (double)s.fSw;
      }

      double tSec = tSampleUs / 1.0e6;

      // Exact format as log-1.csv: T;I1;I2;I3;V1;V2;V3;I_tot;V_zero;Phase
      focFile.printf("%.6g;%.5f;%.5f;%.5f;%.5f;%.5f;%.5f;%.5f;%.5f;%.2f;\n",
          tSec,
          s.curr0, s.curr1, s.curr2,
          s.phV1, s.phV2, s.phV3,
          s.currFir, s.vZero, s.phaseDeg);

      packetsSaved++;
      startTime = millis();
    }
  }

  if (focFile) focFile.flush();
  return packetsSaved;
}

void startLogSession() {
  if (sessionActive) return;

  while (SD.exists("/log-" + String(captureIndex) + ".csv") || 
         SD.exists("/telemetry-" + String(captureIndex) + ".csv")) {
    captureIndex++;
  }

  char focFilename[32];
  char telemFilename[32];
  sprintf(focFilename, "/log-%d.csv", captureIndex);
  sprintf(telemFilename, "/telemetry-%d.csv", captureIndex);

  focFile = SD.open(focFilename, FILE_WRITE);
  telemetryFile = SD.open(telemFilename, FILE_WRITE);

  if (!focFile || !telemetryFile) {
    Serial.println("[ERROR] Failed to open SD files.");
    if (focFile) focFile.close();
    if (telemetryFile) telemetryFile.close();
    return;
  }

  // Exact header matching log-1.csv
  focFile.println("T;I1;I2;I3;V1;V2;V3;I_tot;V_zero;Phase");
  focFile.flush();

  // Header for telemetry file
  telemetryFile.println("timestamp_ms;rpm;duty_now;avg_motor_current;avg_input_current;v_in;temp_fet;temp_motor;id;iq;vd;vq;pid_pos");
  telemetryFile.flush();

  sessionActive = true;
  captureArmed = false;
  digitalWrite(LED_PIN, HIGH);
  Serial.printf("[SESSION] Started Session #%d (Waiting for Duty Trigger > %.2f)\n", captureIndex, dutyTriggerHigh);
}

void stopLogSession() {
  if (!sessionActive) return;

  sessionActive = false;
  captureArmed = false;

  if (focFile) focFile.close();
  if (telemetryFile) telemetryFile.close();

  digitalWrite(LED_PIN, LOW);
  Serial.printf("[SESSION] Stopped Session #%d\n", captureIndex);
  captureIndex++;
}

// --- WI-FI WEB SERVER UI ---
void setupWebServer() {
  WiFi.softAP(ssid, password);
  IPAddress IP = WiFi.softAPIP();
  Serial.print("\n[Wi-Fi] AP Ready! IP: ");
  Serial.println(IP);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    String statusStr = "IDLE";
    String statusClass = "idle";

    if (sessionActive) {
      if (captureArmed) {
        statusStr = "RECORDING (BURST ARMED)";
        statusClass = "recording";
      } else {
        statusStr = "LOGGING ACTIVE (WAITING FOR DUTY TRIGGER)";
        statusClass = "active";
      }
    }

    String html = "<!DOCTYPE html><html><head><title>VESC Dual Logger</title>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
    html += "<style>body{font-family:Arial;margin:20px;background:#f4f6f9;}";
    html += ".card{background:white;padding:20px;border-radius:8px;box-shadow:0 2px 5px rgba(0,0,0,0.1);margin-bottom:20px;}";
    html += ".btn{display:inline-block;padding:12px 20px;color:white;text-decoration:none;border-radius:5px;font-weight:bold;margin-right:10px;}";
    html += ".btn-start{background:#28a745;}.btn-stop{background:#dc3545;}.btn-del{background:#ffc107;color:black;padding:4px 8px;font-size:12px;}";
    html += ".status{padding:6px 12px;border-radius:4px;font-weight:bold;}";
    html += ".active{background:#cce5ff;color:#004085;}.recording{background:#d4edda;color:#155724;}.idle{background:#e2e3e5;color:#383d41;}";
    html += "table{width:100%;border-collapse:collapse;margin-top:15px;}th,td{padding:10px;text-align:left;border-bottom:1px solid #ddd;}</style></head><body>";
    
    html += "<div class='card'><h2>VESC Dual Logger Dashboard</h2>";
    html += "<p>Status: <span class='status " + statusClass + "'>" + statusStr + "</span></p>";
    html += "<p>Trigger Condition: Duty > " + String(dutyTriggerHigh * 100, 0) + "% (Arm) / < " + String(dutyTriggerLow * 100, 0) + "% (Disarm)</p>";
    html += "<div><a href='/start_log' class='btn btn-start'>&#9654; START LOG SESSION</a>";
    html += "<a href='/stop_log' class='btn btn-stop'>&#9632; STOP LOG SESSION</a></div></div>";

    html += "<div class='card'><h3>SD Card Log Files</h3><table><tr><th>Filename</th><th>Size</th><th>Action</th></tr>";

    File root = SD.open("/");
    File file = root.openNextFile();
    bool fileFound = false;

    while(file) {
      String name = String(file.name());
      if(!file.isDirectory() && (name.startsWith("log-") || name.startsWith("telemetry-"))) {
        html += "<tr><td><a href='/download?file=/" + name + "'>" + name + "</a></td>";
        html += "<td>" + String(file.size() / 1024) + " KB</td>";
        html += "<td><a href='/delete?file=/" + name + "' class='btn btn-del'>Delete</a></td></tr>";
        fileFound = true;
      }
      file = root.openNextFile();
    }
    if(!fileFound) html += "<tr><td colspan='3'>No logs found on SD card.</td></tr>";
    html += "</table></div></body></html>";

    request->send(200, "text/html", html);
  });

  server.on("/start_log", HTTP_GET, [](AsyncWebServerRequest *request){
    startRequested = true;
    request->redirect("/");
  });

  server.on("/stop_log", HTTP_GET, [](AsyncWebServerRequest *request){
    stopRequested = true;
    request->redirect("/");
  });

  server.on("/download", HTTP_GET, [](AsyncWebServerRequest *request){
    if (request->hasParam("file")) {
      String fileName = request->getParam("file")->value();
      if (SD.exists(fileName)) {
        request->send(SD, fileName, "text/csv", true); 
        return;
      }
    }
    request->send(404, "text/plain", "File Not Found");
  });

  server.on("/delete", HTTP_GET, [](AsyncWebServerRequest *request){
    if (request->hasParam("file")) {
      String fileName = request->getParam("file")->value();
      if (SD.exists(fileName)) {
        SD.remove(fileName);
      }
    }
    request->redirect("/");
  });

  server.begin();
  Serial.println("[Wi-Fi] Web Server Started!");
}

void setup() {
  Serial.begin(115200);

  VescSerial.setRxBufferSize(16384);
  VescSerial.begin(115200, SERIAL_8N1, RXD2, TXD2);
  UART.setSerialPort(&VescSerial);

  pinMode(TRIGGER_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("[ERROR] SD Card Initialization Failed!");
  } else {
    Serial.println("[OK] SD Card Initialized.");
    setupWebServer();
  }
}

void loop() {
  // Handle Wi-Fi Start/Stop Commands
  if (startRequested) {
    startRequested = false;
    startLogSession();
  }

  if (stopRequested) {
    stopRequested = false;
    stopLogSession();
  }

  if (sessionActive) {
    // 1. Continuous non-blocking telemetry logging (20 Hz)
    logTelemetryIfDue();

    // 2. Poll VESC duty cycle to control sampling trigger
    if (UART.getVescValues()) {
      float dutyNow = fabs(UART.data.dutyCycleNow);

      if (!captureArmed && dutyNow > dutyTriggerHigh) {
        captureArmed = true;
        Serial.printf("[TRIGGER] Duty Cycle (%.2f) > High (%.2f). Burst sampling armed!\n", dutyNow, dutyTriggerHigh);
      } else if (captureArmed && dutyNow < dutyTriggerLow) {
        captureArmed = false;
        Serial.printf("[TRIGGER] Duty Cycle (%.2f) < Low (%.2f). Burst sampling disarmed.\n", dutyNow, dutyTriggerLow);
      }
    }

    // 3. If armed by duty cycle, execute high-speed 3-phase current sampling bursts
    if (captureArmed) {
      double tSampleUs = 0.0;
      for (uint8_t b = 0; b < BURSTS_PER_CAPTURE; b++) {
        if (!sessionActive || stopRequested || !captureArmed) break;
        captureOneBurst(b, tSampleUs);
      }
    }
  } else {
    delay(10);
  }
}