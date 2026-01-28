/*
  SmartVocalCheck (ESP32-S3)
  - BOOT state: SD -> cleanup -> load settings -> init I2S -> connect WiFi
  - Record WAV to SD from INMP441 I2S
  - Upload to API (multipart or raw)
  - Parse JSON {score, message}
  - Send UI commands to CYD over UART

  FIXES:
  ✅ FEEDBACK/ERROR message is sent using MSG:BEGIN / MSG:ADD / MSG:END (chunked)
  ✅ Normalizes punctuation for LVGL
  ✅ UTF8-safe chunk boundaries
  ✅ DynamicJsonDocument sized to body length (prevents parse failures on long messages)

  UPDATE (your request):
  ✅ Adds temporary boolean RESET_SETTINGS_JSON_ON_BOOT
     - If true: delete /settings.json and recreate from DEFAULT_SETTINGS_JSON on boot
     - If false: ignore (normal behavior)

  NEW (your request):
  ✅ Backup WiFi credentials list (array)
  ✅ Connect tries primary first, then rotates through backups until connected
  ✅ If API/upload fails due to WiFi/connectivity, reconnect + rotate, then return to START screen
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>

#include <FS.h>
#include <SPI.h>
#include <SD.h>

#include <ArduinoJson.h>
#include "driver/i2s_std.h"
#include "esp32-hal-ledc.h"

/* ===================== CONFIG ===================== */
static const int LINK_TX = 17; // S3 TX -> CYD RX
static const int LINK_RX = 18; // S3 RX <- CYD TX
static const uint32_t LINK_BAUD = 115200;

// SD SPI pins
static const int SD_CS   = 10;
static const int SD_SCK  = 36;
static const int SD_MOSI = 35;
static const int SD_MISO = 37;

// I2S mic pins
static const int I2S_BCLK = 5;
static const int I2S_WS   = 6;
static const int I2S_DIN  = 8;

// buzzer
static const int BUZZER_PIN = 9;

// Audio/WAV
static const uint32_t SAMPLE_RATE = 16000;
static const uint16_t BITS_PER_SAMPLE = 16;
static const uint16_t CHANNELS = 1;
static const size_t I2S_READ_BYTES = 1024;
static const char* RECORD_PATH = "/record.wav";

// Settings
static const char* SETTINGS_PATH = "/settings.json";

static const char* DEFAULT_SETTINGS_JSON =
"{\n"
"  \"system_name\": \"SmartVocalCheck\",\n"
"  \"wifi_ssid\": \"SmartVocalCheck\",\n"
"  \"wifi_pass\": \"$m@R+V0(@L\",\n"
"  \"max_record_seconds\": \"60\",\n"
"  \"api_endpoint\": \"http://smartvocalcheck.local:8000/analyze\"\n"
"}\n";

static const bool USE_RAW_UPLOAD = false; // false=multipart (/analyze), true=raw bytes

// ✅ TEMP: set to true once to reset /settings.json from DEFAULT_SETTINGS_JSON
static const bool RESET_SETTINGS_JSON_ON_BOOT = false;

/* ===================== BACKUP WIFI LIST (NEW) ===================== */
struct WifiCred {
  const char* ssid;
  const char* pass;
};

// ✅ EDIT THESE: add your backup networks here
static const WifiCred BACKUP_WIFI_LIST[] = {
  { "ErwinHotspot", "12345678" },
  { "OfficeWiFi",   "officepass" },
  { "HomeWiFi",     "homepass" }
};
static const int BACKUP_WIFI_COUNT = (int)(sizeof(BACKUP_WIFI_LIST) / sizeof(BACKUP_WIFI_LIST[0]));

// Round-robin pointer for backups
static int backupWifiRotateIndex = 0;
// track last connected SSID (optional debug/UI)
static String currentConnectedSsid = "";

/* ===================== Timeouts ===================== */
static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
static const uint32_t WAIT_FIRST_BYTE_MS      = 120000;
static const uint32_t HTTP_LINE_TIMEOUT_MS    = 120000;
static const uint32_t HTTP_BODY_TIMEOUT_MS    = 180000;

// Boot behavior
static const uint32_t BOOT_STAGE_PAUSE_MS = 250;
static const uint32_t WIFI_RETRY_PAUSE_MS = 700;
static const int WIFI_BOOT_ATTEMPTS = 3;

/* ===================== BUZZER ===================== */
static const int MELODY_GOODJOB_NOTES[] = { 988, 1319, 1568, 0, 1568, 1760, 1976 };
static const uint16_t MELODY_GOODJOB_DUR_MS[] = { 120, 120, 180, 80, 140, 140, 260 };
static const int MELODY_GOODJOB_LEN =
  sizeof(MELODY_GOODJOB_NOTES) / sizeof(MELODY_GOODJOB_NOTES[0]);

static bool buzActive = false;
static int  buzIdx = 0;
static uint32_t buzNextMs = 0;

static void buzzerInit() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  ledcAttach(BUZZER_PIN, 2000 /*Hz*/, 10 /*bits*/);
  ledcWrite(BUZZER_PIN, 0);
}

static void buzzerStop() {
  buzActive = false;
  buzIdx = 0;
  buzNextMs = 0;
  ledcWriteTone(BUZZER_PIN, 0);
  ledcWrite(BUZZER_PIN, 0);
}

static void buzzerPlayGoodJob() {
  buzzerStop();
  buzActive = true;
  buzIdx = 0;
  buzNextMs = 0;
}

static void buzzerTick() {
  if (!buzActive) return;
  uint32_t now = millis();
  if (buzNextMs != 0 && (int32_t)(now - buzNextMs) < 0) return;

  if (buzIdx >= MELODY_GOODJOB_LEN) { buzzerStop(); return; }

  int freq = MELODY_GOODJOB_NOTES[buzIdx];
  uint16_t dur = MELODY_GOODJOB_DUR_MS[buzIdx];

  if (freq <= 0) {
    ledcWriteTone(BUZZER_PIN, 0);
    ledcWrite(BUZZER_PIN, 0);
  } else {
    ledcWriteTone(BUZZER_PIN, (uint32_t)freq);
    ledcWrite(BUZZER_PIN, 512);
  }

  buzNextMs = now + dur;
  buzIdx++;
}

/* ===================== UART LINK ===================== */
HardwareSerial Link(1);
static String linkLineBuf;

static volatile bool evtStart=false, evtStop=false, evtCancel=false, evtBack=false, evtRetry=false;

static void linkSendLine(const String& s) { Link.print(s); Link.print("\n"); }

static String sanitizeForSet(const String& s) {
  String out = s;
  out.replace("\r", " ");
  out.replace("\n", " ");
  out.replace("\t", " ");
  return out;
}

static inline bool isUtf8Cont(uint8_t b) { return (b & 0xC0) == 0x80; }

static String utf8SafeChunk(const String& s, int i, int maxBytes) {
  int n = (int)s.length();
  int end = i + maxBytes;
  if (end > n) end = n;

  while (end > i && end < n && isUtf8Cont((uint8_t)s[end])) end--;
  if (end == i) {
    end = i + 1;
    while (end < n && isUtf8Cont((uint8_t)s[end])) end++;
  }
  return s.substring(i, end);
}

static String normalizeForUi(String s) {
  s.replace("—", "-");
  s.replace("–", "-");
  s.replace("“", "\"");
  s.replace("”", "\"");
  s.replace("‘", "'");
  s.replace("’", "'");
  return s;
}

static void ui_scr(const char* name) { linkSendLine(String("SCR:") + name); }
static void ui_set(const char* key, const String& val) { linkSendLine(String("SET:") + key + "=" + sanitizeForSet(val)); }

static void ui_msg_chunked(const String& rawMsg) {
  String msg = sanitizeForSet(rawMsg);
  msg = normalizeForUi(msg);

  linkSendLine(String("MSG:BEGIN=") + msg.length());

  const int CHUNK_BYTES = 60; // very safe for CYD line buffer (240)
  for (int i = 0; i < (int)msg.length();) {
    String part = utf8SafeChunk(msg, i, CHUNK_BYTES);
    linkSendLine(String("MSG:ADD=") + part);
    i += part.length();
    delay(2);
  }
  linkSendLine("MSG:END=1");
}

static void handleLinkLine(const String& line) {
  if (line == "EVT:START")  evtStart = true;
  else if (line == "EVT:STOP")   evtStop = true;
  else if (line == "EVT:CANCEL") evtCancel = true;
  else if (line == "EVT:BACK")   evtBack = true;
  else if (line == "EVT:RETRY")  evtRetry = true;
}

static void linkPoll() {
  while (Link.available()) {
    char c = (char)Link.read();
    if (c == '\n') {
      linkLineBuf.trim();
      if (linkLineBuf.length()) handleLinkLine(linkLineBuf);
      linkLineBuf = "";
    } else if (c != '\r') {
      if (linkLineBuf.length() < 220) linkLineBuf += c;
      else linkLineBuf = "";
    }
  }
}

/* ===================== STATE ===================== */
enum AppState { STATE_BOOT, STATE_START, STATE_RECORDING, STATE_PROCESSING, STATE_FEEDBACK, STATE_ERROR };
static AppState state = STATE_BOOT;

struct Settings {
  String system_name;
  String wifi_ssid;
  String wifi_pass;
  uint32_t max_record_seconds;
  String api_endpoint;
};
static Settings settings;

/* ===================== SD ===================== */
static bool initSD() {
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (SD.begin(SD_CS, SPI, 8000000)) return true;
  delay(50);
  return SD.begin(SD_CS, SPI, 1000000);
}

static bool writeDefaultSettings() {
  File f = SD.open(SETTINGS_PATH, FILE_WRITE);
  if (!f) return false;
  f.print(DEFAULT_SETTINGS_JSON);
  f.close();
  return true;
}

// ✅ NEW: reset /settings.json from default (TEMP behavior controlled by boolean)
static bool resetSettingsJsonFromDefault() {
  if (SD.exists(SETTINGS_PATH)) SD.remove(SETTINGS_PATH);
  delay(20);
  return writeDefaultSettings();
}

static uint32_t parseMaxRecordSeconds(JsonVariant v) {
  long val = 60;
  if (v.is<const char*>()) val = String((const char*)v.as<const char*>()).toInt();
  else if (v.is<long>()) val = v.as<long>();
  else if (v.is<int>()) val = v.as<int>();
  else if (v.is<uint32_t>()) val = (long)v.as<uint32_t>();
  if (val < 1) val = 1;
  if (val > 600) val = 600;
  return (uint32_t)val;
}

static bool loadSettings() {
  if (!SD.exists(SETTINGS_PATH)) {
    if (!writeDefaultSettings()) return false;
  }

  File f = SD.open(SETTINGS_PATH, FILE_READ);
  if (!f) return false;
  String json = f.readString();
  f.close();

  StaticJsonDocument<768> doc;
  if (deserializeJson(doc, json)) {
    writeDefaultSettings();
    return false;
  }

  bool hasAll =
    doc.containsKey("system_name") &&
    doc.containsKey("wifi_ssid") &&
    doc.containsKey("wifi_pass") &&
    doc.containsKey("max_record_seconds") &&
    doc.containsKey("api_endpoint");

  if (!hasAll) {
    writeDefaultSettings();
    return false;
  }

  settings.system_name = doc["system_name"].as<String>();
  settings.wifi_ssid   = doc["wifi_ssid"].as<String>();
  settings.wifi_pass   = doc["wifi_pass"].as<String>();
  settings.max_record_seconds = parseMaxRecordSeconds(doc["max_record_seconds"]);
  settings.api_endpoint = doc["api_endpoint"].as<String>();

  if (!settings.system_name.length()) settings.system_name = "SmartVocalCheck";
  if (!settings.api_endpoint.length()) settings.api_endpoint = "http://192.168.254.103:8000/analyze";
  return true;
}

/* ===================== WiFi (UPDATED: fallback rotation) ===================== */
static bool connectWiFiWithCreds(const char* ssid, const char* pass, uint32_t timeoutMs) {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);

  WiFi.begin(ssid, pass);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeoutMs) {
    linkPoll();
    buzzerTick();
    delay(150);
  }

  if (WiFi.status() == WL_CONNECTED) {
    currentConnectedSsid = String(ssid);
    Serial.printf("[WIFI] Connected SSID=%s IP=%s\n", ssid, WiFi.localIP().toString().c_str());
    return true;
  }
  return false;
}

static void wifiHardDisconnect() {
  WiFi.disconnect(true /*wifioff*/);
  delay(200);
  WiFi.mode(WIFI_OFF);
  delay(120);
}

static bool connectWiFiWithFallback(uint32_t timeoutMs = WIFI_CONNECT_TIMEOUT_MS) {
  // 1) Try primary from settings.json first (always)
  if (settings.wifi_ssid.length()) {
    Serial.printf("[WIFI] Try primary: %s\n", settings.wifi_ssid.c_str());
    if (connectWiFiWithCreds(settings.wifi_ssid.c_str(), settings.wifi_pass.c_str(), timeoutMs)) return true;
  }

  // 2) If primary fails, rotate through backups (round-robin start)
  if (BACKUP_WIFI_COUNT <= 0) return false;

  int startIdx = backupWifiRotateIndex;
  for (int k = 0; k < BACKUP_WIFI_COUNT; k++) {
    int i = (startIdx + k) % BACKUP_WIFI_COUNT;
    Serial.printf("[WIFI] Try backup[%d]: %s\n", i, BACKUP_WIFI_LIST[i].ssid);

    if (connectWiFiWithCreds(BACKUP_WIFI_LIST[i].ssid, BACKUP_WIFI_LIST[i].pass, timeoutMs)) {
      // next time start after this one (rotation)
      backupWifiRotateIndex = (i + 1) % BACKUP_WIFI_COUNT;
      return true;
    }
  }

  // rotate anyway (so next reconnect starts from next network)
  backupWifiRotateIndex = (backupWifiRotateIndex + 1) % BACKUP_WIFI_COUNT;
  return false;
}

// Backward-compat wrapper (your original calls)
static bool connectWiFi(uint32_t timeoutMs = WIFI_CONNECT_TIMEOUT_MS) {
  return connectWiFiWithFallback(timeoutMs);
}

/* ===================== WAV ===================== */
static void writeWavHeader(File& f, uint32_t sampleRate, uint16_t bitsPerSample, uint16_t channels, uint32_t dataBytes) {
  uint32_t chunkSize = 36 + dataBytes;
  uint32_t byteRate = sampleRate * channels * (bitsPerSample / 8);
  uint16_t blockAlign = channels * (bitsPerSample / 8);

  f.seek(0);
  f.write((const uint8_t*)"RIFF", 4); f.write((uint8_t*)&chunkSize, 4); f.write((const uint8_t*)"WAVE", 4);
  f.write((const uint8_t*)"fmt ", 4);
  uint32_t sub1 = 16; uint16_t fmt = 1;
  f.write((uint8_t*)&sub1, 4); f.write((uint8_t*)&fmt, 2);
  f.write((uint8_t*)&channels, 2); f.write((uint8_t*)&sampleRate, 4);
  f.write((uint8_t*)&byteRate, 4); f.write((uint8_t*)&blockAlign, 2);
  f.write((uint8_t*)&bitsPerSample, 2);
  f.write((const uint8_t*)"data", 4); f.write((uint8_t*)&dataBytes, 4);
}

/* ===================== I2S ===================== */
static i2s_chan_handle_t rx_chan = NULL;

static bool initI2S() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.auto_clear = true;
  if (i2s_new_channel(&chan_cfg, NULL, &rx_chan) != ESP_OK) return false;

  i2s_std_config_t std_cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)I2S_BCLK,
      .ws   = (gpio_num_t)I2S_WS,
      .dout = I2S_GPIO_UNUSED,
      .din  = (gpio_num_t)I2S_DIN,
      .invert_flags = { .mclk_inv=false, .bclk_inv=false, .ws_inv=false }
    }
  };

  if (i2s_channel_init_std_mode(rx_chan, &std_cfg) != ESP_OK) return false;
  if (i2s_channel_enable(rx_chan) != ESP_OK) return false;
  return true;
}

/* ===================== Recording / Cleanup ===================== */
static bool isRecording = false;
static uint32_t recordStartMs = 0;
static uint32_t secondsShown = 0;
static File recFile;
static uint32_t wavDataBytes = 0;

static bool cancelProcessing = false;
static bool processingStarted = false;

static void forceCleanupWav() {
  if (recFile) recFile.close();
  if (SD.exists(RECORD_PATH)) { SD.remove(RECORD_PATH); delay(20); }
}

static void abortAndCleanupRecording() {
  isRecording = false;
  if (recFile) { recFile.flush(); recFile.close(); }
  if (SD.exists(RECORD_PATH)) { SD.remove(RECORD_PATH); delay(20); }
  wavDataBytes = 0;
  secondsShown = 0;
}

/* ===================== UI helpers ===================== */
static void showBootUI(const String& statusLine) {
  ui_scr("BOOT");
  ui_set("TITLE", settings.system_name.length() ? settings.system_name : "SmartVocalCheck");
  ui_set("STATUS", statusLine);
  ui_set("SCORE", "");
  ui_set("MSG", "");
}

static void showStartUI(const String& statusLine = "Ready") {
  ui_scr("START");
  ui_set("TITLE", settings.system_name);
  ui_set("STATUS", statusLine);
  ui_set("SCORE", "");
  ui_set("MSG", "");
}

static void showProcessingUI(const String& statusLine = "Uploading...") {
  ui_scr("PROCESSING");
  ui_set("STATUS", statusLine);
}

static void showFeedbackUI(int score, const String& msg) {
  ui_scr("FEEDBACK");
  ui_set("SCORE", String(score));
  ui_msg_chunked(msg);
}

static void showErrorUI(const String& title, const String& msg) {
  ui_scr("ERROR");
  ui_set("SCORE", "");
  ui_set("TITLE", title);
  ui_msg_chunked(msg);
}

/* ===================== Start/Stop Recording ===================== */
static bool startRecording(String& failWhy) {
  failWhy = "";
  if (!rx_chan) { failWhy = "I2S not ready"; return false; }
  if (WiFi.status() != WL_CONNECTED) { failWhy = "WiFi not connected"; return false; }

  abortAndCleanupRecording();

  ui_set("SCORE", "");
  ui_set("MSG", "");

  recFile = SD.open(RECORD_PATH, FILE_WRITE);
  if (!recFile) { failWhy = "Open WAV FAIL"; return false; }

  writeWavHeader(recFile, SAMPLE_RATE, BITS_PER_SAMPLE, CHANNELS, 0);
  recFile.flush();

  wavDataBytes = 0;
  recordStartMs = millis();
  secondsShown = 0;
  isRecording = true;

  ui_scr("RECORDING");
  ui_set("REC_SEC", "0");
  ui_set("STATUS", "Recording...");
  return true;
}

static void stopRecordingFinalizeHeader() {
  if (!recFile) return;
  recFile.flush();
  writeWavHeader(recFile, SAMPLE_RATE, BITS_PER_SAMPLE, CHANNELS, wavDataBytes);
  recFile.flush();
  recFile.close();

  float wavSeconds = (float)wavDataBytes / (SAMPLE_RATE * (BITS_PER_SAMPLE / 8) * CHANNELS);
  Serial.printf("[WAV] dataBytes=%lu, seconds=%.2f\n", (unsigned long)wavDataBytes, wavSeconds);
}

static void stopRecording() {
  if (!isRecording) return;
  isRecording = false;
  stopRecordingFinalizeHeader();
}

/* ===================== Response parsing helpers ===================== */
static String trimLeadingSpaces(const String& s) {
  int i = 0;
  while (i < (int)s.length() && (s[i] == ' ' || s[i] == '\r' || s[i] == '\n' || s[i] == '\t')) i++;
  return s.substring(i);
}

static bool parseJsonScoreMessage(const String& body, int& outScore, String& outMsg) {
  String b = trimLeadingSpaces(body);

  size_t cap = b.length() + 1024;
  if (cap < 2048) cap = 2048;
  if (cap > 20000) cap = 20000;

  DynamicJsonDocument doc(cap);
  DeserializationError err = deserializeJson(doc, b);
  if (err) {
    Serial.print("[JSON] parse error: ");
    Serial.println(err.c_str());
    return false;
  }

  if (!doc.containsKey("score") || !doc.containsKey("message")) return false;
  outScore = doc["score"].as<int>();
  outMsg = doc["message"].as<String>();
  outMsg = normalizeForUi(outMsg);
  return true;
}

/* ===================== HTTP read helpers ===================== */
static bool waitForAnyByte(WiFiClient& c, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while ((millis() - t0) < timeoutMs) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) return false;

    if (c.available()) return true;
    if (!c.connected()) break;
    delay(2);
  }
  return false;
}

static bool readLine(WiFiClient& c, String& line, uint32_t timeoutMs) {
  line = "";
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) return false;

    while (c.available()) {
      char ch = (char)c.read();
      line += ch;
      if (line.endsWith("\r\n")) return true;
    }
    if (!c.connected() && !c.available()) break;
    delay(1);
  }
  return false;
}

static bool readHttpBodyChunked(WiFiClient& c, String& outBody, uint32_t timeoutMs) {
  outBody = "";
  for (;;) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) return false;

    String sizeLine;
    if (!readLine(c, sizeLine, timeoutMs)) return false;
    sizeLine.trim();

    int semi = sizeLine.indexOf(';');
    if (semi >= 0) sizeLine = sizeLine.substring(0, semi);
    sizeLine.trim();

    long chunkSize = strtol(sizeLine.c_str(), nullptr, 16);
    if (chunkSize < 0) return false;

    if (chunkSize == 0) {
      String trailer;
      while (readLine(c, trailer, timeoutMs)) {
        if (trailer == "\r\n") break;
      }
      return true;
    }

    long remaining = chunkSize;
    uint32_t start = millis();
    while (remaining > 0 && (millis() - start) < timeoutMs) {
      linkPoll();
      buzzerTick();
      if (evtCancel) { evtCancel=false; cancelProcessing=true; }
      if (cancelProcessing) return false;

      while (c.available() && remaining > 0) {
        outBody += (char)c.read();
        remaining--;
      }
      if (!c.connected() && !c.available() && remaining > 0) return false;
      delay(1);
    }
    if (remaining != 0) return false;

    uint32_t t0 = millis();
    while (!c.available() && (millis() - t0) < timeoutMs) { linkPoll(); buzzerTick(); delay(1); }
    if (c.available()) (void)c.read();
    t0 = millis();
    while (!c.available() && (millis() - t0) < timeoutMs) { linkPoll(); buzzerTick(); delay(1); }
    if (c.available()) (void)c.read();
  }
}

static bool readHttpResponse(WiFiClient& c, int& outStatus, String& outBody, String& outErr) {
  outStatus = 0;
  outBody = "";
  outErr = "";

  if (!waitForAnyByte(c, WAIT_FIRST_BYTE_MS)) {
    outErr = "No status line (no bytes)";
    return false;
  }

  String line;
  if (!readLine(c, line, HTTP_LINE_TIMEOUT_MS)) { outErr = "No status line"; return false; }
  line.trim();
  Serial.print("[HTTP] "); Serial.println(line);

  int sp1 = line.indexOf(' ');
  if (sp1 < 0) { outErr = "Bad status"; return false; }
  int sp2 = line.indexOf(' ', sp1 + 1);
  if (sp2 < 0) sp2 = line.length();
  outStatus = line.substring(sp1 + 1, sp2).toInt();

  bool chunked = false;
  long contentLen = -1;

  for (;;) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) { outErr="Canceled"; return false; }

    if (!readLine(c, line, HTTP_LINE_TIMEOUT_MS)) { outErr = "Hdr timeout"; return false; }
    if (line == "\r\n") break;

    String h = line; h.trim();
    String hl = h; hl.toLowerCase();

    if (hl.startsWith("content-length:")) {
      String v = h.substring(strlen("content-length:"));
      v.trim();
      contentLen = v.toInt();
    }
    if (hl.startsWith("transfer-encoding:") && hl.indexOf("chunked") >= 0) {
      chunked = true;
    }
  }

  if (chunked) {
    if (!readHttpBodyChunked(c, outBody, HTTP_BODY_TIMEOUT_MS)) { outErr = "Chunk read fail"; return false; }
    return true;
  }

  if (contentLen >= 0) {
    long remaining = contentLen;
    uint32_t start = millis();
    while (remaining > 0 && (millis() - start) < HTTP_BODY_TIMEOUT_MS) {
      linkPoll();
      buzzerTick();
      if (evtCancel) { evtCancel=false; cancelProcessing=true; }
      if (cancelProcessing) { outErr="Canceled"; return false; }

      while (c.available() && remaining > 0) {
        outBody += (char)c.read();
        remaining--;
      }
      if (!c.connected() && !c.available() && remaining > 0) { outErr = "Conn lost"; return false; }
      delay(1);
    }
    if (remaining != 0) { outErr = "Body timeout"; return false; }
    return true;
  }

  uint32_t start = millis();
  while ((c.connected() || c.available()) && (millis() - start) < HTTP_BODY_TIMEOUT_MS) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) { outErr="Canceled"; return false; }

    while (c.available()) outBody += (char)c.read();
    delay(1);
  }
  return true;
}

/* ===================== URL parsing ===================== */
static bool parseHttpUrl(const String& url, String& host, int& port, String& path, String& failA, String& failB) {
  failA=""; failB="";
  if (url.startsWith("https://")) { failA="HTTPS not supported"; failB="Use http:// or WiFiClientSecure"; return false; }
  if (!url.startsWith("http://")) { failA="Bad URL"; failB="Must start http://"; return false; }

  String u = url.substring(strlen("http://"));
  int slash = u.indexOf('/');
  String hostPort = (slash >= 0) ? u.substring(0, slash) : u;
  path = (slash >= 0) ? u.substring(slash) : "/";

  host = hostPort;
  port = 80;
  int colon = hostPort.indexOf(':');
  if (colon >= 0) {
    host = hostPort.substring(0, colon);
    port = hostPort.substring(colon + 1).toInt();
    if (port <= 0) port = 80;
  }
  return true;
}

/* ===================== Upload: multipart ===================== */
static bool uploadWavMultipart(const char* filePath, const String& url,
                               int& outScore, String& outMsg,
                               String& outFailA, String& outFailB) {
  outFailA=""; outFailB="";

  if (WiFi.status() != WL_CONNECTED) { outFailA="WiFi not conn"; return false; }
  if (!SD.exists(filePath)) { outFailA="No WAV file"; return false; }

  String host, path;
  int port = 80;
  if (!parseHttpUrl(url, host, port, path, outFailA, outFailB)) return false;

  File f = SD.open(filePath, FILE_READ);
  if (!f) { outFailA="Open WAV FAIL"; return false; }

  WiFiClient client;
  client.setTimeout(180);

  if (!client.connect(host.c_str(), port)) {
    f.close();
    outFailA="Connect FAIL";
    outFailB=host + ":" + String(port);
    return false;
  }

  String boundary = "----SmartVocalCheckBoundary7MA4YWxkTrZu0gW";
  String head =
    "--" + boundary + "\r\n"
    "Content-Disposition: form-data; name=\"file\"; filename=\"record.wav\"\r\n"
    "Content-Type: audio/wav\r\n\r\n";
  String tail = "\r\n--" + boundary + "--\r\n";

  uint32_t totalLen = head.length() + f.size() + tail.length();

  client.print(String("POST ") + path + " HTTP/1.1\r\n");
  client.print(String("Host: ") + host + "\r\n");
  client.print("User-Agent: SmartVocalCheck/1.0\r\n");
  client.print("Accept: application/json\r\n");
  client.print("Accept-Encoding: identity\r\n");
  client.print(String("Content-Type: multipart/form-data; boundary=") + boundary + "\r\n");
  client.print(String("Content-Length: ") + totalLen + "\r\n");
  client.print("Connection: close\r\n\r\n");

  client.print(head);

  uint8_t buf[1024];
  while (f.available()) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) { f.close(); client.stop(); outFailA="Canceled"; return false; }
    if (WiFi.status() != WL_CONNECTED) { f.close(); client.stop(); outFailA="WiFi dropped"; return false; }

    size_t n = f.read(buf, sizeof(buf));
    if (!n) break;
    size_t wr = client.write(buf, n);
    if (wr != n) {
      f.close(); client.stop();
      outFailA="Send FAIL";
      outFailB="Socket write";
      return false;
    }
    delay(1);
  }

  client.print(tail);
  f.close();

  int status = 0;
  String body, err;
  bool okResp = readHttpResponse(client, status, body, err);
  client.stop();

  if (!okResp) { outFailA="Resp FAIL"; outFailB=err; return false; }
  if (status < 200 || status >= 300) {
    outFailA="HTTP " + String(status);
    String shortBody = body; shortBody.replace("\r",""); shortBody.replace("\n"," ");
    if (shortBody.length() > 80) shortBody = shortBody.substring(0, 80);
    outFailB = shortBody.length() ? shortBody : "Server error";
    return false;
  }

  if (!parseJsonScoreMessage(body, outScore, outMsg)) {
    outFailA="JSON parse";
    outFailB="Missing keys/invalid JSON";
    Serial.println("[DEBUG] Body:");
    Serial.println(body);
    return false;
  }

  return true;
}

/* ===================== Upload: raw bytes ===================== */
static bool uploadWavRawBytes(const char* filePath, const String& url,
                              int& outScore, String& outMsg,
                              String& outFailA, String& outFailB) {
  outFailA=""; outFailB="";

  if (WiFi.status() != WL_CONNECTED) { outFailA="WiFi not conn"; return false; }
  if (!SD.exists(filePath)) { outFailA="No WAV file"; return false; }

  String host, path;
  int port = 80;
  if (!parseHttpUrl(url, host, port, path, outFailA, outFailB)) return false;

  File f = SD.open(filePath, FILE_READ);
  if (!f) { outFailA="Open WAV FAIL"; return false; }

  WiFiClient client;
  client.setTimeout(180);

  if (!client.connect(host.c_str(), port)) {
    f.close();
    outFailA="Connect FAIL";
    outFailB=host + ":" + String(port);
    return false;
  }

  uint32_t totalLen = f.size();

  client.print(String("POST ") + path + " HTTP/1.1\r\n");
  client.print(String("Host: ") + host + "\r\n");
  client.print("User-Agent: SmartVocalCheck/1.0\r\n");
  client.print("Accept: application/json\r\n");
  client.print("Accept-Encoding: identity\r\n");
  client.print("Content-Type: audio/wav\r\n");
  client.print(String("Content-Length: ") + totalLen + "\r\n");
  client.print("Connection: close\r\n\r\n");

  uint8_t buf[1024];
  while (f.available()) {
    linkPoll();
    buzzerTick();
    if (evtCancel) { evtCancel=false; cancelProcessing=true; }
    if (cancelProcessing) { f.close(); client.stop(); outFailA="Canceled"; return false; }
    if (WiFi.status() != WL_CONNECTED) { f.close(); client.stop(); outFailA="WiFi dropped"; return false; }

    size_t n = f.read(buf, sizeof(buf));
    if (!n) break;
    size_t wr = client.write(buf, n);
    if (wr != n) {
      f.close(); client.stop();
      outFailA="Send FAIL";
      outFailB="Socket write";
      return false;
    }
    delay(1);
  }
  f.close();

  int status = 0;
  String body, err;
  bool okResp = readHttpResponse(client, status, body, err);
  client.stop();

  if (!okResp) { outFailA="Resp FAIL"; outFailB=err; return false; }
  if (status < 200 || status >= 300) {
    outFailA="HTTP " + String(status);
    String shortBody = body; shortBody.replace("\r",""); shortBody.replace("\n"," ");
    if (shortBody.length() > 80) shortBody = shortBody.substring(0, 80);
    outFailB = shortBody.length() ? shortBody : "Server error";
    return false;
  }

  if (!parseJsonScoreMessage(body, outScore, outMsg)) {
    outFailA="JSON parse";
    outFailB="Missing keys/invalid JSON";
    Serial.println("[DEBUG] Body:");
    Serial.println(body);
    return false;
  }

  return true;
}

/* ===================== NEW: Decide if failure is connectivity-related ===================== */
static bool isConnectivityFail(const String& failA, const String& failB) {
  String a = failA; a.toLowerCase();
  String b = failB; b.toLowerCase();

  if (a.indexOf("wifi") >= 0) return true;
  if (a.indexOf("connect fail") >= 0) return true;
  if (a.indexOf("resp fail") >= 0) return true;
  if (b.indexOf("conn lost") >= 0) return true;
  if (b.indexOf("socket") >= 0) return true;
  if (b.indexOf("no status") >= 0) return true;

  return false;
}

static bool reconnectRotateAndRecoverToStart() {
  showProcessingUI("Reconnecting WiFi...");
  wifiHardDisconnect();

  // rotate + try again
  bool ok = connectWiFiWithFallback(WIFI_CONNECT_TIMEOUT_MS);

  if (ok) {
    // once connected: go back to START screen
    state = STATE_START;
    showStartUI("Ready");
    return true;
  }
  return false;
}

/* ===================== Recording loop ===================== */
static void recordLoop() {
  if (!isRecording) return;

  linkPoll();
  buzzerTick();

  if (evtStop) {
    evtStop = false;
    stopRecording();
    cancelProcessing = false;
    processingStarted = false;
    state = STATE_PROCESSING;
    showProcessingUI("Uploading...");
    return;
  }

  if (evtCancel) {
    evtCancel = false;
    abortAndCleanupRecording();
    state = STATE_START;
    showStartUI("Canceled");
    return;
  }

  uint32_t elapsedSec = (millis() - recordStartMs) / 1000;
  if (elapsedSec != secondsShown) {
    secondsShown = elapsedSec;
    ui_set("REC_SEC", String(secondsShown));
  }

  if (elapsedSec >= settings.max_record_seconds) {
    stopRecording();
    cancelProcessing = false;
    processingStarted = false;
    state = STATE_PROCESSING;
    showProcessingUI("Uploading...");
    return;
  }

  uint8_t i2sBuf[I2S_READ_BYTES];
  size_t bytesRead = 0;
  esp_err_t r = i2s_channel_read(rx_chan, i2sBuf, sizeof(i2sBuf), &bytesRead, 10);
  if (r != ESP_OK || bytesRead == 0) return;

  const int32_t* in = (const int32_t*)i2sBuf;
  size_t frames = bytesRead / 8;

  static int16_t out16[256];
  size_t idx = 0;

  for (size_t i = 0; i < frames; i++) {
    int32_t left32 = in[i * 2 + 0];
    int16_t s16 = (int16_t)(left32 >> 14);
    out16[idx++] = s16;

    if (idx >= 256) {
      size_t need = idx * sizeof(int16_t);
      size_t wr = recFile.write((uint8_t*)out16, need);
      if (wr != need) {
        abortAndCleanupRecording();
        state = STATE_ERROR;
        showErrorUI("SD WRITE FAIL", "Check SD wiring/card");
        return;
      }
      wavDataBytes += wr;
      idx = 0;
    }
  }

  if (idx > 0) {
    size_t need = idx * sizeof(int16_t);
    size_t wr = recFile.write((uint8_t*)out16, need);
    if (wr != need) {
      abortAndCleanupRecording();
      state = STATE_ERROR;
      showErrorUI("SD WRITE FAIL", "Check SD wiring/card");
      return;
    }
    wavDataBytes += wr;
  }

  yield();
}

/* ===================== BOOT sequence ===================== */
static bool bootDone = false;

static void bootStepPause() {
  uint32_t t0 = millis();
  while (millis() - t0 < BOOT_STAGE_PAUSE_MS) {
    linkPoll();
    buzzerTick();
    delay(10);
  }
}

static void doBootOnce() {
  if (bootDone) return;
  bootDone = true;

  settings.system_name = "SmartVocalCheck";

  ui_scr("BOOT");
  ui_set("TITLE", "SmartVocalCheck");
  ui_set("STATUS", "Booting...");
  ui_set("SCORE", "");
  ui_set("MSG", "");

  bootStepPause();

  showBootUI("Init SD...");
  if (!initSD()) { state = STATE_ERROR; showErrorUI("SD ERROR", "Check SD wiring/FAT32"); return; }
  bootStepPause();

  showBootUI("Cleanup files...");
  forceCleanupWav();
  bootStepPause();

  showBootUI("Load settings...");

  if (RESET_SETTINGS_JSON_ON_BOOT) {
    showBootUI("Reset settings.json...");
    resetSettingsJsonFromDefault();
    bootStepPause();
  }

  if (!loadSettings()) {
    settings.system_name = "SmartVocalCheck";
    settings.api_endpoint = "http://192.168.254.103:8000/analyze";
    settings.max_record_seconds = 60;
  }
  ui_set("TITLE", settings.system_name);
  bootStepPause();

  showBootUI("Init microphone...");
  if (!initI2S()) { state = STATE_ERROR; showErrorUI("I2S FAIL", "Check INMP441 wiring"); return; }
  bootStepPause();

  for (int attempt = 1; attempt <= WIFI_BOOT_ATTEMPTS; attempt++) {
    showBootUI("WiFi connect... (" + String(attempt) + "/" + String(WIFI_BOOT_ATTEMPTS) + ")");
    if (connectWiFi(WIFI_CONNECT_TIMEOUT_MS)) break;
    delay(WIFI_RETRY_PAUSE_MS);
    linkPoll();
    buzzerTick();
  }

  if (WiFi.status() != WL_CONNECTED) { state = STATE_ERROR; showErrorUI("WIFI FAIL", "Cannot connect. Check SSID/PASS"); return; }

  state = STATE_START;
  showStartUI("Ready");
}

/* ===================== Setup / Loop ===================== */
void setup() {
  Serial.begin(115200);
  delay(300);

  buzzerInit();

  Link.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  delay(120);

  state = STATE_BOOT;
}

void loop() {
  linkPoll();
  buzzerTick();

  if (state == STATE_BOOT) {
    doBootOnce();
    delay(5);
    return;
  }

  if (evtBack)  {
    evtBack=false;
    buzzerStop();
    cancelProcessing=true;
    processingStarted=false;
    abortAndCleanupRecording();
    state=STATE_START;
    showStartUI("Ready");
  }
  if (evtRetry) {
    evtRetry=false;
    buzzerStop();
    cancelProcessing=true;
    processingStarted=false;
    abortAndCleanupRecording();
    state=STATE_START;
    showStartUI("Ready");
  }

  if (evtStart) {
    evtStart = false;

    if (state == STATE_START || state == STATE_FEEDBACK || state == STATE_ERROR) {
      buzzerStop();

      if (WiFi.status() != WL_CONNECTED) {
        showProcessingUI("Reconnecting WiFi...");
        if (!connectWiFi(WIFI_CONNECT_TIMEOUT_MS)) {
          state = STATE_ERROR;
          showErrorUI("WIFI FAIL", "Cannot connect");
          delay(5);
          return;
        }
      }

      String why;
      if (startRecording(why)) state = STATE_RECORDING;
      else { state = STATE_ERROR; showErrorUI("REC FAIL", why); }
    }
  }

  if (state == STATE_RECORDING) {
    recordLoop();
    delay(2);
    return;
  }

  if (state == STATE_PROCESSING) {
    if (evtCancel) {
      evtCancel=false;
      buzzerStop();
      cancelProcessing=true;
      processingStarted=false;
      abortAndCleanupRecording();
      state=STATE_START;
      showStartUI("Canceled");
      delay(5);
      return;
    }

    if (!processingStarted) {
      processingStarted = true;
      cancelProcessing = false;

      showProcessingUI("Uploading...");

      int score = 0;
      String msg, failA, failB;
      bool ok = USE_RAW_UPLOAD
        ? uploadWavRawBytes(RECORD_PATH, settings.api_endpoint, score, msg, failA, failB)
        : uploadWavMultipart(RECORD_PATH, settings.api_endpoint, score, msg, failA, failB);

      if (cancelProcessing) {
        abortAndCleanupRecording();
        state = STATE_START;
        showStartUI("Canceled");
      } else if (ok) {
        state = STATE_FEEDBACK;
        showFeedbackUI(score, msg);
        buzzerPlayGoodJob();
      } else {
        // ✅ NEW: If failure looks like connectivity, rotate + reconnect, then return to START
        if (isConnectivityFail(failA, failB)) {
          bool recovered = reconnectRotateAndRecoverToStart();
          if (!recovered) {
            state = STATE_ERROR;
            showErrorUI("WIFI FAIL", "All WiFi networks failed");
          }
        } else {
          state = STATE_ERROR;
          showErrorUI("API FAIL", failA + " | " + failB);
        }
      }
    }

    delay(5);
    return;
  }

  if (evtStop) evtStop=false;
  if (evtCancel) evtCancel=false;

  delay(5);
}
