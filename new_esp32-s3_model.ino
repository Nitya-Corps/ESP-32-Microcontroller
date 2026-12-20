// ─────────────────────────────────────────────────────────────────────────────
// Nitya Robot — Waveshare ESP32-S3-Touch-LCD-3.5B Firmware (v1 API + Legacy)
//
// Supported Hardware:
//   - MCU     : ESP32-S3R8 (16MB Flash, 8MB OPI PSRAM)
//   - Display : AXS15231B 3.5" 320x480 QSPI (rotated to 480x320 landscape)
//   - Touch   : AXS15231B capacitive touch over I2C (addr 0x3B)
//   - Audio   : ES8311 codec (I2C init + I2S MCLK/BCLK/LRCK/DOUT)
//   - PMIC    : AXP2101 (optional init via USE_XPOWERS_AXP2101)
//
// Supported MQTT Topics (Outbound to Robot):
//   - robot/cmd/draw/{deviceId}          & robot/cmd/draw/all
//   - robot/cmd/speak/{deviceId}         & robot/cmd/speak/all
//   - robot/cmd/led/{deviceId}           & robot/cmd/led/all
//   - robot/cmd/pixelart/{deviceId}      & robot/cmd/pixelart/all
//   - robot/cmd/image/{deviceId}         & robot/cmd/image/all
//   - robot/cmd/task/{deviceId}          (v1: countdown + DONE / NOT DONE)
//   - robot/cmd/message/{deviceId}       (v1: parent message + optional TTS)
//   - robot/cmd/alarm/{deviceId}         (v1: alarm + countdown + DONE/NOT DONE)
//   - robot/cmd/task/cancel/{deviceId}   (v1: cancel active task/alarm)
//
// Supported MQTT Topics (Inbound to Go Backend):
//   - robot/health/{deviceId}            (heartbeat every 30s)
//   - robot/event/touch/{deviceId}       (legacy touch regions)
//   - robot/event/button/{deviceId}      (BOOT button press)
//   - robot/event/ack/{deviceId}         (v1: displayed / cancelled / failed)
//   - robot/event/task/{deviceId}        (v1: done / not_done)
//   - robot/log/event/{deviceId}         (diagnostic log events)
// ─────────────────────────────────────────────────────────────────────────────

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Arduino_GFX_Library.h>
#include <TJpg_Decoder.h>
#include <Audio.h>

#include "pin_config.h"
#include "es8311_init.h"

#ifdef USE_XPOWERS_AXP2101
#include <XPowersLib.h>
XPowersPMU pmu;
#endif

// ── WiFi / MQTT Configuration ────────────────────────────────────────────────
// Replace WiFi credentials with your network before flashing.
const char* WIFI_SSID   = "YOUR_WIFI_SSID";
const char* WIFI_PASS   = "YOUR_WIFI_PASSWORD";

const char* MQTT_BROKER = "26f381ba8eec4352898e76d562de555d.s1.eu.hivemq.cloud";
const int   MQTT_PORT   = 8883;
const char* MQTT_USER   = "srayansh";
const char* MQTT_PASS   = "Srayansh1";

// ── RGB565 Colors ────────────────────────────────────────────────────────────
static constexpr uint16_t COL_BLACK   = 0x0000;
static constexpr uint16_t COL_WHITE   = 0xFFFF;
static constexpr uint16_t COL_YELLOW  = 0xFFE0;
static constexpr uint16_t COL_GREEN   = 0x07E0;
static constexpr uint16_t COL_DKGREEN = 0x04A0;
static constexpr uint16_t COL_RED     = 0xF800;
static constexpr uint16_t COL_CYAN    = 0x07FF;
static constexpr uint16_t COL_ORANGE  = 0xFD20;
static constexpr uint16_t COL_HEADER  = 0x1967;
static constexpr uint16_t COL_MUTED   = 0x8410;
static constexpr uint16_t COL_CARD    = 0x18E3;

// ── Device ID & MQTT Topics ──────────────────────────────────────────────────
char DEVICE_ID[13] = "unknown";

char TOPIC_DRAW[48];
char TOPIC_DRAW_ALL[32];
char TOPIC_SPEAK[48];
char TOPIC_SPEAK_ALL[32];
char TOPIC_LED[48];
char TOPIC_LED_ALL[32];
char TOPIC_PIXEL_ART[48];
char TOPIC_PIXEL_ART_ALL[32];
char TOPIC_IMAGE_CMD[48];
char TOPIC_IMAGE_ALL[32];

char TOPIC_TASK[48];
char TOPIC_MESSAGE[48];
char TOPIC_ALARM[48];
char TOPIC_TASK_CANCEL[56];

char TOPIC_TOUCH_EVT[48];
char TOPIC_BUTTON_EVT[48];
char TOPIC_TASK_EVT[48];
char TOPIC_ACK_EVT[48];
char TOPIC_HEALTH[48];
char TOPIC_LOG[48];

// ── Display (AXS15231B QSPI via Arduino_GFX) ─────────────────────────────────
Arduino_DataBus* bus = new Arduino_ESP32QSPI(
    LCD_PIN_CS, LCD_PIN_SCK,
    LCD_PIN_D0, LCD_PIN_D1, LCD_PIN_D2, LCD_PIN_D3);

Arduino_GFX* panel = new Arduino_AXS15231B(
    bus, LCD_PIN_RST, 0 /* native rotation */, false /* IPS */,
    PANEL_NATIVE_W, PANEL_NATIVE_H);

// Off-screen framebuffer in PSRAM (smooth, zero-flicker rendering)
Arduino_GFX* gfx = panel;

// ── Audio, Network & MQTT ────────────────────────────────────────────────────
Audio            audio;
WiFiClientSecure wifiClient;
PubSubClient     mqtt(wifiClient);

bool es8311Ready = false;
bool audioActive = false;

// ── Touch State ──────────────────────────────────────────────────────────────
#define MAX_REGIONS 8
struct TouchRegion {
  char id[32];
  int  x, y, w, h;
};

TouchRegion   regions[MAX_REGIONS];
int           regionCount     = 0;
char          screenMeta[512] = "{}";
unsigned long lastTouchMs     = 0;

// ── Screen / Active Task / Message / Alarm State ─────────────────────────────
enum ScreenMode {
  SCREEN_IDLE,
  SCREEN_DRAW,
  SCREEN_TASK,
  SCREEN_MESSAGE,
  SCREEN_ALARM,
  SCREEN_IMAGE,
  SCREEN_PIXELART
};

ScreenMode    currentScreen = SCREEN_IDLE;
ScreenMode    prevScreen    = SCREEN_IDLE;
uint16_t      ledBarColor   = COL_HEADER;

struct ActiveTask {
  bool          active;
  bool          isAlarm;
  bool          hasTaskLog;
  char          commandId[64];
  char          taskId[64];
  int64_t       taskLogId;
  char          title[96];
  char          description[320];
  unsigned long startedMs;
  unsigned long durationMs;
  unsigned long lastDrawnSec;
};

struct ActiveMessage {
  bool          active;
  char          commandId[64];
  char          messageId[128];
  char          text[320];
  unsigned long startedMs;
  unsigned long durationMs;
};

ActiveTask    activeTask    = {};
ActiveMessage activeMessage = {};

// ── Bounded MQTT Command Queue (decouples callback from rendering/HTTPS) ────
constexpr size_t CMD_QUEUE_SIZE = 4;
constexpr size_t CMD_MAX_BYTES  = 8192;

struct PendingCommand {
  char   topic[64];
  char*  payload;
  size_t length;
};

PendingCommand cmdQueue[CMD_QUEUE_SIZE] = {};
size_t         cmdHead  = 0;
size_t         cmdCount = 0;

// ── Timers & Counters ────────────────────────────────────────────────────────
unsigned long lastHealthMs      = 0;
unsigned long lastUptickMs      = 0;
unsigned long lastMqttAttemptMs = 0;
unsigned long uptimeSeconds     = 0;
bool          btnBootLast       = false;
uint32_t      eventSeq          = 0;

// ── Forward Declarations ─────────────────────────────────────────────────────
void initTopics();
void initI2CPeripherals();
void initDisplay();
void initAudio();
void connectWiFi();
void connectMQTT();
void subscribeAll();
void publishHealth();
void publishLog(const char* eventType, const char* message);
void publishAck(const char* commandId, const char* status);
void publishTaskResponse(const char* response);
void publishTouchEvent(const char* regionId, int x, int y);
void publishButtonEvent(int pin, const char* id);
void showIdle();
void renderActiveTaskScreen(bool fullRedraw);
void renderActiveMessageScreen();
void drawWrappedText(const char* text, int x, int y, int maxW, int maxLines, uint16_t fg, uint16_t bg, uint8_t size);
void drawTimerMMSS(unsigned long remainSec, int x, int y, uint16_t bg);
bool readAXS15231BTouch(int& outX, int& outY);
void handleTouchPoint(int x, int y);
void handleImageCommand(const char* url);
void handlePixelArtCommand(JsonDocument& doc);
void executeDrawCmds(JsonArray cmds);
void processQueuedCommand(const char* topic, const char* payload, size_t len);
void enqueueCommand(const char* topic, const byte* payload, unsigned int len);
String makeEventId(const char* prefix);

// ── TJpg_Decoder Output Callback ─────────────────────────────────────────────
bool tftOutput(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  if (y >= SCR_H) return false;
  gfx->draw16bitRGBBitmap(x, y, bitmap, w, h);
  return true;
}

// ── Helper: Build Event ID ───────────────────────────────────────────────────
String makeEventId(const char* prefix) {
  eventSeq++;
  char buf[64];
  snprintf(buf, sizeof(buf), "%s_%s_%lu_%lu",
           prefix, DEVICE_ID, (unsigned long)millis(), (unsigned long)eventSeq);
  return String(buf);
}

// ── Helper: Device ID from MAC ───────────────────────────────────────────────
void initDeviceId() {
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(DEVICE_ID, sizeof(DEVICE_ID), "%02x%02x%02x%02x%02x%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void initTopics() {
  snprintf(TOPIC_DRAW,         sizeof(TOPIC_DRAW),         "robot/cmd/draw/%s",         DEVICE_ID);
  snprintf(TOPIC_DRAW_ALL,     sizeof(TOPIC_DRAW_ALL),     "robot/cmd/draw/all");
  snprintf(TOPIC_SPEAK,        sizeof(TOPIC_SPEAK),        "robot/cmd/speak/%s",        DEVICE_ID);
  snprintf(TOPIC_SPEAK_ALL,    sizeof(TOPIC_SPEAK_ALL),    "robot/cmd/speak/all");
  snprintf(TOPIC_LED,          sizeof(TOPIC_LED),          "robot/cmd/led/%s",          DEVICE_ID);
  snprintf(TOPIC_LED_ALL,      sizeof(TOPIC_LED_ALL),      "robot/cmd/led/all");
  snprintf(TOPIC_PIXEL_ART,    sizeof(TOPIC_PIXEL_ART),    "robot/cmd/pixelart/%s",     DEVICE_ID);
  snprintf(TOPIC_PIXEL_ART_ALL,sizeof(TOPIC_PIXEL_ART_ALL),"robot/cmd/pixelart/all");
  snprintf(TOPIC_IMAGE_CMD,    sizeof(TOPIC_IMAGE_CMD),    "robot/cmd/image/%s",        DEVICE_ID);
  snprintf(TOPIC_IMAGE_ALL,    sizeof(TOPIC_IMAGE_ALL),    "robot/cmd/image/all");

  snprintf(TOPIC_TASK,         sizeof(TOPIC_TASK),         "robot/cmd/task/%s",         DEVICE_ID);
  snprintf(TOPIC_MESSAGE,      sizeof(TOPIC_MESSAGE),      "robot/cmd/message/%s",      DEVICE_ID);
  snprintf(TOPIC_ALARM,        sizeof(TOPIC_ALARM),        "robot/cmd/alarm/%s",        DEVICE_ID);
  snprintf(TOPIC_TASK_CANCEL,  sizeof(TOPIC_TASK_CANCEL),  "robot/cmd/task/cancel/%s",  DEVICE_ID);

  snprintf(TOPIC_TOUCH_EVT,    sizeof(TOPIC_TOUCH_EVT),    "robot/event/touch/%s",      DEVICE_ID);
  snprintf(TOPIC_BUTTON_EVT,   sizeof(TOPIC_BUTTON_EVT),   "robot/event/button/%s",     DEVICE_ID);
  snprintf(TOPIC_TASK_EVT,     sizeof(TOPIC_TASK_EVT),     "robot/event/task/%s",       DEVICE_ID);
  snprintf(TOPIC_ACK_EVT,      sizeof(TOPIC_ACK_EVT),      "robot/event/ack/%s",        DEVICE_ID);
  snprintf(TOPIC_HEALTH,       sizeof(TOPIC_HEALTH),       "robot/health/%s",           DEVICE_ID);
  snprintf(TOPIC_LOG,          sizeof(TOPIC_LOG),          "robot/log/event/%s",        DEVICE_ID);
}

// ── Hardware Init ────────────────────────────────────────────────────────────
void initI2CPeripherals() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);

#ifdef USE_XPOWERS_AXP2101
  if (pmu.begin(Wire, AXP2101_I2C_ADDR, I2C_SDA_PIN, I2C_SCL_PIN)) {
    Serial.println("[pmu] AXP2101 initialized");
    pmu.enableALDO1();
    pmu.enableALDO2();
    pmu.enableALDO3();
    pmu.enableALDO4();
  } else {
    Serial.println("[pmu] AXP2101 not detected");
  }
#endif

  // Probe common peripherals for serial diagnostics
  Wire.beginTransmission(AXS15231B_TOUCH_ADDR);
  Serial.printf("[i2c] AXS15231B touch (0x%02X): %s\n",
                AXS15231B_TOUCH_ADDR, Wire.endTransmission() == 0 ? "OK" : "not found");

  Wire.beginTransmission(ES8311_I2C_ADDR);
  Serial.printf("[i2c] ES8311 codec (0x%02X): %s\n",
                ES8311_I2C_ADDR, Wire.endTransmission() == 0 ? "OK" : "not found");
}

void initDisplay() {
  if (!panel->begin()) {
    Serial.println("[display] panel->begin() failed!");
  }
  panel->setRotation(PANEL_ROTATION);

  // Backlight ON
  if (LCD_PIN_BL >= 0) {
    pinMode(LCD_PIN_BL, OUTPUT);
    digitalWrite(LCD_PIN_BL, HIGH);
  }

  gfx = panel;
  gfx->fillScreen(COL_BLACK);

  TJpgDec.setJpgScale(1);
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(tftOutput);

  Serial.printf("[display] ready (%dx%d)\n", gfx->width(), gfx->height());
}

void initAudio() {
  es8311Ready = ES8311::initPlayback(DEFAULT_VOLUME_PCT, ES8311_I2C_ADDR);
  Serial.printf("[audio] ES8311 init: %s\n", es8311Ready ? "OK" : "FAILED (check I2C/PCB rev)");

  audio.setPinout(I2S_BCLK_PIN, I2S_LRCK_PIN, I2S_DOUT_PIN, I2S_MCLK_PIN);
  audio.setVolume(21); // ESP32-audioI2S scale: 0..21 (ES8311 controls analog gain)
}

// ── UI Rendering ─────────────────────────────────────────────────────────────
void drawHeader(const char* title, uint16_t bg, uint16_t fg) {
  gfx->fillRect(0, 0, SCR_W, 48, bg);
  gfx->setTextColor(fg, bg);
  gfx->setTextSize(2);
  gfx->setCursor(14, 16);
  gfx->print(title);
}

void drawWrappedText(const char* text, int x, int y, int maxW, int maxLines,
                     uint16_t fg, uint16_t bg, uint8_t size) {
  if (!text || !text[0]) return;
  int charW  = 6 * size;
  int lineH  = 8 * size + 6;
  int maxCh  = max(1, maxW / charW);

  gfx->setTextColor(fg, bg);
  gfx->setTextSize(size);

  int line = 0;
  int len  = strlen(text);
  int idx  = 0;

  while (idx < len && line < maxLines) {
    while (idx < len && text[idx] == ' ') idx++;
    if (idx >= len) break;

    int take = min(maxCh, len - idx);
    int nl   = -1;
    for (int i = 0; i < take; i++) {
      if (text[idx + i] == '\n') {
        nl = i;
        break;
      }
    }
    if (nl >= 0) {
      take = nl;
    } else if (idx + take < len && text[idx + take] != ' ') {
      int sp = -1;
      for (int i = take - 1; i > 0; i--) {
        if (text[idx + i] == ' ') {
          sp = i;
          break;
        }
      }
      if (sp > 0) take = sp;
    }

    char lineBuf[128];
    int copyLen = min(take, (int)sizeof(lineBuf) - 1);
    memcpy(lineBuf, text + idx, copyLen);
    lineBuf[copyLen] = '\0';

    gfx->setCursor(x, y + line * lineH);
    gfx->print(lineBuf);

    idx += take;
    if (nl >= 0) idx++;
    line++;
  }
}

void drawTimerMMSS(unsigned long remainSec, int x, int y, uint16_t bg) {
  unsigned long mins = remainSec / 60;
  unsigned long secs = remainSec % 60;
  char buf[16];
  snprintf(buf, sizeof(buf), "%02lu:%02lu", mins, secs);

  gfx->fillRect(x, y, 160, 44, bg);
  gfx->setTextColor(COL_YELLOW, bg);
  gfx->setTextSize(4);
  gfx->setCursor(x, y + 6);
  gfx->print(buf);
}

void setTaskButtons() {
  regionCount = 2;
  strncpy(regions[0].id, "done", sizeof(regions[0].id));
  regions[0].x = 20;  regions[0].y = 240; regions[0].w = 205; regions[0].h = 62;

  strncpy(regions[1].id, "not_done", sizeof(regions[1].id));
  regions[1].x = 255; regions[1].y = 240; regions[1].w = 205; regions[1].h = 62;
}

void showIdle() {
  currentScreen = SCREEN_IDLE;
  regionCount   = 0;
  gfx->fillScreen(COL_BLACK);
  drawHeader("NITYA ROBOT", ledBarColor, COL_WHITE);

  // Cute friendly face
  gfx->fillCircle(170, 145, 24, COL_CYAN);
  gfx->fillCircle(310, 145, 24, COL_CYAN);
  gfx->fillCircle(175, 140, 8, COL_WHITE);
  gfx->fillCircle(315, 140, 8, COL_WHITE);
  gfx->fillRoundRect(195, 200, 90, 12, 6, COL_CYAN);

  gfx->setTextColor(COL_MUTED, COL_BLACK);
  gfx->setTextSize(1);
  gfx->setCursor(14, SCR_H - 20);
  gfx->printf("ID: %s  |  IP: %s  |  MQTT: %s",
              DEVICE_ID, WiFi.localIP().toString().c_str(),
              mqtt.connected() ? "OK" : "OFF");
}

void renderActiveTaskScreen(bool fullRedraw) {
  if (!activeTask.active) return;

  unsigned long elapsedMs = millis() - activeTask.startedMs;
  unsigned long remainSec = elapsedMs >= activeTask.durationMs
                                ? 0
                                : (activeTask.durationMs - elapsedMs) / 1000;

  if (fullRedraw) {
    gfx->fillScreen(COL_BLACK);
    if (activeTask.isAlarm) {
      drawHeader("NITYA  |  ALARM", COL_ORANGE, COL_BLACK);
    } else {
      drawHeader("NITYA  |  TASK", COL_HEADER, COL_WHITE);
    }

    drawWrappedText(activeTask.title, 18, 62, 290, 2, COL_YELLOW, COL_BLACK, 3);
    drawWrappedText(activeTask.description, 18, 134, SCR_W - 36, 3, COL_WHITE, COL_BLACK, 2);

    if (activeTask.hasTaskLog) {
      gfx->fillRoundRect(20, 240, 205, 62, 12, COL_DKGREEN);
      gfx->setTextColor(COL_WHITE, COL_DKGREEN);
      gfx->setTextSize(3);
      gfx->setCursor(82, 258);
      gfx->print("DONE");

      gfx->fillRoundRect(255, 240, 205, 62, 12, COL_RED);
      gfx->setTextColor(COL_WHITE, COL_RED);
      gfx->setTextSize(3);
      gfx->setCursor(284, 258);
      gfx->print("NOT DONE");

      setTaskButtons();
    } else {
      gfx->fillRoundRect(140, 240, 200, 62, 12, COL_ORANGE);
      gfx->setTextColor(COL_BLACK, COL_ORANGE);
      gfx->setTextSize(3);
      gfx->setCursor(208, 258);
      gfx->print("STOP");

      regionCount = 1;
      strncpy(regions[0].id, "stop", sizeof(regions[0].id));
      regions[0].x = 140; regions[0].y = 240; regions[0].w = 200; regions[0].h = 62;
    }
    activeTask.lastDrawnSec = 0xFFFFFFFFUL;
  }

  if (remainSec != activeTask.lastDrawnSec) {
    activeTask.lastDrawnSec = remainSec;
    drawTimerMMSS(remainSec, 315, 64, COL_BLACK);
  }
}

void renderActiveMessageScreen() {
  if (!activeMessage.active) return;
  regionCount = 0;
  gfx->fillScreen(COL_BLACK);
  drawHeader("NITYA  |  MESSAGE", COL_CYAN, COL_BLACK);

  gfx->fillRoundRect(16, 66, SCR_W - 32, SCR_H - 90, 14, COL_CARD);
  drawWrappedText(activeMessage.text, 30, 88, SCR_W - 60, 6, COL_WHITE, COL_CARD, 2);
}

// ── Legacy Canvas Draw ───────────────────────────────────────────────────────
void executeDrawCmds(JsonArray cmds) {
  for (JsonObject cmd : cmds) {
    const char* type = cmd["type"] | "";
    int         x    = cmd["x"]    | 0;
    int         y    = cmd["y"]    | 0;
    int         w    = cmd["w"]    | 0;
    int         h    = cmd["h"]    | 0;
    int         r    = cmd["r"]    | 8;
    uint16_t    col  = (uint16_t)(cmd["color"]    | 0);
    uint16_t    bg   = (uint16_t)(cmd["bg_color"] | 0);

    if      (strcmp(type, "clear")           == 0) gfx->fillScreen(col);
    else if (strcmp(type, "fill_rect")       == 0) gfx->fillRect(x, y, w, h, col);
    else if (strcmp(type, "rect")            == 0) gfx->drawRect(x, y, w, h, col);
    else if (strcmp(type, "fill_round_rect") == 0) gfx->fillRoundRect(x, y, w, h, r, col);
    else if (strcmp(type, "round_rect")      == 0) gfx->drawRoundRect(x, y, w, h, r, col);
    else if (strcmp(type, "fill_circle")     == 0) gfx->fillCircle(x, y, r, col);
    else if (strcmp(type, "circle")          == 0) gfx->drawCircle(x, y, r, col);
    else if (strcmp(type, "line")            == 0) gfx->drawLine(x, y, cmd["x2"] | 0, cmd["y2"] | 0, col);
    else if (strcmp(type, "pixel")           == 0) gfx->drawPixel(x, y, col);
    else if (strcmp(type, "text")            == 0) {
      const char* text = cmd["text"] | "";
      int  size = cmd["size"] | 2;
      bool wrap = cmd["wrap"] | false;
      gfx->setTextColor(col, bg);
      gfx->setTextSize(size);
      gfx->setTextWrap(wrap);
      gfx->setCursor(x, y);
      gfx->print(text);
    }
  }
}

void handlePixelArtCommand(JsonDocument& doc) {
  int width  = doc["width"]  | 0;
  int height = doc["height"] | 0;
  int scale  = doc["scale"]  | 1;
  const char* data = doc["data"] | "";
  JsonArray palette = doc["palette"].as<JsonArray>();

  if (width <= 0 || height <= 0 || scale <= 0 || palette.size() == 0 || !data[0]) return;

  uint16_t colors[32];
  size_t palCount = min((size_t)32, palette.size());
  for (size_t i = 0; i < palCount; i++) {
    const char* hexStr = palette[i] | "#000000";
    if (hexStr[0] == '#') hexStr++;
    unsigned long rgb = strtoul(hexStr, nullptr, 16);
    uint8_t r = (rgb >> 16) & 0xFF;
    uint8_t g = (rgb >> 8) & 0xFF;
    uint8_t b = rgb & 0xFF;
    colors[i] = gfx->color565(r, g, b);
  }

  gfx->fillScreen(COL_BLACK);
  int startX = max(0, (SCR_W - width * scale) / 2);
  int startY = max(0, (SCR_H - height * scale) / 2);
  int dataLen = strlen(data);

  for (int y = 0; y < height; y++) {
    for (int x = 0; x < width; x++) {
      int idx = y * width + x;
      if (idx >= dataLen) break;
      char ch = data[idx];
      int pIdx = -1;
      if (ch >= '0' && ch <= '9') pIdx = ch - '0';
      else if (ch >= 'a' && ch <= 'f') pIdx = 10 + (ch - 'a');
      else if (ch >= 'A' && ch <= 'F') pIdx = 10 + (ch - 'A');
      if (pIdx >= 0 && pIdx < (int)palCount) {
        gfx->fillRect(startX + x * scale, startY + y * scale, scale, scale, colors[pIdx]);
      }
    }
  }
  currentScreen = SCREEN_PIXELART;
  regionCount   = 0;
}

void handleImageCommand(const char* url) {
  if (!url || !url[0]) return;
  HTTPClient http;
  http.setTimeout(10000);
  if (!http.begin(url)) {
    Serial.println("[image] http.begin failed");
    return;
  }
  int code = http.GET();
  if (code != HTTP_CODE_OK) {
    Serial.printf("[image] HTTP %d\n", code);
    http.end();
    return;
  }
  int len = http.getSize();
  if (len <= 0 || len > 200000) {
    http.end();
    return;
  }
  uint8_t* buf = (uint8_t*)ps_malloc(len);
  if (!buf) buf = (uint8_t*)malloc(len);
  if (!buf) {
    http.end();
    return;
  }
  WiFiClient* stream = http.getStreamPtr();
  size_t readTotal = 0;
  unsigned long start = millis();
  while (readTotal < (size_t)len && millis() - start < 8000) {
    size_t avail = stream->available();
    if (avail > 0) {
      int n = stream->readBytes(buf + readTotal, min(avail, (size_t)len - readTotal));
      if (n > 0) readTotal += n;
    } else {
      delay(5);
    }
  }
  http.end();

  if (readTotal > 0) {
    gfx->fillScreen(COL_BLACK);
    TJpgDec.drawJpg(0, 0, buf, readTotal);
    currentScreen = SCREEN_IMAGE;
    regionCount   = 0;
  }
  free(buf);
}

// ── Audio Helper ─────────────────────────────────────────────────────────────
void startSpeechURL(const char* url) {
  if (!url || !url[0]) return;
  Serial.printf("[audio] playing URL: %s\n", url);
  if (audio.isRunning()) {
    audio.stopSong();
  }
  bool ok = audio.connecttohost(url);
  audioActive = ok;
  if (!ok) {
    Serial.println("[audio] connecttohost failed");
  }
}

// ── AXS15231B I2C Capacitive Touch ───────────────────────────────────────────
bool readAXS15231BTouch(int& outX, int& outY) {
  static const uint8_t readCmd[11] = {
    0xB5, 0xAB, 0xA5, 0x5A, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00
  };
  uint8_t data[8] = {};

  Wire.beginTransmission(AXS15231B_TOUCH_ADDR);
  Wire.write(readCmd, sizeof(readCmd));
  if (Wire.endTransmission() != 0) return false;

  if (Wire.requestFrom((int)AXS15231B_TOUCH_ADDR, 8) != 8) return false;
  for (int i = 0; i < 8; i++) data[i] = Wire.read();

  uint8_t points = data[1];
  if (points == 0 || points > 5) return false;

  int rawX = ((data[2] & 0x0F) << 8) | data[3];
  int rawY = ((data[4] & 0x0F) << 8) | data[5];

  if (PANEL_ROTATION == 1) {
    outX = rawY;
    outY = PANEL_NATIVE_W - 1 - rawX;
  } else if (PANEL_ROTATION == 3) {
    outX = PANEL_NATIVE_H - 1 - rawY;
    outY = rawX;
  } else {
    outX = rawX;
    outY = rawY;
  }

  outX = constrain(outX, 0, SCR_W - 1);
  outY = constrain(outY, 0, SCR_H - 1);
  return true;
}

void handleTouchPoint(int x, int y) {
  unsigned long now = millis();
  if (now - lastTouchMs < 300) return;
  lastTouchMs = now;

  Serial.printf("[touch] x=%d y=%d\n", x, y);

  for (int i = 0; i < regionCount; i++) {
    TouchRegion& r = regions[i];
    if (x >= r.x && x <= r.x + r.w && y >= r.y && y <= r.y + r.h) {
      if ((currentScreen == SCREEN_TASK || currentScreen == SCREEN_ALARM) && activeTask.active) {
        if (strcmp(r.id, "done") == 0 && activeTask.hasTaskLog) {
          publishTaskResponse("done");
          activeTask.active = false;
          showIdle();
          return;
        }
        if (strcmp(r.id, "not_done") == 0 && activeTask.hasTaskLog) {
          publishTaskResponse("not_done");
          activeTask.active = false;
          showIdle();
          return;
        }
        if (strcmp(r.id, "stop") == 0) {
          activeTask.active = false;
          showIdle();
          return;
        }
      } else {
        publishTouchEvent(r.id, x, y);
        return;
      }
    }
  }
}

// ── MQTT Publishers ──────────────────────────────────────────────────────────
void publishHealth() {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["ip"]     = WiFi.localIP().toString();
  doc["uptime"] = String(uptimeSeconds) + "s";
  doc["status"] = "online";
  char buf[160];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_HEALTH, (const uint8_t*)buf, n, false);
}

void publishLog(const char* eventType, const char* message) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["event_type"] = eventType;
  doc["message"]    = message;
  char buf[256];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_LOG, (const uint8_t*)buf, n, false);
}

void publishAck(const char* commandId, const char* status) {
  if (!mqtt.connected() || !commandId || !commandId[0]) return;
  JsonDocument doc;
  doc["event_id"]   = makeEventId("ack");
  doc["command_id"] = commandId;
  doc["status"]     = status;
  char buf[256];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_ACK_EVT, (const uint8_t*)buf, n, false);
}

void publishTaskResponse(const char* response) {
  if (!mqtt.connected() || !activeTask.hasTaskLog) return;
  JsonDocument doc;
  doc["event_id"]    = makeEventId("evt");
  doc["command_id"]  = activeTask.commandId;
  doc["task_id"]     = activeTask.taskId;
  doc["task_log_id"] = activeTask.taskLogId;
  doc["response"]    = response;
  char buf[320];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_TASK_EVT, (const uint8_t*)buf, n, false);
  Serial.printf("[task] sent response=%s task_log_id=%lld\n",
                response, (long long)activeTask.taskLogId);
}

void publishTouchEvent(const char* regionId, int x, int y) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["region"] = regionId;
  doc["x"]      = x;
  doc["y"]      = y;
  JsonDocument metaDoc;
  if (deserializeJson(metaDoc, screenMeta) == DeserializationError::Ok) {
    doc["meta"] = metaDoc.as<JsonObject>();
  }
  char buf[640];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_TOUCH_EVT, (const uint8_t*)buf, n, false);
}

void publishButtonEvent(int pin, const char* id) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["pin"] = pin;
  doc["id"]  = id;
  char buf[128];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_BUTTON_EVT, (const uint8_t*)buf, n, false);
}

// ── Command Queue & Dispatch ─────────────────────────────────────────────────
void enqueueCommand(const char* topic, const byte* payload, unsigned int len) {
  if (len == 0 || len >= CMD_MAX_BYTES) {
    Serial.printf("[mqtt] dropped oversized payload (%u bytes) on %s\n", len, topic);
    return;
  }
  if (cmdCount >= CMD_QUEUE_SIZE) {
    Serial.printf("[mqtt] queue full, dropping %s\n", topic);
    return;
  }
  char* copy = (char*)ps_malloc(len + 1);
  if (!copy) copy = (char*)malloc(len + 1);
  if (!copy) return;

  memcpy(copy, payload, len);
  copy[len] = '\0';

  size_t tail = (cmdHead + cmdCount) % CMD_QUEUE_SIZE;
  strncpy(cmdQueue[tail].topic, topic, sizeof(cmdQueue[tail].topic) - 1);
  cmdQueue[tail].topic[sizeof(cmdQueue[tail].topic) - 1] = '\0';
  cmdQueue[tail].payload = copy;
  cmdQueue[tail].length  = len;
  cmdCount++;
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  enqueueCommand(topic, payload, length);
}

void processQueuedCommand(const char* topic, const char* payload, size_t len) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, len);
  if (err) {
    Serial.printf("[mqtt] JSON parse error on %s: %s\n", topic, err.c_str());
    return;
  }

  // ── v1: Task ───────────────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_TASK) == 0) {
    memset(&activeTask, 0, sizeof(activeTask));
    activeTask.active     = true;
    activeTask.isAlarm    = false;
    activeTask.hasTaskLog = true;
    strncpy(activeTask.commandId, doc["command_id"] | "", sizeof(activeTask.commandId) - 1);
    if (doc["task_id"].is<const char*>()) {
      strncpy(activeTask.taskId, doc["task_id"] | "", sizeof(activeTask.taskId) - 1);
    } else if (!doc["task_id"].isNull()) {
      snprintf(activeTask.taskId, sizeof(activeTask.taskId), "%lld", doc["task_id"].as<long long>());
    }
    activeTask.taskLogId = doc["task_log_id"] | (int64_t)0;
    strncpy(activeTask.title, doc["title"] | "Task", sizeof(activeTask.title) - 1);
    strncpy(activeTask.description, doc["description"] | "", sizeof(activeTask.description) - 1);
    int durSec = doc["duration_seconds"] | 60;
    activeTask.durationMs = (unsigned long)max(1, durSec) * 1000UL;
    activeTask.startedMs  = millis();

    activeMessage.active = false;
    currentScreen = SCREEN_TASK;
    renderActiveTaskScreen(true);
    publishAck(activeTask.commandId, "displayed");
    return;
  }

  // ── v1: Parent Message ─────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_MESSAGE) == 0) {
    prevScreen = (currentScreen == SCREEN_MESSAGE) ? SCREEN_IDLE : currentScreen;
    memset(&activeMessage, 0, sizeof(activeMessage));
    activeMessage.active = true;
    strncpy(activeMessage.commandId, doc["command_id"] | "", sizeof(activeMessage.commandId) - 1);
    strncpy(activeMessage.messageId, doc["message_id"] | "", sizeof(activeMessage.messageId) - 1);
    strncpy(activeMessage.text, doc["text"] | "", sizeof(activeMessage.text) - 1);
    int durSec = doc["display_duration_seconds"] | 30;
    activeMessage.durationMs = (unsigned long)max(1, durSec) * 1000UL;
    activeMessage.startedMs  = millis();

    currentScreen = SCREEN_MESSAGE;
    renderActiveMessageScreen();
    publishAck(activeMessage.commandId, "displayed");

    bool speak = doc["speak"] | false;
    const char* audioUrl = doc["audio_url"] | "";
    if (speak && audioUrl[0]) {
      startSpeechURL(audioUrl);
    }
    return;
  }

  // ── v1: Alarm ──────────────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_ALARM) == 0) {
    memset(&activeTask, 0, sizeof(activeTask));
    activeTask.active     = true;
    activeTask.isAlarm    = true;
    activeTask.hasTaskLog = !doc["task_log_id"].isNull() && (doc["task_log_id"].as<int64_t>() > 0);
    strncpy(activeTask.commandId, doc["command_id"] | "", sizeof(activeTask.commandId) - 1);
    if (activeTask.hasTaskLog) {
      activeTask.taskLogId = doc["task_log_id"].as<int64_t>();
    }
    strncpy(activeTask.title, doc["title"] | "Alarm", sizeof(activeTask.title) - 1);
    strncpy(activeTask.description, doc["message"] | "", sizeof(activeTask.description) - 1);
    int durSec = doc["duration_seconds"] | 60;
    activeTask.durationMs = (unsigned long)max(1, durSec) * 1000UL;
    activeTask.startedMs  = millis();

    activeMessage.active = false;
    currentScreen = SCREEN_ALARM;
    renderActiveTaskScreen(true);
    publishAck(activeTask.commandId, "displayed");
    return;
  }

  // ── v1: Cancel Active Task ─────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_TASK_CANCEL) == 0) {
    const char* cancelCmdId = doc["command_id"] | "";
    int64_t targetLogId     = doc["task_log_id"] | (int64_t)0;
    if (activeTask.active && activeTask.taskLogId == targetLogId) {
      activeTask.active = false;
      if (currentScreen == SCREEN_TASK || currentScreen == SCREEN_ALARM) {
        showIdle();
      }
    }
    publishAck(cancelCmdId, "cancelled");
    return;
  }

  // ── Legacy: Speak ──────────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_SPEAK) == 0 || strcmp(topic, TOPIC_SPEAK_ALL) == 0) {
    const char* url = doc["url"] | "";
    if (url[0]) {
      startSpeechURL(url);
    }
    return;
  }

  // ── Legacy: LED status bar color ───────────────────────────────────────────
  if (strcmp(topic, TOPIC_LED) == 0 || strcmp(topic, TOPIC_LED_ALL) == 0) {
    const char* state = doc["state"] | "off";
    if      (strcmp(state, "start")    == 0) ledBarColor = COL_CYAN;
    else if (strcmp(state, "progress") == 0) ledBarColor = COL_ORANGE;
    else if (strcmp(state, "done")     == 0) ledBarColor = COL_DKGREEN;
    else                                     ledBarColor = COL_HEADER;
    if (currentScreen == SCREEN_IDLE) showIdle();
    return;
  }

  // ── Legacy: Draw ───────────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_DRAW) == 0 || strcmp(topic, TOPIC_DRAW_ALL) == 0) {
    activeTask.active    = false;
    activeMessage.active = false;
    regionCount          = 0;

    if (doc["cmds"].is<JsonArray>()) {
      executeDrawCmds(doc["cmds"].as<JsonArray>());
    }
    if (doc["regions"].is<JsonArray>()) {
      JsonArray arr = doc["regions"].as<JsonArray>();
      for (JsonObject r : arr) {
        if (regionCount >= MAX_REGIONS) break;
        strncpy(regions[regionCount].id, r["id"] | "", sizeof(regions[regionCount].id) - 1);
        regions[regionCount].x = r["x"] | 0;
        regions[regionCount].y = r["y"] | 0;
        regions[regionCount].w = r["w"] | 0;
        regions[regionCount].h = r["h"] | 0;
        regionCount++;
      }
    }
    if (!doc["meta"].isNull()) {
      serializeJson(doc["meta"], screenMeta, sizeof(screenMeta));
    } else {
      strcpy(screenMeta, "{}");
    }
    currentScreen = SCREEN_DRAW;
    return;
  }

  // ── Legacy: Pixel Art ──────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_PIXEL_ART) == 0 || strcmp(topic, TOPIC_PIXEL_ART_ALL) == 0) {
    handlePixelArtCommand(doc);
    return;
  }

  // ── Legacy: Image ──────────────────────────────────────────────────────────
  if (strcmp(topic, TOPIC_IMAGE_CMD) == 0 || strcmp(topic, TOPIC_IMAGE_ALL) == 0) {
    handleImageCommand(doc["url"] | "");
    return;
  }
}

// ── WiFi & MQTT Connection ───────────────────────────────────────────────────
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("[wifi] connecting");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[wifi] connected: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[wifi] timeout — will retry in loop()");
  }
}

void subscribeAll() {
  mqtt.subscribe(TOPIC_DRAW, 1);
  mqtt.subscribe(TOPIC_DRAW_ALL, 1);
  mqtt.subscribe(TOPIC_SPEAK, 1);
  mqtt.subscribe(TOPIC_SPEAK_ALL, 1);
  mqtt.subscribe(TOPIC_LED, 1);
  mqtt.subscribe(TOPIC_LED_ALL, 1);
  mqtt.subscribe(TOPIC_PIXEL_ART, 1);
  mqtt.subscribe(TOPIC_PIXEL_ART_ALL, 1);
  mqtt.subscribe(TOPIC_IMAGE_CMD, 1);
  mqtt.subscribe(TOPIC_IMAGE_ALL, 1);

  mqtt.subscribe(TOPIC_TASK, 1);
  mqtt.subscribe(TOPIC_MESSAGE, 1);
  mqtt.subscribe(TOPIC_ALARM, 1);
  mqtt.subscribe(TOPIC_TASK_CANCEL, 1);

  Serial.println("[mqtt] subscribed to all legacy + v1 topics");
}

void connectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  wifiClient.setInsecure(); // Replace with HiveMQ root CA for strict TLS pinning
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(CMD_MAX_BYTES);

  char clientId[40];
  snprintf(clientId, sizeof(clientId), "nitya-s3-%s", DEVICE_ID);

  if (mqtt.connect(clientId, MQTT_USER, MQTT_PASS)) {
    Serial.println("[mqtt] connected");
    subscribeAll();
    publishHealth();
    if (currentScreen == SCREEN_IDLE) showIdle();
  } else {
    Serial.printf("[mqtt] connect failed rc=%d\n", mqtt.state());
  }
}

// ── Arduino Entry Points ─────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Nitya Robot ESP32-S3-Touch-LCD-3.5B ===");

  if (BTN_BOOT_PIN >= 0) {
    pinMode(BTN_BOOT_PIN, INPUT_PULLUP);
  }

  initI2CPeripherals();
  initDisplay();
  initAudio();

  connectWiFi();
  initDeviceId();
  initTopics();
  Serial.printf("[id] DEVICE_ID=%s\n", DEVICE_ID);

  showIdle();
  connectMQTT();
}

void loop() {
  // Keep audio decoding smooth
  audio.loop();

  unsigned long now = millis();

  // Uptime counter (1s)
  if (now - lastUptickMs >= 1000) {
    lastUptickMs = now;
    uptimeSeconds++;
  }

  // WiFi / MQTT reconnect handling
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastMqttAttemptMs > 10000) {
      lastMqttAttemptMs = now;
      connectWiFi();
    }
  } else if (!mqtt.connected()) {
    if (now - lastMqttAttemptMs > 5000) {
      lastMqttAttemptMs = now;
      connectMQTT();
    }
  } else {
    mqtt.loop();
  }

  // Drain one queued MQTT command per loop tick
  if (cmdCount > 0) {
    PendingCommand item = cmdQueue[cmdHead];
    cmdQueue[cmdHead].payload = nullptr;
    cmdHead = (cmdHead + 1) % CMD_QUEUE_SIZE;
    cmdCount--;

    processQueuedCommand(item.topic, item.payload, item.length);
    free(item.payload);
  }

  // Heartbeat every 30s
  if (mqtt.connected() && now - lastHealthMs >= 30000) {
    lastHealthMs = now;
    publishHealth();
  }

  // Live countdown timer refresh for active task/alarm
  if ((currentScreen == SCREEN_TASK || currentScreen == SCREEN_ALARM) && activeTask.active) {
    renderActiveTaskScreen(false);
  }

  // Auto-dismiss parent message after configured duration
  if (currentScreen == SCREEN_MESSAGE && activeMessage.active) {
    if (now - activeMessage.startedMs >= activeMessage.durationMs) {
      activeMessage.active = false;
      if (activeTask.active) {
        currentScreen = activeTask.isAlarm ? SCREEN_ALARM : SCREEN_TASK;
        renderActiveTaskScreen(true);
      } else {
        showIdle();
      }
    }
  }

  // Poll capacitive touch
  int tx = 0, ty = 0;
  if (readAXS15231BTouch(tx, ty)) {
    handleTouchPoint(tx, ty);
  }

  // Optional BOOT button event (active LOW)
  if (BTN_BOOT_PIN >= 0) {
    bool pressed = (digitalRead(BTN_BOOT_PIN) == LOW);
    if (pressed && !btnBootLast) {
      publishButtonEvent(BTN_BOOT_PIN, "boot");
    }
    btnBootLast = pressed;
  }
}
