#define NITYA_AUDIO 0
#define NITYA_BUTTON 0
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <TFT_eSPI.h>
#include <TJpg_Decoder.h>
#if NITYA_AUDIO
#include <Audio.h>
#endif

// ── WiFi / MQTT ───────────────────────────────────────────────────────────────
#include "Secrets.h"

char DEVICE_ID[13] = "unknown";

char TOPIC_DRAW[48];
char TOPIC_DRAW_ALL[32];
char TOPIC_SPEAK[48];
char TOPIC_SPEAK_ALL[32];
char TOPIC_PIXEL_ART[48];
char TOPIC_IMAGE_CMD[48];
char TOPIC_BUTTON_EVT[48];
char TOPIC_HEALTH[32];
char TOPIC_LOG[48];
char TOPIC_ASK[48];

// ── GPIO pins ─────────────────────────────────────────────────────────────────
#define I2S_BCLK    18
#define I2S_LRC     22
#define I2S_DOUT    19
#define BTN_1       14
#if NITYA_BUTTON && BTN_1 == TFT_D7
#error "Move the button off LCD D7 and update BTN_1 before enabling it."
#endif
#ifndef TFT_PARALLEL_8_BIT
#error "Missing Nitya build_opt.h parallel display settings"
#endif
static_assert(TFT_WIDTH == 320 && TFT_HEIGHT == 480, "Expected native 320x480 TFT");

// ── Display constants ─────────────────────────────────────────────────────────
#define SCR_W  480
#define SCR_H  320

// ── Touch regions ─────────────────────────────────────────────────────────────
#define MAX_REGIONS 8

struct TouchRegion {
  char  id[32];
  int   x, y, w, h;
};

TouchRegion regions[MAX_REGIONS];
int         regionCount = 0;
char        screenMeta[512] = "{}";

// ── Globals ───────────────────────────────────────────────────────────────────
TFT_eSPI         tft = TFT_eSPI();
#if NITYA_AUDIO
Audio            audio;
#endif
WiFiClientSecure wifiClient;
PubSubClient     mqtt(wifiClient);

unsigned long lastHealthMs  = 0;
unsigned long uptimeSeconds = 0;
unsigned long lastUptickMs  = 0;
bool          btn1Last      = false;

// ── Forward declarations ──────────────────────────────────────────────────────
void publishHealth();
void publishLog(const char* eventType, const char* message);
void connectWiFi();
void connectMQTT();
void subscribeAll();
void reconnectMQTT();
void showIdle();

// ── Generic canvas ────────────────────────────────────────────────────────────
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

    if      (strcmp(type, "clear")           == 0) tft.fillScreen(col);
    else if (strcmp(type, "fill_rect")       == 0) tft.fillRect(x, y, w, h, col);
    else if (strcmp(type, "rect")            == 0) tft.drawRect(x, y, w, h, col);
    else if (strcmp(type, "fill_round_rect") == 0) tft.fillRoundRect(x, y, w, h, r, col);
    else if (strcmp(type, "round_rect")      == 0) tft.drawRoundRect(x, y, w, h, r, col);
    else if (strcmp(type, "fill_circle")     == 0) tft.fillCircle(x, y, r, col);
    else if (strcmp(type, "circle")          == 0) tft.drawCircle(x, y, r, col);
    else if (strcmp(type, "line")            == 0) tft.drawLine(x, y, cmd["x2"] | 0, cmd["y2"] | 0, col);
    else if (strcmp(type, "pixel")           == 0) tft.drawPixel(x, y, col);
    else if (strcmp(type, "text")            == 0) {
      const char* text = cmd["text"] | "";
      int  size = cmd["size"] | 2;
      bool wrap = cmd["wrap"] | false;
      tft.setTextColor(col, bg);
      tft.setTextSize(size);
      tft.setTextWrap(wrap);
      tft.setCursor(x, y);
      tft.print(text);
    }
  }
}

void parseRegions(JsonArray arr) {
  regionCount = 0;
  for (JsonObject reg : arr) {
    if (regionCount >= MAX_REGIONS) break;
    TouchRegion& tr = regions[regionCount];
    strncpy(tr.id, reg["id"] | "", sizeof(tr.id) - 1);
    tr.id[sizeof(tr.id) - 1] = '\0';
    tr.x = reg["x"] | 0;
    tr.y = reg["y"] | 0;
    tr.w = reg["w"] | 0;
    tr.h = reg["h"] | 0;
    regionCount++;
  }
}

// ── Pixel art ─────────────────────────────────────────────────────────────────
uint16_t hexToRGB565(const char* hex) {
  uint32_t rgb = strtol(hex, nullptr, 16);
  return tft.color565((rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
}

void drawPixelArt(int artW, int artH, int scale, JsonArray palette, const char* data) {
  int len = strlen(data);
  for (int i = 0; i < len && i < artW * artH; i++) {
    char c   = data[i];
    int  idx = (c >= '0' && c <= '9') ? c - '0' : c - 'a' + 10;
    if (idx < 0 || idx >= (int)palette.size()) continue;
    uint16_t color = hexToRGB565(palette[idx].as<const char*>());
    tft.fillRect((i % artW) * scale, (i / artW) * scale, scale, scale, color);
  }
}

// ── JPEG image display ────────────────────────────────────────────────────────
bool jpegBlockOutput(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  if (y >= tft.height()) return 0;
  tft.pushImage(x, y, w, h, bitmap);
  return 1;
}

void showImageFromURL(const char* url, int imgW, int imgH) {
  HTTPClient http;
  http.begin(url);
  http.setTimeout(8000);
  int code = http.GET();
  if (code != 200) { http.end(); return; }

  int len = http.getSize();
  if (len <= 0 || len > 150000) { http.end(); return; }

  uint8_t* buf = psramFound() ? (uint8_t*)ps_malloc(len) : (uint8_t*)malloc(len);
  if (!buf) { http.end(); return; }

  WiFiClient*   stream   = http.getStreamPtr();
  int           got      = 0;
  unsigned long deadline = millis() + 8000;
  while (got < len && millis() < deadline) {
    if (stream->available()) got += stream->readBytes(buf + got, len - got);
  }
  http.end();

  if (got == len) {
    int offsetX = max(0, (SCR_W - imgW) / 2);
    int offsetY = max(0, (SCR_H - imgH) / 2);
    tft.fillScreen(TFT_BLACK);
    TJpgDec.drawJpg(offsetX, offsetY, buf, len);
    regionCount = 0;
  }
  free(buf);
}

// ── Button handling ───────────────────────────────────────────────────────────
void publishButtonEvent(int pin, const char* id) {
  StaticJsonDocument<64> doc;
  doc["pin"] = pin;
  doc["id"]  = id;
  char out[64];
  serializeJson(doc, out);
  mqtt.publish(TOPIC_BUTTON_EVT, out);
}

void handleButtons() {
  bool b1 = digitalRead(BTN_1);
  if (b1 && !btn1Last) publishButtonEvent(BTN_1, "btn1");
  btn1Last = b1;
}

// ── Publish helpers ───────────────────────────────────────────────────────────
void publishHealth() {
  StaticJsonDocument<128> doc;
  char ipBuf[20];
  WiFi.localIP().toString().toCharArray(ipBuf, sizeof(ipBuf));
  doc["ip"]     = ipBuf;
  doc["uptime"] = String(uptimeSeconds) + "s";
  doc["status"] = "online";
  char out[128];
  serializeJson(doc, out);
  mqtt.publish(TOPIC_HEALTH, out, false);
}

void publishLog(const char* eventType, const char* message) {
  StaticJsonDocument<128> doc;
  doc["event_type"] = eventType;
  doc["message"]    = message;
  char out[128];
  serializeJson(doc, out);
  mqtt.publish(TOPIC_LOG, out);
}

// ── MQTT message handler ──────────────────────────────────────────────────────
void onMQTTMessage(char* topic, byte* payload, unsigned int length) {
  const unsigned int BUF = 4096;
  char* buf = (char*)malloc(BUF);
  if (!buf) return;
  length = min(length, BUF - 1);
  memcpy(buf, payload, length);
  buf[length] = '\0';

  DynamicJsonDocument doc(4096);
  if (deserializeJson(doc, buf)) { free(buf); return; }

  if (strcmp(topic, TOPIC_DRAW) == 0 || strcmp(topic, TOPIC_DRAW_ALL) == 0) {
    executeDrawCmds(doc["cmds"].as<JsonArray>());
    parseRegions(doc["regions"].as<JsonArray>());
    JsonObject meta = doc["meta"].as<JsonObject>();
    if (!meta.isNull()) serializeJson(meta, screenMeta, sizeof(screenMeta));
    else strncpy(screenMeta, "{}", sizeof(screenMeta));
  }
  else if (strcmp(topic, TOPIC_SPEAK) == 0 || strcmp(topic, TOPIC_SPEAK_ALL) == 0) {
    const char* text = doc["text"] | "";
    const char* url  = doc["url"]  | "";
    if (strlen(text) > 0) {
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.setTextSize(2);
      tft.setTextWrap(true);
      tft.setCursor(10, 70);
      tft.print(text);
    }
#if NITYA_AUDIO
    if (strlen(url) > 0) audio.connecttohost(url);
#endif
  }
  else if (strcmp(topic, TOPIC_IMAGE_CMD) == 0) {
    const char* url = doc["url"] | "";
    int w = doc["width"]  | SCR_W;
    int h = doc["height"] | SCR_H;
    if (strlen(url) > 0) showImageFromURL(url, w, h);
  }
  else if (strcmp(topic, TOPIC_PIXEL_ART) == 0) {
    int w     = doc["width"]  | 0;
    int h     = doc["height"] | 0;
    int scale = doc["scale"]  | 1;
    const char* data    = doc["data"] | "";
    JsonArray   palette = doc["palette"].as<JsonArray>();
    if (w > 0 && h > 0 && palette.size() > 0 && strlen(data) > 0) {
      tft.fillScreen(TFT_BLACK);
      drawPixelArt(w, h, scale, palette, data);
      regionCount = 0;
    }
  }

  free(buf);
}

// ── Idle screen ───────────────────────────────────────────────────────────────
void showIdle() {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, SCR_W, 50, 0x1967);
  tft.setTextColor(TFT_WHITE, 0x1967);
  tft.setTextSize(3);
  tft.setCursor(10, 13);
  tft.print("NITYA");
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(10, 80);
  tft.print("Connected & Ready!");
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setCursor(10, 120);
  tft.print("Waiting for tasks...");
  regionCount = 0;
  strncpy(screenMeta, "{}", sizeof(screenMeta));
}

// ── WiFi / MQTT ───────────────────────────────────────────────────────────────
void showConnecting(const char* line1, const char* line2, uint16_t col2) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(10, 100);
  tft.print(line1);
  tft.setTextColor(col2, TFT_BLACK);
  tft.setCursor(10, 130);
  tft.print(line2);
}

void connectWiFi() {
  showConnecting("Connecting to WiFi...", WIFI_SSID, TFT_YELLOW);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  int dots = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    dots++;
    if (dots > 40) {
      WiFi.disconnect();
      delay(500);
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      dots = 0;
      tft.fillRect(10, 170, 460, 20, TFT_BLACK);
      tft.setCursor(10, 170);
      tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
      tft.print("Retrying...");
    }
  }
}

void subscribeAll() {
  mqtt.subscribe(TOPIC_DRAW,       1);
  mqtt.subscribe(TOPIC_DRAW_ALL,   1);
  mqtt.subscribe(TOPIC_SPEAK,      1);
  mqtt.subscribe(TOPIC_SPEAK_ALL,  1);
  mqtt.subscribe(TOPIC_PIXEL_ART,  1);
  mqtt.subscribe(TOPIC_IMAGE_CMD,  1);
}

void connectMQTT() {
  showConnecting("Connecting to server...", MQTT_BROKER, TFT_CYAN);
  const char* lwt = "{\"status\":\"offline\"}";
  while (!mqtt.connected()) {
    if (mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASS, TOPIC_HEALTH, 1, false, lwt)) {
      subscribeAll();
      publishLog("boot", "ESP32 online");
    } else {
      tft.fillRect(10, 170, 460, 20, TFT_BLACK);
      tft.setCursor(10, 170);
      tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
      tft.print("Retrying in 3s...");
      delay(3000);
    }
  }
}

void reconnectMQTT() {
  const char* lwt = "{\"status\":\"offline\"}";
  if (mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASS, TOPIC_HEALTH, 1, false, lwt)) {
    subscribeAll();
  }
}

// ── Setup / Loop ──────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  {
    WiFi.mode(WIFI_STA);
    String mac = WiFi.macAddress();
    mac.replace(":", "");
    mac.toLowerCase();
    mac.toCharArray(DEVICE_ID, sizeof(DEVICE_ID));
  }

  snprintf(TOPIC_DRAW,       sizeof(TOPIC_DRAW),       "robot/cmd/draw/%s",     DEVICE_ID);
  snprintf(TOPIC_DRAW_ALL,   sizeof(TOPIC_DRAW_ALL),   "robot/cmd/draw/all");
  snprintf(TOPIC_SPEAK,      sizeof(TOPIC_SPEAK),      "robot/cmd/speak/%s",    DEVICE_ID);
  snprintf(TOPIC_SPEAK_ALL,  sizeof(TOPIC_SPEAK_ALL),  "robot/cmd/speak/all");
  snprintf(TOPIC_PIXEL_ART,  sizeof(TOPIC_PIXEL_ART),  "robot/cmd/pixelart/%s", DEVICE_ID);
  snprintf(TOPIC_IMAGE_CMD,  sizeof(TOPIC_IMAGE_CMD),  "robot/cmd/image/%s",    DEVICE_ID);
  snprintf(TOPIC_BUTTON_EVT, sizeof(TOPIC_BUTTON_EVT), "robot/event/button/%s", DEVICE_ID);
  snprintf(TOPIC_HEALTH,     sizeof(TOPIC_HEALTH),     "robot/health/%s",       DEVICE_ID);
  snprintf(TOPIC_LOG,        sizeof(TOPIC_LOG),        "robot/log/event/%s",    DEVICE_ID);
  snprintf(TOPIC_ASK,        sizeof(TOPIC_ASK),        "robot/ask/%s",          DEVICE_ID);

  TJpgDec.setJpgScale(1);
  TJpgDec.setSwapBytes(true);
  TJpgDec.setCallback(jpegBlockOutput);

#if NITYA_BUTTON
  pinMode(BTN_1, INPUT);
#endif

#if NITYA_AUDIO
  audio.setPinout(I2S_BCLK, I2S_LRC, I2S_DOUT);
  audio.setVolume(15);
#endif

  connectWiFi();

  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(5, 305);
  tft.print("ID: ");
  tft.print(DEVICE_ID);

  wifiClient.setInsecure();
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMQTTMessage);
  mqtt.setBufferSize(4096);
  connectMQTT();

  publishHealth();
  lastHealthMs = millis();
  lastUptickMs = millis();

  showIdle();
}

void loop() {
  if (WiFi.status() == WL_CONNECTED && !mqtt.connected()) reconnectMQTT();
  if (mqtt.connected()) mqtt.loop();
#if NITYA_AUDIO
  audio.loop();
#endif

  unsigned long now = millis();
  if (now - lastUptickMs >= 1000)  { uptimeSeconds++; lastUptickMs = now; }
  if (now - lastHealthMs >= 30000 && mqtt.connected()) { publishHealth(); lastHealthMs = now; }

#if NITYA_BUTTON
  handleButtons();
#endif
  delay(10);
}