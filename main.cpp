#include <Arduino.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include <WiFi.h>

const char *AP_SSID = "ESP32S3-CamTest";
const char *AP_PASS = "12345678";

// --- Serial Steering Output ---
constexpr int STEER_UART_NUM = 1;
constexpr int STEER_RX_PIN = 3;
constexpr int STEER_TX_PIN = 40;
constexpr uint32_t STEER_BAUD = 115200;
HardwareSerial SteerSerial(STEER_UART_NUM);

struct CamPins {
  int pwdn, reset, xclk, siod, sioc;
  int y9, y8, y7, y6, y5, y4, y3, y2;
  int vsync, href, pclk;
};

const CamPins CAM_PINS = {
  -1, -1, 15, 4, 5, 16, 17, 18, 12, 10, 8, 9, 11, 6, 7, 13
};

struct Params {
  volatile int exp = 35;            // Keeps room dim while laser core saturates
  volatile int gain = 0;            // 0 eliminates dark-room chroma speckle noise
  volatile int haloThresh = 65;     // Pure-green halo excess: G - max(R, B)
  volatile bool mask = false;
  volatile bool sensorDirty = true;
};
Params P;

struct Result {
  int cx = -1, cy = -1, n = 0;
  bool found = false;
  float fps = 0, err = 0;
};
Result latest;

static float estX = -1.0f, estY = -1.0f;

portMUX_TYPE resultLock = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t jpgMutex;
uint8_t *sharedJpg = NULL;
size_t sharedJpgLen = 0;
volatile uint32_t jpgSeq = 0;
volatile uint32_t lastJpegRequest = 0;
const uint32_t VIEWER_TIMEOUT_MS = 1500;

int frameW = 0, frameH = 0;
uint8_t *annot = NULL;

httpd_handle_t server = NULL;
httpd_handle_t streamServer = NULL;

bool initCamera(const CamPins &p) {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = p.y2;   config.pin_d1 = p.y3;
  config.pin_d2 = p.y4;   config.pin_d3 = p.y5;
  config.pin_d4 = p.y6;   config.pin_d5 = p.y7;
  config.pin_d6 = p.y8;   config.pin_d7 = p.y9;
  config.pin_xclk = p.xclk; config.pin_pclk = p.pclk;
  config.pin_vsync = p.vsync; config.pin_href = p.href;
  config.pin_sccb_sda = p.siod; config.pin_sccb_scl = p.sioc;
  config.pin_pwdn = p.pwdn; config.pin_reset = p.reset;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_QVGA; // 320x240
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_QQVGA; // 160x120
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  if (esp_camera_init(&config) != ESP_OK) {
    esp_camera_deinit();
    return false;
  }
  frameW = psramFound() ? 320 : 160;
  frameH = psramFound() ? 240 : 120;

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);
  }
  return true;
}

void applySensorSettings() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;
  s->set_whitebal(s, 0);
  s->set_awb_gain(s, 0);
  s->set_exposure_ctrl(s, 0);
  s->set_aec2(s, 0);
  s->set_gain_ctrl(s, 0);
  s->set_aec_value(s, P.exp);
  s->set_agc_gain(s, P.gain);
}

static inline void unpack565(const uint8_t *px, int &r, int &g, int &b) {
  uint16_t v = (px[0] << 8) | px[1];
  r = (v >> 11) & 0x1F; r = (r << 3) | (r >> 2);
  g = (v >> 5) & 0x3F;  g = (g << 2) | (g >> 4);
  b = v & 0x1F;         b = (b << 3) | (b << 2);
}

// Pure-green halo pixel test: G is high AND more than double R and B
// (Eliminates yellow/cyan glare where R or B is also high)
static inline int getHaloScore(int R, int G, int B, int minExcess) {
  if (G < 130) return 0;
  int maxBg = (R > B) ? R : B;
  if (G < (maxBg << 1)) return 0; // Requires G >= 2 * max(R, B)
  int excess = G - maxBg;
  return (excess >= minExcess) ? excess : 0;
}

// Saturated white/light-green laser core test: all channels bright (G >= 220, R >= 150, B >= 150)
static inline bool isLaserCore(int R, int G, int B) {
  return (G >= 220 && R >= 150 && B >= 150);
}

void detect(const uint8_t *buf, int w, int h, Result &r) {
  const int minExcess = P.haloThresh;
  const bool saveMask = P.mask;

  if (saveMask) memset(annot, 0, (size_t)w * h * 2);

  // Single-pass scan for pure-green halo pixels
  int bestScore = 0;
  int bestX = -1, bestY = -1;

  for (int y = 4; y < h - 4; y++) {
    const uint8_t *row = buf + (size_t)y * w * 2;
    for (int x = 4; x < w - 4; x++) {
      int R, G, B;
      unpack565(row + x * 2, R, G, B);
      int halo = getHaloScore(R, G, B, minExcess);
      if (halo == 0) continue;

      if (saveMask) {
        uint8_t *p = annot + ((size_t)y * w + x) * 2;
        p[0] = 0xF8; p[1] = 0x00; // Red = candidate pure-green pixel
      }

      // Verify a saturated bright core exists within 5 pixels of this green halo pixel
      // (Rejects green shirts/objects that lack a laser core, and rejects window glare
      //  which lacks a pure-green G >= 2*R halo!)
      bool hasCore = false;
      for (int dy = -5; dy <= 5 && !hasCore; dy += 2) {
        const uint8_t *cRow = buf + (size_t)(y + dy) * w * 2;
        for (int dx = -5; dx <= 5; dx += 2) {
          int cR, cG, cB;
          unpack565(cRow + (x + dx) * 2, cR, cG, cB);
          if (isLaserCore(cR, cG, cB)) {
            hasCore = true;
            break;
          }
        }
      }

      if (!hasCore) continue;

      if (saveMask) {
        uint8_t *p = annot + ((size_t)y * w + x) * 2;
        p[0] = 0x07; p[1] = 0xE0; // Green = confirmed Core+Halo laser pixel
      }

      int score = halo;
      if (estX >= 0) {
        float dx = x - estX;
        float dy = y - estY;
        if ((dx * dx + dy * dy) < (65.0f * 65.0f)) score += 30;
      }

      if (score > bestScore) {
        bestScore = score;
        bestX = x;
        bestY = y;
      }
    }
  }

  // Compute centroid of the confirmed laser dot (core + halo) in a 14px box around bestX, bestY
  long sumX = 0, sumY = 0, cnt = 0;
  if (bestX >= 0) {
    int x0 = max(0, bestX - 14), x1 = min(w - 1, bestX + 14);
    int y0 = max(0, bestY - 14), y1 = min(h - 1, bestY + 14);
    for (int y = y0; y <= y1; y++) {
      const uint8_t *row = buf + (size_t)y * w * 2;
      for (int x = x0; x <= x1; x++) {
        int R, G, B;
        unpack565(row + x * 2, R, G, B);
        if (getHaloScore(R, G, B, minExcess) > 0 || isLaserCore(R, G, B)) {
          sumX += x;
          sumY += y;
          cnt++;
        }
      }
    }
  }

  r.n = (int)cnt;
  if (cnt >= 2 && cnt <= 350) {
    float measX = (float)sumX / cnt;
    float measY = (float)sumY / cnt;
    estX = (estX < 0) ? measX : (estX * 0.2f + measX * 0.8f);
    estY = (estY < 0) ? measY : (estY * 0.2f + measY * 0.8f);

    r.found = true;
    r.cx = constrain((int)(estX + 0.5f), 0, w - 1);
    r.cy = constrain((int)(estY + 0.5f), 0, h - 1);
    float half = w / 2.0f;
    r.err = constrain((r.cx - half) / half, -1.0f, 1.0f);
  } else {
    estX = estY = -1.0f;
    r.found = false;
    r.cx = r.cy = -1;
    r.err = 0.0f;
  }
}

static inline void putPx(int x, int y, uint16_t c) {
  if (x < 0 || y < 0 || x >= frameW || y >= frameH) return;
  uint8_t *p = annot + ((size_t)y * frameW + x) * 2;
  p[0] = c >> 8; p[1] = c & 0xFF;
}

void publishJpeg(const Result &r) {
  for (int y = 0; y < frameH; y += 4) putPx(frameW / 2, y, 0x001F);
  if (r.found) {
    for (int d = -12; d <= 12; d++) {
      putPx(r.cx + d, r.cy, 0xF81F);
      putPx(r.cx, r.cy + d, 0xF81F);
    }
  }

  camera_fb_t view = {};
  view.buf = annot;
  view.len = (size_t)frameW * frameH * 2;
  view.width = frameW;
  view.height = frameH;
  view.format = PIXFORMAT_RGB565;

  uint8_t *jpg = NULL;
  size_t len = 0;
  if (!frame2jpg(&view, 60, &jpg, &len)) return;

  xSemaphoreTake(jpgMutex, portMAX_DELAY);
  free(sharedJpg);
  sharedJpg = jpg;
  sharedJpgLen = len;
  jpgSeq++;
  xSemaphoreGive(jpgMutex);
}

void detectTask(void *) {
  uint32_t lastUs = micros();
  float fps = 0;
  for (;;) {
    if (P.sensorDirty) {
      P.sensorDirty = false;
      applySensorSettings();
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    const bool mask = P.mask;

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    Result r;
    detect(fb->buf, fb->width, fb->height, r);

    bool viewer = (millis() - lastJpegRequest) < VIEWER_TIMEOUT_MS;
    if (viewer && !mask) memcpy(annot, fb->buf, fb->len);
    esp_camera_fb_return(fb);

    uint32_t now = micros();
    float inst = 1e6f / max<uint32_t>(now - lastUs, 1);
    fps = (fps == 0) ? inst : (fps * 0.9f + inst * 0.1f);
    lastUs = now;
    r.fps = fps;

    portENTER_CRITICAL(&resultLock);
    latest = r;
    portEXIT_CRITICAL(&resultLock);

    SteerSerial.printf("S,%.3f,%d,%d,%d\n", r.err, r.cy, r.n, r.found ? 1 : 0);

    if (viewer) publishJpeg(r);
    taskYIELD();
  }
}

Result getLatest() {
  portENTER_CRITICAL(&resultLock);
  Result r = latest;
  portEXIT_CRITICAL(&resultLock);
  return r;
}

size_t copyNewJpeg(uint8_t *&buf, size_t &cap, uint32_t &seen) {
  size_t len = 0;
  xSemaphoreTake(jpgMutex, portMAX_DELAY);
  if (sharedJpg && jpgSeq != seen) {
    if (sharedJpgLen > cap) {
      uint8_t *nb = (uint8_t *)realloc(buf, sharedJpgLen);
      if (nb) { buf = nb; cap = sharedJpgLen; }
    }
    if (sharedJpgLen <= cap) {
      memcpy(buf, sharedJpg, sharedJpgLen);
      len = sharedJpgLen;
      seen = jpgSeq;
    }
  }
  xSemaphoreGive(jpgMutex);
  return len;
}

static const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Laser Tracker</title>
<style>
body{font-family:sans-serif;margin:0 auto;padding:12px;max-width:520px;background:#111;color:#eee}
img{width:100%;border:1px solid #444;image-rendering:pixelated}
#st{font-family:monospace;font-size:15px;margin:8px 0;padding:6px;background:#222}
.row{display:flex;align-items:center;gap:8px;margin:6px 0}
.row label{width:96px;font-size:14px}.row input[type=range]{flex:1}
.row span{width:44px;text-align:right;font-family:monospace}
.found{color:#4f4}.lost{color:#f66}
</style>
</head>
<body>
<h2>Laser Tracker</h2>
<img id="v" src="">
<div id="st">connecting...</div>
<div class="row"><label><input type="checkbox" id="mask"> Show mask</label></div>
<div id="sl"></div>
<script>
const S=[['exp','Exposure',5,250],['gain','Gain',0,20],['haloThresh','Halo Green',30,140]];
const $=id=>document.getElementById(id);
$('v').src=location.protocol+'//'+location.hostname+':81/stream';
const set=(k,v)=>fetch('/set?'+k+'='+v);
let t={};
for(const [k,name,lo,hi] of S){
  $('sl').insertAdjacentHTML('beforeend', `<div class="row"><label>${name}</label><input type="range" id="${k}" min="${lo}" max="${hi}"><span id="${k}_v"></span></div>`);
  $(k).oninput=e=>{$(k+'_v').textContent=e.target.value;clearTimeout(t[k]);t[k]=setTimeout(()=>set(k,e.target.value),120);};
}
$('mask').onchange=e=>set('mask',e.target.checked?1:0);
let init=false;
async function poll(){
  try{
    const j=await (await fetch('/status')).json();
    if(!init){init=true;for(const [k] of S){$(k).value=j[k];$(k+'_v').textContent=j[k];}$('mask').checked=j.mask;}
    $('st').innerHTML=`<b class="${j.found?'found':'lost'}">${j.found?'FOUND':'lost'}</b> cx=${j.cx} cy=${j.cy} n=${j.n} err=${j.err.toFixed(2)} fps=${j.fps.toFixed(1)}`;
  }catch(e){$('st').textContent='no status';}
  setTimeout(poll,250);
}
poll();
</script>
</body>
</html>
)rawliteral";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  Result r = getLatest();
  char json[256];
  snprintf(json, sizeof(json),
           "{\"cx\":%d,\"cy\":%d,\"n\":%d,\"found\":%s,\"fps\":%.1f,\"err\":%.3f,"
           "\"exp\":%d,\"gain\":%d,\"haloThresh\":%d,\"mask\":%s}",
           r.cx, r.cy, r.n, r.found ? "true" : "false", r.fps, r.err,
           P.exp, P.gain, P.haloThresh, P.mask ? "true" : "false");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t setHandler(httpd_req_t *req) {
  char query[128], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing query");
    return ESP_FAIL;
  }
  int changed = 0;
  if (httpd_query_key_value(query, "exp", val, sizeof(val)) == ESP_OK) {
    P.exp = constrain(atoi(val), 0, 1200); P.sensorDirty = true; changed++;
  }
  if (httpd_query_key_value(query, "gain", val, sizeof(val)) == ESP_OK) {
    P.gain = constrain(atoi(val), 0, 30); P.sensorDirty = true; changed++;
  }
  if (httpd_query_key_value(query, "haloThresh", val, sizeof(val)) == ESP_OK) {
    P.haloThresh = constrain(atoi(val), 15, 180); changed++;
  }
  if (httpd_query_key_value(query, "mask", val, sizeof(val)) == ESP_OK) {
    P.mask = atoi(val); changed++;
  }
  if (!changed) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unknown key");
    return ESP_FAIL;
  }
  return statusHandler(req);
}

#define BOUNDARY "frameboundary"
static esp_err_t streamHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  uint8_t *buf = NULL; size_t cap = 0; uint32_t seen = 0; char header[96];
  for (;;) {
    lastJpegRequest = millis();
    size_t len = copyNewJpeg(buf, cap, seen);
    if (!len) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
    int hlen = snprintf(header, sizeof(header),
                        "\r\n--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)len);
    if (httpd_resp_send_chunk(req, header, hlen) != ESP_OK ||
        httpd_resp_send_chunk(req, (const char *)buf, len) != ESP_OK) break;
  }
  free(buf);
  return ESP_OK;
}

void startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  httpd_uri_t index_uri = {"/", HTTP_GET, indexHandler, NULL};
  httpd_uri_t status_uri = {"/status", HTTP_GET, statusHandler, NULL};
  httpd_uri_t set_uri = {"/set", HTTP_GET, setHandler, NULL};
  if (httpd_start(&server, &config) == ESP_OK) {
    httpd_register_uri_handler(server, &index_uri);
    httpd_register_uri_handler(server, &status_uri);
    httpd_register_uri_handler(server, &set_uri);
  }
  config.server_port = 81;
  config.ctrl_port += 1;
  httpd_uri_t stream_uri = {"/stream", HTTP_GET, streamHandler, NULL};
  if (httpd_start(&streamServer, &config) == ESP_OK) {
    httpd_register_uri_handler(streamServer, &stream_uri);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  delay(300);
  if (!initCamera(CAM_PINS)) return;
  annot = (uint8_t *)ps_malloc((size_t)frameW * frameH * 2);
  if (!annot) return;

  SteerSerial.begin(STEER_BAUD, SERIAL_8N1, STEER_RX_PIN, STEER_TX_PIN);
  jpgMutex = xSemaphoreCreateMutex();
  WiFi.softAP(AP_SSID, AP_PASS);
  startServers();
  xTaskCreatePinnedToCore(detectTask, "detect", 8192, NULL, 3, NULL, 1);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}