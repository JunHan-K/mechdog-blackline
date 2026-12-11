// MechDog ESP32-S3 camera firmware: Wi-Fi stream (same as before) + black line detection over I2C.
//
// Keeps what the PC programs use:
//   Wi-Fi AP "HW_ESP32S3CAM" (open), IP 192.168.5.1, MJPEG stream http://192.168.5.1:81/stream
// Adds:
//   http://192.168.5.1/line     -> JSON with the latest line result (debug)
//   http://192.168.5.1/t.pgm    -> the 160x120 "T" image the detector sees (debug)
//   POST http://192.168.5.1/update  -> new app firmware over Wi-Fi (py tools\cam_flash.py --ota)
//   I2C slave 0x53 (SDA 47, SCL 48): write register 0xB0, read 8 bytes:
//     [0] 0x4C magic  [1] frame seq (wraps)  [2] found (0/1)  [3] strips found (0..6)
//     [4] x_near  [5] x_far  [6] error   (int8, -100..100 = image left..right, 0 = centre)
//     [7] detector time in ms (capped 255)
//
// Detector = port of linevision.py (PC): per horizontal strip, column profile of
// T = V + 1.5*(R-B); tape = falling edge then rising edge with tape-like width and contrast.
//
// Build: arduino-cli, core esp32:esp32@2.0.17, board esp32s3 with OPI PSRAM (see firmware/README.md).

#include <WiFi.h>
#include <Wire.h>
#include <Update.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "freertos/semphr.h"

// ---------- camera pins: ESP32-S3-EYE layout (Hiwonder ESP32-S3 vision module) ----------
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5
#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

// ---------- settings ----------
static const char *AP_SSID = "HW_ESP32S3CAM";
// Station mode: join the home router (2.4GHz only on ESP32-S3) so the PC keeps its internet and
// reaches the camera at http://<dhcp-ip>:81/stream. Falls back to the AP above if it can't join.
static const bool USE_STA = true;
static const char *STA_SSID = "cafeYarn_3F_2.4G";
static const char *STA_PASS = "";             // open network (no password)
static const uint32_t STA_JOIN_MS = 15000;   // give up and start the AP after this
static const int I2C_ADDR = 0x53;
static const int I2C_SDA = 47, I2C_SCL = 48;
static const uint8_t REG_LINE = 0xB0;
static const bool VFLIP = false, HMIRROR = false;   // change if the picture is upside down / mirrored

// detector (same meaning as linevision.py)
static const int W = 160, H = 120;                  // VGA JPEG decoded at 1/4
static const float COLOR_W = 1.5f;
static const float STRIP_TOP = 0.45f;
static const int N_STRIPS = 6;
static const float MIN_EDGE = 8, MIN_CONTRAST = 10;
static const float WIDTH_MIN = 0.06f, WIDTH_MAX = 0.6f;
static const float TRACK_W = 40;

// ---------- shared state ----------
static SemaphoreHandle_t jpgLock;
static uint8_t *jpgBuf = nullptr;    // latest JPEG for the stream
static size_t jpgLen = 0, jpgCap = 0;
static uint32_t jpgSeq = 0;

static uint8_t *rgb = nullptr;       // W*H*2 RGB565 (big endian)
static uint8_t *timg = nullptr;      // W*H T image (0..255) for /t.pgm
static volatile uint8_t lineReg[8] = {0x4C, 0, 0, 0, 0, 0, 0, 0};
static volatile uint8_t i2cReg = REG_LINE;
static float lastX = 0;
static uint8_t seq = 0;
static float resNear = 0, resFar = 0, resErr = 0;
static int resFound = 0, resStrips = 0, resMs = 0;

// ---------- detector ----------
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

static int cmpf(const void *a, const void *b) {
  float d = *(const float *)a - *(const float *)b;
  return (d > 0) - (d < 0);
}

static float medianOf(float *v, int n) {
  qsort(v, n, sizeof(float), cmpf);
  return n ? v[n / 2] : 0;
}

// one strip -> best tape x (-1..1); returns false if none
static bool stripLine(const float *prof, float preferX, float *outX) {
  const int w = W;
  float p[W], g[W];
  for (int x = 0; x < w; x++) {             // box 5 smoothing ('same')
    float s = 0;
    for (int d = -2; d <= 2; d++) {
      int xx = x + d;
      if (xx >= 0 && xx < w) s += prof[xx];
    }
    p[x] = s / 5;
  }
  int k = max(3, 8 * w / 320);
  for (int x = 0; x < w; x++) g[x] = 0;
  for (int x = k; x < w - k; x++) g[x] = p[x + k] - p[x - k];

  int lefts[W], rights[W], nl = 0, nr = 0;
  for (int x = k; x < w - k; x++) {
    int a = max(0, x - 6), b = min(w - 1, x + 6);
    if (g[x] < -MIN_EDGE) {
      bool m = true;
      for (int i = a; i <= b; i++) if (g[i] < g[x]) { m = false; break; }
      if (m) lefts[nl++] = x;
    }
    if (g[x] > MIN_EDGE) {
      bool m = true;
      for (int i = a; i <= b; i++) if (g[i] > g[x]) { m = false; break; }
      if (m) rights[nr++] = x;
    }
  }
  int side = max(6, w / 16);
  bool have = false;
  float bestScore = 0, bestX = 0;
  float tmp[W];
  for (int li = -1; li < nl; li++) {
    for (int ri = 0; ri <= nr; ri++) {
      int L = li < 0 ? -1 : lefts[li];
      int R = ri == nr ? -1 : rights[ri];
      if (L < 0 && R < 0) continue;
      int l0 = L >= 0 ? L : 0, r0 = R >= 0 ? R : w - 1;
      if (r0 - l0 < WIDTH_MIN * w || r0 - l0 > WIDTH_MAX * w) continue;
      int n = 0;
      for (int x = l0 + 3; x < max(l0 + 4, r0 - 2); x++) tmp[n++] = p[x];
      float inside = medianOf(tmp, n);
      float c = 1e9;
      if (L >= 0) {
        n = 0;
        for (int x = max(0, L - side); x < L; x++) tmp[n++] = p[x];
        if (n) c = min(c, medianOf(tmp, n) - inside);
      }
      if (R >= 0) {
        n = 0;
        for (int x = R + 1; x < min(w, R + 1 + side); x++) tmp[n++] = p[x];
        if (n) c = min(c, medianOf(tmp, n) - inside);
      }
      if (c < MIN_CONTRAST || c > 1e8) continue;
      float xn = (l0 + r0) / 2.0f / (w / 2.0f) - 1.0f;
      float score = (L >= 0 ? -g[L] : 0) + (R >= 0 ? g[R] : 0) + min(c, 30.0f) - TRACK_W * fabsf(xn - preferX);
      if (L < 0 || R < 0) score -= 15;
      if (!have || score > bestScore) { have = true; bestScore = score; bestX = xn; }
    }
  }
  if (have) *outX = bestX;
  return have;
}

static void detect() {
  uint32_t t0 = millis();
  // T image
  for (int i = 0; i < W * H; i++) {
    uint16_t px = (rgb[2 * i] << 8) | rgb[2 * i + 1];
    int r = ((px >> 11) & 0x1F) << 3, g = ((px >> 5) & 0x3F) << 2, b = (px & 0x1F) << 3;
    int v = max(r, max(g, b));
    float t = v + COLOR_W * (r - b);
    timg[i] = (uint8_t)clampf(t * 0.5f + 64, 0, 255);   // stored scaled for /t.pgm
  }
  int yTop = (int)(H * STRIP_TOP);
  float xs[N_STRIPS];
  int npts = 0;
  float prefer = lastX;
  float prof[W], col[H];
  for (int s = N_STRIPS - 1; s >= 0; s--) {               // bottom strip first
    int y0 = yTop + (H - yTop) * s / N_STRIPS, y1 = yTop + (H - yTop) * (s + 1) / N_STRIPS;
    for (int x = 0; x < W; x++) {
      int n = 0;
      for (int y = y0; y < y1; y++) col[n++] = (timg[y * W + x] - 64) * 2.0f;
      prof[x] = medianOf(col, n);
    }
    float x;
    if (stripLine(prof, prefer, &x)) {
      xs[npts++] = x;
      prefer = x;
    }
    // keep near/far split by strip position like linevision (first 3 found = near)
  }
  resStrips = npts;
  resFound = npts >= 2;
  if (resFound) {
    float nearv[3], farv[3];
    int nn = 0, nf = 0;
    for (int i = 0; i < npts; i++) {
      if (i < N_STRIPS / 2) nearv[nn++] = xs[i]; else farv[nf++] = xs[i];
    }
    resNear = medianOf(nearv, nn);
    resFar = nf ? medianOf(farv, nf) : resNear;
    resErr = 0.6f * resNear + 0.4f * resFar;
    lastX = resNear;
  }
  resMs = millis() - t0;
  seq++;
  uint8_t r[8] = {0x4C, seq, (uint8_t)resFound, (uint8_t)resStrips,
                  (uint8_t)(int8_t)(resFound ? clampf(resNear * 100, -100, 100) : 0),
                  (uint8_t)(int8_t)(resFound ? clampf(resFar * 100, -100, 100) : 0),
                  (uint8_t)(int8_t)(resFound ? clampf(resErr * 100, -100, 100) : 0),
                  (uint8_t)min(resMs, 255)};
  noInterrupts();
  for (int i = 0; i < 8; i++) lineReg[i] = r[i];
  interrupts();
}

// ---------- capture task ----------
static void captureTask(void *) {
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { delay(10); continue; }
    // stream: software-encode the RGB565 frame to JPEG (the sensor can't output JPEG itself)
    uint8_t *jb = nullptr;
    size_t jl = 0;
    bool jok = fmt2jpg(fb->buf, fb->len, fb->width, fb->height, fb->format, 80, &jb, &jl);
    if (jok) {
      xSemaphoreTake(jpgLock, portMAX_DELAY);
      if (jl > jpgCap) {
        free(jpgBuf);
        jpgCap = jl + 16384;
        jpgBuf = (uint8_t *)ps_malloc(jpgCap);
      }
      if (jpgBuf) {
        memcpy(jpgBuf, jb, jl);
        jpgLen = jl;
        jpgSeq++;
      }
      xSemaphoreGive(jpgLock);
      free(jb);
    }
    // detector: nearest-downscale the RGB565 frame into the W x H buffer the detector expects
    bool ok = false;
    if (fb->format == PIXFORMAT_RGB565 && fb->width >= W && fb->height >= H) {
      int sx = fb->width / W, sy = fb->height / H;
      const uint16_t *src = (const uint16_t *)fb->buf;
      uint16_t *dst = (uint16_t *)rgb;
      for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
          dst[y * W + x] = src[(y * sy) * fb->width + x * sx];
      ok = true;
    }
    esp_camera_fb_return(fb);
    if (ok) detect();
    delay(1);
  }
}

// ---------- I2C ----------
static void onI2CReceive(int n) {
  while (Wire.available()) i2cReg = Wire.read();
}

static void onI2CRequest() {
  uint8_t out[8];
  noInterrupts();
  for (int i = 0; i < 8; i++) out[i] = lineReg[i];
  interrupts();
  if (i2cReg != REG_LINE) out[0] = 0xFF;   // unknown register -> "no data" (like the old firmware)
  Wire.slaveWrite(out, 8);
}

// ---------- HTTP ----------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CT = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t streamHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, STREAM_CT);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  uint8_t *buf = (uint8_t *)ps_malloc(200 * 1024);
  if (!buf) return ESP_FAIL;
  uint32_t last = 0;
  esp_err_t res = ESP_OK;
  while (res == ESP_OK) {
    size_t len = 0;
    xSemaphoreTake(jpgLock, portMAX_DELAY);
    if (jpgSeq != last && jpgLen <= 200 * 1024) {
      memcpy(buf, jpgBuf, jpgLen);
      len = jpgLen;
      last = jpgSeq;
    }
    xSemaphoreGive(jpgLock);
    if (!len) { delay(5); continue; }
    char part[96];
    size_t hl = snprintf(part, sizeof(part), STREAM_PART, (unsigned)len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hl);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)buf, len);
  }
  free(buf);
  return res;
}

static esp_err_t lineHandler(httpd_req_t *req) {
  char js[200];
  snprintf(js, sizeof(js),
           "{\"seq\":%u,\"found\":%d,\"strips\":%d,\"x_near\":%.3f,\"x_far\":%.3f,\"error\":%.3f,\"ms\":%d}",
           seq, resFound, resStrips, resNear, resFar, resErr, resMs);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, js, strlen(js));
}

static esp_err_t tHandler(httpd_req_t *req) {
  static uint8_t out[16 + W * H];
  int hl = snprintf((char *)out, 16, "P5\n%d %d\n255\n", W, H);
  memcpy(out + hl, timg, W * H);
  httpd_resp_set_type(req, "image/x-portable-graymap");
  return httpd_resp_send(req, (const char *)out, hl + W * H);
}

// Firmware update over Wi-Fi (no BOOT button needed): POST the app .bin to /update
//   py tools\cam_flash.py --ota
static esp_err_t updateHandler(httpd_req_t *req) {
  int remaining = req->content_len;
  if (remaining <= 0 || !Update.begin(remaining)) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad size");
    return ESP_FAIL;
  }
  static uint8_t buf[4096];
  while (remaining > 0) {
    int n = httpd_req_recv(req, (char *)buf, min(remaining, (int)sizeof(buf)));
    if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
    if (n <= 0 || Update.write(buf, n) != (size_t)n) {
      Update.abort();
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write failed");
      return ESP_FAIL;
    }
    remaining -= n;
  }
  if (!Update.end(true)) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "verify failed");
    return ESP_FAIL;
  }
  httpd_resp_sendstr(req, "OK rebooting");
  delay(500);
  ESP.restart();
  return ESP_OK;
}

static esp_err_t indexHandler(httpd_req_t *req) {
  const char *html =
      "<html><body style='font-family:sans-serif'><h3>MechDog camera</h3>"
      "<img src='http://192.168.5.1:81/stream' width=640><pre id=l></pre>"
      "<script>setInterval(()=>fetch('/line').then(r=>r.text()).then(t=>l.textContent=t),300)</script>"
      "</body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, strlen(html));
}

// Live sensor tuning without reflashing, e.g.
//   /ctrl?awb=0&wbm=0&aec=0&exp=200&agc=0&gain=0&bri=-1&con=1&sat=2&ael=-2
// Any omitted key is left unchanged. Returns the sensor status so you can read back what stuck
// (the GC2145 driver ignores controls it does not implement). awb/wbm set white balance,
// aec+exp set manual exposure, agc+gain set manual gain.
static esp_err_t ctrlHandler(httpd_req_t *req) {
  sensor_t *s = esp_camera_sensor_get();
  char q[256], v[16];
  if (s && httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    if (httpd_query_key_value(q, "awb", v, sizeof(v)) == ESP_OK) s->set_whitebal(s, atoi(v));
    if (httpd_query_key_value(q, "awbg", v, sizeof(v)) == ESP_OK) s->set_awb_gain(s, atoi(v));
    if (httpd_query_key_value(q, "wbm", v, sizeof(v)) == ESP_OK) s->set_wb_mode(s, atoi(v));
    if (httpd_query_key_value(q, "aec", v, sizeof(v)) == ESP_OK) s->set_exposure_ctrl(s, atoi(v));
    if (httpd_query_key_value(q, "aec2", v, sizeof(v)) == ESP_OK) s->set_aec2(s, atoi(v));
    if (httpd_query_key_value(q, "exp", v, sizeof(v)) == ESP_OK) s->set_aec_value(s, atoi(v));
    if (httpd_query_key_value(q, "ael", v, sizeof(v)) == ESP_OK) s->set_ae_level(s, atoi(v));
    if (httpd_query_key_value(q, "agc", v, sizeof(v)) == ESP_OK) s->set_gain_ctrl(s, atoi(v));
    if (httpd_query_key_value(q, "gain", v, sizeof(v)) == ESP_OK) s->set_agc_gain(s, atoi(v));
    if (httpd_query_key_value(q, "gc", v, sizeof(v)) == ESP_OK) s->set_gainceiling(s, (gainceiling_t)atoi(v));
    if (httpd_query_key_value(q, "bri", v, sizeof(v)) == ESP_OK) s->set_brightness(s, atoi(v));
    if (httpd_query_key_value(q, "con", v, sizeof(v)) == ESP_OK) s->set_contrast(s, atoi(v));
    if (httpd_query_key_value(q, "sat", v, sizeof(v)) == ESP_OK) s->set_saturation(s, atoi(v));
  }
  char out[256];
  int n = 0;
  if (s) n = snprintf(out, sizeof(out),
    "{\"awb\":%d,\"awb_gain\":%d,\"wb_mode\":%d,\"aec\":%d,\"aec2\":%d,\"aec_value\":%d,"
    "\"ae_level\":%d,\"agc\":%d,\"agc_gain\":%d,\"gainceiling\":%d,\"brightness\":%d,"
    "\"contrast\":%d,\"saturation\":%d}",
    s->status.awb, s->status.awb_gain, s->status.wb_mode, s->status.aec, s->status.aec2,
    s->status.aec_value, s->status.ae_level, s->status.agc, s->status.agc_gain,
    s->status.gainceiling, s->status.brightness, s->status.contrast, s->status.saturation);
  else n = snprintf(out, sizeof(out), "{\"error\":\"no sensor\"}");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, out, n);
}

static void startHttp() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = 80;
  c.ctrl_port = 32768;
  httpd_handle_t h80 = NULL;
  if (httpd_start(&h80, &c) == ESP_OK) {
    httpd_uri_t u1 = {"/", HTTP_GET, indexHandler, NULL};
    httpd_uri_t u2 = {"/line", HTTP_GET, lineHandler, NULL};
    httpd_uri_t u3 = {"/t.pgm", HTTP_GET, tHandler, NULL};
    httpd_register_uri_handler(h80, &u1);
    httpd_register_uri_handler(h80, &u2);
    httpd_register_uri_handler(h80, &u3);
    httpd_uri_t u4 = {"/update", HTTP_POST, updateHandler, NULL};
    httpd_register_uri_handler(h80, &u4);
    httpd_uri_t u5 = {"/ctrl", HTTP_GET, ctrlHandler, NULL};
    httpd_register_uri_handler(h80, &u5);
  }
  c.server_port = 81;
  c.ctrl_port = 32769;
  httpd_handle_t h81 = NULL;
  if (httpd_start(&h81, &c) == ESP_OK) {
    httpd_uri_t s = {"/stream", HTTP_GET, streamHandler, NULL};
    httpd_register_uri_handler(h81, &s);
  }
}

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  jpgLock = xSemaphoreCreateMutex();
  rgb = (uint8_t *)ps_malloc(W * H * 2);
  timg = (uint8_t *)ps_malloc(W * H);

  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM; cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM; cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM; cfg.pin_pclk = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM; cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM; cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM; cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  // This camera's sensor (GC032A-class) has no hardware JPEG, so grab RGB565 and encode JPEG in
  // software (fmt2jpg) in captureTask. QVGA keeps the software encode fast enough for a live view.
  cfg.pixel_format = PIXFORMAT_RGB565;
  cfg.frame_size = FRAMESIZE_QVGA;      // 320x240
  cfg.jpeg_quality = 12;
  cfg.fb_count = 2;
  cfg.fb_location = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode = CAMERA_GRAB_LATEST;
  esp_err_t err = esp_camera_init(&cfg);
  Serial.printf("camera init 0x%x\n", err);
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    // Hiwonder's own orientation per sensor (camera_setting.c in their LineTracking source)
    bool vf = false, hm = false;
    if (s->id.PID == OV3660_PID || s->id.PID == OV2640_PID || s->id.PID == GC032A_PID) vf = true;
    if (s->id.PID == OV3660_PID) s->set_saturation(s, -2);
    s->set_vflip(s, vf != VFLIP);
    s->set_hmirror(s, hm != HMIRROR);
    Serial.printf("sensor PID 0x%x\n", s->id.PID);
  }

#ifndef NO_I2C_SLAVE
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);
  Wire.begin((uint8_t)I2C_ADDR, I2C_SDA, I2C_SCL, 100000);
#else
  // Side camera build (-DNO_I2C_SLAVE): Wi-Fi stream only. A second 0x53 slave on the robot's
  // I2C bus collides with the bottom camera and corrupts the IMU readings (robot keeps twitching).
  Serial.println("I2C slave disabled (side camera build)");
#endif

  bool sta_ok = false;
  if (USE_STA) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(STA_SSID, STA_PASS);
    Serial.printf("joining %s ...\n", STA_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_JOIN_MS) {
      delay(250);
      Serial.print('.');
    }
    sta_ok = WiFi.status() == WL_CONNECTED;
    if (sta_ok) {
      Serial.printf("\nSTA connected, stream at http://%s:81/stream\n", WiFi.localIP().toString().c_str());
    } else {
      Serial.println("\nSTA join failed, falling back to AP");
    }
  }
  if (!sta_ok) {
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(IPAddress(192, 168, 5, 1), IPAddress(192, 168, 5, 1), IPAddress(255, 255, 255, 0));
    WiFi.softAP(AP_SSID);
    WiFi.setSleep(false);
    Serial.println("AP mode, stream at http://192.168.5.1:81/stream");
  }
  startHttp();

  if (err == ESP_OK) xTaskCreatePinnedToCore(captureTask, "cap", 12 * 1024, NULL, 5, NULL, 1);
  Serial.println("ready");
}

void loop() { delay(1000); }
