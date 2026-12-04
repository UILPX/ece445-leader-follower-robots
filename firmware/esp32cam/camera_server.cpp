#include "camera_server.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_system.h>
#include <freertos/semphr.h>
#include <lwip/sockets.h>
#include <atomic>
#include <cstdlib>
#include <cstring>

namespace {
struct Mode { const char* name; framesize_t size; unsigned width, height; };
constexpr Mode modes[] = {{"vga", FRAMESIZE_VGA, 640, 480}, {"xga", FRAMESIZE_XGA, 1024, 768},
                          {"uxga", FRAMESIZE_UXGA, 1600, 1200},
                          {"wide", FRAMESIZE_VGA, 640, 360}};
constexpr int wideMode = 3;

// B is mounted upside down. Native rows 300..1199 are the upright top 900
// rows. Select the full 1600-column sensor window before JPEG compression.
bool selectMode(sensor_t* sensor, int mode) {
  if (!sensor || sensor->set_framesize(sensor, modes[mode].size)) return false;
  if (mode != wideMode) return true;
  constexpr int uxgaSensorMode = 0;  // OV2640_MODE_UXGA in the Espressif driver.
  return sensor->set_res_raw && !sensor->set_res_raw(sensor, uxgaSensorMode,0,0,0,
      0,300,1600,900,640,360,true,false);
}

// set_res_raw changes the JPEG sensor window without updating framesize_t.
// Read the encoded size rather than trusting the framebuffer's preset label.
bool jpegSizeMatches(const camera_fb_t* fb, const Mode& mode) {
  if (fb->len < 4 || fb->buf[0]!=0xff || fb->buf[1]!=0xd8) return false;
  size_t i=2;
  while (i+4 <= fb->len && fb->buf[i]==0xff) {
    while (i<fb->len && fb->buf[i]==0xff) ++i;
    if (i+3>fb->len) return false;
    const uint8_t marker=fb->buf[i++];
    if (marker==0xda || marker==0xd9) return false;
    const size_t length=(fb->buf[i]<<8)|fb->buf[i+1];
    if (length<2 || length>fb->len-i) return false;
    if (marker==0xc0 || marker==0xc2) {
      if (length<8) return false;
      return ((fb->buf[i+3]<<8)|fb->buf[i+4])==static_cast<int>(mode.height) &&
             ((fb->buf[i+5]<<8)|fb->buf[i+6])==static_cast<int>(mode.width);
    }
    i+=length;
  }
  return false;
}
struct VideoState {
  int mode = wideMode, requested = wideMode, fps = 12, error = 0;
  uint32_t appliedRevision = 0, revision = 0;
  bool healthy = false, pending = false, streamLive = false;
  camera_status_t controls{};
};
VideoState state;
SemaphoreHandle_t stateMutex;
std::atomic<uint32_t> streamEpoch{0};
char bootId[17] = {};
httpd_handle_t infoServer = nullptr, streamServer = nullptr;

// Sensor writes run under this lock. A resolution change also waits for the old
// stream handler to return its framebuffer. No lock is held during TCP writes.
class Lock {
 public:
  Lock() { xSemaphoreTake(stateMutex, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(stateMutex); }
  Lock(const Lock&) = delete;
  Lock& operator=(const Lock&) = delete;
};

bool initSensor() {
  if (!psramFound()) {
    Serial.println("Camera needs the AI Thinker PSRAM board configuration.");
    return false;
  }
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5; c.pin_d1 = 18; c.pin_d2 = 19; c.pin_d3 = 21;
  c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27; c.pin_pwdn = 32; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_UXGA;  // Allocate for the largest selectable mode.
  c.jpeg_quality = 18;
  c.fb_count = 2; c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) { Serial.printf("Camera init failed: 0x%x\n", err); return false; }
  sensor_t* s = esp_camera_sensor_get();
  if (!s || s->id.PID != OV2640_PID || !selectMode(s, wideMode) ||
      s->set_hmirror(s, 0) || s->set_vflip(s, 0)) return false;
  state.controls = s->status;
  return true;
}

bool restoreControls(sensor_t* s, const camera_status_t& old) {
  int error = s->set_quality(s, old.quality);
  error |= s->set_hmirror(s, old.hmirror);
  error |= s->set_vflip(s, old.vflip);
  error |= s->set_gain_ctrl(s, old.agc);
  if (!old.agc) error |= s->set_agc_gain(s, old.agc_gain);
  error |= s->set_aec2(s, old.aec2);
  error |= s->set_exposure_ctrl(s, old.aec);
  if (!old.aec) error |= s->set_aec_value(s, old.aec_value);
  error |= s->set_ae_level(s, old.ae_level);
  error |= s->set_brightness(s, old.brightness);
  error |= s->set_contrast(s, old.contrast);
  return error == 0;
}

void applyResolution() {
  Lock lock;
  if (!state.pending || state.streamLive) return;
  sensor_t* s = esp_camera_sensor_get();
  const camera_status_t old = state.controls;
  bool ok = selectMode(s, state.requested) && restoreControls(s, old);
  bool restored = ok || (selectMode(s, state.mode) && restoreControls(s, old));
  if (ok) state.mode = state.requested;
  if (restored) state.controls = s->status;
  state.error = ok ? 0 : restored ? 1 : 2;
  state.healthy = restored;
  state.requested = state.mode;
  state.appliedRevision = state.revision;
  state.pending = false;
}

esp_err_t errorReply(httpd_req_t* req, const char* status, const char* message) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, message);
}
const char* boolean(bool value) { return value ? "true" : "false"; }

esp_err_t settingsReply(httpd_req_t* req) {
  VideoState v;
  { Lock lock; v = state; }
  const auto& s = v.controls;
  char json[640];
  int n = snprintf(json, sizeof(json),
    "{\"fw\":\"integrated-camera-1\",\"boot_id\":\"%s\",\"uptime_ms\":%lu,"
    "\"resolution\":\"%s\",\"requested_resolution\":\"%s\",\"width\":%u,\"height\":%u,"
    "\"target_fps\":%d,\"video_pending\":%s,\"video_error\":%d,\"video_revision\":%lu,"
    "\"video_requested_revision\":%lu,\"camera_ok\":%s,\"stream_live\":%s,"
    "\"agc\":%s,\"gain\":%d,\"aec\":%s,\"exposure\":%d,\"ae\":%d,\"brightness\":%d,\"contrast\":%d}",
    bootId, (unsigned long)millis(), modes[v.mode].name, modes[v.requested].name, modes[v.mode].width,
    modes[v.mode].height, v.fps, boolean(v.pending), v.error, (unsigned long)v.appliedRevision,
    (unsigned long)v.revision, boolean(v.healthy), boolean(v.streamLive), boolean(s.agc), s.agc_gain,
    boolean(s.aec), s.aec_value, s.ae_level, s.brightness, s.contrast);
  if (n <= 0 || n >= (int)sizeof(json)) return errorReply(req, "500 Internal Server Error", "Status overflow");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, json, n);
}

enum Setting { Resolution, Fps, Gain, Exposure, Ae, Brightness, Contrast, Unknown };
Setting parseSetting(const char* name) {
  static const char* names[] = {"resolution", "target_fps", "gain", "exposure", "ae", "brightness", "contrast"};
  for (int i = 0; i < Unknown; ++i) if (!strcmp(name, names[i])) return static_cast<Setting>(i);
  return Unknown;
}

bool parseValue(Setting key, const char* value, int& out, bool& automatic) {
  automatic = !strcmp(value, "auto");
  if (automatic) return key == Gain || key == Exposure;
  if (key == Resolution) {
    for (int i = 0; i < static_cast<int>(sizeof(modes)/sizeof(modes[0])); ++i) if (!strcmp(value, modes[i].name)) { out = i; return true; }
    return false;
  }
  char* end;
  long number = strtol(value, &end, 10);
  const int lo = key == Fps ? 5 : key == Gain || key == Exposure ? 0 : -2;
  const int hi = key == Fps || key == Gain ? 30 : key == Exposure ? 1200 : 2;
  if (end == value || *end || number < lo || number > hi) return false;
  out = (int)number;
  return true;
}
bool setControl(sensor_t* s, Setting key, int value, bool automatic) {
  switch (key) {
    case Gain: return !s->set_gain_ctrl(s, automatic) && (automatic || !s->set_agc_gain(s, value));
    case Exposure: return !s->set_aec2(s, 0) && !s->set_exposure_ctrl(s, automatic) &&
                          (automatic || !s->set_aec_value(s, value));
    case Ae: return !s->set_ae_level(s, value);
    case Brightness: return !s->set_brightness(s, value);
    case Contrast: return !s->set_contrast(s, value);
    default: return false;
  }
}

esp_err_t changeSettings(httpd_req_t* req) {
  char query[96], name[24], value[20];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "name", name, sizeof(name)) != ESP_OK ||
      httpd_query_key_value(query, "value", value, sizeof(value)) != ESP_OK)
    return errorReply(req, "400 Bad Request", "Expected a name and value");
  const Setting key = parseSetting(name);
  int number = 0;
  bool automatic = false;
  if (key == Unknown || !parseValue(key, value, number, automatic))
    return errorReply(req, "400 Bad Request", "Invalid camera setting or range");
  bool busy = false, failed = false, pending = false;
  {
    Lock lock;
    if (state.pending) busy = true;
    else if (!state.healthy) failed = true;
    else if (key == Resolution && state.mode != number) {
      state.requested = number;
      state.error = 0;
      state.pending = pending = true;
      ++state.revision;
      ++streamEpoch;
    } else {
      if (key == Fps) state.fps = number;
      else if (key != Resolution) {
        sensor_t* s = esp_camera_sensor_get();
        failed = !s || !setControl(s, key, number, automatic);
        if (failed) state.healthy = s && restoreControls(s, state.controls);
        if (s && state.healthy) state.controls = s->status;
      }
      state.error = failed ? (state.healthy ? 1 : 2) : 0;
      state.appliedRevision = ++state.revision;
    }
  }
  if (busy) return errorReply(req, "409 Conflict", "Resolution change in progress");
  if (failed) return errorReply(req, "503 Service Unavailable", "Sensor setting failed; check camera status");
  if (pending) httpd_resp_set_status(req, "202 Accepted");
  return settingsReply(req);
}

esp_err_t stream(httpd_req_t* req) {
  uint32_t epoch;
  int mode;
  {
    Lock lock;
    if (!state.healthy || state.pending || state.streamLive) {
      epoch = 0; mode = -1;
    } else {
      state.streamLive = true;
      epoch = streamEpoch.load(); mode = state.mode;
    }
  }
  if (mode < 0) return errorReply(req, "503 Service Unavailable", "Stream unavailable");
  int one = 1;
  setsockopt(httpd_req_to_sockfd(req), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  uint32_t session = esp_random();
  if (!session) session = 1;
  uint32_t seq = 0, nextFrame = millis(), captureFloor = nextFrame;
  esp_err_t result = ESP_OK;
  while (result == ESP_OK && WiFi.status() == WL_CONNECTED && epoch == streamEpoch.load()) {
    int fps;
    { Lock lock; if (!state.healthy || state.pending) break; fps = state.fps; }
    const int32_t wait = (int32_t)(nextFrame - millis());
    if (wait > 0) vTaskDelay(pdMS_TO_TICKS(wait));
    nextFrame = millis() + (1000u + fps - 1u) / fps;
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { result = ESP_FAIL; break; }
    uint32_t capture = (uint32_t)((uint64_t)fb->timestamp.tv_sec * 1000 + fb->timestamp.tv_usec / 1000);
    if (epoch == streamEpoch.load() && fb->format == PIXFORMAT_JPEG && fb->len &&
        jpegSizeMatches(fb,modes[mode]) &&
        (int32_t)(capture - captureFloor) >= 0) {
      captureFloor = capture + 1;
      char header[248];
      int n = snprintf(header, sizeof(header),
        "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n"
        "X-Boot-Id: %s\r\nX-Session: %lu\r\nX-Sequence: %lu\r\nX-Capture-Ms: %lu\r\nX-Send-Ms: %lu\r\n%s\r\n",
        (unsigned)fb->len, bootId, (unsigned long)session, (unsigned long)++seq,
        (unsigned long)capture, (unsigned long)millis(),
        mode==wideMode ? "X-Native-Crop-Top: 120\r\n" : "");
      result = n > 0 && n < (int)sizeof(header) ? httpd_resp_send_chunk(req, header, n) : ESP_FAIL;
      if (result == ESP_OK) result = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    }
    esp_camera_fb_return(fb);
  }
  { Lock lock; state.streamLive = false; }
  return ESP_FAIL;  // Close the socket, including when a configuration change ended it.
}

bool endpoint(httpd_handle_t server, const char* path, httpd_method_t method, esp_err_t (*handler)(httpd_req_t*)) {
  httpd_uri_t route = {};
  route.uri = path; route.method = method; route.handler = handler;
  return httpd_register_uri_handler(server, &route) == ESP_OK;
}
bool startServers() {
  httpd_config_t info = HTTPD_DEFAULT_CONFIG();
  info.server_port = 80; info.stack_size = 6144;
  info.send_wait_timeout = 1; info.recv_wait_timeout = 1;
  httpd_config_t video = info;
  video.server_port = 81; video.ctrl_port = info.ctrl_port + 1;
  if (httpd_start(&infoServer, &info) == ESP_OK &&
      endpoint(infoServer, "/", HTTP_GET, settingsReply) &&
      endpoint(infoServer, "/status", HTTP_GET, settingsReply) &&
      endpoint(infoServer, "/settings", HTTP_GET, settingsReply) &&
      endpoint(infoServer, "/settings", HTTP_POST, changeSettings) &&
      httpd_start(&streamServer, &video) == ESP_OK && endpoint(streamServer, "/stream", HTTP_GET, stream)) return true;
  if (streamServer) { httpd_stop(streamServer); streamServer = nullptr; }
  if (infoServer) { httpd_stop(infoServer); infoServer = nullptr; }
  return false;
}
}  // namespace

void initializeVideo() {
  stateMutex = xSemaphoreCreateMutex();
  if (!stateMutex) { Serial.println("Camera mutex unavailable"); return; }
  snprintf(bootId, sizeof(bootId), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
  state.healthy = initSensor();
  Serial.println(state.healthy ? "OV2640 ready" : "OV2640 unavailable; check PSRAM and camera connection");
}
void invalidateStream() { ++streamEpoch; }
void serviceVideo() {
  if (!stateMutex) return;
  static uint32_t nextAttempt = 0;
  if (!infoServer && (int32_t)(millis() - nextAttempt) >= 0) {
    nextAttempt = millis() + 2000;
    startServers();
  }
  applyResolution();
}
