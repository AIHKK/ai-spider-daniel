#include "cam.h"
#include "camera_pins.h"
#include "esp_system.h"
#include <WiFi.h>

static bool s_ok = false;
static char s_err[96] = "未初始化";
static SemaphoreHandle_t s_lock = nullptr;
static bool s_streamStarted = false;
static WiFiServer s_streamServer(81);
static const uint8_t STREAM_FPS = 12;

// ---------------- 初始化 ----------------

bool Cam::begin() {
  if (!s_lock) s_lock = xSemaphoreCreateMutex();

  camera_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_pwdn = PWDN_GPIO_NUM;
  cfg.pin_reset = RESET_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM;
  cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM;
  cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM;
  cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d0 = Y2_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM;
  cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_pclk = PCLK_GPIO_NUM;

  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size = FRAMESIZE_QVGA;      // 320x240, 单片内 RAM 也能跑
  cfg.jpeg_quality = 12;
  cfg.fb_count = 1;
  cfg.fb_location = CAMERA_FB_IN_DRAM;  // 当前未启用 PSRAM
  cfg.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  cfg.sccb_i2c_port = -1;               // 用 SCCB 自己的引脚, 不占用 Wire(21/47)

  Serial.printf("[CAM] 初始化... 空闲堆=%u PSRAM=%s\n",
                (unsigned)ESP.getFreeHeap(), psramFound() ? "有" : "无");

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    snprintf(s_err, sizeof(s_err), "camera init failed: %s", esp_err_to_name(err));
    Serial.printf("[CAM] 初始化失败: %s (空闲堆=%u)\n", esp_err_to_name(err),
                  (unsigned)ESP.getFreeHeap());
    Serial.println("      检查: 摄像头排线是否插好 / 摄像头供电 3V3");
    return false;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (!s) {
    snprintf(s_err, sizeof(s_err), "sensor not found");
    Serial.println("[CAM] 未识别到传感器");
    return false;
  }

  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_quality(s, 12);
  s->set_brightness(s, 0);
  s->set_contrast(s, 0);
  s->set_saturation(s, 0);

  s_ok = true;
  snprintf(s_err, sizeof(s_err), "ok");
  Serial.printf("[OK] OV2640 就绪 PID=0x%02X, 空闲堆=%u\n", s->id.PID,
                (unsigned)ESP.getFreeHeap());
  return true;
}

bool Cam::ok() { return s_ok; }
const char* Cam::lastError() { return s_err; }
sensor_t* Cam::sensor() { return s_ok ? esp_camera_sensor_get() : nullptr; }

void Cam::toggleMirror(bool horizontal) {
  sensor_t* s = sensor();
  if (!s) return;
  if (horizontal) {
    s->set_hmirror(s, !s->status.hmirror);
    Serial.printf("[CAM] 左右镜像=%d\n", s->status.hmirror);
  } else {
    s->set_vflip(s, !s->status.vflip);
    Serial.printf("[CAM] 上下翻转=%d\n", s->status.vflip);
  }
}

// ---------------- 帧访问(带锁) ----------------

camera_fb_t* Cam::grab() {
  if (!s_ok || !s_lock) return nullptr;
  if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) return nullptr;
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) xSemaphoreGive(s_lock);
  return fb;
}

void Cam::release(camera_fb_t* fb) {
  if (!fb) return;
  esp_camera_fb_return(fb);
  if (s_lock) xSemaphoreGive(s_lock);
}

// ---------------- MJPEG 流 ----------------

// 丢弃请求头, 返回请求行(GET /stream HTTP/1.1)
static String readRequest(WiFiClient& client) {
  client.setTimeout(300);
  String first = client.readStringUntil('\n');
  for (uint8_t i = 0; i < 16; i++) {
    if (!client.available()) {
      if (!client.connected()) break;
      vTaskDelay(pdMS_TO_TICKS(2));
      if (!client.available()) break;
    }
    String line = client.readStringUntil('\n');
    if (line.length() <= 1) break;
  }
  return first;
}

static void serveStream(WiFiClient& client) {
  client.setNoDelay(true);
  String req = readRequest(client);

  if (req.indexOf("/stream") < 0) {
    client.print("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
    client.stop();
    return;
  }

  client.print("HTTP/1.1 200 OK\r\n"
               "Content-Type: multipart/x-mixed-replace; boundary=spiderframe\r\n"
               "Cache-Control: no-cache, no-store\r\n"
               "Pragma: no-cache\r\n"
               "Connection: close\r\n\r\n");

  while (client.connected()) {
    camera_fb_t* fb = Cam::grab();
    if (!fb) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    size_t len = fb->len;
    client.printf("--spiderframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                  (unsigned)len);
    size_t sent = client.write(fb->buf, len);
    client.print("\r\n");
    Cam::release(fb);
    if (sent != len) break;  // 浏览器断开
    vTaskDelay(pdMS_TO_TICKS(1000 / STREAM_FPS));
  }
  client.stop();
}

static void streamTask(void*) {
  s_streamServer.setNoDelay(true);
  s_streamServer.begin();
  for (;;) {
    WiFiClient client = s_streamServer.available();
    if (!client) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    serveStream(client);
  }
}

void Cam::startStream() {
  if (!s_ok || s_streamStarted) return;
  s_streamStarted = true;
  // 固定跑在 core0(WiFi 所在核), 不打扰 core1 的舵机/表情循环
  xTaskCreatePinnedToCore(streamTask, "camstream", 6144, nullptr, 2, nullptr, 0);
  Serial.println("[OK] 视频流已启动: http://<设备IP>:81/stream");
}
