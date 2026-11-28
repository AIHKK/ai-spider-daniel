#pragma once
#include <Arduino.h>
#include "esp_camera.h"

// OV2640 摄像头: 初始化 + 独立任务的 MJPEG 流服务(端口 81)
namespace Cam {

bool begin();                     // 初始化摄像头(需在 WiFi 之前调用)
bool ok();
const char* lastError();

void startStream();               // WiFi 就绪后调用, 启动 :81/stream 服务

camera_fb_t* grab();              // 取一帧(内部加锁), 失败返回 nullptr
void release(camera_fb_t* fb);    // 归还帧并解锁

void toggleMirror(bool horizontal);  // 左右/上下翻转(按实际安装方向调整)
sensor_t* sensor();

}  // namespace Cam
