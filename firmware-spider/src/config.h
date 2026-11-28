#pragma once
#include <Arduino.h>

/* ===================== 实际接线 =====================
 * ESP32-S3-CAM            PCA9685
 *   GPIO21     ----------  SDA
 *   GPIO47     ----------  SCL
 *   3V3        ----------  VCC
 *   GND        ----------  GND / OE
 * LM2596 5.1V OUT+ ------  PCA9685 V+
 * LM2596 OUT-   ----------  PCA9685 GND + ESP32 GND（共地）
 *
 * 舵机: 棕=GND 红=5V 橙=信号
 * 通道分配与原程序一致: 0/2/4/6=髋, 1/3/5/7=膝
 * =================================================== */

// ---------- I2C ----------
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 47
#define PCA9685_ADDR 0x40

// ---------- 舵机 ----------
#define SERVO_COUNT 8
#define SERVO_PWM_HZ 50.0f
// 与原程序一致: map(angle, 0, 180, 150, 600) 的 PCA9685 tick 值
#define SERVO_MIN_TICK 150
#define SERVO_MAX_TICK 600
#define SERVO_SPEED_DPS 150.0f   // 舵机最大角速度(度/秒)

// ---------- 通道分配 ----------
// 腿编号: 0=左前FL 1=右前FR 2=左后RL 3=右后RR
#define CH_FL_HIP 0
#define CH_FL_KNEE 1
#define CH_FR_HIP 2
#define CH_FR_KNEE 3
#define CH_RL_HIP 4
#define CH_RL_KNEE 5
#define CH_RR_HIP 6
#define CH_RR_KNEE 7

// ---------- 默认姿态(实测) ----------
// 坐下: 髋 65/109/98/71, 膝 70/118/106/60 (用户实测标准坐姿)
// 站立: 髋中心与坐姿相同(保留外八修正), 膝从坐姿向外伸直 40°
static const float DEFAULT_STAND_HIP[4]  = {65.0f, 109.0f, 98.0f, 71.0f};
static const float DEFAULT_STAND_KNEE[4] = {30.0f, 158.0f, 146.0f, 20.0f};

// 髋关节"向前摆动"对应的角度方向 (按原程序动作推断, 反了用 m 命令改)
static const int8_t DEFAULT_HIP_DIR[4]  = {-1, 1, -1, 1};
// 膝关节"抬腿(向 90° 折叠)"对应的角度方向
static const int8_t DEFAULT_LIFT_DIR[4] = {1, -1, -1, 1};

// ---------- 步态参数 ----------
#define DEFAULT_STEP_DEG 16.0f    // 髋摆动幅度 ±16°
#define DEFAULT_LIFT_DEG 22.0f    // 抬腿高度(膝关节角度)
#define DEFAULT_SIT_DEG 40.0f     // 坐下时膝关节相对站立折叠的角度(使坐姿回到实测值)
#define DEFAULT_PERIOD_MS 2400    // 爬行步态一个完整周期(四步)
#define DEFAULT_DIR_SIGN 1        // 整体行走方向, 前进时反了改成 -1
#define MAX_STEP_DEG 40.0f
#define MAX_LIFT_DEG 50.0f
#define MIN_PERIOD_MS 500
#define MAX_PERIOD_MS 4000

// ---------- WiFi ----------
// 填上手机热点/路由器的账号密码后, 蜘蛛会"同时"开热点并连接该网络(AP+STA):
//   - 手机连 SpiderQuad 热点依旧能看画面
//   - 电脑在同一个热点下也能直接访问蜘蛛, 跑手势脚本
// 留空则只开热点(AP 模式)
//
// !!! 重要 !!! 这里故意留空, 请不要把真实密码提交到公开仓库。
// 你需要自己复制一份并填写(或者直接在本地修改本文件, 但不要 git 提交):
#define WIFI_SSID ""
#define WIFI_PASS ""
// 蜘蛛自己开的热点(手机直连用), 建议改掉默认密码
#define AP_SSID "SpiderQuad"
#define AP_PASS "12345678"
