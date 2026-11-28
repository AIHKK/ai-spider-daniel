#pragma once
#include <Arduino.h>
#include "config.h"
#include "pca9685.h"

// 舵机总线: 逻辑角度 -> 微调/取反 -> 脉宽, 并限制角速度
class ServoBus {
public:
  bool begin();
  void setTarget(uint8_t ch, float logicalAngle);
  void update(uint32_t nowMs);
  // 逐路输出当前目标角, 用于上电时抑制 8 个舵机同时启动的电流冲击
  void snapToTargets(uint16_t gapMs = 60);

  float current(uint8_t ch) const { return _cur[ch]; }
  float target(uint8_t ch) const { return _tgt[ch]; }

  void setTrim(uint8_t ch, float deg) { _trim[ch] = constrain(deg, -30.0f, 30.0f); }
  float trim(uint8_t ch) const { return _trim[ch]; }
  void setInvert(uint8_t ch, bool inv) { _inv[ch] = inv; }
  bool invert(uint8_t ch) const { return _inv[ch]; }

  void setSpeed(float dps) { _speed = dps; }
  bool ok() const { return _pwm.isConnected(); }

private:
  void output(uint8_t ch, float logical);

  PCA9685 _pwm;
  float _cur[SERVO_COUNT];
  float _tgt[SERVO_COUNT];
  float _trim[SERVO_COUNT];
  bool _inv[SERVO_COUNT];
  uint32_t _lastOut = 0;
  float _speed = SERVO_SPEED_DPS;
};
