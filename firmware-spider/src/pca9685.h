#pragma once
#include <Arduino.h>

// PCA9685 最小驱动: 只实现本项目需要的 PWM 频率与占空设置
class PCA9685 {
public:
  bool begin(uint8_t addr);
  void setPWMFreq(float hz);
  void setPWM(uint8_t ch, uint16_t on, uint16_t off);
  bool isConnected() const { return _ok; }

private:
  void write8(uint8_t reg, uint8_t val);
  uint8_t read8(uint8_t reg);

  uint8_t _addr = 0x40;
  bool _ok = false;
};
