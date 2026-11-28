#include "pca9685.h"
#include "config.h"
#include <Wire.h>
#include <math.h>

#define REG_MODE1 0x00
#define REG_MODE2 0x01
#define REG_PRESCALE 0xFE
#define REG_LED0_ON_L 0x06

bool PCA9685::begin(uint8_t addr) {
  _addr = addr;
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);

  Wire.beginTransmission(_addr);
  _ok = (Wire.endTransmission() == 0);
  if (!_ok) return false;

  write8(REG_MODE1, 0x00);   // 退出休眠
  delay(5);
  setPWMFreq(SERVO_PWM_HZ);
  return true;
}

void PCA9685::setPWMFreq(float hz) {
  // 25MHz 内部时钟 / (4096 * hz) - 1
  float prescaleVal = 25000000.0f / (4096.0f * hz) - 1.0f;
  uint8_t prescale = (uint8_t)floorf(prescaleVal + 0.5f);

  uint8_t oldMode = read8(REG_MODE1);
  write8(REG_MODE1, (uint8_t)((oldMode & 0x7F) | 0x10)); // 进入休眠才能改预分频
  write8(REG_PRESCALE, prescale);
  write8(REG_MODE1, oldMode);
  delay(5);
  write8(REG_MODE1, (uint8_t)(oldMode | 0xA1));          // RESTART + 自动递增
}

void PCA9685::setPWM(uint8_t ch, uint16_t on, uint16_t off) {
  Wire.beginTransmission(_addr);
  Wire.write((uint8_t)(REG_LED0_ON_L + 4 * ch));
  Wire.write((uint8_t)(on & 0xFF));
  Wire.write((uint8_t)(on >> 8));
  Wire.write((uint8_t)(off & 0xFF));
  Wire.write((uint8_t)(off >> 8));
  Wire.endTransmission();
}

void PCA9685::write8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(_addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t PCA9685::read8(uint8_t reg) {
  Wire.beginTransmission(_addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(_addr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}
