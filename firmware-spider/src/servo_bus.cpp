#include "servo_bus.h"

bool ServoBus::begin() {
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    _cur[i] = 90.0f;
    _tgt[i] = 90.0f;
    _trim[i] = 0.0f;
    _inv[i] = false;
  }

  if (!_pwm.begin(PCA9685_ADDR)) return false;

  // 注意: 这里只初始化芯片, 不立即输出 PWM.
  // 由 snapToTargets() 在参数载入后逐路使能, 避免 8 路同时动作拉垮 5V.
  _lastOut = millis();
  return true;
}

void ServoBus::snapToTargets(uint16_t gapMs) {
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    _cur[i] = _tgt[i];
    output(i, _cur[i]);
    if (gapMs) delay(gapMs);
  }
  _lastOut = millis();
}

void ServoBus::setTarget(uint8_t ch, float logicalAngle) {
  if (ch >= SERVO_COUNT) return;
  _tgt[ch] = constrain(logicalAngle, 0.0f, 180.0f);
}

void ServoBus::update(uint32_t nowMs) {
  if (_lastOut == 0) {
    _lastOut = nowMs;
    return;
  }

  uint32_t elapsed = nowMs - _lastOut;
  if (elapsed < 20) return;          // 50Hz 刷新
  float dt = elapsed / 1000.0f;
  if (dt > 0.2f) dt = 0.2f;
  _lastOut = nowMs;

  float maxStep = _speed * dt;
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (_cur[i] < _tgt[i]) {
      _cur[i] += maxStep;
      if (_cur[i] > _tgt[i]) _cur[i] = _tgt[i];
    } else if (_cur[i] > _tgt[i]) {
      _cur[i] -= maxStep;
      if (_cur[i] < _tgt[i]) _cur[i] = _tgt[i];
    }
    output(i, _cur[i]);
  }
}

void ServoBus::output(uint8_t ch, float logical) {
  float a = logical + _trim[ch];
  if (_inv[ch]) a = 180.0f - a;
  a = constrain(a, 0.0f, 180.0f);

  // 与原程序相同的 tick 映射: angle 0-180 -> 150-600
  uint16_t off = (uint16_t)(SERVO_MIN_TICK +
                            (SERVO_MAX_TICK - SERVO_MIN_TICK) * (a / 180.0f) + 0.5f);
  _pwm.setPWM(ch, 0, off);
}
