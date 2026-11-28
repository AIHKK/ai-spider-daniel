#pragma once
#include <Arduino.h>
#include "config.h"
#include "servo_bus.h"

enum class SpiderMode : uint8_t {
  SIT = 0, STAND, WALK, BACK, TURN_LEFT, TURN_RIGHT, DEMO, GREET, WIGGLE, DANCE, HOLD,
  SWAY, STRETCH, LIFT_FL, LIFT_FR, LIFT_RL, LIFT_RR, LEAN_FRONT, LEAN_BACK
};

// 2 自由度/腿的姿态与步态生成器
// 爬行步态(Wave Gait): 一次只抬一条腿, 始终三条腿支撑, 默认模式
// 对角小跑(Trot): 对角两条腿同时抬起
class Gait {
public:
  void begin(ServoBus* bus);
  void update(uint32_t nowMs);

  void setMode(SpiderMode m);
  SpiderMode mode() const { return _mode; }
  const char* modeName() const;
  const char* modeKey() const;

  float step() const { return _step; }
  float lift() const { return _lift; }
  float sitDelta() const { return _sit; }
  uint16_t period() const { return _period; }
  float hipCenter(uint8_t leg) const { return _hip[leg]; }
  float kneeCenter(uint8_t leg) const { return _knee[leg]; }
  int8_t hipDir(uint8_t leg) const { return _hipDir[leg]; }
  int8_t liftDir(uint8_t leg) const { return _liftDir[leg]; }
  bool trot() const { return _trot; }
  int8_t dirSign() const { return _dirSign; }
  float phase() const { return _phase; }

  void setStep(float v) { _step = constrain(v, 0.0f, MAX_STEP_DEG); }
  void setLift(float v) { _lift = constrain(v, 0.0f, MAX_LIFT_DEG); }
  void setSitDelta(float v) { _sit = constrain(v, -60.0f, 60.0f); }
  void setPeriod(int v) { _period = (uint16_t)constrain(v, MIN_PERIOD_MS, MAX_PERIOD_MS); }
  void setHipCenter(uint8_t leg, float v) { if (leg < 4) _hip[leg] = constrain(v, 0.0f, 180.0f); }
  void setKneeCenter(uint8_t leg, float v) { if (leg < 4) _knee[leg] = constrain(v, 0.0f, 180.0f); }
  void setHipDir(uint8_t leg, int8_t d) { if (leg < 4) _hipDir[leg] = (d < 0 ? -1 : 1); }
  void setLiftDir(uint8_t leg, int8_t d) { if (leg < 4) _liftDir[leg] = (d < 0 ? -1 : 1); }
  void setTrot(bool t) { _trot = t; }
  void setDirSign(int8_t s) { _dirSign = (s < 0 ? -1 : 1); }

private:
  void applyPose(const float hip[4], const float knee[4]);

  ServoBus* _bus = nullptr;
  SpiderMode _mode = SpiderMode::HOLD;
  float _step = DEFAULT_STEP_DEG;
  float _lift = DEFAULT_LIFT_DEG;
  float _sit = DEFAULT_SIT_DEG;
  uint16_t _period = DEFAULT_PERIOD_MS;
  float _phase = 0.0f;
  uint32_t _lastMs = 0;
  float _hip[4] = {DEFAULT_STAND_HIP[0], DEFAULT_STAND_HIP[1], DEFAULT_STAND_HIP[2], DEFAULT_STAND_HIP[3]};
  float _knee[4] = {DEFAULT_STAND_KNEE[0], DEFAULT_STAND_KNEE[1], DEFAULT_STAND_KNEE[2], DEFAULT_STAND_KNEE[3]};
  int8_t _hipDir[4] = {DEFAULT_HIP_DIR[0], DEFAULT_HIP_DIR[1], DEFAULT_HIP_DIR[2], DEFAULT_HIP_DIR[3]};
  int8_t _liftDir[4] = {DEFAULT_LIFT_DIR[0], DEFAULT_LIFT_DIR[1], DEFAULT_LIFT_DIR[2], DEFAULT_LIFT_DIR[3]};
  bool _trot = false;
  int8_t _dirSign = DEFAULT_DIR_SIGN;
};
