#pragma once
#include <Arduino.h>
#include <TFT_eSPI.h>
#include "gait.h"

// 表情类型
enum class FaceEmotion : uint8_t {
  NEUTRAL = 0, HAPPY, WINK, ANGRY, CRY, CUTE, RELAX, FOCUS, LAUGH,
  CURIOUS, EXCITED, SURPRISE, SLEEPY, SHY
};

// 可插值的面部参数, 所有表情之间平滑过渡
struct FaceLook {
  float x[2], y[2], w[2], h[2], r[2];
  float smile[2];      // >0 上弯(笑眼), <0 下弯(哭眼), 0=方眼
  float gazeX, gazeY;  // 视线偏移
  float glow;          // 眼睛亮度
  float cr, cg, cb;    // 眼睛/嘴巴颜色 0~255
  float mouthX, mouthY, mouthW, mouthOpen, mouthCurve;
};

// 240x240 全屏 HUD 表情: 深色屏即脸, 无外圈、无网格
class Face {
public:
  bool begin();
  // 由主循环每帧调用, 根据当前步态自动切换表情, gaitPhase 用于动作同步
  void update(uint32_t nowMs, SpiderMode mode, float gaitPhase = 0.0f);
  // 串口/HTTP 手动指定表情, 持续 holdMs 后恢复自动
  void setOverride(FaceEmotion e, uint32_t nowMs, uint16_t holdMs);
  static int emotionFromName(const String& s);
  static const char* emotionName(FaceEmotion e);

private:
  void draw(FaceEmotion e, uint32_t now);
  void drawEye(uint8_t i, uint32_t now, float offX, float offY, float hScale);
  void drawMouth(FaceEmotion e, uint32_t now);
  void drawOverlay(FaceEmotion e, uint32_t now);
  void targetFor(FaceEmotion e, uint32_t now);
  static FaceEmotion mapMode(SpiderMode m);
  static bool isIdleMode(SpiderMode m);
  static FaceEmotion randomIdleEmotion();

  TFT_eSPI _tft;
  TFT_eSprite _spr = TFT_eSprite(&_tft);
  bool _ready = false;
  SpiderMode _lastMode = SpiderMode::HOLD;
  FaceEmotion _emotion = FaceEmotion::NEUTRAL;
  FaceEmotion _override = FaceEmotion::NEUTRAL;
  bool _hasOverride = false;
  uint32_t _overrideUntil = 0;
  uint32_t _lastDraw = 0;
  uint32_t _lastAnim = 0;
  bool _idle = false;
  uint32_t _nextIdle = 0;
  uint32_t _switchAt = 0;
  uint32_t _nextBlink = 0;
  uint32_t _blinkStart = 0;
  float _blink = 0.0f;
  float _gaitPhase = 0.0f;
  FaceLook _cur{};
  FaceLook _tgt{};
};
