#include "face.h"
#include <math.h>

// ===================== 颜色 =====================
static uint16_t C_BG    = 0;
static uint16_t C_CYAN  = 0;
static uint16_t C_WHITE = 0;
static uint16_t C_BLUE  = 0;
static uint16_t C_PINK  = 0;
static uint16_t C_RED   = 0;

static inline uint16_t rgb565f(float r, float g, float b) {
  int ri = (int)constrain(r, 0.0f, 255.0f);
  int gi = (int)constrain(g, 0.0f, 255.0f);
  int bi = (int)constrain(b, 0.0f, 255.0f);
  return (uint16_t)(((ri & 0xF8) << 8) | ((gi & 0xFC) << 3) | (bi >> 3));
}

static uint16_t mix565(uint16_t a, uint16_t b, float t) {
  t = constrain(t, 0.0f, 1.0f);
  int ar = (a >> 11) & 0x1F, ag = (a >> 5) & 0x3F, ab = a & 0x1F;
  int br = (b >> 11) & 0x1F, bg = (b >> 5) & 0x3F, bb = b & 0x1F;
  int r  = ar + (int)((br - ar) * t + 0.5f);
  int g  = ag + (int)((bg - ag) * t + 0.5f);
  int bl = ab + (int)((bb - ab) * t + 0.5f);
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

static void fillEllipseS(TFT_eSprite& s, int cx, int cy, int rx, int ry, uint16_t c) {
  if (rx <= 0 || ry <= 0) return;
  for (int y = -ry; y <= ry; y++) {
    float t = (float)y / (float)ry;
    int w = (int)((float)rx * sqrtf(1.0f - t * t));
    s.drawFastHLine(cx - w, cy + y, 2 * w + 1, c);
  }
}

static void drawHeart(TFT_eSprite& s, int x, int y, int r, uint16_t c) {
  if (r < 3) return;
  s.fillCircle(x - r / 2, y - r / 4, r / 2, c);
  s.fillCircle(x + r / 2, y - r / 4, r / 2, c);
  s.fillTriangle(x - r, y, x + r, y, x, y + r, c);
}

// 所有表情的基准值（眼睛已上移 3mm≈18px, 眼距加宽 3mm）
static void baseLook(FaceLook& L) {
  L.x[0] = 77;  L.x[1] = 163;
  L.y[0] = 100; L.y[1] = 100;
  L.w[0] = 44;  L.w[1] = 44;
  L.h[0] = 62;  L.h[1] = 62;
  L.r[0] = 12;  L.r[1] = 12;
  L.smile[0] = 0; L.smile[1] = 0;
  L.gazeX = 0; L.gazeY = 0;
  L.glow = 0.8f;
  L.cr = 63; L.cg = 230; L.cb = 255;
  L.mouthX = 120; L.mouthY = 178;
  L.mouthW = 36; L.mouthOpen = 0.02f; L.mouthCurve = 0.15f;
}

bool Face::begin() {
  _tft.init();
  _tft.setRotation(0);

  C_BG    = rgb565f(4, 6, 10);
  C_CYAN  = rgb565f(63, 230, 255);
  C_WHITE = rgb565f(223, 251, 255);
  C_BLUE  = rgb565f(90, 190, 255);
  C_PINK  = rgb565f(255, 124, 155);
  C_RED   = rgb565f(255, 82, 96);

  // 上电自检: 红/绿/蓝各闪一下, 用于确认 SPI 接线和初始化
  _tft.fillScreen(TFT_RED);
  delay(150);
  _tft.fillScreen(TFT_GREEN);
  delay(150);
  _tft.fillScreen(TFT_BLUE);
  delay(150);
  _tft.fillScreen(TFT_BLACK);

  Serial.printf("[TFT] 初始化完成, 空闲堆=%u\n", (unsigned)ESP.getFreeHeap());

  _spr.setColorDepth(16);
  if (!_spr.createSprite(240, 240)) {
    Serial.printf("[TFT] sprite 分配失败, 空闲堆=%u\n", (unsigned)ESP.getFreeHeap());
    return false;
  }

  baseLook(_cur);
  baseLook(_tgt);
  _cur.glow = 0.15f;   // 上电从暗到亮淡入
  _lastAnim = millis();
  _switchAt = millis();
  _nextBlink = millis() + 2200;

  _ready = true;
  draw(FaceEmotion::NEUTRAL, millis());
  _spr.pushSprite(0, 0);
  return true;
}

FaceEmotion Face::mapMode(SpiderMode m) {
  switch (m) {
    case SpiderMode::STAND:      return FaceEmotion::HAPPY;
    case SpiderMode::SIT:        return FaceEmotion::RELAX;
    case SpiderMode::WALK:       return FaceEmotion::HAPPY;
    case SpiderMode::BACK:       return FaceEmotion::CRY;
    case SpiderMode::TURN_LEFT:
    case SpiderMode::TURN_RIGHT: return FaceEmotion::ANGRY;
    case SpiderMode::DEMO:       return FaceEmotion::WINK;
    case SpiderMode::GREET:      return FaceEmotion::EXCITED;
    case SpiderMode::WIGGLE:     return FaceEmotion::CUTE;
    case SpiderMode::DANCE:      return FaceEmotion::LAUGH;
    case SpiderMode::SWAY:       return FaceEmotion::CUTE;
    case SpiderMode::STRETCH:    return FaceEmotion::SLEEPY;
    case SpiderMode::LIFT_FL:
    case SpiderMode::LIFT_FR:
    case SpiderMode::LIFT_RL:
    case SpiderMode::LIFT_RR:    return FaceEmotion::WINK;
    case SpiderMode::LEAN_FRONT:
    case SpiderMode::LEAN_BACK:  return FaceEmotion::RELAX;
    case SpiderMode::HOLD:       return FaceEmotion::RELAX;
    default:                     return FaceEmotion::NEUTRAL;
  }
}

bool Face::isIdleMode(SpiderMode m) {
  return m == SpiderMode::STAND || m == SpiderMode::SIT || m == SpiderMode::HOLD;
}

// 待机随机表情: 以自然、亲和的状态为主
FaceEmotion Face::randomIdleEmotion() {
  static const FaceEmotion kIdle[] = {
    FaceEmotion::HAPPY,  FaceEmotion::RELAX,  FaceEmotion::CURIOUS,
    FaceEmotion::WINK,   FaceEmotion::CUTE,   FaceEmotion::EXCITED,
    FaceEmotion::SHY,    FaceEmotion::SLEEPY, FaceEmotion::NEUTRAL,
  };
  const size_t n = sizeof(kIdle) / sizeof(kIdle[0]);
  return kIdle[random((long)n)];
}

void Face::update(uint32_t nowMs, SpiderMode mode, float gaitPhase) {
  _gaitPhase = gaitPhase;
  if (!_ready) return;

  if (_hasOverride && (int32_t)(nowMs - _overrideUntil) >= 0) {
    _hasOverride = false;
    _lastMode = mode;
    _emotion = mapMode(mode);
    _idle = isIdleMode(mode);
    _nextIdle = nowMs + 3000;
    _switchAt = nowMs;
    _nextBlink = nowMs + 1500 + (uint32_t)random(2000);
  }

  if (!_hasOverride) {
    if (mode != _lastMode) {
      _lastMode = mode;
      _emotion = mapMode(mode);
      _idle = isIdleMode(mode);
      _nextIdle = nowMs + 3500;
      _switchAt = nowMs;
    } else if (_idle && (int32_t)(nowMs - _nextIdle) >= 0) {
      // 待机时每 3~6 秒自然换一个表情
      FaceEmotion e = _emotion;
      for (uint8_t i = 0; i < 6 && e == _emotion; i++) {
        e = randomIdleEmotion();
      }
      _emotion = e;
      _nextIdle = nowMs + 3000 + (uint32_t)random(3000);
      _switchAt = nowMs;
    }
  }

  // 眨眼调度: 2.8~6.4 秒一次, 单次约 160ms
  if (_nextBlink == 0) _nextBlink = nowMs + 2200;
  if ((int32_t)(nowMs - _nextBlink) >= 0) {
    _blinkStart = nowMs;
    _nextBlink = nowMs + 2800 + (uint32_t)random(3600);
  }
  int32_t bt = (int32_t)(nowMs - _blinkStart);
  float blink = 0.0f;
  if (bt >= 0 && bt < 160) {
    blink = (bt < 70) ? (float)bt / 70.0f : (float)(160 - bt) / 90.0f;
    if (blink > 1.0f) blink = 1.0f;
  }
  _blink = blink;

  if (nowMs - _lastDraw < 55) return;   // 约 18fps
  _lastDraw = nowMs;

  FaceEmotion e = _hasOverride ? _override : _emotion;
  targetFor(e, nowMs);
  draw(e, nowMs);
  _spr.pushSprite(0, 0);
}

void Face::setOverride(FaceEmotion e, uint32_t nowMs, uint16_t holdMs) {
  _override = e;
  _hasOverride = true;
  _overrideUntil = nowMs + holdMs;
  _switchAt = nowMs;
}

const char* Face::emotionName(FaceEmotion e) {
  switch (e) {
    case FaceEmotion::HAPPY: return "happy";
    case FaceEmotion::WINK: return "wink";
    case FaceEmotion::ANGRY: return "angry";
    case FaceEmotion::CRY: return "cry";
    case FaceEmotion::CUTE: return "cute";
    case FaceEmotion::RELAX: return "relax";
    case FaceEmotion::FOCUS: return "focus";
    case FaceEmotion::LAUGH: return "laugh";
    case FaceEmotion::CURIOUS: return "curious";
    case FaceEmotion::EXCITED: return "excited";
    case FaceEmotion::SURPRISE: return "surprise";
    case FaceEmotion::SLEEPY: return "sleepy";
    case FaceEmotion::SHY: return "shy";
    default: return "neutral";
  }
}

int Face::emotionFromName(const String& s) {
  String t = s;
  t.toLowerCase();
  if (t == "happy") return (int)FaceEmotion::HAPPY;
  if (t == "wink") return (int)FaceEmotion::WINK;
  if (t == "angry") return (int)FaceEmotion::ANGRY;
  if (t == "cry") return (int)FaceEmotion::CRY;
  if (t == "cute") return (int)FaceEmotion::CUTE;
  if (t == "relax") return (int)FaceEmotion::RELAX;
  if (t == "focus") return (int)FaceEmotion::FOCUS;
  if (t == "laugh") return (int)FaceEmotion::LAUGH;
  if (t == "curious") return (int)FaceEmotion::CURIOUS;
  if (t == "excited") return (int)FaceEmotion::EXCITED;
  if (t == "surprise") return (int)FaceEmotion::SURPRISE;
  if (t == "sleepy") return (int)FaceEmotion::SLEEPY;
  if (t == "shy") return (int)FaceEmotion::SHY;
  if (t == "neutral") return (int)FaceEmotion::NEUTRAL;
  return -1;
}

// ===================== 目标姿态 =====================
void Face::targetFor(FaceEmotion e, uint32_t now) {
  (void)now;
  baseLook(_tgt);
  switch (e) {
    case FaceEmotion::HAPPY:
      _tgt.smile[0] = _tgt.smile[1] = 0.85f;
      _tgt.y[0] = _tgt.y[1] = 94;
      _tgt.h[0] = _tgt.h[1] = 56;
      _tgt.glow = 1.0f;
      _tgt.mouthW = 54; _tgt.mouthCurve = 1.0f; _tgt.mouthOpen = 0.25f;
      break;
    case FaceEmotion::WINK:
      _tgt.smile[0] = 0.9f;
      _tgt.smile[1] = 0.0f;
      _tgt.x[1] = 165;
      _tgt.y[1] = 92;
      _tgt.h[1] = 54;
      _tgt.glow = 0.95f;
      _tgt.mouthW = 48; _tgt.mouthCurve = 0.9f; _tgt.mouthOpen = 0.2f;
      break;
    case FaceEmotion::ANGRY:
      _tgt.w[0] = _tgt.w[1] = 46;
      _tgt.h[0] = _tgt.h[1] = 40;
      _tgt.y[0] = _tgt.y[1] = 106;
      _tgt.cr = 255; _tgt.cg = 82; _tgt.cb = 96;
      _tgt.glow = 0.95f;
      _tgt.mouthW = 44; _tgt.mouthCurve = -0.9f; _tgt.mouthOpen = 0.0f;
      break;
    case FaceEmotion::CRY:
      _tgt.smile[0] = _tgt.smile[1] = -0.7f;
      _tgt.h[0] = _tgt.h[1] = 46;
      _tgt.y[0] = _tgt.y[1] = 100;
      _tgt.gazeY = 2;
      _tgt.cr = 90; _tgt.cg = 190; _tgt.cb = 255;
      _tgt.glow = 0.9f;
      _tgt.mouthW = 44; _tgt.mouthCurve = -1.0f; _tgt.mouthOpen = 0.35f;
      break;
    case FaceEmotion::CUTE:
      _tgt.w[0] = _tgt.w[1] = 46;
      _tgt.h[0] = _tgt.h[1] = 64;
      _tgt.gazeY = -2;
      _tgt.cr = 255; _tgt.cg = 124; _tgt.cb = 155;
      _tgt.glow = 1.05f;
      _tgt.mouthW = 24; _tgt.mouthCurve = 0.0f; _tgt.mouthOpen = 0.55f;
      break;
    case FaceEmotion::RELAX:
      _tgt.h[0] = _tgt.h[1] = 36;
      _tgt.y[0] = _tgt.y[1] = 102;
      _tgt.cr = 63; _tgt.cg = 205; _tgt.cb = 230;
      _tgt.glow = 0.6f;
      _tgt.mouthW = 30; _tgt.mouthCurve = 0.3f; _tgt.mouthOpen = 0.05f;
      break;
    case FaceEmotion::FOCUS:
      _tgt.w[0] = _tgt.w[1] = 34;
      _tgt.h[0] = _tgt.h[1] = 46;
      _tgt.cr = 180; _tgt.cg = 245; _tgt.cb = 255;
      _tgt.glow = 1.0f;
      _tgt.mouthW = 26; _tgt.mouthCurve = 0.0f; _tgt.mouthOpen = 0.0f;
      break;
    case FaceEmotion::LAUGH:
      _tgt.smile[0] = _tgt.smile[1] = 1.0f;
      _tgt.y[0] = _tgt.y[1] = 96;
      _tgt.h[0] = _tgt.h[1] = 58;
      _tgt.glow = 1.1f;
      _tgt.mouthW = 58; _tgt.mouthCurve = 1.0f; _tgt.mouthOpen = 0.75f;
      break;
    case FaceEmotion::CURIOUS:
      _tgt.x[0] = 75;
      _tgt.x[1] = 165;
      _tgt.h[0] = 74; _tgt.y[0] = 96;
      _tgt.h[1] = 44; _tgt.y[1] = 102;
      _tgt.gazeX = 4; _tgt.gazeY = -3;
      _tgt.mouthW = 18; _tgt.mouthCurve = 0.0f; _tgt.mouthOpen = 0.5f;
      break;
    case FaceEmotion::EXCITED:
      _tgt.w[0] = _tgt.w[1] = 48;
      _tgt.h[0] = _tgt.h[1] = 66;
      _tgt.glow = 1.15f;
      _tgt.mouthW = 50; _tgt.mouthCurve = 1.0f; _tgt.mouthOpen = 0.5f;
      break;
    case FaceEmotion::SURPRISE:
      _tgt.w[0] = _tgt.w[1] = 52;
      _tgt.h[0] = _tgt.h[1] = 74;
      _tgt.cr = 225; _tgt.cg = 250; _tgt.cb = 255;
      _tgt.glow = 1.2f;
      _tgt.mouthW = 20; _tgt.mouthCurve = 0.0f; _tgt.mouthOpen = 0.65f;
      break;
    case FaceEmotion::SLEEPY:
      _tgt.h[0] = _tgt.h[1] = 16;
      _tgt.y[0] = _tgt.y[1] = 106;
      _tgt.cr = 40; _tgt.cg = 150; _tgt.cb = 170;
      _tgt.glow = 0.35f;
      _tgt.mouthW = 24; _tgt.mouthCurve = 0.0f; _tgt.mouthOpen = 0.3f;
      break;
    case FaceEmotion::SHY:
      _tgt.h[0] = _tgt.h[1] = 34;
      _tgt.y[0] = _tgt.y[1] = 104;
      _tgt.gazeY = 3;
      _tgt.cr = 255; _tgt.cg = 150; _tgt.cb = 175;
      _tgt.glow = 0.8f;
      _tgt.mouthW = 30; _tgt.mouthCurve = 0.6f; _tgt.mouthOpen = 0.12f;
      break;
    default:
      break;
  }
}

// ===================== 绘制 =====================
void Face::draw(FaceEmotion e, uint32_t now) {
  float dt = (float)(now - _lastAnim) / 1000.0f;
  if (dt < 0) dt = 0;
  if (dt > 0.12f) dt = 0.12f;
  _lastAnim = now;
  float k = 1.0f - expf(-10.0f * dt);   // 平滑过渡系数

  for (uint8_t i = 0; i < 2; i++) {
    _cur.x[i] += (_tgt.x[i] - _cur.x[i]) * k;
    _cur.y[i] += (_tgt.y[i] - _cur.y[i]) * k;
    _cur.w[i] += (_tgt.w[i] - _cur.w[i]) * k;
    _cur.h[i] += (_tgt.h[i] - _cur.h[i]) * k;
    _cur.r[i] += (_tgt.r[i] - _cur.r[i]) * k;
    _cur.smile[i] += (_tgt.smile[i] - _cur.smile[i]) * k;
  }
  _cur.gazeX += (_tgt.gazeX - _cur.gazeX) * k;
  _cur.gazeY += (_tgt.gazeY - _cur.gazeY) * k;
  _cur.glow += (_tgt.glow - _cur.glow) * k;
  _cur.cr += (_tgt.cr - _cur.cr) * k;
  _cur.cg += (_tgt.cg - _cur.cg) * k;
  _cur.cb += (_tgt.cb - _cur.cb) * k;
  _cur.mouthX += (_tgt.mouthX - _cur.mouthX) * k;
  _cur.mouthY += (_tgt.mouthY - _cur.mouthY) * k;
  _cur.mouthW += (_tgt.mouthW - _cur.mouthW) * k;
  _cur.mouthOpen += (_tgt.mouthOpen - _cur.mouthOpen) * k;
  _cur.mouthCurve += (_tgt.mouthCurve - _cur.mouthCurve) * k;

  // 每个表情的动态偏移
  float offX = 0.0f, offY = 0.0f, hScale = 1.0f;
  switch (e) {
    case FaceEmotion::HAPPY:
      offY = 2.0f * sinf((float)now / 260.0f);
      break;
    case FaceEmotion::EXCITED:
      offY = 4.0f * sinf((float)now / 170.0f);
      break;
    case FaceEmotion::LAUGH:
      offX = 2.0f * sinf((float)now / 90.0f);
      offY = 2.0f * sinf((float)now / 140.0f);
      break;
    case FaceEmotion::ANGRY:
      offX = 1.2f * sinf((float)now / 60.0f);
      break;
    case FaceEmotion::SLEEPY:
      hScale = 1.0f + 0.12f * sinf((float)now / 900.0f);
      break;
    case FaceEmotion::SURPRISE: {
      uint32_t d = now - _switchAt;
      if (d < 220) hScale = 1.0f + 0.12f * (1.0f - (float)d / 220.0f);
      break;
    }
    default:
      break;
  }

  // 与蜘蛛动作同相位, 让表情跟着身体一起动
  const float TAU = 6.2831853f;
  switch (_lastMode) {
    case SpiderMode::SWAY:
      offX += 9.0f * sinf(TAU * _gaitPhase);
      offY += 1.5f * sinf(2.0f * TAU * _gaitPhase);
      break;
    case SpiderMode::WIGGLE:
      offX += 5.0f * sinf(TAU * _gaitPhase);
      break;
    case SpiderMode::DANCE:
      offX += 4.0f * sinf(2.0f * TAU * _gaitPhase);
      offY += 3.0f * sinf(4.0f * TAU * _gaitPhase);
      break;
    case SpiderMode::WALK:
    case SpiderMode::BACK:
      offY += 1.5f * sinf(4.0f * TAU * _gaitPhase);
      break;
    case SpiderMode::GREET:
      offX += 2.5f * sinf(6.0f * TAU * _gaitPhase);
      break;
    case SpiderMode::STRETCH:
      offY += 2.0f * sinf(TAU * _gaitPhase);
      break;
    case SpiderMode::TURN_LEFT:
      offX += -5.0f;
      break;
    case SpiderMode::TURN_RIGHT:
      offX += 5.0f;
      break;
    default:
      break;
  }

  if (_idle) {
    offX += 3.0f * sinf((float)now / 1900.0f);
    offY += 2.0f * sinf((float)now / 2600.0f);
  }
  if (now - _switchAt < 140) {
    offX += ((now / 35) % 2) ? 2.0f : -2.0f;   // 切换瞬间轻微抖动
  }

  _spr.fillSprite(C_BG);
  drawEye(0, now, offX, offY, hScale);
  drawEye(1, now, offX, offY, hScale);
  drawMouth(e, now);
  drawOverlay(e, now);
}

void Face::drawEye(uint8_t i, uint32_t now, float offX, float offY, float hScale) {
  (void)now;
  float glow = constrain(_cur.glow, 0.25f, 1.25f);
  uint16_t eyeC = rgb565f(_cur.cr * glow, _cur.cg * glow, _cur.cb * glow);
  uint16_t fillC = mix565(C_BG, eyeC, 0.14f);
  uint16_t scanC = mix565(C_BG, eyeC, 0.45f);

  float w = _cur.w[i];
  float h = _cur.h[i] * hScale;
  float sm = _cur.smile[i];
  float amt = fabsf(sm);

  int cx = (int)(_cur.x[i] + _cur.gazeX + offX);
  int cy = (int)(_cur.y[i] + _cur.gazeY + offY);

  // 方眼(可被眨眼/笑眼压缩)
  if (amt < 0.92f) {
    float visH = h * (1.0f - _blink * 0.92f) * (1.0f - amt);
    if (visH < 4.0f) visH = 4.0f;
    int hh = (int)visH;
    int ww = (int)w;
    int rad = (int)fminf(_cur.r[i], visH * 0.5f);
    int x0 = cx - ww / 2;
    int y0 = cy - hh / 2;

    _spr.fillRoundRect(x0, y0, ww, hh, rad, fillC);
    _spr.drawRoundRect(x0, y0, ww, hh, rad, eyeC);

    if (hh > 10 && ww > 16) {
      _spr.drawFastHLine(x0 + ww / 4, cy, ww / 2, scanC);
      _spr.fillCircle(x0 + (int)(ww * 0.30f), y0 + (int)(hh * 0.28f), 2,
                      mix565(eyeC, C_WHITE, 0.6f));
    }
  }

  // 弯眼(笑/哭)
  if (amt > 0.05f) {
    int halfW = (int)(w * 0.5f);
    int depth = (int)(sm * h * 0.50f);
    int thick = (int)(5.0f + 5.0f * amt);
    int baseY = cy + (sm > 0 ? (int)(h * 0.10f) : (int)(-h * 0.10f));
    const int n = 20;
    for (int s = 0; s <= n; s++) {
      float t = -1.0f + 2.0f * (float)s / n;
      int px = cx + (int)(t * halfW);
      int py = baseY - (int)((1.0f - t * t) * depth);
      _spr.fillCircle(px, py, thick / 2, eyeC);
    }
  }
}

void Face::drawMouth(FaceEmotion e, uint32_t now) {
  float glow = constrain(_cur.glow, 0.25f, 1.25f) * 0.9f;
  uint16_t mc = rgb565f(_cur.cr * glow, _cur.cg * glow, _cur.cb * glow);
  uint16_t fillC = mix565(C_BG, mc, 0.22f);

  int cx = (int)_cur.mouthX;
  int cy = (int)_cur.mouthY;
  int w = (int)_cur.mouthW;
  float open = _cur.mouthOpen;
  float curve = _cur.mouthCurve;

  // 嘴巴随表情做小幅动画
  switch (e) {
    case FaceEmotion::LAUGH:
      open = 0.55f + 0.45f * fabsf(sinf((float)now / 110.0f));
      break;
    case FaceEmotion::CRY:
      curve = -1.0f + 0.18f * sinf((float)now / 120.0f);
      open = 0.3f + 0.1f * sinf((float)now / 140.0f);
      break;
    case FaceEmotion::SLEEPY:
      open = 0.22f + 0.12f * sinf((float)now / 900.0f);
      break;
    case FaceEmotion::EXCITED:
      open += 0.12f * sinf((float)now / 170.0f);
      break;
    case FaceEmotion::SURPRISE: {
      uint32_t d = now - _switchAt;
      if (d < 220) open += 0.25f * (1.0f - (float)d / 220.0f);
      break;
    }
    default:
      break;
  }
  open = constrain(open, 0.0f, 1.0f);

  if (open < 0.18f) {
    // 线状嘴: 按 curve 上翘或下垂
    const int n = 16;
    for (int i = 0; i <= n; i++) {
      float t = -1.0f + 2.0f * (float)i / n;
      int x = cx + (int)(t * w * 0.5f);
      int y = cy - (int)(curve * (1.0f - t * t) * 9.0f);
      _spr.fillCircle(x, y, 2, mc);
    }
  } else {
    int rx = w / 2;
    int ry = (int)(4.0f + 14.0f * open);
    int y = cy + (int)(curve * 2.0f);
    fillEllipseS(_spr, cx, y, rx + 1, ry + 1, mc);
    fillEllipseS(_spr, cx, y, rx, ry, fillC);
    if (open > 0.45f) {
      // 张嘴时给一条小舌头/亮边, 让嘴巴更有表情
      fillEllipseS(_spr, cx, y + ry / 3, rx / 2, ry / 3, mix565(fillC, mc, 0.55f));
    }
  }
}

void Face::drawOverlay(FaceEmotion e, uint32_t now) {
  switch (e) {
    case FaceEmotion::CURIOUS: {
      float a = 0.55f + 0.45f * sinf((float)now / 420.0f);
      uint16_t qc = mix565(C_BG, C_CYAN, a);
      _spr.drawWideLine(183, 47, 191, 42, 2, qc);
      _spr.drawWideLine(191, 42, 199, 47, 2, qc);
      _spr.drawWideLine(199, 47, 199, 57, 2, qc);
      _spr.drawWideLine(199, 57, 192, 63, 2, qc);
      _spr.fillCircle(192, 72, 2, qc);
      break;
    }
    case FaceEmotion::SLEEPY: {
      for (int k = 0; k < 2; k++) {
        float t = fmodf((float)now / 1400.0f + (float)k * 0.5f, 1.0f);
        int x = 176 + k * 9;
        int y = 72 - (int)(t * 42.0f);
        uint16_t zc = mix565(C_BG, C_CYAN, 0.65f * (1.0f - t));
        _spr.drawWideLine(x, y, x + 10, y, 2, zc);
        _spr.drawWideLine(x + 10, y, x, y + 12, 2, zc);
        _spr.drawWideLine(x, y + 12, x + 10, y + 12, 2, zc);
      }
      break;
    }
    case FaceEmotion::CRY: {
      for (int k = 0; k < 2; k++) {
        int t = (int)((now / 60 + (uint32_t)k * 20) % 46);
        int x = (k == 0) ? 60 : 180;
        int y = 112 + t;
        float a = 1.0f - (float)t / 46.0f;
        _spr.fillRoundRect(x - 2, y, 4, 9, 2, mix565(C_BG, C_BLUE, a));
      }
      break;
    }
    case FaceEmotion::SHY: {
      uint16_t bc = mix565(C_BG, C_PINK, 0.55f);
      _spr.fillRoundRect(52, 138, 32, 6, 3, bc);
      _spr.fillRoundRect(156, 138, 32, 6, 3, bc);
      break;
    }
    case FaceEmotion::EXCITED: {
      const int px[4] = {46, 194, 46, 194};
      const int py[4] = {50, 50, 190, 190};
      for (int k = 0; k < 4; k++) {
        float a = 0.3f + 0.5f * fabsf(sinf((float)now / 260.0f + (float)k));
        uint16_t sc = mix565(C_BG, C_CYAN, a);
        _spr.drawWideLine(px[k] - 5, py[k], px[k] + 5, py[k], 2, sc);
        _spr.drawWideLine(px[k], py[k] - 5, px[k], py[k] + 5, 2, sc);
      }
      break;
    }
    case FaceEmotion::CUTE: {
      uint16_t hc = mix565(C_BG, C_PINK, 0.85f);
      int r1 = 7 + (int)(2.0f * sinf((float)now / 300.0f));
      int r2 = 7 + (int)(2.0f * sinf((float)now / 300.0f + 3.1f));
      drawHeart(_spr, 48, 58, r1, hc);
      drawHeart(_spr, 192, 58, r2, hc);
      break;
    }
    case FaceEmotion::FOCUS: {
      int sy = 24 + (int)((now / 9) % 192);
      uint16_t lc = mix565(C_BG, C_CYAN, 0.32f);
      _spr.drawFastHLine(28, sy, 184, lc);
      _spr.drawFastVLine(28, sy - 5, 10, lc);
      _spr.drawFastVLine(211, sy - 5, 10, lc);
      break;
    }
    case FaceEmotion::SURPRISE: {
      uint32_t d = now - _switchAt;
      if (d < 220) {
        float a = 1.0f - (float)d / 220.0f;
        uint16_t fc = mix565(C_BG, C_WHITE, a * 0.8f);
        _spr.drawWideLine(34, 34, 46, 46, 2, fc);
        _spr.drawWideLine(206, 34, 194, 46, 2, fc);
        _spr.drawWideLine(34, 206, 46, 194, 2, fc);
        _spr.drawWideLine(206, 206, 194, 194, 2, fc);
      }
      break;
    }
    case FaceEmotion::ANGRY: {
      uint16_t bc = mix565(C_BG, C_RED, 0.85f);
      _spr.drawWideLine(51, 64, 99, 74, 3, bc);
      _spr.drawWideLine(189, 64, 141, 74, 3, bc);
      break;
    }
    default:
      break;
  }
}
