#include "gait.h"
#include <math.h>

// 腿顺序: 0=左前 1=右前 2=左后 3=右后
static const uint8_t LEG_CH[4][2] = {
  {CH_FL_HIP, CH_FL_KNEE},
  {CH_FR_HIP, CH_FR_KNEE},
  {CH_RL_HIP, CH_RL_KNEE},
  {CH_RR_HIP, CH_RR_KNEE},
};

// 爬行步态: 每腿摆动相占 25%, 抬腿顺序 左后->左前->右后->右前
// 任一时刻只有一条腿离地, 其余三条支撑
static const float CRAWL_OFFSET[4] = {0.25f, 0.75f, 0.0f, 0.5f};

// 对角小跑: 对角腿同相, 各占 50%
static const float TROT_OFFSET[4] = {0.0f, 0.5f, 0.5f, 0.0f};

static const float LEG_SIDE[4] = {1.0f, -1.0f, 1.0f, -1.0f};  // 左 +1, 右 -1

void Gait::begin(ServoBus* bus) {
  _bus = bus;
  _lastMs = 0;
  _phase = 0.0f;
}

void Gait::setMode(SpiderMode m) {
  _mode = m;  // 保留相位, 切换时由角速度限制平滑过渡
}

const char* Gait::modeName() const {
  switch (_mode) {
    case SpiderMode::SIT: return "坐下";
    case SpiderMode::STAND: return "站立";
    case SpiderMode::WALK: return "前进";
    case SpiderMode::BACK: return "后退";
    case SpiderMode::TURN_LEFT: return "左转";
    case SpiderMode::TURN_RIGHT: return "右转";
    case SpiderMode::DEMO: return "单腿演示";
    case SpiderMode::GREET: return "打招呼";
    case SpiderMode::WIGGLE: return "扭屁股";
    case SpiderMode::DANCE: return "跳舞";
    case SpiderMode::HOLD: return "保持";
    case SpiderMode::SWAY: return "左右扭身";
    case SpiderMode::STRETCH: return "伸懒腰";
    case SpiderMode::LIFT_FL: return "抬左前腿";
    case SpiderMode::LIFT_FR: return "抬右前腿";
    case SpiderMode::LIFT_RL: return "抬左后腿";
    case SpiderMode::LIFT_RR: return "抬右后腿";
    case SpiderMode::LEAN_FRONT: return "前趴";
    case SpiderMode::LEAN_BACK: return "后趴";
  }
  return "保持";
}

const char* Gait::modeKey() const {
  switch (_mode) {
    case SpiderMode::SIT: return "sit";
    case SpiderMode::STAND: return "stand";
    case SpiderMode::WALK: return "walk";
    case SpiderMode::BACK: return "back";
    case SpiderMode::TURN_LEFT: return "left";
    case SpiderMode::TURN_RIGHT: return "right";
    case SpiderMode::DEMO: return "demo";
    case SpiderMode::GREET: return "greet";
    case SpiderMode::WIGGLE: return "wiggle";
    case SpiderMode::DANCE: return "dance";
    case SpiderMode::HOLD: return "hold";
    case SpiderMode::SWAY: return "sway";
    case SpiderMode::STRETCH: return "stretch";
    case SpiderMode::LIFT_FL: return "lift_fl";
    case SpiderMode::LIFT_FR: return "lift_fr";
    case SpiderMode::LIFT_RL: return "lift_rl";
    case SpiderMode::LIFT_RR: return "lift_rr";
    case SpiderMode::LEAN_FRONT: return "lean_front";
    case SpiderMode::LEAN_BACK: return "lean_back";
  }
  return "hold";
}

void Gait::update(uint32_t nowMs) {
  if (!_bus) return;

  float dt = 0.0f;
  if (_lastMs != 0) dt = (nowMs - _lastMs) / 1000.0f;
  _lastMs = nowMs;
  dt = constrain(dt, 0.0f, 0.1f);

  // 保持模式不覆盖目标角, 便于手动调舵机
  if (_mode == SpiderMode::HOLD) return;

  float hip[4], knee[4];
  for (uint8_t i = 0; i < 4; i++) {
    hip[i] = _hip[i];
    knee[i] = _knee[i];
  }

  if (_mode == SpiderMode::STAND) {
    applyPose(hip, knee);
    return;
  }

  // 单腿抬起: 只有指定腿抬膝, 其余三条腿保持站立中心角
  if (_mode >= SpiderMode::LIFT_FL && _mode <= SpiderMode::LIFT_RR) {
    uint8_t idx = (uint8_t)_mode - (uint8_t)SpiderMode::LIFT_FL;
    knee[idx] = _knee[idx] + _liftDir[idx] * _lift * 1.5f;
    applyPose(hip, knee);
    return;
  }

  // 前趴: 前两腿坐姿, 后两腿站姿; 后趴相反
  if (_mode == SpiderMode::LEAN_FRONT || _mode == SpiderMode::LEAN_BACK) {
    uint8_t from = (_mode == SpiderMode::LEAN_FRONT) ? 0 : 2;
    for (uint8_t i = from; i < (uint8_t)(from + 2); i++) {
      knee[i] = _knee[i] + _liftDir[i] * _sit;
    }
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::SIT) {
    // 膝关节朝"折叠"方向收起, 身体下沉
    for (uint8_t i = 0; i < 4; i++) knee[i] = _knee[i] + _liftDir[i] * _sit;
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::DEMO) {
    // 左前腿: 抬起 -> 前摆 -> 落下 -> 后摆(支撑)
    _phase += dt / 2.0f;   // 2 秒一个循环
    _phase -= floorf(_phase);
    float u = (_phase < 0.5f) ? (_phase / 0.5f) : ((_phase - 0.5f) / 0.5f);
    float e = u * u * (3.0f - 2.0f * u);
    if (_phase < 0.5f) {
      // 摆动相: 后极限 -> 前极限, 中段抬到最高
      hip[0] = _hip[0] + _hipDir[0] * _step * (-1.0f + 2.0f * e);
      knee[0] = _knee[0] + _liftDir[0] * _lift * sinf(PI * u);
    } else {
      // 支撑相: 前极限 -> 后极限, 脚贴地
      hip[0] = _hip[0] + _hipDir[0] * _step * (1.0f - 2.0f * e);
    }
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::GREET) {
    // 打招呼: 左前腿抬起, 髋关节左右挥动 3 次后放下
    _phase += dt / 3.0f;
    _phase -= floorf(_phase);
    float up = 0.0f;
    if (_phase < 0.15f) up = _phase / 0.15f;
    else if (_phase < 0.72f) up = 1.0f;
    else if (_phase < 0.85f) up = 1.0f - (_phase - 0.72f) / 0.13f;
    float wave = sinf(2.0f * PI * 6.0f * _phase);
    knee[0] = _knee[0] + _liftDir[0] * _lift * 2.6f * up;
    hip[0] = _hip[0] + _hipDir[0] * _step * 0.9f * up * wave;
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::WIGGLE) {
    // 扭屁股: 两条后腿交替抬起前后摆, 前腿轻微反向
    _phase += dt / 2.5f;
    _phase -= floorf(_phase);
    float s = sinf(2.0f * PI * _phase);
    hip[2] = _hip[2] + _hipDir[2] * _step * 0.9f * s;
    hip[3] = _hip[3] - _hipDir[3] * _step * 0.9f * s;
    knee[2] = _knee[2] + _liftDir[2] * _lift * 0.7f * fmaxf(0.0f, s);
    knee[3] = _knee[3] + _liftDir[3] * _lift * 0.7f * fmaxf(0.0f, -s);
    hip[0] = _hip[0] - _hipDir[0] * _step * 0.2f * s;
    hip[1] = _hip[1] + _hipDir[1] * _step * 0.2f * s;
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::DANCE) {
    // 跳舞: 4 拍, 对角腿交替抬起, 髋部左右摆, 支撑腿随拍起伏
    _phase += dt / 1.0f;   // 4 拍约 4 秒
    _phase -= floorf(_phase);
    float bp = _phase * 4.0f;
    uint8_t beat = (uint8_t)bp;
    float u = bp - (float)beat;
    bool pairA = (beat % 2 == 0);           // A: 左前+右后
    float up = sinf(PI * u);
    float sway = sinf(2.0f * PI * _phase * 2.0f);
    for (uint8_t i = 0; i < 4; i++) {
      bool lifted = pairA ? (i == 0 || i == 3) : (i == 1 || i == 2);
      if (lifted) {
        knee[i] = _knee[i] + _liftDir[i] * _lift * up;
        hip[i] = _hip[i] + _hipDir[i] * _step * 0.8f * sway;
      } else {
        knee[i] = _knee[i] + _liftDir[i] * 4.0f * up;   // 机身随拍下沉
      }
    }
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::SWAY) {
    // 左右扭身: 左/右两侧交替反向扫腿, 身体绕竖直轴左右摇摆,
    // 同时对角腿轻微抬落, 模拟小狗扭动身体的姿态
    _phase += dt / 2.2f;
    _phase -= floorf(_phase);
    float s = sinf(2.0f * PI * _phase);
    for (uint8_t i = 0; i < 4; i++) {
      float side = (i == 0 || i == 2) ? 1.0f : -1.0f;   // 左侧 +1, 右侧 -1
      hip[i] = _hip[i] + _hipDir[i] * _step * 0.9f * s * side;
    }
    float pos = fmaxf(0.0f, s);
    float neg = fmaxf(0.0f, -s);
    knee[0] = _knee[0] + _liftDir[0] * _lift * 0.28f * pos;
    knee[3] = _knee[3] + _liftDir[3] * _lift * 0.28f * pos;
    knee[1] = _knee[1] + _liftDir[1] * _lift * 0.28f * neg;
    knee[2] = _knee[2] + _liftDir[2] * _lift * 0.28f * neg;
    applyPose(hip, knee);
    return;
  }

  if (_mode == SpiderMode::STRETCH) {
    // 伸懒腰(猫): 前腿前伸、膝伸直使前身下沉, 后膝折叠把后半身抬起,
    // 保持时带极轻微抖动, 然后缓慢回位
    _phase += dt / 3.6f;
    _phase -= floorf(_phase);
    float k;
    if (_phase < 0.35f) {
      float u = _phase / 0.35f;
      k = u * u * (3.0f - 2.0f * u);
    } else if (_phase < 0.75f) {
      k = 1.0f;
    } else {
      float u = (_phase - 0.75f) / 0.25f;
      k = 1.0f - u * u * (3.0f - 2.0f * u);
    }
    float tremble = 1.0f + 0.03f * sinf((float)nowMs / 90.0f) * k;
    for (uint8_t i = 0; i < 4; i++) {
      if (i < 2) {
        // 前腿: 向前伸, 膝向"伸直"方向展开(与抬腿方向相反)
        hip[i] = _hip[i] + _hipDir[i] * _step * 1.1f * k;
        knee[i] = _knee[i] - _liftDir[i] * _lift * 0.8f * k * tremble;
      } else {
        // 后腿: 略后撤, 膝关节折叠抬起后半身
        hip[i] = _hip[i] - _hipDir[i] * _step * 0.5f * k;
        knee[i] = _knee[i] + _liftDir[i] * _lift * 1.0f * k * tremble;
      }
    }
    applyPose(hip, knee);
    return;
  }

  // ===== 行走: WALK / BACK / TURN_LEFT / TURN_RIGHT =====
  _phase += dt * 1000.0f / (float)_period;
  _phase -= floorf(_phase);

  const float* offset = _trot ? TROT_OFFSET : CRAWL_OFFSET;
  float ratio = _trot ? 0.5f : 0.25f;
  bool turning = (_mode == SpiderMode::TURN_LEFT || _mode == SpiderMode::TURN_RIGHT);

  for (uint8_t i = 0; i < 4; i++) {
    float local = _phase - offset[i];
    local -= floorf(local);  // 归一化到 [0,1)

    float f;        // 逻辑前后位移: +1=脚在身体前方
    float lift = 0.0f;

    if (local < ratio) {
      // 摆动相: 脚离地, 从后往前摆
      float u = local / ratio;
      float e = u * u * (3.0f - 2.0f * u);  // 平滑加减速
      f = -1.0f + 2.0f * e;
      lift = sinf(PI * u);                  // 中段抬到最高
    } else {
      // 支撑相: 脚踩地, 缓慢向后推, 推动身体前进
      float u = (local - ratio) / (1.0f - ratio);
      f = 1.0f - 2.0f * u;
    }

    if (turning) {
      // 原地转: 左右两侧支撑相反向扫动产生偏航, 而不是固定摆角
      f *= (_mode == SpiderMode::TURN_LEFT) ? -LEG_SIDE[i] : LEG_SIDE[i];
    } else {
      f *= _dirSign * (_mode == SpiderMode::BACK ? -1.0f : 1.0f);
    }

    hip[i] = _hip[i] + _hipDir[i] * f * _step;
    knee[i] = _knee[i] + _liftDir[i] * _lift * lift;
  }

  applyPose(hip, knee);
}

void Gait::applyPose(const float hip[4], const float knee[4]) {
  for (uint8_t i = 0; i < 4; i++) {
    _bus->setTarget(LEG_CH[i][0], hip[i]);
    _bus->setTarget(LEG_CH[i][1], knee[i]);
  }
}
