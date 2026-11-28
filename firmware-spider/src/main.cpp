#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_system.h>
#include <string.h>
#include <stdlib.h>

#include "config.h"
#include "servo_bus.h"
#include "gait.h"
#include "face.h"
#include "cam.h"
#include "web_ui.h"

ServoBus bus;
Gait gait;
Face face;
WebServer server(80);
Preferences prefs;

// 结构变更后改 magic, 旧 Flash 数据自动失效
static const uint32_t SETTINGS_MAGIC = 0x53504948;  // 'SPIH' 坐姿/站姿基准更新

struct Settings {
  uint32_t magic;
  float hip[4];
  float knee[4];
  float trim[SERVO_COUNT];
  uint8_t invert[SERVO_COUNT];
  int8_t hipDir[4];
  int8_t liftDir[4];
  int8_t dirSign;
  uint8_t trot;
  float step;
  float lift;
  float sit;
  uint16_t period;
};

static Settings g_set;

static const uint8_t LEG_HIP_CH[4] = {CH_FL_HIP, CH_FR_HIP, CH_RL_HIP, CH_RR_HIP};
static const uint8_t LEG_KNEE_CH[4] = {CH_FL_KNEE, CH_FR_KNEE, CH_RL_KNEE, CH_RR_KNEE};

// ===================== 参数存取 =====================
static void fillDefaults(Settings& s) {
  memset(&s, 0, sizeof(s));
  s.magic = SETTINGS_MAGIC;
  for (uint8_t i = 0; i < 4; i++) {
    s.hip[i] = DEFAULT_STAND_HIP[i];
    s.knee[i] = DEFAULT_STAND_KNEE[i];
    s.hipDir[i] = DEFAULT_HIP_DIR[i];
    s.liftDir[i] = DEFAULT_LIFT_DIR[i];
  }
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    s.trim[i] = 0.0f;
    s.invert[i] = false;
  }
  s.dirSign = DEFAULT_DIR_SIGN;
  s.trot = 0;

  s.step = DEFAULT_STEP_DEG;
  s.lift = DEFAULT_LIFT_DEG;
  s.sit = DEFAULT_SIT_DEG;
  s.period = DEFAULT_PERIOD_MS;
}

static void applySettings(const Settings& s) {
  for (uint8_t i = 0; i < 4; i++) {
    gait.setHipCenter(i, s.hip[i]);
    gait.setKneeCenter(i, s.knee[i]);
    gait.setHipDir(i, s.hipDir[i]);
    gait.setLiftDir(i, s.liftDir[i]);
  }
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    bus.setTrim(i, s.trim[i]);
    bus.setInvert(i, s.invert[i] != 0);
  }
  gait.setDirSign(s.dirSign);
  gait.setTrot(s.trot != 0);
  gait.setStep(s.step);
  gait.setLift(s.lift);
  gait.setSitDelta(s.sit);
  gait.setPeriod(s.period);
}

static bool readSettings() {
  prefs.begin("spider", true);
  size_t n = prefs.getBytes("cfg", &g_set, sizeof(g_set));
  prefs.end();
  return (n == sizeof(g_set) && g_set.magic == SETTINGS_MAGIC);
}

static void saveSettings() {
  g_set.magic = SETTINGS_MAGIC;
  for (uint8_t i = 0; i < 4; i++) {
    g_set.hip[i] = gait.hipCenter(i);
    g_set.knee[i] = gait.kneeCenter(i);
    g_set.hipDir[i] = gait.hipDir(i);
    g_set.liftDir[i] = gait.liftDir(i);
  }
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    g_set.trim[i] = bus.trim(i);
    g_set.invert[i] = bus.invert(i) ? 1 : 0;
  }
  g_set.dirSign = gait.dirSign();
  g_set.trot = gait.trot() ? 1 : 0;
  g_set.step = gait.step();
  g_set.lift = gait.lift();
  g_set.sit = gait.sitDelta();
  g_set.period = gait.period();

  prefs.begin("spider", false);
  prefs.putBytes("cfg", &g_set, sizeof(g_set));
  prefs.end();
}

// ===================== 串口 =====================
static void printHelp() {
  Serial.println();
  Serial.println("===== 四足机器蜘蛛 命令 =====");
  Serial.println("s 站立        c 坐下        w 前进        b 后退");
  Serial.println("l 左转        r 右转        x 停止保持    d 单腿演示");
  Serial.println("1 打招呼      2 扭屁股      3 跳舞      4 左右扭身   5 伸懒腰");
  Serial.println("6 抬左前腿    7 抬右前腿    8 抬左后腿  9 抬右后腿   a 前趴   k 后趴");
  Serial.println("f <happy|wink|angry|cry|cute|relax|focus|laugh|curious|excited|surprise|sleepy|shy>  表情测试 5 秒");
  Serial.println("t <通道0-7> <角度>        直接测试单个舵机");
  Serial.println("e <腿1-4> <h|k> <角度>    设置站立中心角");
  Serial.println("o <通道> <微调角度>       机械零位微调");
  Serial.println("v <通道> <0|1>            舵机方向取反");
  Serial.println("g crawl|trot              爬行步态 / 对角小跑");
  Serial.println("m <腿1-4> <h|l> <1|-1>    髋摆动/抬腿的方向");
  Serial.println("p <step|lift|sit|period|dir> <值>");
  Serial.println("j 打印状态    i 扫描I2C    save 保存    reset 恢复默认");
  Serial.println("视频流: http://<设备IP>:81/stream   单帧: /capture");
}

static void printState() {
  Serial.printf("步态:%s  方向:%d  模式:%s\n", gait.trot() ? "对角小跑" : "爬行",
                gait.dirSign(), gait.modeName());
  Serial.printf("步幅:%.1f  抬腿:%.1f  周期:%ums  坐下:%.1f\n",
                gait.step(), gait.lift(), (unsigned)gait.period(), gait.sitDelta());
  Serial.println("腿  髋中心/当前      膝中心/当前");
  for (uint8_t i = 0; i < 4; i++) {
    Serial.printf("%u   %5.1f / %5.1f    %5.1f / %5.1f\n", i + 1,
                  gait.hipCenter(i), bus.current(LEG_HIP_CH[i]),
                  gait.kneeCenter(i), bus.current(LEG_KNEE_CH[i]));
  }
  Serial.println("通道微调/取反:");
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    Serial.printf("  CH%d trim=%.1f inv=%d\n", i, bus.trim(i), bus.invert(i) ? 1 : 0);
  }
}

static void scanI2C() {
  Serial.println("扫描 I2C 总线...");
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  发现设备 0x%02X\n", a);
      found++;
    }
  }
  if (found == 0) Serial.println("  未发现设备: 检查 SDA/SCL/3.3V/共地");
}

static void handleCommand(String cmd) {
  char buf[96];
  cmd.toCharArray(buf, sizeof(buf));
  char* t = strtok(buf, " \t");
  if (!t) return;
  String c(t);

  if (c == "h" || c == "?") { printHelp(); return; }
  if (c == "s") { gait.setMode(SpiderMode::STAND); Serial.println("-> 站立"); return; }
  if (c == "c") { gait.setMode(SpiderMode::SIT); Serial.println("-> 坐下"); return; }
  if (c == "w") { gait.setMode(SpiderMode::WALK); Serial.println("-> 前进"); return; }
  if (c == "b") { gait.setMode(SpiderMode::BACK); Serial.println("-> 后退"); return; }
  if (c == "l") { gait.setMode(SpiderMode::TURN_LEFT); Serial.println("-> 左转"); return; }
  if (c == "r") { gait.setMode(SpiderMode::TURN_RIGHT); Serial.println("-> 右转"); return; }
  if (c == "x") { gait.setMode(SpiderMode::HOLD); Serial.println("-> 停止(保持当前姿态)"); return; }
  if (c == "d") { gait.setMode(SpiderMode::DEMO); Serial.println("-> 单腿演示"); return; }
  if (c == "1") { gait.setMode(SpiderMode::GREET); Serial.println("-> 打招呼"); return; }
  if (c == "2") { gait.setMode(SpiderMode::WIGGLE); Serial.println("-> 扭屁股"); return; }
  if (c == "3") { gait.setMode(SpiderMode::DANCE); Serial.println("-> 跳舞"); return; }
  if (c == "4") { gait.setMode(SpiderMode::SWAY); Serial.println("-> 左右扭身"); return; }
  if (c == "5") { gait.setMode(SpiderMode::STRETCH); Serial.println("-> 伸懒腰"); return; }
  if (c == "6") { gait.setMode(SpiderMode::LIFT_FL); Serial.println("-> 抬左前腿"); return; }
  if (c == "7") { gait.setMode(SpiderMode::LIFT_FR); Serial.println("-> 抬右前腿"); return; }
  if (c == "8") { gait.setMode(SpiderMode::LIFT_RL); Serial.println("-> 抬左后腿"); return; }
  if (c == "9") { gait.setMode(SpiderMode::LIFT_RR); Serial.println("-> 抬右后腿"); return; }
  if (c == "a") { gait.setMode(SpiderMode::LEAN_FRONT); Serial.println("-> 前趴"); return; }
  if (c == "k") { gait.setMode(SpiderMode::LEAN_BACK); Serial.println("-> 后趴"); return; }

  if (c == "f") {
    char* a1 = strtok(NULL, " \t");
    if (!a1) { Serial.println("用法: f <happy|wink|angry|cry|cute|relax|focus|laugh|curious|excited|surprise|sleepy|shy>"); return; }
    int e = Face::emotionFromName(String(a1));
    if (e < 0) { Serial.println("未知表情"); return; }
    face.setOverride((FaceEmotion)e, millis(), 5000);
    Serial.printf("-> 表情 %s (5秒)\n", Face::emotionName((FaceEmotion)e));
    return;
  }

  if (c == "t") {
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println("用法: t <通道0-7> <角度>"); return; }
    int ch = atoi(a1);
    float a = atof(a2);
    if (ch < 0 || ch >= SERVO_COUNT) { Serial.println("通道超范围 (0-7)"); return; }
    gait.setMode(SpiderMode::HOLD);
    bus.setTarget((uint8_t)ch, a);
    Serial.printf("CH%d -> %.1f\n", ch, a);
    return;
  }

  if (c == "e") {
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    char* a3 = strtok(NULL, " \t");
    if (!a1 || !a2 || !a3) { Serial.println("用法: e <腿1-4> <h|k> <角度>"); return; }
    int leg = atoi(a1);
    char ax = a2[0];
    float ang = atof(a3);
    if (leg < 1 || leg > 4) { Serial.println("腿号 1-4"); return; }
    if (ax == 'h') gait.setHipCenter((uint8_t)(leg - 1), ang);
    else if (ax == 'k') gait.setKneeCenter((uint8_t)(leg - 1), ang);
    else { Serial.println("关节 h=髋 k=膝"); return; }
    printState();
    return;
  }

  if (c == "o") {
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println("用法: o <通道> <微调角度>"); return; }
    int ch = atoi(a1);
    if (ch < 0 || ch >= SERVO_COUNT) { Serial.println("通道超范围"); return; }
    bus.setTrim((uint8_t)ch, atof(a2));
    Serial.printf("CH%d trim=%.1f\n", ch, bus.trim((uint8_t)ch));
    return;
  }

  if (c == "v") {
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println("用法: v <通道> <0|1>"); return; }
    int ch = atoi(a1);
    if (ch < 0 || ch >= SERVO_COUNT) { Serial.println("通道超范围"); return; }
    bus.setInvert((uint8_t)ch, atoi(a2) != 0);
    Serial.printf("CH%d inv=%d\n", ch, bus.invert((uint8_t)ch) ? 1 : 0);
    return;
  }

  if (c == "p") {
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println("用法: p <step|lift|sit|period|dir> <值>"); return; }
    String k(a1);
    float v = atof(a2);
    if (k == "step") gait.setStep(v);
    else if (k == "lift") gait.setLift(v);
    else if (k == "sit") gait.setSitDelta(v);
    else if (k == "period") gait.setPeriod((int)v);
    else if (k == "dir") gait.setDirSign(v < 0 ? -1 : 1);
    else { Serial.println("未知参数"); return; }
    printState();
    return;
  }

  if (c == "g") {
    char* a1 = strtok(NULL, " \t");
    if (!a1) { Serial.println("用法: g <crawl|trot>"); return; }
    String k(a1);
    if (k == "crawl") gait.setTrot(false);
    else if (k == "trot") gait.setTrot(true);
    else { Serial.println("用法: g <crawl|trot>"); return; }
    Serial.printf("步态: %s\n", gait.trot() ? "对角小跑" : "爬行");
    return;
  }

  if (c == "m") {
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    char* a3 = strtok(NULL, " \t");
    if (!a1 || !a2 || !a3) { Serial.println("用法: m <腿1-4> <h|l> <1|-1>"); return; }
    int leg = atoi(a1);
    int d = atoi(a3) < 0 ? -1 : 1;
    if (leg < 1 || leg > 4) { Serial.println("腿号 1-4"); return; }
    if (a2[0] == 'h') gait.setHipDir((uint8_t)(leg - 1), d);
    else if (a2[0] == 'l') gait.setLiftDir((uint8_t)(leg - 1), d);
    else { Serial.println("h=髋 l=抬腿"); return; }
    Serial.printf("腿%d %s方向 -> %d\n", leg, a2[0] == 'h' ? "髋" : "抬腿", d);
    return;
  }

  if (c == "j") { printState(); return; }
  if (c == "i") { scanI2C(); return; }
  if (c == "save") {
    saveSettings();
    Serial.println("已保存到 Flash");
    return;
  }
  if (c == "reset") {
    prefs.begin("spider", false);
    prefs.clear();
    prefs.end();
    Serial.println("已恢复默认参数, 重启中...");
    delay(300);
    ESP.restart();
  }

  Serial.println("未知命令, 输入 h 查看帮助");
}

static void processSerial() {
  static String line;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line.length() > 0) {
        line.trim();
        if (line.length() > 0) handleCommand(line);
        line = "";
      }
    } else if (line.length() < 80) {
      line += ch;
    }
  }
}

// ===================== 网页接口 =====================
static void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handleStatus() {
  String j;
  j.reserve(600);
  j += "{\"modeKey\":\"";
  j += gait.modeKey();
  j += "\",\"mode\":\"";
  j += gait.modeName();
  j += "\",\"gait\":\"";
  j += gait.trot() ? "trot" : "crawl";
  j += "\",\"step\":";
  j += String(gait.step(), 1);
  j += ",\"lift\":";
  j += String(gait.lift(), 1);
  j += ",\"period\":";
  j += String((unsigned int)gait.period());
  j += ",\"angles\":[";
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (i) j += ",";
    j += String(bus.current(i), 1);
  }
  j += "],\"trims\":[";
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (i) j += ",";
    j += String(bus.trim(i), 1);
  }
  j += "],\"cam\":";
  j += Cam::ok() ? "1" : "0";
  j += "}";
  server.send(200, "application/json; charset=utf-8", j);
}

static void handleCmd() {
  String m = server.arg("m");
  SpiderMode md;
  if (m == "sit") md = SpiderMode::SIT;
  else if (m == "stand") md = SpiderMode::STAND;
  else if (m == "walk") md = SpiderMode::WALK;
  else if (m == "back") md = SpiderMode::BACK;
  else if (m == "left") md = SpiderMode::TURN_LEFT;
  else if (m == "right") md = SpiderMode::TURN_RIGHT;
  else if (m == "demo") md = SpiderMode::DEMO;
  else if (m == "greet") md = SpiderMode::GREET;
  else if (m == "wiggle") md = SpiderMode::WIGGLE;
  else if (m == "dance") md = SpiderMode::DANCE;
  else if (m == "sway") md = SpiderMode::SWAY;
  else if (m == "stretch") md = SpiderMode::STRETCH;
  else if (m == "lift_fl") md = SpiderMode::LIFT_FL;
  else if (m == "lift_fr") md = SpiderMode::LIFT_FR;
  else if (m == "lift_rl") md = SpiderMode::LIFT_RL;
  else if (m == "lift_rr") md = SpiderMode::LIFT_RR;
  else if (m == "lean_front") md = SpiderMode::LEAN_FRONT;
  else if (m == "lean_back") md = SpiderMode::LEAN_BACK;
  else if (m == "hold") md = SpiderMode::HOLD;
  else {
    server.send(400, "text/plain", "bad mode");
    return;
  }
  gait.setMode(md);
  server.send(200, "text/plain", "ok");
}

static void handleServo() {
  if (!server.hasArg("ch") || !server.hasArg("a")) {
    server.send(400, "text/plain", "need ch & a");
    return;
  }
  int ch = server.arg("ch").toInt();
  if (ch < 0 || ch >= SERVO_COUNT) {
    server.send(400, "text/plain", "bad ch");
    return;
  }
  gait.setMode(SpiderMode::HOLD);
  bus.setTarget((uint8_t)ch, server.arg("a").toFloat());
  server.send(200, "text/plain", "ok");
}

static void handleParam() {
  if (server.hasArg("step")) gait.setStep(server.arg("step").toFloat());
  if (server.hasArg("lift")) gait.setLift(server.arg("lift").toFloat());
  if (server.hasArg("period")) gait.setPeriod(server.arg("period").toInt());
  if (server.hasArg("sit")) gait.setSitDelta(server.arg("sit").toFloat());
  if (server.hasArg("gait")) gait.setTrot(server.arg("gait") == "trot");
  server.send(200, "text/plain", "ok");
}

static void handleTrim() {
  int ch = server.arg("ch").toInt();
  if (ch < 0 || ch >= SERVO_COUNT) {
    server.send(400, "text/plain", "bad ch");
    return;
  }
  if (server.hasArg("deg")) bus.setTrim((uint8_t)ch, server.arg("deg").toFloat());
  if (server.hasArg("inv")) bus.setInvert((uint8_t)ch, server.arg("inv").toInt() != 0);
  server.send(200, "text/plain", "ok");
}

static void handleSave() {
  saveSettings();
  server.send(200, "text/plain; charset=utf-8", "saved");
}

static void handleFace() {
  String e = server.arg("e");
  int v = Face::emotionFromName(e);
  if (v < 0) {
    server.send(400, "text/plain", "bad emotion");
    return;
  }
  uint16_t hold = server.hasArg("ms") ? (uint16_t)server.arg("ms").toInt() : 5000;
  face.setOverride((FaceEmotion)v, millis(), hold);
  server.send(200, "text/plain", "ok");
}

static void handleCapture() {
  camera_fb_t* fb = Cam::grab();
  if (!fb) {
    server.send(503, "text/plain", "camera busy");
    return;
  }
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);
  Cam::release(fb);
}

static void handleCam() {
  String t = server.arg("toggle");
  if (t == "hm") Cam::toggleMirror(true);
  else if (t == "vm") Cam::toggleMirror(false);
  sensor_t* s = Cam::sensor();
  if (!s) {
    server.send(503, "text/plain", "no camera");
    return;
  }
  String j = "{\"hm\":";
  j += s->status.hmirror;
  j += ",\"vm\":";
  j += s->status.vflip;
  j += "}";
  server.send(200, "application/json", j);
}

// ===================== WiFi =====================
static void setupWiFi() {
  bool useSta = strlen(WIFI_SSID) > 0;

  WiFi.mode(useSta ? WIFI_AP_STA : WIFI_AP);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // 降低发射电流峰值
  WiFi.setSleep(false);                 // 视频流需要低延迟
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[WiFi] 热点 %s / 密码 %s -> http://%s\n", AP_SSID, AP_PASS,
                WiFi.softAPIP().toString().c_str());

  if (!useSta) return;

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] 连接 %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] 已连接, 电脑访问 http://%s  (视频流 http://%s:81/stream)\n",
                  WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[WiFi] STA 连接失败, 仅保留热点模式");
  }
}

// ===================== 主流程 =====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n\n=== 四足机器蜘蛛 启动 ===");
  esp_reset_reason_t rr = esp_reset_reason();
  Serial.printf("[启动] 复位原因=%d%s\n", (int)rr,
                rr == ESP_RST_BROWNOUT ? "  <-- 欠压复位, 供电不足!" : "");

  if (!bus.begin()) {
    Serial.println("[错误] 未找到 PCA9685(0x40)");
    Serial.println("       检查: SDA=GPIO21 SCL=GPIO47 3.3V 共地 (串口输入 i 可扫描)");
  } else {
    Serial.println("[OK] PCA9685 就绪, PWM 50Hz");
  }

  gait.begin(&bus);

  if (!face.begin()) {
    Serial.println("[警告] ST7789 屏初始化失败, 检查 VCC=3V3 SCL=39 SDA=40 RES=2 DC=42 CS=41");
  } else {
    Serial.println("[OK] ST7789 表情屏就绪");
  }

  if (!Cam::begin()) {
    Serial.printf("[警告] 摄像头不可用: %s\n", Cam::lastError());
  }

  if (readSettings()) {
    applySettings(g_set);
    Serial.println("[OK] 已载入 Flash 中的参数");
  } else {
    fillDefaults(g_set);
    applySettings(g_set);
    saveSettings();
    Serial.println("[信息] 使用默认参数并已写入 Flash");
  }

  gait.setMode(SpiderMode::STAND);

  // 计算站立目标后逐路使能, 避免 8 个舵机上电瞬间同时启动
  gait.update(millis());
  bus.snapToTargets(60);

  setupWiFi();
  Cam::startStream();

  server.on("/", handleRoot);
  server.on("/api/status", handleStatus);
  server.on("/api/cmd", handleCmd);
  server.on("/api/servo", handleServo);
  server.on("/api/param", handleParam);
  server.on("/api/trim", handleTrim);
  server.on("/api/save", handleSave);
  server.on("/api/face", handleFace);
  server.on("/api/cam", handleCam);
  server.on("/capture", handleCapture);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();

  printHelp();
}

void loop() {
  server.handleClient();
  processSerial();
  gait.update(millis());
  bus.update(millis());
  face.update(millis(), gait.mode(), gait.phase());
  delay(2);
}
