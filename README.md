# AI 控制四足机器蜘蛛 · Daniel

一个"能走、能看、能听、有表情"的四足机器人小项目。由两块 ESP32-S3 组成：

- **蜘蛛板（身体）**：8 个舵机 + 摄像头 + 1.54 寸圆屏，负责走路、做动作、显示表情、出视频流。
- **语音板（嘴巴和耳朵）**：麦克风 + 喇叭，接小智（xiaozhi-esp32）语音助手，听到人话后通过 WiFi 发 HTTP 指令去控制蜘蛛。

整个系统可以这样理解：

```
  你说话
    │
    ▼
┌──────────────┐   ① 语音识别 + 大模型(云端)   ┌─────────────┐
│  语音板       │ ───────────────────────────► │  小智服务器  │
│  ESP32-S3     │ ◄─────────────────────────── │  (云端)      │
│  INMP441麦    │        ② 返回要执行的指令      └─────────────┘
│  MAX98357A喇叭│
└──────┬───────┘
       │ ③ 通过 WiFi 发 HTTP 请求(局域网内)
       │    GET http://<蜘蛛IP>/api/cmd?m=walk
       ▼
┌──────────────┐
│  蜘蛛板       │ ④ 算出每条腿的角度 → PCA9685 → 8 个舵机动
│  ESP32-S3-CAM │ ⑤ 同时刷新圆屏表情、推摄像头视频流
└──────────────┘
       │
       ▼
   手机/电脑浏览器打开 http://<蜘蛛IP>/ 就能看到控制台和实时画面
```

> 这份文档是给"编程小白 + 想从头看懂每一行代码"的人写的。专业词后面都会用大白话解释一遍。

---

## 目录

1. [硬件清单与接线](#1-硬件清单与接线)
2. [目录结构](#2-目录结构)
3. [编译与烧录](#3-编译与烧录)
4. [程序怎么读（逐文件讲解）](#4-程序怎么读逐文件讲解)
5. [通信协议：HTTP 接口](#5-通信协议http-接口)
6. [语音板：怎么接进小智](#6-语音板怎么接进小智)
7. [仿真：先在电脑里跑起来](#7-仿真先在电脑里跑起来)
8. [踩坑记录与排错](#8-踩坑记录与排错)
9. [学习路线（建议的阅读顺序）](#9-学习路线建议的阅读顺序)
10. [安全与密钥说明](#10-安全与密钥说明)
11. [参考与致谢](#11-参考与致谢)
12. [许可证](#12-许可证)

---

## 1. 硬件清单与接线

### 1.1 蜘蛛板

| 部件 | 型号 | 说明 |
| --- | --- | --- |
| 主控 | ESP32-S3-CAM（带 OV2640 摄像头） | 大脑，跑固件、连 WiFi、出视频 |
| 舵机驱动 | PCA9685 | 16 路 PWM 扩展板，通过 I2C 用 2 根线控制 16 个舵机 |
| 舵机 | MG90S × 8 | 四足 × 每腿 2 个关节（髋 + 膝） |
| 降压 | LM2596 可调 | 把电池电压降到 **5.1V** 给舵机供电 |
| 屏幕 | ST7789 1.54" 240×240 | 显示表情的"脸" |
| 电源 | 2 节 18650 串联（7.4V 左右） | 舵机瞬间电流大，一定要独立供电 |

**接线表（这是实测能跑通的接法）**

| ESP32-S3-CAM | 接到 |
| --- | --- |
| GPIO21 | PCA9685 SDA |
| GPIO47 | PCA9685 SCL |
| 3V3 | PCA9685 VCC |
| GND | PCA9685 GND、PCA9685 OE、LM2596 OUT−（共地！） |
| GPIO39 | ST7789 SCL（时钟） |
| GPIO40 | ST7789 SDA（数据） |
| GPIO41 | ST7789 CS |
| GPIO42 | ST7789 DC |
| GPIO2 | ST7789 RES |
| 3V3 | ST7789 VCC |

| PCA9685 | 接到 |
| --- | --- |
| V+ | LM2596 OUT+（5.1V） |
| GND | LM2596 OUT−、ESP32 GND |
| CH0~CH7 | 8 个舵机信号线（橙线） |

舵机线色：**棕 = GND，红 = 5V，橙 = 信号**。

通道分配（代码里 `config.h` 也是这么定义的）：

```
CH0 = 左前髋    CH1 = 左前膝
CH2 = 右前髋    CH3 = 右前膝
CH4 = 左后髋    CH5 = 左后膝
CH6 = 右后髋    CH7 = 右后膝
```

> **为什么要独立供电？**
> ESP32 自身只能提供几百毫安，8 个舵机同时启动的瞬间电流能达到 2A 以上。如果舵机也从 ESP32 取电，电压会被瞬间拉低，ESP32 直接重启（串口会打印"欠压复位 / brownout"）。所以舵机走 LM2596，并且一定要和 ESP32 **共地**（GND 连在一起），否则信号电平没有参考点，舵机会乱抖。

### 1.2 语音板

| 部件 | 型号 | 说明 |
| --- | --- | --- |
| 主控 | ESP32-S3（N16R8：16MB Flash / 8MB PSRAM） | 跑小智固件 |
| 麦克风 | INMP441（I2S 数字麦） | 收音 |
| 功放 | MAX98357A（I2S 功放） | 放音，接小喇叭 |
| 按键 | 板载 BOOT（GPIO0） | 单击开始/结束对话 |

| ESP32-S3 | INMP441 | MAX98357A |
| --- | --- | --- |
| GPIO4 | WS | — |
| GPIO5 | SCK | — |
| GPIO6 | SD | — |
| GPIO7 | — | DIN |
| GPIO15 | — | BCLK |
| GPIO16 | — | LRC |
| 3V3 | VDD | — |
| 5V | — | VIN |
| GND | GND、L/R（L/R 接 GND 表示左声道） | GND |

### 1.3 两块板怎么配合

语音板**不直接接线**到蜘蛛板，它们靠 WiFi 通信：

1. 两块板连同一个手机热点/路由器。
2. 蜘蛛启动后串口会打印自己的 IP，例如 `http://192.168.43.246`。
3. 语音板里存着这个地址（默认 `http://192.168.43.246`，见 `spider_controller.h`）。
4. 你对语音板说话 → 云端大模型决定调用 `self.spider.control` 工具 → 语音板发 `GET /api/cmd?m=walk` → 蜘蛛走起来。

> **IP 会变吗？** 会。热点重启后设备可能拿到不同 IP。改地址有两个办法：语音说"把蜘蛛地址设成 http://新的IP"（对应 MCP 工具 `self.spider.set_url`），或者重新编译语音固件改默认值。

---

## 2. 目录结构

```
ai-spider-daniel/
├── README.md                     ← 你正在看的这份文档
├── firmware-spider/              ← 蜘蛛主控固件（PlatformIO 工程）
│   ├── platformio.ini            ← 编译配置：板型、依赖库、屏幕引脚
│   └── src/
│       ├── config.h              ← 所有引脚、默认姿态、WiFi（密码留空！）
│       ├── pca9685.h / .cpp      ← PCA9685 芯片的最小驱动
│       ├── servo_bus.h / .cpp    ← 8 路舵机的"总线"：限速、微调、取反
│       ├── gait.h / .cpp         ← 【核心】步态生成：站立/走路/各种动作
│       ├── face.h / .cpp         ← 【核心】240×240 表情系统
│       ├── cam.h / .cpp          ← OV2640 摄像头 + MJPEG 视频流
│       ├── camera_pins.h         ← 摄像头引脚
│       ├── web_ui.h              ← 内嵌的网页控制台（一整段 HTML）
│       └── main.cpp              ← 程序入口：串口命令、HTTP 接口、启动流程
├── firmware-voice/               ← 语音板（小智 xiaozhi-esp32 的板级接入）
│   ├── boards/spider-voice/
│   │   ├── config.h              ← 音频引脚
│   │   ├── config.json           ← 板型声明
│   │   ├── spider_voice_board.cc ← 板子类：按键、主机名、音频
│   │   └── spider_controller.h   ← 【核心】4 个 MCP 工具，负责发 HTTP 给蜘蛛
│   └── upstream-changes.patch    ← 对 xiaozhi-esp32 官方代码的 4 处改动
└── sim/                          ← 电脑上的 MuJoCo 物理仿真
    ├── spider.xml                ← 蜘蛛的 3D 模型和物理参数
    ├── sim.py                    ← 正弦步态仿真 + 指标
    ├── optimize.py               ← CMA-ES 自动调步态参数
    ├── mission.py                ← 障碍赛道任务（爬坡、转弯、掉头）
    ├── view_cn.py                ← 全中文界面的仿真窗口
    ├── best_params.json          ← 优化出来的参数
    └── requirements.txt
```

---

## 3. 编译与烧录

### 3.1 蜘蛛固件（PlatformIO）

**准备**：安装 VS Code + PlatformIO 插件。它第一次编译会自动下载 ESP32 工具链（约 1GB，耐心等）。

**第一步：填 WiFi**

打开 `firmware-spider/src/config.h`，把下面两行填上你手机热点的账号密码（**不要提交到 Git**）：

```c
#define WIFI_SSID "你的热点名"
#define WIFI_PASS "你的热点密码"
```

留空也能用，只是蜘蛛只开自己的热点 `SpiderQuad`（密码 `12345678`，建议改掉）。

**第二步：编译**

```bash
cd firmware-spider
pio run
```

编译成功后，固件在 `.pio/build/spider/` 下：`bootloader.bin`、`partitions.bin`、`firmware.bin`。

**第三步：烧录（本项目特别注意）**

这块板子的 **RTS 复位线没有接**，所以 esptool 不能自动让芯片进入下载模式，必须手动操作：

1. 按住板子上的 **BOOT** 键不松；
2. 点一下 **RST**（复位）键，然后松开 RST；
3. 这时再松开 BOOT —— 芯片进入"等待接收固件"状态；
4. 执行烧录命令：

```bash
python -m esptool --chip esp32s3 --port COM10 -b 460800 \
  --before no_reset --after hard_reset \
  write-flash -fm dio -ff 80m \
  0x0     .pio/build/spider/bootloader.bin \
  0x8000  .pio/build/spider/partitions.bin \
  0x10000 .pio/build/spider/firmware.bin
```

5. 烧完 **再按一次 RST**，程序才开始运行。

> `COM10` 要换成你电脑上实际的串口（设备管理器里看，一般是 CH340 芯片）。
> `--before no_reset` 的意思是"不要尝试自动复位"，因为线没接，复位指令发不过去。

**第四步：看串口**

用 PlatformIO 的串口监视器（115200 波特率）或任意串口工具，正常启动会看到：

```
=== 四足机器蜘蛛 启动 ===
[OK] PCA9685 就绪, PWM 50Hz
[OK] ST7789 表情屏就绪
[OK] OV2640 就绪 PID=0x26
[OK] 已载入 Flash 中的参数
[WiFi] 热点 SpiderQuad / 密码 ... -> http://192.168.4.1
[WiFi] 已连接, 电脑访问 http://192.168.43.246
[OK] 视频流已启动: http://<设备IP>:81/stream
```

### 3.2 语音固件（xiaozhi-esp32）

语音板基于官方开源项目 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32)。**不要把整个官方仓库拷进本项目**，正确做法是：

1. 克隆官方仓库（版本用 `9f0dafb` 附近都可以）：

```bash
git clone https://github.com/78/xiaozhi-esp32.git
cd xiaozhi-esp32
```

2. 把本仓库的 `firmware-voice/boards/spider-voice/` 整个文件夹复制到 `main/boards/` 下。

3. 应用另外 4 处改动（新增板型选项、注册板目录、加 `esp_http_client` 依赖、让主机名可定制）：

```bash
git apply path/to/upstream-changes.patch
```

如果 patch 因为官方代码有更新而冲突，也可以手动改，改动很小，patch 文件里能看到全部内容。

4. 配置项目（进入 menuconfig）：

```bash
idf.py menuconfig
```

- `Xiaozhi Assistant` → `Board Type` → 选 **Spider Voice（四足蜘蛛语音板）**
- `Flash Size` → 16MB
- PSRAM → **Octal** 模式
- 唤醒词保持默认（使用 ESP-SR 的 AFE 唤醒，内置词是"你好小智"）

5. 编译：

```bash
idf.py build
```

6. 烧录（这块板有 FTDI，串口是 COM4）：

```bash
cd build
python -m esptool --chip esp32s3 --port COM4 -b 921600 \
  write-flash -fm dio -ff 80m -fs 16MB \
  0x0      bootloader/bootloader.bin \
  0x8000   partition_table/partition-table.bin \
  0xd000   ota_data_initial.bin \
  0x20000  xiaozhi.bin \
  0x800000 generated_assets.bin
```

> 不同版本的 xiaozhi 产物文件名可能略有差异，以 `build/` 目录里实际生成的 `.bin` 为准。`generated_assets.bin` 是表情/字体等资源包，必须烧。

### 3.3 第一次通电检查清单

- [ ] 舵机 5V 来自 LM2596，不是 ESP32 的 5V
- [ ] ESP32 GND、PCA9685 GND、LM2596 OUT− 三者相连
- [ ] 上电时 8 个舵机是**逐个**动到站立位，不是"啪"一下全部弹起
- [ ] 串口没有 `欠压复位` 字样
- [ ] 屏幕先闪红/绿/蓝（自检），再出现表情
- [ ] 浏览器打开 `http://<IP>/` 能看到控制台和画面

---

## 4. 程序怎么读（逐文件讲解）

> 建议打开源码对着看。下面每个文件都按"它负责什么 → 关键代码 → 你要理解的点"来讲。

### 4.0 先建立整体印象

主循环（`main.cpp` 的 `loop()`）每转一圈做 5 件事：

```cpp
void loop() {
  server.handleClient();                     // ① 处理网页/HTTP 请求
  processSerial();                           // ② 处理串口输入的命令
  gait.update(millis());                     // ③ 算出 8 个关节此刻该在什么角度
  bus.update(millis());                      // ④ 把角度平滑地"挪"过去，输出 PWM
  face.update(millis(), gait.mode(), gait.phase());  // ⑤ 画表情
  delay(2);                                  // ⑥ 让出 CPU
}
```

这就是整个固件的骨架：**算角度 → 平滑输出 → 画脸**，同时随时响应外部指令。

```
       ┌──────────────┐
命令 ─►│  Gait        │ 产生"目标角度" (0~180°)
       │  步态生成器   │
       └──────┬───────┘
              ▼ setTarget()
       ┌──────────────┐
       │  ServoBus    │ 限速、微调、取反、换算成 PWM tick
       └──────┬───────┘
              ▼ setPWM()
       ┌──────────────┐
       │  PCA9685     │ 硬件产生 50Hz PWM
       └──────┬───────┘
              ▼
           8 个舵机
```

### 4.1 `config.h`——所有"常量"都在这

这个文件不写逻辑，只放**配置**。初学者最容易犯的错就是改代码逻辑，其实大多数调整（引脚、姿态、步幅）都只需要改这里。

关键内容：

```c
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 47
#define PCA9685_ADDR 0x40
```

PCA9685 是 I2C 设备，每个设备有一个 7 位地址；0x40 是它的默认地址（板子上 A0~A5 焊盘都不接时）。

```c
static const float DEFAULT_STAND_HIP[4]  = {65.0f, 109.0f, 98.0f, 71.0f};
static const float DEFAULT_STAND_KNEE[4] = {30.0f, 158.0f, 146.0f, 20.0f};
```

这是**站立时**四条腿的髋、膝角度（单位：度，顺序 = 左前、右前、左后、右后）。

为什么四个数差这么多？因为 8 个舵机是手工装的，机械零位不可能完全一致，所以每条腿的"看起来是正前方"对应的角度不同。这几个数字是**实测标定**出来的。

```c
static const int8_t DEFAULT_HIP_DIR[4]  = {-1, 1, -1, 1};
static const int8_t DEFAULT_LIFT_DIR[4] = {1, -1, -1, 1};
```

舵机装反了怎么办？不用拆，改方向系数即可：`+1` 表示"角度变大 = 向前摆"，`-1` 表示相反。`LIFT_DIR` 同理，控制"抬腿"是往哪个方向转。

```c
#define SERVO_SPEED_DPS 150.0f   // 舵机最大角速度(度/秒)
```

MG90S 的额定速度大约 0.1 秒转 60°，也就是 600°/s 空载；带负载会慢很多。这里故意限制成 150°/s，**让动作看起来自然，同时保护齿轮**。

### 4.2 `pca9685.cpp`——用 2 根线控制 16 路 PWM

PCA9685 内部是一个 25MHz 时钟 + 16 个计数器。我们要做两件事：设置频率、设置每路的占空比。

**设置频率**

```c
float prescaleVal = 25000000.0f / (4096.0f * hz) - 1.0f;  // hz=50 时约 121
```

- 25MHz 是芯片内部时钟；
- 4096 是一个周期被切成 4096 份（12 位）；
- 50Hz 是舵机标准频率（周期 20ms）。

算出来预分频值约 121。写这个寄存器前必须先让芯片"睡眠"（MODE1 的 bit4 置 1），否则改了不生效——这是芯片手册的要求，代码里已经处理：

```c
write8(REG_MODE1, (oldMode & 0x7F) | 0x10); // 进入休眠
write8(REG_PRESCALE, prescale);             // 改分频
write8(REG_MODE1, oldMode);                 // 退出休眠
delay(5);
write8(REG_MODE1, (oldMode | 0xA1));        // 重启 + 自动递增地址
```

**设置某一路的 PWM**

```c
void PCA9685::setPWM(uint8_t ch, uint16_t on, uint16_t off) {
  Wire.beginTransmission(_addr);
  Wire.write((uint8_t)(REG_LED0_ON_L + 4 * ch));  // 每路占 4 个寄存器
  Wire.write((uint8_t)(on & 0xFF));
  Wire.write((uint8_t)(on >> 8));
  Wire.write((uint8_t)(off & 0xFF));
  Wire.write((uint8_t)(off >> 8));
  Wire.endTransmission();
}
```

`on` 是"从第几个 tick 开始高电平"，`off` 是"第几个 tick 变低"。舵机只关心高电平持续多久，所以 `on` 固定 0，只调 `off`。

### 4.3 `servo_bus.cpp`——舵机的"变速箱"

Gait 模块只负责"目标角度应该是多少"，ServoBus 负责三件事：

**① 角度换算成 tick**

```c
uint16_t off = SERVO_MIN_TICK + (SERVO_MAX_TICK - SERVO_MIN_TICK) * (a / 180.0f) + 0.5f;
// 150 ~ 600
```

50Hz 下，4096 个 tick 对应 20ms，所以 1 tick ≈ 4.88µs。
- 150 tick ≈ 0.73ms
- 600 tick ≈ 2.93ms

这两个值对应舵机的两个极限位置。用的范围比标准 0.5~2.5ms 更宽，是为了榨出更多转角。

**② 限速（核心）**

```c
uint32_t elapsed = nowMs - _lastOut;
if (elapsed < 20) return;          // 50Hz 刷新
float maxStep = _speed * dt;       // 150°/s × 时间 = 这一帧最多走多少度

if (_cur[i] < _tgt[i]) {
  _cur[i] += maxStep;              // 一步一步挪过去
  if (_cur[i] > _tgt[i]) _cur[i] = _tgt[i];
}
```

如果没有这段，Gait 每帧算出来一个大跳变，舵机会"瞬间弹过去"，机械结构会被打坏、电流也会飙高。有了限速，再大的角度变化也会被拉成匀速运动。

**③ 避免上电 8 路同时启动**

```c
void ServoBus::snapToTargets(uint16_t gapMs) {
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    _cur[i] = _tgt[i];
    output(i, _cur[i]);
    if (gapMs) delay(gapMs);   // 每路间隔 60ms
  }
}
```

`begin()` 时故意不输出 PWM，等参数载入、算出站立姿态后，再一路一路地打开。8 个舵机同时启动的峰值电流足以把 5V 拉崩。

**④ 微调与取反**

```c
float a = logical + _trim[ch];        // 机械零位微调
if (_inv[ch]) a = 180.0f - a;         // 装反了就在软件里翻转
```

### 4.4 `gait.cpp`——最核心的步态生成

先理解一个概念：**步态 = 每条腿的"相位"**。

想象一个 0~1 循环的时钟。每条腿的相位错开一点，就形成了走路：

```c
static const float CRAWL_OFFSET[4] = {0.25f, 0.75f, 0.0f, 0.5f};
// 腿0=左前 腿1=右前 腿2=左后 腿3=右后
```

按相位排一下：左后(0) → 左前(0.25) → 右后(0.5) → 右前(0.75)。
任一时刻只有一条腿在动，另外三条撑地——这是**爬行步态（wave gait）**，最稳，适合四足小机器人。

#### 行走的公式（看懂这一段就懂了一半）

```c
_phase += dt * 1000.0f / (float)_period;   // 相位前进
_phase -= floorf(_phase);                  // 限制在 0~1

for (uint8_t i = 0; i < 4; i++) {
  float local = _phase - offset[i];
  local -= floorf(local);                  // 这条腿自己的相位

  float f, lift = 0.0f;

  if (local < ratio) {
    // —— 摆动相：脚离地，从后往前甩
    float u = local / ratio;               // 0~1
    float e = u * u * (3.0f - 2.0f * u);   // 平滑曲线(两端慢中间快)
    f = -1.0f + 2.0f * e;                  // -1 → +1
    lift = sinf(PI * u);                   // 中间抬最高
  } else {
    // —— 支撑相：脚踩地，从前往后推(推动身体前进)
    float u = (local - ratio) / (1.0f - ratio);
    f = 1.0f - 2.0f * u;                   // +1 → -1
  }

  hip[i]  = _hip[i]  + _hipDir[i]  * f * _step;
  knee[i] = _knee[i] + _liftDir[i] * _lift * lift;
}
```

拆开看：

- `f` 是"这条腿相对身体的前后位置"，+1 = 在身体前方，-1 = 在后方。
- 摆动相时脚要离地，所以 `lift` 变成一条正弦拱形，`f` 从 -1 走到 +1（把脚往前送）。
- 支撑相时脚贴地，`f` 从 +1 退回 -1（身体相对脚往前走，所以看起来脚在往后推）。
- `u*u*(3-2u)` 叫 **smoothstep（平滑阶跃）**，作用是让起点和终点速度慢、中间快，避免机械冲击。

`ratio` 在爬行步态是 0.25（一条腿 25% 时间在动），对角小跑是 0.5。

#### 转向怎么实现的？

```c
f *= (_mode == SpiderMode::TURN_LEFT) ? -LEG_SIDE[i] : LEG_SIDE[i];
```

`LEG_SIDE` 左侧 +1、右侧 -1。左转时右侧腿正常向后推、左侧腿反向，相当于"左边刹车右边前进"，身体就原地转。这不需要额外的"转身舵机"，纯靠四条腿的配合。

#### 其它动作（都在这一个函数里）

| 动作 | 实现思路 |
| --- | --- |
| `SIT` 坐下 | 四个膝盖同时朝"折叠"方向收 `_sit` 度，身体降低 |
| `STAND` 站立 | 直接输出中心的髋/膝角 |
| `LIFT_FL/FR/RL/RR` 抬单腿 | 指定那条腿的膝盖多抬 `_lift * 1.5`，其余腿不动 |
| `LEAN_FRONT` 前趴 | 前两条腿坐到坐姿角，后两条保持站立 |
| `LEAN_BACK` 后趴 | 反过来 |
| `DEMO` 单腿演示 | 左前腿走 2 秒一个循环：抬起→前甩→落地→后推 |
| `GREET` 打招呼 | 左前腿抬得很高（`_lift * 2.6`），同时髋部左右快速挥动 |
| `WIGGLE` 扭屁股 | 两条后腿反相摆动 + 交替抬起，前腿轻微反向配重 |
| `SWAY` 左右扭身 | 左右两侧腿反向扫动，身体绕竖直轴摇摆（学小狗扭身） |
| `STRETCH` 伸懒腰 | 前腿前伸、膝伸直把前身压低；后膝折叠把屁股抬高，中间带轻微抖动（学猫伸懒腰） |
| `DANCE` 跳舞 | 4 拍循环，对角腿交替抬起，髋部随节拍左右摆 |

> **为什么动作都写在 `update()` 里，而不是各自一个函数？**
> 因为所有模式共享同一个"相位"和同一套输出路径（`applyPose`）。放在一起，切换模式时相位不用重置，动作能平滑接续，不会"顿一下"。

### 4.5 `face.cpp`——240×240 的表情系统

这块屏幕就是蜘蛛的脸。设计原则：**整块屏就是脸，没有边框、没有网格、没有四角刻度**，只有两只眼睛、一张嘴和几个小装饰。

#### 一、为什么用 Sprite（离屏缓冲）

```c
TFT_eSprite _spr = TFT_eSprite(&_tft);
...
_spr.fillSprite(C_BG);
drawEye(...); drawMouth(...); drawOverlay(...);
_spr.pushSprite(0, 0);
```

`TFT_eSprite` 是一块 240×240×2 字节 ≈ 112KB 的内存画布。所有绘制先在内存里完成，最后一次性推给屏幕。

好处：**没有闪烁**。如果直接往屏幕上画，你会看到"先清背景再画眼睛"的撕裂感。

#### 二、所有表情都是"一组可插值的参数"

```c
struct FaceLook {
  float x[2], y[2], w[2], h[2], r[2];   // 两只眼睛的位置/宽/高/圆角
  float smile[2];                        // >0 上弯(笑眼) <0 下弯(哭眼)
  float gazeX, gazeY;                    // 视线偏移
  float glow;                            // 亮度
  float cr, cg, cb;                      // 颜色 RGB
  float mouthX, mouthY, mouthW, mouthOpen, mouthCurve;  // 嘴
};
```

每个表情（开心、疑惑、生气……）只是给这个结构体填不同的数字（`targetFor()`）。然后每帧做一次"向目标靠拢"：

```c
float k = 1.0f - expf(-10.0f * dt);   // dt 越大，k 越接近 1
_cur.h[i] += (_tgt.h[i] - _cur.h[i]) * k;
```

这叫**指数平滑**：当前值每次都往目标值挪一部分，永远追不上但越来越近。效果就是任何两个表情之间都是**平滑变形**，而不是突然切换。

#### 三、眨眼与待机

```c
if ((int32_t)(nowMs - _nextBlink) >= 0) {
  _blinkStart = nowMs;
  _nextBlink = nowMs + 2800 + random(3600);   // 2.8~6.4 秒眨一次
}
```

眨眼就是把眼睛高度压扁 92%，持续 160ms（70ms 闭、90ms 睁），所以看起来是"啪嗒"一下。

待机（站着、坐着、保持）时，每 3~6 秒随机换一个表情：

```c
static const FaceEmotion kIdle[] = {
  HAPPY, RELAX, CURIOUS, WINK, CUTE, EXCITED, SHY, SLEEPY, NEUTRAL
};
```

#### 四、表情跟着身体一起动（这部分很出彩）

```cpp
face.update(millis(), gait.mode(), gait.phase());
```

主循环把**步态的相位**也传给了脸。于是：

- 跳舞时，脸跟着左右晃；
- 扭身时，眼睛横向偏移 ±9 像素；
- 打招呼时，眼睛快速抖动；
- 走路时，眼睛随步伐轻微上下浮动。

看 `draw()` 里这一段：

```cpp
case SpiderMode::SWAY:
  offX += 9.0f * sinf(TAU * _gaitPhase);
  offY += 1.5f * sinf(2.0f * TAU * _gaitPhase);
  break;
```

同一个 `_gaitPhase`，腿和眼睛一起动，看起来就"活"了。

#### 五、14 种表情的差异

| 表情 | 关键参数变化 |
| --- | --- |
| neutral | 基准方形眼，微微上弯的嘴 |
| happy | 眼睛上弯 0.85，嘴变宽变弯 |
| wink | 左眼弯、右眼方（单眼眨眼） |
| angry | 眼睛变矮变宽、变红，嘴下弯 |
| cry | 眼睛下弯、变蓝，配流下的泪滴 |
| cute | 眼睛变细长、粉色，嘴张小圆 |
| relax | 眼睛压扁、变暗，表示放松 |
| focus | 眼睛变窄，配一条上下扫描线 |
| laugh | 眼睛大弯、张嘴大笑，脸轻微抖动 |
| curious | 左眼大右眼小，视线偏移，右上角一个"？" |
| excited | 眼睛放大、更亮，四角闪光 |
| surprise | 眼睛瞬间放大，四角出现冲击线 |
| sleepy | 眼睛眯成一条缝、变暗，右上角飘"Z" |
| shy | 眼睛压低、粉红，脸颊两道腮红 |

装饰（问号、Z、泪、腮红、爱心、扫描线）都在 `drawOverlay()`，用 `mix565()` 做半透明渐隐——TFT 不支持 alpha，所以靠"往背景色里混"来模拟透明。

### 4.6 `cam.cpp`——摄像头与视频流

**先解决一个坑**：ESP32-S3-CAM 的摄像头数据线占用了大量 GPIO（4~18），和 I2C（21/47）、屏幕（39~42）不冲突，但**默认摄像头会用 Wire 的 I2C 去配置传感器**。I2C 已经被 PCA9685 占了，所以这里：

```c
cfg.sccb_i2c_port = -1;   // 用 SCCB 自己的引脚, 不占用 Wire(21/47)
```

SCCB 是摄像头专用的 I2C 变种，`-1` 表示"自己找一组引脚当 SCCB"，这样两套 I2C 互不干扰。

**没用 PSRAM，所以只能跑小分辨率**：

```c
cfg.frame_size = FRAMESIZE_QVGA;      // 320x240
cfg.jpeg_quality = 12;
cfg.fb_count = 1;
cfg.fb_location = CAMERA_FB_IN_DRAM;
```

一帧 QVGA JPEG 大约 10~20KB，DRAM 扛得住。如果想上 VGA 或更高，必须外挂 PSRAM。

**视频流是一个独立任务**：

```c
xTaskCreatePinnedToCore(streamTask, "camstream", 6144, nullptr, 2, nullptr, 0);
```

- `PinnedToCore(..., 0)`：固定在 core 0。ESP32-S3 双核，WiFi 协议栈也在 core 0，把视频流和它放一起，core 1 专门跑舵机/表情，**互不卡顿**。
- 协议是 `multipart/x-mixed-replace`，也就是"多发几张图，浏览器自动连续播放"，本质和 MJPEG 一样。浏览器 `<img src="http://ip:81/stream">` 就能看。

**为什么要加锁？**

```c
xSemaphoreTake(s_lock, pdMS_TO_TICKS(500));
camera_fb_t* fb = esp_camera_fb_get();
```

视频流任务和 `/capture` 单帧接口可能同时要摄像头，摄像头一次只能给一块缓冲区，所以用一个互斥锁（信号量）排队。

### 4.7 `web_ui.h`——网页控制台

整个页面是一段 C 字符串（`R"rawliteral(...)rawliteral"`），编译进固件，不依赖任何 CDN。`GET /` 时直接 `server.send_P()` 发给浏览器。

页面功能：
- 实时画面（指向 `:81/stream`）
- 19 个动作按钮
- 步态参数滑块（步幅/抬腿/周期）
- 8 个关节手动控制 + 微调
- 保存到 Flash

通信就是 `fetch('/api/...')`，每 500ms 拉一次 `/api/status` 刷新界面。手机浏览器直接可用。

### 4.8 `main.cpp`——把所有东西串起来

**① 参数持久化（掉电不丢）**

`Settings` 结构体 + `Preferences`（ESP32 的 NVS 键值存储，可以理解为"单片机里的小硬盘"）：

```c
prefs.begin("spider", false);
prefs.putBytes("cfg", &g_set, sizeof(g_set));
```

开头有个 `SETTINGS_MAGIC = 0x53504948`（ASCII 是 `SPIH`）。如果结构体字段改了，改一下 magic，旧数据自动作废，避免读到错位的垃圾值。

**② 串口命令**

`handleCommand()` 是一个大的 if 链，支持：

| 命令 | 作用 |
| --- | --- |
| `s` `c` `w` `b` `l` `r` `x` | 站/坐/前/后/左/右/停 |
| `1`~`9` `a` `k` | 打招呼/扭屁股/跳舞/扭身/伸懒腰/抬四腿/前趴/后趴 |
| `f <表情>` | 测试表情 5 秒 |
| `t <通道> <角度>` | 直接驱动单个舵机（调试用） |
| `e <腿> <h|k> <角度>` | 改站立中心角 |
| `o <通道> <角度>` | 机械零位微调 |
| `v <通道> <0|1>` | 舵机方向取反 |
| `g crawl|trot` | 切换爬行/小跑 |
| `p step|lift|sit|period|dir <值>` | 改步态参数 |
| `j` / `i` / `save` / `reset` | 打印状态 / 扫描 I2C / 保存 / 恢复默认 |

**③ 启动顺序很讲究**

```cpp
if (!bus.begin()) { ... }          // 1. 先初始化 PCA9685，但不输出
gait.begin(&bus);
face.begin();                      // 2. 初始化屏幕
Cam::begin();                      // 3. 初始化摄像头
if (readSettings()) applySettings(g_set); else { 默认值并保存 }
gait.setMode(SpiderMode::STAND);   // 4. 目标姿态 = 站立
gait.update(millis());
bus.snapToTargets(60);             // 5. 逐路、间隔 60ms 输出
setupWiFi();                       // 6. 连网（后面再说）
Cam::startStream();                // 7. 开视频流
server.begin();                    // 8. 开网页服务
```

顺序错了会出问题：比如先开 WiFi 再初始化摄像头，启动瞬间的电流叠加容易欠压；比如参数没载入就输出 PWM，蜘蛛会用错误姿态"啪"地站起。

**④ WiFi 双模式**

```c
WiFi.mode(useSta ? WIFI_AP_STA : WIFI_AP);
WiFi.setTxPower(WIFI_POWER_8_5dBm);   // 降低发射电流峰值
WiFi.setSleep(false);                 // 视频流需要低延迟
```

- 永远开自己的热点 `SpiderQuad`（手机直连，不依赖路由器）；
- 如果填了 `WIFI_SSID`，同时连你的路由器（这样电脑和语音板能通过局域网访问）；
- 发射功率故意降到 8.5dBm：WiFi 发射瞬间电流能到 300mA，和舵机抢电容易欠压。

---

## 5. 通信协议：HTTP 接口

蜘蛛在 80 端口提供以下接口（全部 GET，返回纯文本或 JSON）：

| 接口 | 参数 | 说明 |
| --- | --- | --- |
| `GET /` | — | 网页控制台 |
| `GET /api/status` | — | JSON：当前模式、步态、步幅、抬腿、周期、8 路角度、微调 |
| `GET /api/cmd` | `m=<动作>` | 切换动作 |
| `GET /api/servo` | `ch=0~7&a=0~180` | 直接驱动某一路（会先切到 hold） |
| `GET /api/param` | `step/lift/period/sit/gait` | 改步态参数 |
| `GET /api/trim` | `ch=&deg=` 或 `ch=&inv=` | 微调 / 取反 |
| `GET /api/save` | — | 保存到 Flash |
| `GET /api/face` | `e=<表情>&ms=<毫秒>` | 显示指定表情，到时自动恢复 |
| `GET /api/cam` | `toggle=hm|vm` | 摄像头镜像/翻转 |
| `GET /capture` | — | 返回一张 JPEG 单帧（带 CORS） |
| `GET :81/stream` | — | MJPEG 视频流 |

动作名（`m=` 的值）：

```
stand sit walk back left right hold demo
greet wiggle dance sway stretch
lift_fl lift_fr lift_rl lift_rr
lean_front lean_back
```

表情名（`e=` 的值）：

```
neutral happy wink angry cry cute relax focus
laugh curious excited surprise sleepy shy
```

例子：

```bash
curl "http://192.168.43.246/api/cmd?m=walk"
curl "http://192.168.43.246/api/face?e=curious&ms=3000"
curl "http://192.168.43.246/api/status"
```

---

## 6. 语音板：怎么接进小智

### 6.1 板级文件

**`config.h`**：只定义音频引脚（INMP441 麦克风、MAX98357A 功放）和 BOOT 键。没有屏幕，所以不需要显示相关配置。

```c
#define AUDIO_I2S_METHOD_SIMPLEX
```

`SIMPLEX` 是"单向"音频：麦克风只负责输入，功放只负责输出，各用一套 I2S 引脚，互不共用。

**`spider_voice_board.cc`**：板子类，继承官方 `WifiBoard`，只做三件事：

```cpp
std::string GetStationHostnamePrefix() override { return "Daniel"; }
```

让设备在路由器里显示为 `Daniel-XXXX`（XXXX 是 MAC 后两位），方便在后台找到它。

```cpp
boot_button_.OnClick([this]() {
  if (app.GetDeviceState() == kDeviceStateStarting) {
    EnterWifiConfigMode();   // 开机时单击 = 进入配网
    return;
  }
  app.ToggleChatState();     // 平时单击 = 开始/结束对话
});
```

```cpp
void InitializeTools() { static SpiderController spider; }
```

构造 `SpiderController`，在里面注册 4 个 MCP 工具。

### 6.2 `spider_controller.h`——语音和蜘蛛之间的桥

MCP（Model Context Protocol）可以理解成"给大模型看的工具菜单"：我们把工具的名字、说明、参数告诉云端，云端决定什么时候调用哪个。

注册的 4 个工具：

| 工具名 | 作用 |
| --- | --- |
| `self.spider.control` | 18 个动作：stand/sit/walk/back/left/right/stop/greet/wiggle/dance/sway/stretch/lift_*/lean_* |
| `self.spider.face` | 13 个表情 |
| `self.spider.status` | 读蜘蛛状态 JSON |
| `self.spider.set_url` | 改蜘蛛地址 |

工具被调用时，实际就是发一个 HTTP GET：

```cpp
bool Request(const std::string& path, std::string* body = nullptr) {
  std::string url = Url() + path;          // 例如 http://192.168.43.246/api/cmd?m=walk
  esp_http_client_config_t config = {};
  config.url = url.c_str();
  config.timeout_ms = 3000;
  ...
}
```

**一个很贴心的细节：自动停止**

```cpp
#define SPIDER_AUTO_HOLD_SEC 10

void RestartAutoHold(bool moving) {
  esp_timer_stop(hold_timer_);
  if (moving) esp_timer_start_once(hold_timer_, 10 * 1000 * 1000);
}
```

走路类指令（walk/back/left/right）发出后，如果 10 秒内没有新指令，自动发 `hold`。防止"听到一次'前进'就一直往前走撞墙"。

### 6.3 对上游客服代码的 4 处改动

官方 xiaozhi-esp32 不认识我们这块板，所以要"接入注册"：

1. **`main/Kconfig.projbuild`**：新增板型选项 `BOARD_TYPE_SPIDER_VOICE`，这样 menuconfig 里能选到。
2. **`main/CMakeLists.txt`**：新增 `elseif(CONFIG_BOARD_TYPE_SPIDER_VOICE)` 指向 `spider-voice` 目录；并加 `esp_http_client` 依赖（发 HTTP 请求的库）。
3. **`wifi_board.h/.cc`**：把写死的主机名前缀改成虚函数 `GetStationHostnamePrefix()`，板子可以重写成 `Daniel`。这是唯一一处改动到公共代码的地方，改动很小且向后兼容。

完整 diff 在 `firmware-voice/upstream-changes.patch`。

### 6.4 关于名字和唤醒词

这两个是不同概念，容易混淆：

| 概念 | 当前状态 | 在哪改 |
| --- | --- | --- |
| 设备名称（路由器/日志里显示） | **Daniel** | `spider_voice_board.cc` 的 `GetStationHostnamePrefix()` |
| 唤醒词（你喊什么它答应） | ESP-SR AFE 内置词（"你好小智"） | `idf.py menuconfig` → 唤醒词相关选项 |

唤醒词不是随便写个字符串就行的，它对应一个训练好的声学模型。想换成"你好 Daniel"，需要用乐鑫的唤醒词定制工具训练模型，或者改用"命令词识别"方案。这是本项目**没有做**的部分，不要被名字误导。

---

## 7. 仿真：先在电脑里跑起来

`sim/` 是一套 MuJoCo（一个物理仿真引擎）的模型，让你**不接硬件也能看蜘蛛走路**，还可以自动调参数。

```bash
pip install -r requirements.txt
python sim.py                       # 开窗口看它走
python sim.py --no-view --seconds 8 # 只看数值
python optimize.py --evals 300      # 自动优化步态参数
python mission.py                   # 障碍赛道：爬 6°/9°/12° 坡 → 转弯 → 掉头
python view_cn.py                   # 中文界面窗口
```

模型参数按 3D 打印件实测：机身 75×66×10mm，髋到膝 39mm，膝到脚 58mm，约 0.34kg。

有意思的是 `optimize.py` 里的一个约束：

```python
hip_speed = 2.0 * math.pi * x[2] * x[0]   # 髋关节峰值角速度
over = max(0.0, hip_speed - 150.0) / 150.0
```

**仿真出来的步态如果超过真机舵机能力（150°/s），直接扣分。** 这样优化结果才能"搬得回"硬件，否则仿真里健步如飞，真机上根本转不动。

> 仿真不是必须的，但它能帮你理解"相位""步幅""抬腿高度"这些概念，而且改参数不用怕摔坏机器人。

---

## 8. 踩坑记录与排错

这些都是实际遇到过的问题，按现象查：

**① 串口打印 `欠压复位 / brownout`**
- 原因：舵机抢电。检查舵机是否从 LM2596 供电、是否共地、电池是否够力（18650 要能出 2A）。
- 已做的缓解：`snapToTargets(60)` 逐路启动、WiFi 功率降到 8.5dBm、`setSleep(false)` 减少抖动。

**② `未找到 PCA9685(0x40)`**
- 检查 SDA=21 / SCL=47 有没有接反、3V3 有没有电、GND 是否共地。
- 串口输入 `i` 可以扫描 I2C 总线，看能不能发现 0x40。

**③ 屏幕黑屏**
- 检查 `platformio.ini` 里的屏幕引脚是否和实际接线一致。
- `-DUSE_FSPI_PORT=1`：ESP32-S3 + Arduino core 3.x 必须指定 SPI 外设编号，否则 TFT_eSPI 会写错寄存器。
- 上电会闪红/绿/蓝，如果连闪都不闪，基本是 SPI 接线或供电问题。

**④ 摄像头初始化失败**
- 没有 PSRAM 时只能用 QVGA + DRAM，别改大分辨率。
- 检查排线是否插紧、摄像头 3V3 供电。
- `sccb_i2c_port = -1` 不能省，否则会和 PCA9685 抢 I2C。

**⑤ 烧录时 `Failed to connect`**
- 本项目 RTS 复位线没接，必须手动按住 BOOT → 点 RST → 松 RST → 松 BOOT。
- 用 `--before no_reset`，不要试图让工具自动复位。

**⑥ 语音板连不上 / 说"网络连接失败"**
- 第一次使用要配网：开机时单击 BOOT 进入配网模式。
- 检查 2.4GHz（ESP32 不支持 5GHz）。
- 设备名是 `Daniel-XXXX`，在路由器后台能查到。

**⑦ 语音说"前进"但蜘蛛不动**
- 先确认蜘蛛 IP 没变：浏览器打开 `http://<IP>/api/status`。
- 用 `self.spider.set_url` 改地址。
- 确认两块板在同一个局域网（同一热点）。

**⑧ 动作卡顿、表情掉帧**
- 视频流任务固定在 core 0，舵机/表情在 core 1；如果自己改过任务优先级，注意别都挤在一个核。
- 表情绘制约 18fps（55ms 一帧），舵机刷新 50Hz（20ms），这是刻意分开的频率。

---

## 9. 学习路线（建议的阅读顺序）

如果你要从零看懂，按这个顺序，每一步都能单独验证：

1. **先玩起来**：烧好固件，用网页控制台把 19 个动作都点一遍，建立感性认识。
2. **`config.h`**：认识引脚、通道、默认姿态。改一个默认角度，重新烧录看变化。
3. **`pca9685.cpp`**：理解"为什么是 150~600 tick"。用串口 `t 0 90` 单独转一个舵机。
4. **`servo_bus.cpp`**：把 `SERVO_SPEED_DPS` 改成 600，感受"没有限速"是什么样（小心机械）。
5. **`gait.cpp`**：这是重点。先只看 `WALK` 分支，画一张"相位-前後位置"的图，再对照 `STRETCH`/`SWAY` 理解如何用同一套接口拼出新动作。
6. **`face.cpp`**：先看 `FaceLook` 结构，再看 `targetFor()` 里每个表情的数字，最后看 `draw()` 的平滑和 `drawOverlay()` 的装饰。
7. **`main.cpp`**：串口命令 → HTTP 接口 → 启动顺序。理解"为什么顺序不能乱"。
8. **`web_ui.h`**：前端只是 `fetch`，对照接口表看。
9. **`cam.cpp`**：理解 FreeRTOS 任务、互斥锁、MJPEG 协议。
10. **语音板**：先看 `spider_controller.h` 的 4 个工具，再理解 MCP 是什么，最后看 patch 里怎么把板子注册进官方项目。
11. **仿真**：用 `sim.py` 验证你对步态的理解，用 `optimize.py` 理解"参数是怎么被搜出来的"。

> 学习建议：每看懂一个模块，就改一个数字、烧一次、看一次效果。**这个项目最大的优势是"闭环很快"** —— 改完 30 秒就能看到机器人的反应。

---

## 10. 安全与密钥说明

- 本仓库里的 `firmware-spider/src/config.h` 已经**清空 WiFi 账号密码**。你本地使用时自己填，**不要提交**。
- 如果你 fork 了这个仓库并改了 `config.h`，提交前务必检查 `git status`，必要时用：

```bash
git update-index --skip-worktree firmware-spider/src/config.h
```

- 蜘蛛自带热点默认密码是 `12345678`，建议改成你自己的。
- 舵机堵转电流很大，调试单关节时**先把机器人架空**，不要让它顶着地面硬转。

---

## 11. 参考与致谢

- [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32)：语音助手固件，本项目的语音板基于它的板级框架接入。
- Desk-Emoji（Mark Yang）：表情设计思路参考（"整屏即脸、参数化表情"的方向），本项目代码与素材均为自行实现，未直接拷贝其素材。
- RoboEyes（FluxGarage）：同理，仅借鉴"眼睛动画"的表达方式。
- MuJoCo：物理仿真引擎。

如果这个项目对你有帮助，欢迎点个 Star。

---

## 12. 许可证

本项目采用 **PolyForm Noncommercial License 1.0.0**（非商业许可），完整条款见 [LICENSE](LICENSE)。许可证要求随副本保留这行声明：

```
Required Notice: Copyright AIHKK (2026)
```

用大白话说：

- **可以**：个人学习、研究、实验、兴趣爱好、业余项目；学校、公益组织、公共研究机构、政府部门内部使用；可以修改代码，也可以再分发（分发时要附上这份许可证）。
- **不可以**：任何**商业用途**。比如把代码或改出来的产品拿去卖、用在收费的产品或服务里、作为商用方案交付给客户。
- **没有担保**：软件按现状提供，作者不对使用后果负责。

需要商业授权的话，请单独联系作者协商。

还要说明三点：

- `firmware-voice/` 里的板级代码是基于 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32)（**MIT 许可证**）的板级框架编写的。上游代码及派生部分仍遵循 MIT 许可证，请保留其原始版权声明；本项目新增的板级文件与文档适用上面的非商业许可。
- `sim/` 运行时依赖 MuJoCo（Apache-2.0），本仓库只包含自己编写的 Python 代码。
- 表情系统是原创实现，只在设计思路上参考了 Desk-Emoji / RoboEyes，**没有拷贝**它们的 GPLv3 代码或素材。

---

*本项目仅用于学习与个人娱乐。舵机、锂电池都有一定危险性，请在安全环境下操作。*
