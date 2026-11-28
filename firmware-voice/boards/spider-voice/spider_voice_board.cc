#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "spider_controller.h"

#include <esp_log.h>

#define TAG "SpiderVoiceBoard"

// 无屏幕的极简语音板：INMP441 + MAX98357A，靠 BOOT 键对话。
class SpiderVoiceBoard : public WifiBoard {
private:
    Button boot_button_;

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

public:
    SpiderVoiceBoard() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO) {
        ESP_LOGI(TAG, "内置名称: Daniel");
        InitializeButtons();
        InitializeTools();
    }

    // 局域网/路由器中显示为 Daniel-XXXX
    std::string GetStationHostnamePrefix() override { return "Daniel"; }

    void InitializeTools() {
        static SpiderController spider;
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }
};

DECLARE_BOARD(SpiderVoiceBoard);
