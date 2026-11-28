#ifndef SPIDER_CONTROLLER_H
#define SPIDER_CONTROLLER_H

#include <string>

#include <esp_http_client.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "mcp_server.h"
#include "settings.h"

// 蜘蛛控制板默认地址（蜘蛛连同一个热点后由路由器分配，可用 self.spider.set_url 改）
#define SPIDER_DEFAULT_URL "http://192.168.43.246"

// 行走类指令发出后 10 秒没有新指令就自动 hold，防止一直往前走
#define SPIDER_AUTO_HOLD_SEC 10

class SpiderController {
private:
    Settings settings_{"spider", true};
    esp_timer_handle_t hold_timer_ = nullptr;

    static std::string TrimUrl(std::string url) {
        while (!url.empty() && url.back() == '/') {
            url.pop_back();
        }
        return url;
    }

    std::string Url() {
        return TrimUrl(settings_.GetString("url", SPIDER_DEFAULT_URL));
    }

    bool Request(const std::string& path, std::string* body = nullptr) {
        std::string url = Url() + path;
        esp_http_client_config_t config = {};
        config.url = url.c_str();
        config.timeout_ms = 3000;
        config.method = HTTP_METHOD_GET;
        esp_http_client_handle_t client = esp_http_client_init(&config);
        if (client == nullptr) {
            return false;
        }
        bool ok = false;
        if (esp_http_client_open(client, 0) == ESP_OK) {
            esp_http_client_fetch_headers(client);
            char buffer[128];
            int read = 0;
            while ((read = esp_http_client_read(client, buffer, sizeof(buffer))) > 0) {
                if (body != nullptr && body->size() < 512) {
                    body->append(buffer, read);
                }
            }
            ok = esp_http_client_get_status_code(client) == 200;
        }
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        ESP_LOGI("Spider", "%s -> %s", url.c_str(), ok ? "ok" : "fail");
        return ok;
    }

    static void OnAutoHold(void* arg) {
        static_cast<SpiderController*>(arg)->Request("/api/cmd?m=hold");
    }

    void RestartAutoHold(bool moving) {
        if (hold_timer_ == nullptr) {
            return;
        }
        esp_timer_stop(hold_timer_);
        if (moving) {
            esp_timer_start_once(hold_timer_, (uint64_t)SPIDER_AUTO_HOLD_SEC * 1000 * 1000);
        }
    }

    static bool InList(const std::string& value, const char* const* list, size_t count) {
        for (size_t i = 0; i < count; i++) {
            if (value == list[i]) {
                return true;
            }
        }
        return false;
    }

public:
    SpiderController() {
        esp_timer_create_args_t timer_args = {};
        timer_args.callback = &SpiderController::OnAutoHold;
        timer_args.arg = this;
        timer_args.name = "spider_hold";
        esp_timer_create(&timer_args, &hold_timer_);

        auto& mcp = McpServer::GetInstance();

        mcp.AddTool(
            "self.spider.control",
            "控制四足机器蜘蛛。action 可选: stand(站立) sit(坐下) walk(前进) back(后退) "
            "left(左转) right(右转) stop(停止) greet(打招呼) wiggle(扭屁股) dance(跳舞) "
            "sway(左右扭身) stretch(伸懒腰) lift_fl(抬左前腿) lift_fr(抬右前腿) "
            "lift_rl(抬左后腿) lift_rr(抬右后腿) lean_front(前趴) lean_back(后趴)",
            PropertyList({Property("action", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ToolResult {
                static const char* kActions[] = {"stand", "sit", "walk", "back", "left",
                                                 "right", "stop", "greet", "wiggle", "dance",
                                                 "sway", "stretch", "lift_fl", "lift_fr",
                                                 "lift_rl", "lift_rr", "lean_front", "lean_back"};
                std::string action = properties["action"].value<std::string>();
                if (!InList(action, kActions, sizeof(kActions) / sizeof(kActions[0]))) {
                    return std::unexpected("未知动作: " + action);
                }
                if (action == "stop") {
                    action = "hold";
                }
                if (!Request("/api/cmd?m=" + action)) {
                    return std::unexpected("蜘蛛无响应，检查地址 " + Url());
                }
                bool moving = (action == "walk" || action == "back" || action == "left" ||
                               action == "right");
                RestartAutoHold(moving);
                return std::string("蜘蛛已执行: ") + action;
            });

        mcp.AddTool(
            "self.spider.face",
            "让蜘蛛的屏幕显示表情。emotion 可选: happy wink angry cry cute relax focus laugh "
            "curious excited surprise sleepy shy",
            PropertyList({Property("emotion", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ToolResult {
                static const char* kEmotions[] = {
                    "happy", "wink", "angry", "cry", "cute", "relax", "focus", "laugh",
                    "curious", "excited", "surprise", "sleepy", "shy"};
                std::string emotion = properties["emotion"].value<std::string>();
                if (!InList(emotion, kEmotions, sizeof(kEmotions) / sizeof(kEmotions[0]))) {
                    return std::unexpected("未知表情: " + emotion);
                }
                if (!Request("/api/face?e=" + emotion)) {
                    return std::unexpected("蜘蛛无响应，检查地址 " + Url());
                }
                return std::string("蜘蛛表情: ") + emotion;
            });

        mcp.AddTool("self.spider.status", "读取蜘蛛当前状态(JSON)",
                    PropertyList(), [this](const PropertyList& properties) -> ToolResult {
                        std::string body;
                        if (!Request("/api/status", &body)) {
                            return std::unexpected("蜘蛛无响应，检查地址 " + Url());
                        }
                        return body;
                    });

        mcp.AddTool(
            "self.spider.set_url", "设置蜘蛛控制地址，例如 http://192.168.43.246",
            PropertyList({Property("url", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ToolResult {
                std::string url = TrimUrl(properties["url"].value<std::string>());
                if (url.rfind("http://", 0) != 0) {
                    return std::unexpected("地址必须以 http:// 开头");
                }
                settings_.SetString("url", url);
                return std::string("蜘蛛地址已设为 ") + url;
            });
    }
};

#endif  // SPIDER_CONTROLLER_H
