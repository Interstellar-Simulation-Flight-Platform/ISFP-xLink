#ifndef ISFP_BASE_H
#define ISFP_BASE_H

// 共享基础头: 仅放跨模块公共内容 (Windows/SDK 预备、共享数据结构、全局变量
// 声明、插件常量)。各模块的类声明放在与实现 .cpp 同名的头文件里
// (如 network_manager.h / mapping/csl_manager.h), 不再集中于此。

// Prevent Windows Socket API conflicts
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#ifndef _WINSOCKAPI_
#define _WINSOCKAPI_
#endif

#include <windows.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <queue>
#include <cmath>
#include <vector>
#include <deque>
#include <map>
#include <filesystem>

// X-Plane SDK Headers
#include "XPLMDataAccess.h"
#include "XPLMDefs.h"
#include "XPLMDisplay.h"
#include "XPLMInstance.h"
#include "XPLMMenus.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

#include <nlohmann/json.hpp>
using json = nlohmann::json;

#pragma comment(lib, "ws2_32.lib")

namespace ISFP {
    // Flight data structure
    struct FlightData {
        double latitude;
        double longitude;
        double altitude;
        double elevation;
        double pitch;
        double bank;
        double heading;
        double indicated_airspeed;
        double true_airspeed;
        double groundspeed;
        double vertical_speed;
        double altitude_msl;
        double altitude_agl;
        double mag_heading;
        double true_heading;
        int com1_freq;
        int com2_freq;
        int transponder;
        std::string squawk_mode; // "S"=未开启, "N"=已开启
        int gear_deploy;
        float flaps_ratio;
        float throttle_ratio;
        // 灯光模拟: 网络包可选携带 (FSD9/API 缺省不携带 -> 启发式推断,
        // 见 src/mapping/light_simulator.cpp)
        bool lights_known;   // 包内是否携带显式灯光开关
        bool lights_nav;     // 导航灯
        bool lights_taxi;    // 滑行灯
        bool lights_landing; // 着陆灯
        bool lights_beacon;  // 信标灯
        bool lights_strobe;  // 频闪灯
        bool on_ground;      // 包内 on_ground 字段 (FSD9/API 均携带)
        bool valid;
        double last_update_time; //本机steady-clock收包时间(秒),网络线程写入,用于CSL双样本插值
        std::string callsign;
        std::string aircraft; // 飞机模型名称（用于CSL映射）
        std::string aircraft_family; // 飞机机型家族（如A320、B738），来自JSON的_aircraft_family字段

        FlightData() : valid(false), last_update_time(0.0), on_ground(false),
            lights_known(false), lights_nav(false), lights_taxi(false),
            lights_landing(false), lights_beacon(false), lights_strobe(false) {}
    };

    // ATC / Controller data structure
    struct ATCData {
        std::string callsign;
        std::string frequency;     // e.g. "118.100"
        std::string controller_type; // e.g. "TWR", "APP", "CTR"
        double latitude  = 0.0;
        double longitude = 0.0;
        int rating = 0;
        bool valid = false;
    };

    // CSL Extern
    extern std::vector<FlightData> g_valid_players;
    extern std::mutex g_player_mutex;
    extern std::vector<FlightData> g_draw_players;
    extern std::mutex g_draw_mutex;
    extern std::atomic<bool> g_csl_log_enabled;

    // ATC / Controller data
    extern std::vector<ATCData> g_atc_list;
    extern std::mutex g_atc_mutex;

    // EFB Query Results (thread-safe)
    extern std::string g_efb_route_result;
    extern std::mutex g_efb_route_mutex;
    extern std::string g_efb_weather_result;
    extern std::mutex g_efb_weather_mutex;

    // Plugin version info
    constexpr const char* PLUGIN_NAME = "ISFP-xLink";
    constexpr const char* PLUGIN_SIGNATURE = "com.isfp.xlink";
    constexpr const char* PLUGIN_DESCRIPTION = "ISFP-xLink - X-Plane Native Plugin";
    constexpr int PLUGIN_VERSION = 10210;

    // Default server config - plugin acts as server
    constexpr const char* DEFAULT_HOST = "0.0.0.0";  // Listen on all interfaces
    constexpr int DEFAULT_PORT = 51001;
    constexpr int DATA_SEND_INTERVAL_MS = 500; // 2Hz data send frequency

    // MainThread
    enum class MainThreadTaskType {
        DESTROY_ALL_AIRCRAFT,
        CLEAR_PLAYER_DATA,
        DESTROY_AND_CLEAR
    };

    struct MainThreadTask {
        MainThreadTaskType type;
    };

    // Language
    enum class Language { EN, CN };
    extern Language g_language;

    // Hotkey binding
    struct HotkeyBinding {
        int vkey = 'I';       // Virtual key code
        bool ctrl = false;    // Ctrl modifier
        bool shift = true;    // Shift modifier
        bool alt = false;     // Alt modifier
    };
    extern HotkeyBinding g_hotkey;
    extern HotkeyBinding g_mouseyoke_hotkey;
    extern HotkeyBinding g_navdisplay_hotkey;

    // Sync menu checkmarks with current state
    void SyncMenuCheckmarks();

} // namespace ISFP

#endif // ISFP_BASE_H
