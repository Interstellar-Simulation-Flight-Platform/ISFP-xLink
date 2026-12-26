/*
 * ISFP-xLink - X-Plane Native Plugin
 * Native X-Plane plugin based on XPSDK430
 * Communicates with ISFP-Connect Python app via TCP
 */

 /*
 更新日志:
  - **v1.3.03 (2026-10-24)**:
  - 新增:功能:滑行指引系统
  - 新增:功能:滑行走廊光点指引(圆形OBJ灯珠+发光光晕,箭头/光点二选一,菜单Switch:CorridorStyle切换)
  - 新增:功能:机场平面地图
  - 新增:功能:地图点击规划滑行路线(A\*搜索apt.dat地面网络,世界内走廊+地图高亮显示)
  - 新增:功能:起飞滑行路线偏好(点击跑道附近自动启用,优先沿跑道方向长距离滑行,末端才切换滑行道)
  - 优化:功能:主滑行道随飞机位置选择-飞机靠跑道时沿贴跑道平行道长距离滑行,否则用第二根滑行道
  - 新增:功能:滑行路线支持从飞机后方生成(多起点评估,倒退滑行进入路线)
  - 修复:功能:CSL映射飞机移动时会出现瞬移
  - 修复:功能:滑行路线走廊从机头前方24m开始,避免渲染在机身下穿模进机舱
  - 优化:功能:滑行路线转弯区域合并为单段相切圆弧,消除转弯处的多余碎线段
  - 优化:功能:转弯圆弧半径提升至30m并允许回吞入口直线段,转弯平滑圆润,消除箭头90度跳变
  - 优化:功能:机场平面地图数据源切换为Geo.ISFP-cPak(优先插件目录Data,回退X-Plane根目录Data,不再解析apt.dat与tgx)
  - 新增:功能:GEO数据随插件部署(插件目录Data/Airport源文件+Data/Geo.ISFP-cPak运行时包)
  - 修复:功能:滑行路线转弯圆弧圆心选在外侧导致弧线绕反+折线回折(转角尖角/轨道交叉/箭头错位)
  - 修复:功能:滑行走廊冲过终点无限延长-近U形回头切点爆炸+远距离相交点无约束+尾巴反向回头三项修复
  - 修复:功能:走廊沿末段方向无限延伸-PoseAt按固定步长索引路线2m采样导致8倍越界外推,改为样本自带弧长+二分查找定位
  - 新增:功能:起飞模式推尾起始-路线从机尾方向生成时先沿机身纵轴直线倒退至滑行道,再以单段圆弧转入滑行道
  - 修复:功能:推尾直线与机身轴线对齐-机尾射线接近路网即拼接(不再要求与首段边精确相交),消除机尾侧向偏移
  - 修复:功能:推尾路径偏离机身轴线-原路线首段与机尾轴对齐时直接沿引导线行驳(不重规划),发散时机尾直线延伸至首个路网穿越点并将转弯弧烘焙进路线(地图与走廊一致)
  - 优化:功能:推尾直线延伸至机尾射线穿越的首个路网边(垂直到下方滑行道),在穿越点重新规划后续路线(两端点分别A*取最优),不再提前拐向侧向边
  - 修复:功能:滑行指引与nav_disp路径位置不符-圆弧拟合加保真度闸门(偏差≤2m),超限回退精确跟随nav_disp折线(曲线/大转角不再切角)
  - 升级:功能:适配新版GDE容器v3(ISFP-Geo-2026,分片RK+包裹CK+内联nonce+尾部HMAC-SHA256)，NavGeoPak重写并合入nav_display
  - 优化:功能:单机场驻留内存-移除多机场缓存，切换时销毁当前机场数据后按需解包提取下一个
  - 工具:新增tools/pack_geo.py(v3打包器，含新魔数)
  - 修复:GDE:导出过程打包进Backup/.orig.json/.saveN.json/的.bak备份文件-导出执行器过滤器与pack_geo.py同步加固
  - 修复:功能:主面板点X关闭后全部快捷键失效-ImGui帧停止后IsAnyItemActive/WantTextInput冻结为真,状态闸门改为仅面板可见时生效(三个热键轮询统一修复)
  - 修复:功能:快捷键点击后会反复触发
  - 修复:功能:窗口在隐藏状态下仍然被阻塞
  - **v1.2.10 (2026-08-22)**:
  - 修复:功能:MouseYoke开启后约5分钟失效
  - 修复:功能:MouseYoke热键切换逻辑反转
  - **v1.2.8 (2026-06-19)**:
  - 修复:功能:管制员信息不显示
  - **v1.2.7 (2026-06-19)**:
  - 修复:功能:首次启动游戏快捷键不生效
  - **v1.2.6 (2026-06-13)**:
  - 修复:功能:同一个ISFP-Connect重复连接导致连接失败
  - 修复:功能:获取的COM1/COM2数值错误
  - 修复:功能:获取的Squawk模式错误
  - **v1.2.3 (2026-06-06)**:
  - 新增:功能:UI面板
  - 修复:功能:多客户端连接时游戏卡死
  - 修复:功能:飞机轨迹预测修复为10s
  - 修复:功能:CSL映射所有支持的飞机(CSL映射包)
  - **v1.1.2 (2026-05-17)**:
  - 修复:功能:CSL映射其他飞机(插件端)
  - 修复:功能:当断开FSD连接后仍然显示机组标牌
 - **v1.1.0 (2026-05-16)**:
  - 新增:功能:CSL映射(目前所有飞机均映射为A319)。
  - 新增:UI:菜单插件功能控制面板,支持控制FSD/CSL状态。
- **v1.0.0 (2026-05-10)**:
  - 首发正式版本，支持 X-Plane 全版本连飞接入、完整 FSD 协议适配、模拟器内置菜单管理全套插件能力。
*/

#include "isfp_base.h"
#include "config_manager.h"
#include "network_manager.h"
#include "simulator_data_manager.h"
#include "mapping/csl_manager.h"
#include "mapping/wakeflow.h"
#include "mapping/light_simulator.h"
#include "imgui_manager.h"
#include "mouse_yoke.h"
#include "nav_display.h"
#include "taxi_nav.h"
#include "utils.h"
#include "logger.h"
#include "XPLMMenus.h"
#include "XPLMPlugin.h"
#include <XPLMDisplay.h>
#include "XPLMGraphics.h"
#include "XPLMUtilities.h"
#include "XPLMNavigation.h"
#include <cstdio>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <vector>
#include <fstream>

// Draw callback state
static bool g_draw_callback_registered = false;
static XPLMDataRef g_mat_world = nullptr;
static XPLMDataRef g_mat_proj = nullptr;
static XPLMDataRef g_viewport = nullptr;
static XPLMDataRef g_screen_h = nullptr;

// Forward declarations
void RenderLabels();
static int DrawCallback(XPLMDrawingPhase inPhase, int inIsBefore, void* inRefcon);

// Forward declaration for flight loop callback
static float FlightLoopCallback(float inElapsedSinceLastCall, 
                                 float inElapsedTimeSinceLastFlightLoop, 
                                 int inCounter, 
                                 void* inRef);

// Forward declaration for per-frame CSL interpolation loop
static float CSLFrameLoopCallback(float inElapsedSinceLastCall,
                                  float inElapsedTimeSinceLastFlightLoop,
                                  int inCounter,
                                  void* inRef);

namespace ISFP {
	class CSLAircraft;

    NetworkManager* g_network = nullptr;
    DataRefManager* g_datarefs = nullptr;
    CSLManager* g_csl = nullptr;

    // ATC / Controller data
    std::vector<ATCData> g_atc_list;
    std::mutex g_atc_mutex;

    // Plugin state
    static std::atomic<bool> g_plugin_enabled{false};
    static XPLMFlightLoopID g_flight_loop_id = nullptr;
    static XPLMFlightLoopID g_csl_frame_loop_id = nullptr;

    // Configuration
    static std::string g_host = DEFAULT_HOST;
    int g_port = DEFAULT_PORT;

    // MenuHandler
    static XPLMMenuID g_Menu ;
    static int g_FirstMenu;
    static XPLMMenuID g_SecondMenu;

    //FSD Socket Activate
    std::atomic<bool> g_fsd_enabled = true;

    //CSL Activate
    std::atomic<bool> g_csl_enabled = true;

    //CSL Log Activate
    std::atomic<bool> g_csl_log_enabled{false};

    // Language
    Language g_language = Language::CN;

    // Hotkey
    // NOTE: All global hotkey polling lives in ImGuiManager::Render()
    // (CheckGlobalHotkey / CheckGlobalMouseRollerHotkey /
    // CheckGlobalNavDisplayHotkey). Do not poll them from the flight loop as
    // well — two independent edge detectors toggle a feature twice per press.
    HotkeyBinding g_hotkey;
    HotkeyBinding g_mouseyoke_hotkey;

    //CSL Config
    std::vector<FlightData> g_valid_players;
    std::mutex g_player_mutex;
    std::vector<FlightData> g_draw_players;
    std::mutex g_draw_mutex;

    // EFB Query Results
    std::string g_efb_route_result;
    std::mutex g_efb_route_mutex;
    std::string g_efb_weather_result;
    std::mutex g_efb_weather_mutex;

    // ImGui Manager (declared in imgui_manager.h, defined here)
    ImGuiManager* g_imgui = nullptr;

    // Mouse Yoke Manager
    MouseYokeManager* g_mouseyoke = nullptr;
    std::atomic<bool> g_mouseyoke_enabled{false};

    // Nav Display Manager (defined in nav_display.cpp)
    HotkeyBinding g_navdisplay_hotkey; // default unbound, loaded from config

    // Taxi guidance corridor (TaxiNav): the pointer g_taxi_nav is defined in
    // taxi_nav.cpp and declared extern in taxi_nav.h (included above)

} // namespace ISFP

using namespace ISFP;

// Reload counter — incremented on every XPluginStart.
// Used by RenderLabels() to detect stale static state across reloads.
static int g_plugin_reload_count = 0;

// ==================== Sync Menu Checkmarks ====================
void ISFP::SyncMenuCheckmarks() {
        if (!g_SecondMenu) return;
        XPLMCheckMenuItem(g_SecondMenu, 0,
            (g_imgui && g_imgui->IsVisible()) ? xplm_Menu_Checked : xplm_Menu_NoCheck);
        XPLMCheckMenuItem(g_SecondMenu, 1,
            g_fsd_enabled ? xplm_Menu_Checked : xplm_Menu_NoCheck);
        XPLMCheckMenuItem(g_SecondMenu, 2,
            g_csl_enabled ? xplm_Menu_Checked : xplm_Menu_NoCheck);
        XPLMCheckMenuItem(g_SecondMenu, 3,
            g_csl_log_enabled ? xplm_Menu_Checked : xplm_Menu_NoCheck);
    }

// ==================== X-Plane Plugin MenuHandler ====================

void MenuHandler(void *inMenuRef, void *inItemRef)
{
    int cmd = (int)(intptr_t)inItemRef;
    switch (cmd)
    {
    case 0:
        // Show/Hide UI: immediate toggle
        if (g_imgui) {
            g_imgui->ToggleVisibility();
        }
        XPLMCheckMenuItem(g_SecondMenu, 0,
            (g_imgui && g_imgui->IsVisible()) ? xplm_Menu_Checked : xplm_Menu_NoCheck);
        SyncMenuCheckmarks();
        break;
    case 1:
        g_fsd_enabled = !g_fsd_enabled;
        if (!g_fsd_enabled && g_network) {
            g_network->StopServer();
            Logger::Main("ISFP-xLink:Menu:FSD服务已关闭\n");
        }
        else if (g_fsd_enabled && g_network) {
            g_network->StartServer(g_port);
            Logger::Main("ISFP-xLink:Menu:FSD服务已启用\n");
        }
        SyncMenuCheckmarks();
        if (g_config) { g_config->SetBool("plugin.fsd.enabled", g_fsd_enabled.load()); g_config->Save(); }
        break;
    case 2:
        g_csl_enabled = !g_csl_enabled;
        if (!g_csl_enabled) {
            g_csl->Stop();
            Logger::Main("ISFP-xLink:Menu:CSL模型已关闭\n");
        }
        else if (g_csl_enabled) {
            g_csl->Start();
            Logger::Main("ISFP-xLink:Menu:CSL模型已启用\n");
        }
        SyncMenuCheckmarks();
        if (g_config) { g_config->SetBool("plugin.csl.enabled", g_csl_enabled.load()); g_config->Save(); }
        break;
    case 3:
        g_csl_log_enabled = !g_csl_log_enabled;
        Logger::SetEnabled(g_csl_log_enabled.load());
        Logger::Main(g_csl_log_enabled ?
            "ISFP-xLink:Menu:Log_Enabled\n" :
            "ISFP-xLink:Menu:Log_Disabled\n");
        SyncMenuCheckmarks();
        if (g_config) { g_config->SetBool("plugin.csl.log_enabled", g_csl_log_enabled.load()); g_config->Save(); }
        break;
    case 4:
        XPLMReloadPlugins();
        Logger::Main("ISFP-xLink:Menu:Reloaded all plugins\n");
        break;
    default:
        break;
    }
}

// ==================== X-Plane Plugin Draw Callbacks ====================
// Draw labels before X-Plane's window layer
static int DrawCallback(XPLMDrawingPhase inPhase, int inIsBefore, void* inRefcon)
{
    if (inPhase == xplm_Phase_Window && inIsBefore)
    {
        RenderLabels();
    }
    return 1;
}

// Render ImGui after X-Plane's window layer (using SEH to catch any crashes)
static int DrawCallbackImGui(XPLMDrawingPhase inPhase, int inIsBefore, void* inRefcon)
{
    if (inPhase == xplm_Phase_Window && !inIsBefore)
    {
        if (g_imgui) {
            g_imgui->Render();
        }
    }
    return 1;
}

// ==================== X-Plane Plugin Entry Points ====================

// Actual initialization logic — called from XPluginStart's SEH wrapper.
// Kept separate to avoid C2712 (__try with C++ object unwinding).
static int DoXPluginStart(char* outName, char* outSig, char* outDesc) {
    strcpy(outName, PLUGIN_NAME);
    strcpy(outSig, PLUGIN_SIGNATURE);
    strcpy(outDesc, PLUGIN_DESCRIPTION);

    ++g_plugin_reload_count;

    {
        char xp_root[512] = {};
        XPLMGetSystemPath(xp_root);
        std::string logs_dir = std::string(xp_root) + "Resources\\plugins\\ISFP_xLink\\logs";
        // enabled=true: 本次加载清理旧日志并立即开始记录 (阶段标记可见)
        Logger::Init(logs_dir, true);
    }
    XPLMDebugString("ISFP-xLink:Start:Logger init done\n");

    Logger::Main("ISFP-xLink:Start:0/9 XPluginStart entered\n");
    Logger::Stage(1, "插件启动");
    XPLMDebugString("ISFP-xLink:Start:0/9 entered\n");
    
    g_Menu = XPLMFindPluginsMenu();
    g_FirstMenu = XPLMAppendMenuItem(g_Menu, "ISFP-xLink", nullptr, 0);
    g_SecondMenu = XPLMCreateMenu("ISFP-xLink", g_Menu, g_FirstMenu, MenuHandler, nullptr);
    int Secret0 = XPLMAppendMenuItem(g_SecondMenu, "Show/Hide UI", reinterpret_cast<void*>(0), 0);
    int Secret1 = XPLMAppendMenuItem(g_SecondMenu, "Enable:FSD", reinterpret_cast<void*>(1), 0);
    int Secret2 = XPLMAppendMenuItem(g_SecondMenu, "Enable:CSL", reinterpret_cast<void*>(2), 0);
    int Secret3 = XPLMAppendMenuItem(g_SecondMenu, "Enable:Log", reinterpret_cast<void*>(3), 0);
    int Secret4 = XPLMAppendMenuItem(g_SecondMenu, "*Reload All Plugins", reinterpret_cast<void*>(4), 0);
    XPLMCheckMenuItem(g_SecondMenu, 0, g_imgui && g_imgui->IsVisible() ? xplm_Menu_Checked : xplm_Menu_NoCheck);
    XPLMCheckMenuItem(g_SecondMenu, 1, g_fsd_enabled ? xplm_Menu_Checked : xplm_Menu_NoCheck);
    XPLMCheckMenuItem(g_SecondMenu, 2, g_csl_enabled ? xplm_Menu_Checked : xplm_Menu_NoCheck);
    XPLMCheckMenuItem(g_SecondMenu, 3, g_csl_log_enabled ? xplm_Menu_Checked : xplm_Menu_NoCheck);
    XPLMDebugString("ISFP-xLink:Start:1/9 Menu created\n");

    g_network = new NetworkManager();
    g_datarefs = new DataRefManager();
    g_csl = new CSLManager();
    XPLMDebugString("ISFP-xLink:Start:2-3/9 Managers created\n");

    
    
    if (!g_datarefs->Initialize()) {
        XPLMDebugString("ISFP-xLink:Start:FAIL DataRef::Initialize\n");
        return 0;
    }
    XPLMDebugString("ISFP-xLink:Start:4/9 DataRef initialized\n");
    
    if (!g_network->Initialize()) {
        XPLMDebugString("ISFP-xLink:Start:FAIL Network::Initialize\n");
        delete g_datarefs;
        delete g_network;
        return 0;
    }
    XPLMDebugString("ISFP-xLink:Start:5/9 Network initialized\n");

    if (!g_csl->Initialize()) {
        XPLMDebugString("ISFP-xLink:Start:FAIL CSL::Initialize\n");
        return 0;
    }
    XPLMDebugString("ISFP-xLink:Start:6/9 CSL initialized\n");

    g_config = new ConfigManager();
    g_config->Load();
    {
        std::string lang = g_config->GetString("ui.language", "CN");
        g_language = (lang == "CN") ? Language::CN : Language::EN;
        g_fsd_enabled         = g_config->GetBool("plugin.fsd.enabled", true);
        g_csl_enabled         = g_config->GetBool("plugin.csl.enabled", true);
        g_mouseyoke_enabled   = g_config->GetBool("plugin.mouseyoke.hidden", false);
        // NavDisplay 暂时整体禁用: 不读取配置, 恒为关闭
        g_navdisplay_enabled  = false;
        g_csl_log_enabled     = g_config->GetBool("plugin.csl.log_enabled", false);
        g_hotkey.vkey  = g_config->GetInt("hotkey.toggle_ui.vkey", 'I');
        g_hotkey.ctrl  = g_config->GetBool("hotkey.toggle_ui.ctrl", false);
        g_hotkey.shift = g_config->GetBool("hotkey.toggle_ui.shift", true);
        g_hotkey.alt   = g_config->GetBool("hotkey.toggle_ui.alt", false);
        g_mouseyoke_hotkey.vkey  = g_config->GetInt("hotkey.mouseyoke.vkey", 0);
        g_mouseyoke_hotkey.ctrl  = g_config->GetBool("hotkey.mouseyoke.ctrl", false);
        g_mouseyoke_hotkey.shift = g_config->GetBool("hotkey.mouseyoke.shift", false);
        g_mouseyoke_hotkey.alt   = g_config->GetBool("hotkey.mouseyoke.alt", false);
        // 导航显示快捷键临时停用: 固定为空, 不读取配置
        g_navdisplay_hotkey.vkey  = 0;
        g_navdisplay_hotkey.ctrl  = false;
        g_navdisplay_hotkey.shift = false;
        g_navdisplay_hotkey.alt   = false;
    }
    Logger::SetEnabled(g_csl_log_enabled.load());
    SyncMenuCheckmarks();
    XPLMDebugString("ISFP-xLink:Start:7/9 Config loaded\n");

    g_imgui = new ImGuiManager();
    if (!g_imgui->Initialize()) {
        XPLMDebugString("ISFP-xLink:Start:FAIL ImGui::Initialize\n");
        delete g_imgui;
        g_imgui = nullptr;
    } else {
        g_imgui->SetVisible(!g_imgui->GetHideOnStartup());
    }
    g_mouseyoke = new MouseYokeManager();
    if (g_mouseyoke->Initialize()) {
        if (g_mouseyoke_enabled.load()) g_mouseyoke->SetHidden(true);
    } else {
        XPLMDebugString("ISFP-xLink:Start:FAIL MouseYoke::Initialize\n");
        delete g_mouseyoke;
        g_mouseyoke = nullptr;
    }
    XPLMDebugString("ISFP-xLink:Start:8/9 ImGui+MouseYoke done\n");

    // NavDisplay 暂时整体禁用: 不创建/初始化, 不加载 Geo 数据, 不注册窗口
    g_navdisplay = nullptr;
    g_taxi_nav = new TaxiNav();
    if (!g_taxi_nav->Initialize()) {
        XPLMDebugString("ISFP-xLink:Start:FAIL TaxiNav::Initialize\n");
        delete g_taxi_nav;
        g_taxi_nav = nullptr;
    }

    XPLMCreateFlightLoop_t flightLoop = {0};
    flightLoop.structSize       = sizeof(XPLMCreateFlightLoop_t);
    flightLoop.phase            = xplm_FlightLoop_Phase_AfterFlightModel;
    flightLoop.callbackFunc     = FlightLoopCallback;
    flightLoop.refcon           = nullptr;
    g_flight_loop_id = XPLMCreateFlightLoop(&flightLoop);
    if (g_flight_loop_id) XPLMScheduleFlightLoop(g_flight_loop_id, 0.1f, 1);

    // CSL 位置插值用独立每帧循环: 位置更新与渲染同频, 其余逻辑仍在 10Hz 主循环
    XPLMCreateFlightLoop_t frameLoop = {0};
    frameLoop.structSize   = sizeof(XPLMCreateFlightLoop_t);
    frameLoop.phase        = xplm_FlightLoop_Phase_AfterFlightModel;
    frameLoop.callbackFunc = CSLFrameLoopCallback;
    frameLoop.refcon       = nullptr;
    g_csl_frame_loop_id = XPLMCreateFlightLoop(&frameLoop);
    if (g_csl_frame_loop_id) XPLMScheduleFlightLoop(g_csl_frame_loop_id, -1.0f, 1);

    if (g_network) g_network->StartServer(g_port);
    if (g_csl) g_csl->Start();
    XPLMDebugString("ISFP-xLink:Start:9/9 FlightLoop+Server+CSL done\n");

    XPLMRegisterDrawCallback(DrawCallback, xplm_Phase_Window, 1, nullptr);
    XPLMRegisterDrawCallback(DrawCallbackImGui, xplm_Phase_Window, 0, nullptr);
    g_draw_callback_registered = true;
    XPLMDebugString("ISFP-xLink:Start:Draw callbacks registered\n");

    Logger::Main("ISFP-xLink:Plugin:插件启动成功\n");
    return 1;
}

PLUGIN_API int XPluginStart(char* outName, char* outSig, char* outDesc) {
#pragma warning(push)
#pragma warning(disable: 2712)
    __try {
        return DoXPluginStart(outName, outSig, outDesc);
    }
    __except (EXCEPTION_EXECUTE_HANDLER) {
        XPLMDebugString("ISFP-xLink:Start:CRASH in XPluginStart! Returning 0\n");
        return 0;
    }
#pragma warning(pop)
}

PLUGIN_API void XPluginStop(void) {
    XPLMDebugString("ISFP-xLink:Stop:ENTER XPluginStop\n");

    // Mark plugin as disabled first to stop flight loop callbacks immediately
    g_plugin_enabled = false;

#pragma warning(push)
#pragma warning(disable: 2712)
    __try {
        if (g_flight_loop_id) {
            XPLMDestroyFlightLoop(g_flight_loop_id);
            g_flight_loop_id = nullptr;
        }
        if (g_csl_frame_loop_id) {
            XPLMDestroyFlightLoop(g_csl_frame_loop_id);
            g_csl_frame_loop_id = nullptr;
        }
        if(g_draw_callback_registered)
        {
            XPLMUnregisterDrawCallback(DrawCallback, xplm_Phase_Window, 1, nullptr);
            XPLMUnregisterDrawCallback(DrawCallbackImGui, xplm_Phase_Window, 0, nullptr);
            g_draw_callback_registered = false;
        }
        if (g_SecondMenu) {
            XPLMDestroyMenu(g_SecondMenu);
            g_SecondMenu = nullptr;
        }
        if (g_imgui)
        {
            g_imgui->Shutdown();
            delete g_imgui;
            g_imgui = nullptr;
        }
        if (g_navdisplay) {
            g_navdisplay->Shutdown();
            delete g_navdisplay;
            g_navdisplay = nullptr;
        }
        if (g_taxi_nav) {
            g_taxi_nav->Shutdown();
            delete g_taxi_nav;
            g_taxi_nav = nullptr;
        }
        if (g_mouseyoke) {
            g_mouseyoke->Shutdown();
            delete g_mouseyoke;
            g_mouseyoke = nullptr;
        }
        if (g_network) {
            g_network->Shutdown();
            delete g_network;
            g_network = nullptr;
        }
        if (g_csl)
        {
            g_csl->Stop();
            g_csl->Shutdown();
            delete g_csl;
            g_csl = nullptr;
        }
        if (g_datarefs) {
            g_datarefs->Shutdown();
            delete g_datarefs;
            g_datarefs = nullptr;
        }
    }
    __except (EXCEPTION_EXECUTE_HANDLER) {
        XPLMDebugString("ISFP-xLink:Stop:CRASH in cleanup block\n");
        g_flight_loop_id = nullptr;
        g_csl_frame_loop_id = nullptr;
        g_imgui = nullptr;
        g_navdisplay = nullptr;
        g_taxi_nav = nullptr;
        g_mouseyoke = nullptr;
        g_network = nullptr;
        g_csl = nullptr;
        g_datarefs = nullptr;
    }
#pragma warning(pop)

#pragma warning(push)
#pragma warning(disable: 2712)
    __try {
        if (g_config) {
            g_config->Save();
            delete g_config;
            g_config = nullptr;
        }
    }
    __except (EXCEPTION_EXECUTE_HANDLER) {
        XPLMDebugString("ISFP-xLink:Stop:CRASH in ConfigManager\n");
        g_config = nullptr;
    }
#pragma warning(pop)

#pragma warning(push)
#pragma warning(disable: 2712)
    __try {
        Logger::Main("ISFP-xLink:Plugin:插件已停止\n");
        Logger::Stage(4, "插件停止");
        Logger::FlushAll();
        Logger::Shutdown();
    }
    __except (EXCEPTION_EXECUTE_HANDLER) {
        XPLMDebugString("ISFP-xLink:Stop:CRASH in Logger shutdown\n");
    }
#pragma warning(pop)

    XPLMDebugString("ISFP-xLink:Stop:EXIT XPluginStop\n");
}

PLUGIN_API int XPluginEnable(void) {
    Logger::Stage(2, "插件启用");
    Logger::Main("ISFP-xLink:Plugin:插件正在启用...\n");

    g_plugin_enabled = true;

    // Flight loop may have been paused while the plugin was disabled
    if (g_flight_loop_id)
    {
        XPLMScheduleFlightLoop(g_flight_loop_id, 0.1f, 1);
    }
    if (g_csl_frame_loop_id)
    {
        XPLMScheduleFlightLoop(g_csl_frame_loop_id, -1.0f, 1);
    }

    // XPluginDisable() stopped the TCP server, so it must be restarted here.
    // Otherwise the UI/menu would still report FSD as enabled while nothing
    // is listening and the client can never reconnect.
    if (g_fsd_enabled.load() && g_network) {
        g_network->StartServer(g_port);
        Logger::Main("ISFP-xLink:Plugin:FSD服务已重新启动\n");
    }

    Logger::Main("ISFP-xLink:Plugin:插件已启用\n");
    return 1;
}

PLUGIN_API void XPluginDisable(void) {
    Logger::Stage(3, "插件停用");
    XPLMDebugString("ISFP-xLink:Disable:ENTER\n");
    g_plugin_enabled = false;
    if (g_network) {
        g_network->StopServer();
    }
    XPLMDebugString("ISFP-xLink:Disable:EXIT\n");
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID inFrom, int inMsg, void* inParam) {
    // Handle messages from X-Plane
    switch (inMsg) {
        case XPLM_MSG_PLANE_LOADED:
            Logger::Main("ISFP-xLink:Plugin:飞机已加载\n");
            break;
            
        case XPLM_MSG_AIRPORT_LOADED:
            Logger::Main("ISFP-xLink:Plugin:机场已加载\n");
            break;
            
        case XPLM_MSG_SCENERY_LOADED:
            Logger::Main("ISFP-xLink:Plugin:地景已加载\n");
            break;
    }
}

// ==================== Flight Loop Callback ====================
static float FlightLoopCallback(float inElapsedSinceLastCall, 
                                 float inElapsedTimeSinceLastFlightLoop, 
                                 int inCounter, 
                                 void* inRef) {

    // Safety: check plugin state FIRST before any access (avoids crash during reload)
    if (!g_plugin_enabled.load()) {
        return 0.1f;
    }

    // ---- Global hotkeys ----
    // UI / MouseYoke / NavDisplay hotkeys are polled ONLY in
    // ImGuiManager::Render() via CheckGlobalHotkey(),
    // CheckGlobalMouseRollerHotkey() and CheckGlobalNavDisplayHotkey().
    // Polling them here in parallel with the render path was the root cause
    // of "one press toggles twice" (each poller keeps its own edge state).
    // ---- End global hotkeys ----

    // Keep the yoke indicator hidden
    // X-Plane may reset eq_pfc_yoke periodically, so re-assert every frame
    if (g_mouseyoke && g_mouseyoke_enabled.load()) {
        g_mouseyoke->Apply();
    }

    // Nav display: auto-detect nearest airport every ~5s and load its data.
    // Runs regardless of window visibility so data is ready as soon as
    // the user opens the nav display.
    if (g_navdisplay && g_datarefs) {
        static XPLMDataRef dr_lat = XPLMFindDataRef("sim/flightmodel/position/latitude");
        static XPLMDataRef dr_lon = XPLMFindDataRef("sim/flightmodel/position/longitude");
        if (dr_lat && dr_lon) {
            // Frame-count throttle (~0.1s per loop -> 50 frames = 5s).
            // Starts ready so the first check runs immediately on launch.
            static int detect_counter = 50;
            static std::string s_last_detect_icao;   // 上次记录的机场, 同机场不重复打日志
            static bool s_locked_logged = false;
            static bool s_none_logged = false;
            if (++detect_counter >= 50) {
                detect_counter = 0;
                // The user manually selected an airport — don't override it
                if (g_navdisplay->IsManualIcaoLocked()) {
                    if (!s_locked_logged) {
                        s_locked_logged = true;
                        Logger::Main("ISFP-xLink:NavDisplay:手动锁定,跳过自动切换\n");
                    }
                } else {
                    s_locked_logged = false;
                    float lat = static_cast<float>(XPLMGetDatad(dr_lat));
                    float lon = static_cast<float>(XPLMGetDatad(dr_lon));
                    // Aircraft position may not be valid on the very first
                    // frames; retry next frame instead of waiting 5s
                    if (lat > -0.5f && lat < 0.5f && lon > -0.5f && lon < 0.5f) {
                        detect_counter = 49;
                    } else {
                        XPLMNavRef nav = XPLMFindNavAid(nullptr, nullptr, &lat, &lon, nullptr, xplm_Nav_Airport);
                        if (nav != XPLM_NAV_NOT_FOUND) {
                            char icao_buf[32] = { 0 };
                            XPLMGetNavAidInfo(nav, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                                              icao_buf, nullptr, nullptr);
                            if (icao_buf[0]) {
                                s_none_logged = false;
                                // 每 5s 检测一次: 同一机场只记一次日志
                                if (s_last_detect_icao != icao_buf) {
                                    s_last_detect_icao = icao_buf;
                                    Logger::Main((std::string)"ISFP-xLink:NavDisplay:检测到最近机场: " + icao_buf + "\n");
                                }
                                g_navdisplay->RequestAirport(icao_buf);
                            }
                        } else if (!s_none_logged) {
                            s_none_logged = true;
                            Logger::Main("ISFP-xLink:NavDisplay:附近未找到机场\n");
                        }
                    }
                }
            }
        }
    }

    if (!g_network || !g_datarefs) {
        return 0.1f;
    }

    if (!g_fsd_enabled) {
        return 0.1f;
    }

    // Get flight data
    FlightData data = g_datarefs->GetFlightData();
    
    // Send data to connected client
    if (data.valid && g_network->IsClientConnected()) {
        g_network->SendData(data);
    }

    // Re-check plugin state (may have changed during SendData)
    if (!g_plugin_enabled.load() || !g_network || !g_datarefs) {
        return 0.1f;
    }

    // CSL渲染:双样本插值(按呼号配对,Hermite路径平滑,渲染时钟滞后一个更新周期)
    if (!g_fsd_enabled || !g_csl || !g_csl_enabled) {
        return 0.1f;
    }

    std::vector<ISFP::FlightData> current_players;
    {
        std::lock_guard<std::mutex> lock(ISFP::g_player_mutex);
        current_players = ISFP::g_valid_players;
    }

    const double now_s = ISFP::SteadyNowSeconds();
    g_csl->UpdatePlayerSamples(current_players, now_s);

    // 位置插值由 CSLFrameLoopCallback 每帧执行, 本循环只负责 10Hz 样本处理

    // Return next callback interval (seconds) - 10Hz = 0.1s
    return 0.1f;
}

// ==================== CSL Frame Loop Callback ====================
// 作用: 每帧执行 CSL 插值并推送实例位置, 位置更新与渲染同频 (60FPS)
// 调用时机: X-Plane 每帧飞行模型之后 (调度间隔 -1f 表示下一帧继续调用)
static float CSLFrameLoopCallback(float inElapsedSinceLastCall,
                                  float inElapsedTimeSinceLastFlightLoop,
                                  int inCounter,
                                  void* inRef) {
    if (!g_plugin_enabled.load()) return -1.0f;
    if (!g_fsd_enabled || !g_csl || !g_csl_enabled) return -1.0f;

    g_csl->TickInterpolation(ISFP::SteadyNowSeconds());
    return -1.0f;
}

// ===================== Labels Drawing =====================
void RenderLabels()
{
    // Logger::Main("ISFP-xLink:Render:开始执行标签绘制\n");

    if (!g_plugin_enabled) {
        Logger::Main("ISFP-xLink:Render:插件未启用，退出绘制\n");
        return;
    }

    // Initialize datarefs on first call (and re-init after each reload)
    static int s_last_reload_count = -1;
    static XPLMDataRef s_world_matrix = nullptr;
    static XPLMDataRef s_proj_matrix = nullptr;
    static XPLMDataRef s_viewport = nullptr;

    if (s_last_reload_count != g_plugin_reload_count) {
        s_world_matrix = XPLMFindDataRef("sim/graphics/view/world_matrix");
        s_proj_matrix = XPLMFindDataRef("sim/graphics/view/projection_matrix");
        s_viewport = XPLMFindDataRef("sim/graphics/view/viewport");
        s_last_reload_count = g_plugin_reload_count;
    }

    if (!s_world_matrix || !s_proj_matrix || !s_viewport) {
        Logger::Main("ISFP-xLink:Render:矩阵数据引用初始化失败\n");
        return;
    }

    // Get matrices and viewport
    float world_mat[16], proj_mat[16];
    int viewport[4];
    XPLMGetDatavf(s_world_matrix, world_mat, 0, 16);
    XPLMGetDatavf(s_proj_matrix, proj_mat, 0, 16);
    XPLMGetDatavi(s_viewport, viewport, 0, 4);

    // Draw state setup
    XPLMSetGraphicsState(0, 0, 0, 1, 1, 0, 0);
    float color[] = { 0.2f, 1.0f, 0.2f };

    // Get player data for drawing
    std::vector<ISFP::FlightData> players;
    {
        std::lock_guard<std::mutex> lock(g_draw_mutex);
        players = g_draw_players;
    }

    char log_buf[256];
    snprintf(log_buf, sizeof(log_buf), "ISFP-xLink:Render:读取到飞机数量：%zu\n", players.size());
    // Logger::Main(log_buf);

    for (auto& ac : players)
    {
        if (!ac.valid || ac.callsign.empty()) continue;

        // 标签高度修正
        double world_x, world_y, world_z;
        double plane_alt_m = ac.altitude_msl; // 高度字段已是米
        XPLMWorldToLocal(ac.latitude, ac.longitude, plane_alt_m, &world_x, &world_y, &world_z);
        world_y += 10.0; // 飞机头顶偏移15米

        // 矩阵乘法：3D→裁剪空间
        float vec[4] = { (float)world_x, (float)world_y, (float)world_z, 1.0f };
        float view[4];
        for (int i = 0; i < 4; ++i) {
            view[i] = vec[0] * world_mat[i] + vec[1] * world_mat[i+4] + vec[2] * world_mat[i+8] + vec[3] * world_mat[i+12];
        }

        float clip[4];
        for (int i = 0; i < 4; ++i) {
            clip[i] = view[0] * proj_mat[i] + view[1] * proj_mat[i+4] + view[2] * proj_mat[i+8] + view[3] * proj_mat[i+12];
        }

        // 齐次除法：裁剪空间→NDC坐标
        if (clip[3] <= 0) continue;
        float ndc_x = clip[0] / clip[3];
        float ndc_y = clip[1] / clip[3];
        float ndc_z = clip[2] / clip[3];

        // 绘制在可视范围内的飞机
        if (ndc_x < -1 || ndc_x > 1 || ndc_y < -1 || ndc_y > 1 || ndc_z < -1 || ndc_z > 1) continue;

        int screen_x = static_cast<int>(viewport[0] + (ndc_x + 1.0f) * viewport[2] / 2.0f);
        int screen_y = static_cast<int>(viewport[1] + (ndc_y + 1.0f) * viewport[3] / 2.0f);

        // Text Alignment: Centered
        int text_width = static_cast<int>(ac.callsign.size()) * 8;
        screen_x -= text_width / 2;

        // Draw Callsign
        XPLMDrawString(color, screen_x, screen_y, (char*)ac.callsign.c_str(), nullptr, xplmFont_Proportional);
        snprintf(log_buf, sizeof(log_buf), "ISFP-xLink:Render:绘制呼号：%s 坐标：(%d, %d)\n", ac.callsign.c_str(), screen_x, screen_y);
        // Logger::Main(log_buf);
    }

    // Default state restore
    XPLMSetGraphicsState(0, 0, 0, 0, 1, 1, 0);
    // Logger::Main("ISFP-xLink:Render:标签绘制执行完毕\n");
}
