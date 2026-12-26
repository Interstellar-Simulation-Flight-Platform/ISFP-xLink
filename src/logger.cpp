#include "logger.h"
#include <ctime>
#include <sstream>
#include <iomanip>
#include <sys/stat.h>
#include <direct.h>

std::ofstream Logger::s_network;
std::ofstream Logger::s_imgui;
std::ofstream Logger::s_csl;
std::ofstream Logger::s_main;
std::mutex    Logger::s_mutex;
bool          Logger::s_initialized = false;
bool          Logger::s_enabled = false;
std::string   Logger::s_logs_dir;

static std::string Timestamp() {
    time_t now = time(nullptr);
    struct tm t;
    localtime_s(&t, &now);
    char buf[32];
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", t.tm_hour, t.tm_min, t.tm_sec);
    return buf;
}

void Logger::Init(const std::string& logs_dir, bool enabled) {
    std::lock_guard<std::mutex> lock(s_mutex);
    // 每次插件加载都会走到这里: 关闭残留句柄并清理旧日志, 从全新记录开始
    s_network.close();
    s_imgui.close();
    s_csl.close();
    s_main.close();
    s_logs_dir = logs_dir;
    s_initialized = false;
    if (!enabled) {
        s_enabled = false;
        remove((s_logs_dir + "/Network.log").c_str());
        remove((s_logs_dir + "/ImGui.log").c_str());
        remove((s_logs_dir + "/CSL.log").c_str());
        remove((s_logs_dir + "/Main.log").c_str());
        _rmdir(s_logs_dir.c_str());
        return;
    }
    s_enabled = true;
    _mkdir(s_logs_dir.c_str());
    // trunc 模式: 本次加载的日志从零开始
    s_network.open(s_logs_dir + "/Network.log", std::ios::trunc);
    s_imgui.open(s_logs_dir + "/ImGui.log", std::ios::trunc);
    s_csl.open(s_logs_dir + "/CSL.log", std::ios::trunc);
    s_main.open(s_logs_dir + "/Main.log", std::ios::trunc);
    s_initialized = true;
}

void Logger::Shutdown() {
    FlushAll();
    s_network.close();
    s_imgui.close();
    s_csl.close();
    s_main.close();
    s_initialized = false;
    s_enabled = false;
}

void Logger::SetEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (enabled == s_enabled) return;
    s_enabled = enabled;

    if (!enabled) {
        // Close files, delete them, remove directory
        s_network.close();
        s_imgui.close();
        s_csl.close();
        s_main.close();
        remove((s_logs_dir + "/Network.log").c_str());
        remove((s_logs_dir + "/ImGui.log").c_str());
        remove((s_logs_dir + "/CSL.log").c_str());
        remove((s_logs_dir + "/Main.log").c_str());
        _rmdir(s_logs_dir.c_str());
        s_initialized = false;
    }
    // When re-enabling, files will be created lazily on next Write()
}

void Logger::Write(std::ofstream& file, const std::string& msg) {
    if (!file.is_open()) return;
    std::string ts = Timestamp();
    std::string clean = msg;
    while (!clean.empty() && (clean.back() == '\n' || clean.back() == '\r'))
        clean.pop_back();
    file << "[" << ts << "] " << clean << std::endl;
}

// 写入阶段分隔标记到全部日志文件, 用于区分插件的一次完整工作阶段。
// 参数用 const char* 而非 std::string: 调用点可能位于 __try 块内,
// 避免在调用点构造需要展开的临时对象 (C2712)。
void Logger::Stage(int n, const char* desc) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (!s_enabled) return;
    EnsureOpen();
    std::string line = "===阶段" + std::to_string(n) +
                       ((desc && *desc) ? (" " + std::string(desc) + "===") : "===") + "\n";
    if (s_main.is_open())    { s_main    << line; s_main.flush(); }
    if (s_network.is_open()) { s_network << line; s_network.flush(); }
    if (s_imgui.is_open())   { s_imgui   << line; s_imgui.flush(); }
    if (s_csl.is_open())     { s_csl     << line; s_csl.flush(); }
}

// 打开尚未就绪的日志文件 (追加模式, 保留多会话内容)。open 失败不缓存成功
// 状态 — 后续每次写入都会重试, 规避重载周期中残留句柄释放的时序延迟
// (曾致日志永久沉默)。
void Logger::EnsureOpen() {
    _mkdir(s_logs_dir.c_str());
    if (!s_network.is_open())
        s_network.open(s_logs_dir + "/Network.log", std::ios::app);
    if (!s_imgui.is_open())
        s_imgui.open(s_logs_dir + "/ImGui.log", std::ios::app);
    if (!s_csl.is_open())
        s_csl.open(s_logs_dir + "/CSL.log", std::ios::app);
    if (!s_main.is_open())
        s_main.open(s_logs_dir + "/Main.log", std::ios::app);
    s_initialized = true;
}

void Logger::Network(const std::string& msg) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (s_enabled && !s_network.is_open()) EnsureOpen();
    Write(s_network, msg);
}

void Logger::ImGui(const std::string& msg) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (s_enabled && !s_imgui.is_open()) EnsureOpen();
    Write(s_imgui, msg);
}

void Logger::CSL(const std::string& msg) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (s_enabled && !s_csl.is_open()) EnsureOpen();
    Write(s_csl, msg);
}

void Logger::Main(const std::string& msg) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (s_enabled && !s_main.is_open()) EnsureOpen();
    Write(s_main, msg);
}

void Logger::FlushAll() {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (s_network.is_open()) s_network.flush();
    if (s_imgui.is_open())   s_imgui.flush();
    if (s_csl.is_open())     s_csl.flush();
    if (s_main.is_open())    s_main.flush();
}
