#include "csl_manager.h"
#include "utils.h"
#include "wakeflow.h"
#include "light_simulator.h"
#include <fstream>
#include <iomanip>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <vector>
#include <algorithm>
#include <nlohmann/json.hpp>
#include <filesystem>
#include "logger.h"

using json = nlohmann::json;
namespace fs = std::filesystem;

namespace ISFP
{
    // ==================== CSL Config File Operations ====================
    // Get full path of CSL configuration file
    std::string GetConfigFilePath() {
        fs::path cfg_path = fs::path(GetProfilesPath()) / "CSL_Config.json";
        return cfg_path.string();
    }

    // Load CSL config from JSON file
    bool LoadCSLConfig(CSLConfig& outCfg) {
        std::string config_path = GetConfigFilePath();
        if (!fs::exists(config_path)) {
            Logger::CSL("ISFP-xLink:CSL:配置文件不存在\n");
            return false;
        }

        try {
            std::ifstream file(config_path);
            json j = json::parse(file, nullptr, false);
            if (j.is_discarded()) {
                Logger::CSL("ISFP-xLink:CSL:配置文件解析失败\n");
                return false;
            }

            outCfg.csl_path = j["csl_path"].get<std::string>();
            outCfg.aircraft_mapped.clear();
            Logger::CSL("ISFP-xLink:CSL:配置加载成功\n");
            return true;
        }
        catch (...) {
            Logger::CSL("ISFP-xLink:CSL:配置加载异常\n");
            return false;
        }
    }

    // Save CSL config to JSON file
    void SaveCSLConfig(const CSLConfig& cfg) {
        std::string config_path = GetConfigFilePath();
        try {
            json j;
            j["csl_path"] = cfg.csl_path;
            j["aircraft_mapped"] = json::object();
            std::ofstream file(config_path);
            file << std::setw(4) << j << std::endl;
        }
        catch (...) {
            Logger::CSL("ISFP-xLink:CSL:配置保存失败\n");
        }
    }

    // Scan CSL directory and generate folder-to-OBJ mapping config
    void ValidateAndUpdateCSLConfig() {
        CSLConfig cfg;
        if (!LoadCSLConfig(cfg)) {
            cfg.csl_path = "Resources/plugins/IVAO_CSL/CSL";
            cfg.aircraft_mapped.clear();
        }

        char xp_root[512] = { 0 };
        XPLMGetSystemPath(xp_root);
        fs::path full_csl_path = fs::path(xp_root) / cfg.csl_path;

        if (!fs::exists(full_csl_path)) {
            Logger::CSL("ISFP-xLink:CSL:CSL根目录不存在\n");
            SaveCSLConfig(cfg);
            if (g_csl) g_csl->ReloadConfigCache();
            return;
        }

        json aircraft_map;
        try {
            // 递归扫描所有子目录
            // X-CSL 包为多级嵌套结构: 制造商/机型/涂装OBJ
            // 按OBJ所在相对子目录分组, 如 "AIRBUS/A319": ["A319_CES.obj", ...]
            for (const auto& file_entry : fs::recursive_directory_iterator(full_csl_path)) {
                if (!file_entry.is_regular_file()) continue;

                std::string ext = file_entry.path().extension().string();
                std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
                if (ext != ".obj") continue;

                // 跳过非标准 OBJ（开头4字节全0, 如某些 X-CSL 的航空公司占位文件）
                bool valid = true;
                FILE* f = nullptr;
                fopen_s(&f, file_entry.path().string().c_str(), "rb");
                if (f) {
                    char hdr[4] = {};
                    if (fread(hdr, 1, 4, f) == 4 && hdr[0] == 0 && hdr[1] == 0 && hdr[2] == 0 && hdr[3] == 0)
                        valid = false;
                    fclose(f);
                }
                if (!valid) continue;

                // 相对 CSL 根目录的子目录路径作为 key
                std::string rel_dir = file_entry.path().parent_path().string();
                std::replace(rel_dir.begin(), rel_dir.end(), '\\', '/');
                {
                    std::string root_norm = full_csl_path.string();
                    std::replace(root_norm.begin(), root_norm.end(), '\\', '/');
                    if (!root_norm.empty() && root_norm.back() != '/')
                        root_norm += '/';
                    if (rel_dir.find(root_norm) == 0)
                        rel_dir = rel_dir.substr(root_norm.length());
                }

                aircraft_map[rel_dir].push_back(file_entry.path().filename().string());
            }
        }
        catch (...) {
            Logger::CSL("ISFP-xLink:CSL:扫描模型目录失败\n");
            if (g_csl) g_csl->ReloadConfigCache();
            return;
        }

        std::string config_path = GetConfigFilePath();
        try {
            json j;
            j["csl_path"] = cfg.csl_path;
            j["aircraft_mapped"] = aircraft_map;
            std::ofstream file(config_path);
            file << std::setw(4) << j << std::endl;
            Logger::CSL("ISFP-xLink:CSL:模型配置已生成\n");
        }
        catch (...) {
            Logger::CSL("ISFP-xLink:CSL:配置写入失败\n");
        }

        // The config file changed on disk (or was rewritten above) -> refresh cache
        if (g_csl) g_csl->ReloadConfigCache();
    }

    // ==================== CSLAircraft Class ====================
    // Model lifecycle only: load / hide / destroy. Movement simulation lives
    // in mappingsimulator.cpp.
    CSLAircraft::CSLAircraft() {
        memset(&draw_info_, 0, sizeof(draw_info_));
        draw_info_.structSize = sizeof(XPLMDrawInfo_t);
        draw_info_.x = 0;
        draw_info_.y = 0;
        draw_info_.z = -10000;
        terrain_probe_ = XPLMCreateProbe(xplm_ProbeY);
    }

    CSLAircraft::~CSLAircraft() {
        Destroy();
        // 探针随对象生命期, 不随模型实例销毁, 在析构时统一释放
        if (terrain_probe_) {
            XPLMDestroyProbe(terrain_probe_);
            terrain_probe_ = nullptr;
        }
    }

    // 读取 OBJ 文件顶点最低 Y 值。各机型 OBJ 的原点约定不一致: 有的原点
    // 在机轮着地面, 有的在机身中部, 需要由几何最低点反推出原点离地高度。
    static bool ReadObjMinY(const char* obj_path, double& out_min_y) {
        std::ifstream in(obj_path, std::ios::binary);
        if (!in) return false;
        bool any = false;
        double mn = 1e9;
        std::string line;
        while (std::getline(in, line)) {
            if (line.size() < 2 || line[0] != 'V' || line[1] != 'T') continue;
            const char* p = line.c_str() + 2;
            char* end = nullptr;
            // VT x y z ... 取第二个数为 Y
            strtod(p, &end);
            if (end == p) continue;
            p = end;
            double y = strtod(p, &end);
            if (end == p) continue;
            if (y < mn) mn = y;
            any = true;
        }
        if (!any) return false;
        out_min_y = mn;
        return true;
    }

    // 解析 OBJ 的起落架动画链, 求 gear_ratio=1 (起落架放下) 时机轮的最低 Y。
    // 部分机型的 CSL 模型带有起落架/滑橇/发动机动画, 原始顶点不是最终渲染
    // 位置, 直接用全局最低点会把动画部件的原始坐标当成轮底导致机体悬空。
    static bool ReadObjGearBottomY(const char* obj_path, double& out_bottom_y) {
        std::ifstream in(obj_path, std::ios::binary);
        if (!in) return false;

        struct Frame {
            double ty = 0.0;      // 本层平移 (gear_ratio=1 时)
            bool gear = false;    // 本层或祖先引用了 gear_ratio
            double ymin = 1e30;   // 本层 TRIS 引用的顶点最低 Y
            bool has_tris = false;
        };

        std::vector<double> vt_y;
        std::vector<int> idxbuf;
        std::vector<Frame> stack;
        double best = 1e30;
        bool found = false;

        auto finish_frame = [&]() {
            if (stack.empty()) return;
            Frame f = stack.back();
            stack.pop_back();
            if (f.has_tris && f.gear) {
                double ty = f.ty;
                for (const auto& s : stack) ty += s.ty;
                double bottom = f.ymin + ty;
                if (bottom < best) { best = bottom; found = true; }
            }
        };

        std::string line;
        while (std::getline(in, line)) {
            if (line.size() < 2) continue;
            if (line[0] == 'V' && line[1] == 'T') {
                const char* p = line.c_str() + 2;
                char* end = nullptr;
                strtod(p, &end);
                if (end == p) continue;
                p = end;
                double y = strtod(p, &end);
                if (end == p) continue;
                vt_y.push_back(y);
                continue;
            }
            const char* q = line.c_str();
            while (*q == ' ' || *q == '\t') ++q;
            char op[32];
            size_t oi = 0;
            while (*q && *q != ' ' && *q != '\t' && oi + 1 < sizeof(op)) op[oi++] = *q++;
            op[oi] = 0;
            if (strcmp(op, "ANIM_begin") == 0) {
                stack.push_back(Frame{});
            } else if (strcmp(op, "ANIM_end") == 0) {
                finish_frame();
            } else if (strcmp(op, "ANIM_trans_key") == 0) {
                double key = 0, x = 0, y = 0, z = 0;
                if (sscanf(q, "%lf %lf %lf %lf", &key, &x, &y, &z) == 4 &&
                    key >= 0.79 && !stack.empty()) {
                    stack.back().ty = y;
                }
            } else if (strcmp(op, "ANIM_trans") == 0) {
                double x1 = 0, y1 = 0, z1 = 0;
                if (sscanf(q, "%lf %lf %lf", &x1, &y1, &z1) == 3 && !stack.empty()) {
                    stack.back().ty = y1;
                }
            } else if (strcmp(op, "IDX") == 0 || strcmp(op, "IDX10") == 0) {
                const char* r = q;
                for (;;) {
                    while (*r == ' ' || *r == '\t') ++r;
                    if (!*r) break;
                    char* end = nullptr;
                    long v = strtol(r, &end, 10);
                    if (end == r) break;
                    idxbuf.push_back((int)v);
                    r = end;
                }
            } else if (strcmp(op, "TRIS") == 0) {
                int off = 0, cnt = 0;
                if (sscanf(q, "%d %d", &off, &cnt) == 2 && !stack.empty()) {
                    Frame& f = stack.back();
                    for (int k = off; k < off + cnt * 3 && k < (int)idxbuf.size(); ++k) {
                        int vi = idxbuf[k];
                        if (vi >= 0 && vi < (int)vt_y.size() && vt_y[vi] < f.ymin)
                            f.ymin = vt_y[vi];
                    }
                    f.has_tris = true;
                }
            }
            if (line.find("gear_ratio") != std::string::npos) {
                for (auto& s : stack) s.gear = true;
            }
        }
        while (!stack.empty()) finish_frame();

        if (!found) return false;
        out_bottom_y = best;
        return true;
    }

    // Load OBJ model and create graphics instance
    bool CSLAircraft::LoadModel(const char* objFilePath) {
        Destroy();

        Logger::CSL(("ISFP-xLink:CSL:加载模型: " + std::string(objFilePath) + "\n").c_str());

        obj_ = XPLMLoadObject(objFilePath);
        if (!obj_) {
            Logger::CSL("ISFP-xLink:CSL:模型加载失败\n");
            return false;
        }

        // 模型原点对齐接地平面: 优先取起落架动画 (gear_ratio=1) 后的机轮
        // 最低点; 没有起落架动画时退回全模型最低点
        {
            double bottom_y = 0.0;
            bool have = ReadObjGearBottomY(objFilePath, bottom_y);
            if (!have) have = ReadObjMinY(objFilePath, bottom_y);
            if (have) {
                double off = -bottom_y;
                if (off < 0.0) off = 0.0;
                if (off > 8.0) off = 8.0;
                cg_offset_m_ = off;
            } else {
                cg_offset_m_ = -1.0; // 解析失败时交由机型推断
            }
        }

        // 每实例控制数据ref (齿轮/襟翼/推力/灯光, light_simulator.cpp): 名字
        // 列表必须与每帧传入 XPLMInstanceSetPosition 的浮点块顺序一致。
        // SDK 要求数组以空指针结尾, 不能传 NULL。
        static const char* kNoDatarefs[] = { nullptr };
        const char** dr_names = LightSimulator::Get().Ready()
            ? LightSimulator::Get().InstanceDatarefNames() : kNoDatarefs;
        instance_ = XPLMCreateInstance(obj_, dr_names);
        if (!instance_) {
            XPLMUnloadObject(obj_);
            obj_ = nullptr;
            Logger::CSL("ISFP-xLink:CSL:实例创建失败\n");
            return false;
        }

        Logger::CSL("ISFP-xLink:CSL:模型加载成功\n");
        return instance_ != nullptr;
    }

    // Hide aircraft by moving it far away
    void CSLAircraft::Hide() {
        if (!instance_) return;
        draw_info_.x = 0.0f;
        draw_info_.y = 0.0f;
        draw_info_.z = -10000.0f;
        // 实例注册了控制数据ref后, data 指针必须有效 (SDK: 每ref一个float)
        static const float kZeroBlock[LightSimulator::kInstanceDatarefCount] = {};
        XPLMInstanceSetPosition(instance_, &draw_info_, kZeroBlock);
    }

    // Destroy instance and unload model
    void CSLAircraft::Destroy() {
        // 探针保留: LoadModel 会先调用 Destroy, 探针不能在此时释放
        if (instance_) {
            XPLMDestroyInstance(instance_);
            instance_ = nullptr;
        }
        if (obj_) {
            XPLMUnloadObject(obj_);
            obj_ = nullptr;
        }
    }

    // ==================== CSLManager Class ====================
    CSLManager::CSLManager() = default;
    CSLManager::~CSLManager() {
        Shutdown();
    }

    // Initialize CSL manager and load config
    bool CSLManager::Initialize() {
        if (initialized_) return true;

        initialized_ = true;
        // 在首个 CSL OBJ 加载之前注册控制数据ref (SDK 要求)
        LightSimulator::Get().Initialize();
        ValidateAndUpdateCSLConfig();
        EnsureConfigCache();
        WakeFlow::Get().Initialize();
        Logger::CSL("ISFP-xLink:CSL:管理器初始化完成\n");
        return true;
    }

    // Start CSL rendering
    bool CSLManager::Start() {
        if (!initialized_ || running_) return false;

        running_ = true;
        Logger::CSL("ISFP-xLink:CSL:管理器已启动\n");
        return true;
    }

    // Stop CSL rendering and hide all aircraft
    void CSLManager::Stop() {
        if (!initialized_ || !running_) return;

        running_ = false;
        for (auto& kv : planes_) {
            if (kv.second.ac) {
                kv.second.ac->Hide();
                kv.second.hidden = true;
            }
        }
        WakeFlow::Get().RemoveAll();
        {
            // Labels follow the models: clear them together
            std::lock_guard<std::mutex> lock(g_draw_mutex);
            g_draw_players.clear();
        }
        Logger::CSL("ISFP-xLink:CSL:管理器已停止\n");
    }

    // Destroy all aircraft instances
    void CSLManager::DestroyAllAircraft() {
        for (auto& kv : planes_) {
            delete kv.second.ac;
        }
        planes_.clear();
        last_packet_t_ = 0.0;
        WakeFlow::Get().RemoveAll();
        LightSimulator::Get().RemoveAll();
        Logger::CSL("ISFP-xLink:CSL:所有飞机模型已销毁\n");
    }

    // Full shutdown of CSL system
    void CSLManager::Shutdown() {
        Stop();
        DestroyAllAircraft();
        WakeFlow::Get().Shutdown();
        LightSimulator::Get().Shutdown();
        initialized_ = false;
    }

    size_t CSLManager::GetAircraftCount() const {
        return planes_.size();
    }

    // ==================== CSL Config Cache ====================
    void CSLManager::ReloadConfigCache() {
        cfg_cached_ = false;
        EnsureConfigCache();
    }

    void CSLManager::EnsureConfigCache() {
        if (cfg_cached_) return;
        cfg_cached_ = true;
        cfg_aircraft_map_ = json::object();
        cfg_csl_path_.clear();

        std::ifstream file(GetConfigFilePath());
        if (!file.is_open()) return;
        json j = json::parse(file, nullptr, false);
        if (j.is_discarded()) return;

        if (j.contains("csl_path")) {
            cfg_csl_path_ = j["csl_path"].get<std::string>();
            std::replace(cfg_csl_path_.begin(), cfg_csl_path_.end(), '\\', '/');
        }

        // XPLMLoadObject only accepts paths relative to the X-Plane root:
        // strip the root prefix if the user configured an absolute path
        char xp_root[512] = { 0 };
        XPLMGetSystemPath(xp_root);
        std::string xp_root_str = xp_root;
        std::replace(xp_root_str.begin(), xp_root_str.end(), '\\', '/');
        if (!xp_root_str.empty() && xp_root_str.back() != '/') xp_root_str += '/';
        std::string csl_lower = cfg_csl_path_;
        std::string root_lower = xp_root_str;
        std::transform(csl_lower.begin(), csl_lower.end(), csl_lower.begin(), ::tolower);
        std::transform(root_lower.begin(), root_lower.end(), root_lower.begin(), ::tolower);
        if (!cfg_csl_path_.empty() && csl_lower.find(root_lower) == 0) {
            cfg_csl_path_ = cfg_csl_path_.substr(xp_root_str.length());
            static bool s_path_convert_logged = false;
            if (!s_path_convert_logged) {
                s_path_convert_logged = true;
                Logger::CSL(("ISFP-xLink:CSL:绝对路径转相对: " + cfg_csl_path_ + "\n").c_str());
            }
        }

        if (j.contains("aircraft_mapped")) {
            cfg_aircraft_map_ = j["aircraft_mapped"];
        }
    }

    // Create aircraft by matching model name and airline code (folder -> OBJ lookup)
    CSLAircraft* CSLManager::CreateAircraftByModelName(const std::string& model_name, const std::string& airline_code, const std::string& aircraft_family)
    {
        if (!initialized_ || model_name.empty()) return nullptr;

        EnsureConfigCache();
        const std::string& csl_path = cfg_csl_path_;
        const json& aircraft_map = cfg_aircraft_map_;
        if (csl_path.empty() || !aircraft_map.is_object() || aircraft_map.empty()) return nullptr;

        // Build relative path from X-Plane root (XPLMLoadObject resolves relative paths)
        auto build_path = [&](const std::string& folder, const std::string& obj_file) -> std::string {
            return csl_path + "/" + folder + "/" + obj_file;
            // e.g. "Resources/plugins/CSL/A319/A319_AAF.obj"
        };

        // First pass: find folder whose last segment matches model name
        // e.g. model "B738" -> "BOEING/B738"
        std::string matched_folder;
        {
            std::string best_key;
            size_t best_len = std::string::npos;
            for (auto& item : aircraft_map.items()) {
                std::string folder = item.key();
                // 取路径最后一段与机型名比较
                size_t pos = folder.find_last_of('/');
                std::string leaf = (pos == std::string::npos) ? folder : folder.substr(pos + 1);
                if (leaf == model_name && folder.length() < best_len) {
                    best_key = folder;
                    best_len = folder.length();
                }
            }
            if (!best_key.empty()) matched_folder = best_key;
        }
        // Second pass: relaxed substring match on full relative path
        if (matched_folder.empty()) {
            for (auto& item : aircraft_map.items()) {
                if (item.key().find(model_name) != std::string::npos) {
                    matched_folder = item.key();
                    break;
                }
            }
        }

        std::string final_path;
        bool found = false;

        if (!matched_folder.empty()) {
            // Prefer obj containing airline code, fallback to first
            for (auto& obj : aircraft_map[matched_folder]) {
                std::string obj_file = obj.get<std::string>();
                if (!airline_code.empty() && obj_file.find(airline_code) != std::string::npos) {
                    final_path = build_path(matched_folder, obj_file);
                    found = true;
                    break;
                }
                if (final_path.empty())
                    final_path = build_path(matched_folder, obj_file);
            }
            if (!found && !final_path.empty())
                found = true;
        }

        // Not found → directly load A319 as fallback
        if (!found) {
            for (auto& item : aircraft_map.items()) {
                std::string folder = item.key();
                if (folder.find("A319") != std::string::npos) {
                    for (auto& obj : item.value()) {
                        std::string obj_file = obj.get<std::string>();
                        final_path = build_path(folder, obj_file);
                        found = true;
                        break;
                    }
                    if (found) break;
                }
            }
        }

        // No matching aircraft found after all passes
        if (!found) {
            Logger::CSL(("ISFP-xLink:CSL:No matching aircraft found for model=" + model_name +
                (airline_code.empty() ? "" : " airline=" + airline_code) +
                (aircraft_family.empty() ? "" : " family=" + aircraft_family) + "\n").c_str());
            return nullptr;
        }

        CSLAircraft* ac = new CSLAircraft();
        if (ac->LoadModel(final_path.c_str())) {
            return ac;
        }

        delete ac;
        return nullptr;
    }

} // namespace ISFP
