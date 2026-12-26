#include "plane_assets.h"
#include "logger.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <XPLMUtilities.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace ISFP {

namespace {

std::wstring Utf8ToWide(const std::string& s) {
    if (s.empty()) return std::wstring();
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), nullptr, 0);
    if (n <= 0) return std::wstring();
    std::wstring w(static_cast<size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
}

std::string WideToUtf8(const std::wstring& w) {
    if (w.empty()) return std::string();
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(),
                                nullptr, 0, nullptr, nullptr);
    if (n <= 0) return std::string();
    std::string s(static_cast<size_t>(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(),
                        &s[0], n, nullptr, nullptr);
    return s;
}

bool DirExists(const std::string& path) {
    if (path.empty()) return false;
    std::wstring w = Utf8ToWide(path);
    DWORD a = GetFileAttributesW(w.c_str());
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
}

bool FileExists(const std::string& path) {
    if (path.empty()) return false;
    std::wstring w = Utf8ToWide(path);
    DWORD a = GetFileAttributesW(w.c_str());
    return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
}

std::string PluginRootDir() {
    HMODULE mod = ::GetModuleHandleW(L"ISFP_xLink.xpl");
    if (!mod) return std::string();
    wchar_t path[MAX_PATH] = {};
    if (!::GetModuleFileNameW(mod, path, MAX_PATH)) return std::string();
    std::wstring dir(path);
    size_t pos = dir.find_last_of(L'\\');
    if (pos == std::wstring::npos) return std::string();
    dir.resize(pos);
    pos = dir.find_last_of(L'\\');
    if (pos == std::wstring::npos) return std::string();
    dir.resize(pos);
    return WideToUtf8(dir);
}

PlaneAssetPaths ResolvePaths() {
    PlaneAssetPaths p;
    std::string root = PluginRootDir();
    if (!root.empty()) {
        std::string cand = root + "\\Data";
        if (DirExists(cand)) p.data_dir = cand;
    }
    if (p.data_dir.empty()) {
        char sys[512] = {};
        XPLMGetSystemPath(sys);
        std::string cand = std::string(sys) +
            "Resources\\plugins\\ISFP_xLink\\Data";
        p.data_dir = cand;
    }
    p.icon_dir = p.data_dir + "\\Texture\\2DPlane";
    p.model_dir = p.data_dir + "\\Texture\\3DPlane";
    return p;
}

bool StartsWith(const std::string& s, const char* prefix) {
    size_t n = std::char_traits<char>::length(prefix);
    return s.size() >= n && s.compare(0, n, prefix) == 0;
}

const char* const kHeliIcao[] = {
    "R22", "R44", "R66", "R4", "R88", "R92",
    "B06", "B105", "B212", "B222", "B230", "B407", "B412", "B427",
    "B429", "B430", "B505", "B525",
    "AS50", "AS55", "AS65", "A109", "A119", "A139", "A149", "A169", "A189",
    "AW09", "AW109", "AW119", "AW139", "AW169", "AW189",
    "EC20", "EC25", "EC30", "EC35", "EC45", "EC55", "EC65", "EC75",
    "H12", "H125", "H130", "H135", "H140", "H145", "H160", "H175",
    "H215", "H225", "H369", "H500",
    "UH1", "UH60", "UH72", "CH47", "CH53",
    "S55", "S61", "S64", "S70", "S76", "S92",
    "MI2", "MI8", "MI17", "MI24", "MI26", "KA27", "KA32",
    "NH90", "LYNX", "EH10", "V22", "V280", "W3",
};

bool IsHeliIcao(const std::string& icao) {
    for (const char* p : kHeliIcao) {
        if (StartsWith(icao, p)) return true;
    }
    return false;
}

const char* const kQuadIcao[] = {
    "A388", "A380", "A34", "A124", "A225", "B74", "C5M", "C17",
    "IL76", "IL86", "IL96", "A400", "C130", "B52", "KC10",
};

bool IsQuadIcao(const std::string& icao) {
    for (const char* p : kQuadIcao) {
        if (StartsWith(icao, p)) return true;
    }
    return false;
}

struct ModelEntry {
    const char* prefix;
    const char* file;
};

const ModelEntry kModelMap[] = {
    {"A318", "a318"}, {"A319", "a319"}, {"A19N", "a319"},
    {"A320", "a320"}, {"A20N", "a320"},
    {"A321", "a321"}, {"A21N", "a321"},
    {"A332", "a332"}, {"A338", "a332"},
    {"A333", "a333"}, {"A339", "a333"},
    {"A342", "a343"}, {"A343", "a343"},
    {"A345", "a346"}, {"A346", "a346"}, {"A34", "a343"},
    {"A359", "a359"}, {"A35K", "a359"},
    {"A388", "a380"}, {"A380", "a380"},
    {"B735", "b736"}, {"B736", "b736"},
    {"B733", "b737"}, {"B737", "b737"},
    {"B738", "b738"}, {"B739", "b739"},
    {"B741", "b744"}, {"B742", "b744"}, {"B743", "b744"},
    {"B744", "b744"}, {"B748", "b748"},
    {"B752", "b752"}, {"B753", "b753"},
    {"B762", "b762"}, {"B763", "b763"}, {"B764", "b764"},
    {"B772", "b772"}, {"B77L", "b772"},
    {"B773", "b773"}, {"B77W", "b773"},
    {"B788", "b788"}, {"B789", "b789"}, {"B78X", "b789"},
    {"B461", "bae146"}, {"B462", "bae146"}, {"B463", "bae146"},
    {"RJ85", "bae146"}, {"RJ1H", "bae146"}, {"RJ70", "bae146"},
    {"A3ST", "beluga"},
    {"C25A", "citation"}, {"C25B", "citation"}, {"C25C", "citation"},
    {"C25M", "citation"}, {"C510", "citation"}, {"C525", "citation"},
    {"C550", "citation"}, {"C551", "citation"}, {"C560", "citation"},
    {"C56X", "citation"}, {"C680", "citation"}, {"C68A", "citation"},
    {"C700", "citation"}, {"C750", "citation"},
    {"CRJ1", "crj700"}, {"CRJ2", "crj700"}, {"CRJ7", "crj700"},
    {"CRJ9", "crj900"}, {"CRJX", "crj900"},
    {"BCS1", "cs100"}, {"BCS3", "cs300"},
    {"E170", "e170"}, {"E75L", "e170"}, {"E175", "e170"},
    {"E190", "e190"}, {"E195", "e190"}, {"E290", "e190"}, {"E295", "e190"},
    {"ASK21", "ask21"}, {"ASK23", "ask21"}, {"DG80", "ask21"},
    {"PA28", "pa28"}, {"P28A", "pa28"}, {"P28B", "pa28"},
    {"P28R", "pa28"}, {"P28T", "pa28"},
    {"DH8D", "q400"}, {"DH8C", "q400"}, {"DH8B", "q400"},
    {"AT42", "atr42"}, {"AT43", "atr42"}, {"AT45", "atr42"},
    {"AT72", "atr42"}, {"AT75", "atr42"}, {"AT76", "atr42"},
};

std::string FindModelFile(const std::string& icao) {
    if (icao.empty()) return std::string();
    if (IsHeliIcao(icao)) return "heli";
    const ModelEntry* best = nullptr;
    size_t best_len = 0;
    for (const auto& e : kModelMap) {
        size_t n = std::char_traits<char>::length(e.prefix);
        if (StartsWith(icao, e.prefix) && n > best_len) {
            best = &e;
            best_len = n;
        }
    }
    return best ? std::string(best->file) : std::string();
}

struct IconInfo {
    std::string file;
    float yaw_offset = 0.0f;
};

using IconMap = std::unordered_map<std::string, IconInfo>;
using ModelYawMap = std::unordered_map<std::string, float>;

IconMap& Icons() {
    static IconMap map;
    static bool loaded = false;
    static std::mutex mtx;
    std::lock_guard<std::mutex> lk(mtx);
    if (loaded) return map;
    loaded = true;
    map["plane"] = {"plane.png", 0.0f};
    map["twin"] = {"twin.png", 0.0f};
    map["quad"] = {"quad.png", 0.0f};
    map["single"] = {"single.png", 45.0f};
    map["heli"] = {"heli.png", 0.0f};

    const PlaneAssetPaths& p = GetPlaneAssetPaths();
    std::string path = p.icon_dir + "\\icons.json";
    std::ifstream f(std::filesystem::u8path(path));
    if (!f.is_open()) return map;
    try {
        nlohmann::json j;
        f >> j;
        for (auto it = j.begin(); it != j.end(); ++it) {
            IconInfo info;
            if (it.value().contains("file"))
                info.file = it.value()["file"].get<std::string>();
            if (it.value().contains("yaw_offset"))
                info.yaw_offset = it.value()["yaw_offset"].get<float>();
            if (!info.file.empty()) map[it.key()] = info;
        }
    } catch (...) {
    }
    return map;
}

ModelYawMap& ModelYaws() {
    static ModelYawMap map;
    static bool loaded = false;
    static std::mutex mtx;
    std::lock_guard<std::mutex> lk(mtx);
    if (loaded) return map;
    loaded = true;
    const PlaneAssetPaths& p = GetPlaneAssetPaths();
    std::string path = p.model_dir + "\\models.json";
    std::ifstream f(std::filesystem::u8path(path));
    if (!f.is_open()) return map;
    try {
        nlohmann::json j;
        f >> j;
        if (j.contains("files") && j["files"].is_object()) {
            for (auto it = j["files"].begin(); it != j["files"].end(); ++it) {
                if (it.value().contains("yaw_offset"))
                    map[it.key()] = it.value()["yaw_offset"].get<float>();
            }
        }
    } catch (...) {
    }
    return map;
}

}

const PlaneAssetPaths& GetPlaneAssetPaths() {
    static PlaneAssetPaths paths = ResolvePaths();
    return paths;
}

std::string NormalizeIcao(const std::string& icao) {
    std::string out;
    out.reserve(icao.size());
    for (unsigned char c : icao) {
        if (std::isalnum(c)) out.push_back((char)std::toupper(c));
    }
    return out;
}

PlaneIconCategory GetPlaneIconCategory(const std::string& icao, int num_engines) {
    std::string code = NormalizeIcao(icao);
    if (IsHeliIcao(code)) return PlaneIconCategory::Heli;
    if (num_engines >= 4) return PlaneIconCategory::Quad;
    if (num_engines == 1) return PlaneIconCategory::Single;
    if (num_engines >= 2) return PlaneIconCategory::Twin;
    if (IsQuadIcao(code)) return PlaneIconCategory::Quad;
    return PlaneIconCategory::Plane;
}

const char* PlaneIconKey(PlaneIconCategory cat) {
    switch (cat) {
    case PlaneIconCategory::Twin: return "twin";
    case PlaneIconCategory::Quad: return "quad";
    case PlaneIconCategory::Single: return "single";
    case PlaneIconCategory::Heli: return "heli";
    default: return "plane";
    }
}

std::string GetPlaneIconFile(PlaneIconCategory cat) {
    return Icons()[PlaneIconKey(cat)].file;
}

float GetPlaneIconYawOffset(const std::string& key) {
    auto it = Icons().find(key);
    return it == Icons().end() ? 0.0f : it->second.yaw_offset;
}

std::string GetPlane3DModelFile(const std::string& icao) {
    std::string file = FindModelFile(NormalizeIcao(icao));
    if (file.empty()) return std::string();
    const PlaneAssetPaths& p = GetPlaneAssetPaths();
    if (!FileExists(p.model_dir + "\\" + file + ".glb")) return std::string();
    return file + ".glb";
}

float GetPlane3DModelYawOffset(const std::string& fileName) {
    auto& map = ModelYaws();
    auto it = map.find(fileName);
    if (it != map.end()) return it->second;
    return 180.0f;
}

}
