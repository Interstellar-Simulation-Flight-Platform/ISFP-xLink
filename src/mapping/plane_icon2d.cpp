#include "plane_icon2d.h"
#include "logger.h"

#include <imgui.h>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>

#include <stb/stb_image.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <vector>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

namespace ISFP {

void DrawPlaneImageQuad(ImDrawList* dl, unsigned int texture, const ImVec2& center,
                        float size, float angle_rad, unsigned int tint, bool flip_v) {
    if (!dl || texture == 0 || size <= 0.0f) return;
    const float c = std::cos(angle_rad);
    const float s = std::sin(angle_rad);
    const float h = size * 0.5f;
    ImVec2 r(c * h, s * h);
    ImVec2 u(s * h, -c * h);
    ImVec2 p0(center.x - r.x - u.x, center.y - r.y - u.y);
    ImVec2 p1(center.x + r.x - u.x, center.y + r.y - u.y);
    ImVec2 p2(center.x + r.x + u.x, center.y + r.y + u.y);
    ImVec2 p3(center.x - r.x + u.x, center.y - r.y + u.y);
    ImVec2 uv0(0.0f, flip_v ? 1.0f : 0.0f);
    ImVec2 uv1(1.0f, flip_v ? 1.0f : 0.0f);
    ImVec2 uv2(1.0f, flip_v ? 0.0f : 1.0f);
    ImVec2 uv3(0.0f, flip_v ? 0.0f : 1.0f);
    dl->AddImageQuad((ImTextureID)(intptr_t)texture, p0, p1, p2, p3,
                     uv0, uv1, uv2, uv3, (ImU32)tint);
}

bool PlaneIcon2D::Initialize(const std::string& iconDir) {
    dir_ = iconDir;
    initialized_ = true;
    if (!std::filesystem::is_directory(std::filesystem::u8path(dir_))) {
        Logger::Main("ISFP-xLink:Plane2D:icon directory missing: " + dir_ + "\n");
    }
    return true;
}

void PlaneIcon2D::Shutdown() {
    if (!initialized_) return;
    initialized_ = false;
    if (!textures_.empty() && wglGetCurrentContext()) {
        for (auto& kv : textures_) {
            GLuint tex = (GLuint)kv.second;
            if (tex) glDeleteTextures(1, &tex);
        }
    }
    textures_.clear();
}

unsigned int PlaneIcon2D::Load(const std::string& file) {
    auto it = textures_.find(file);
    if (it != textures_.end()) return it->second;

    std::string path = dir_ + "\\" + file;
    std::ifstream f(std::filesystem::u8path(path), std::ios::binary);
    if (!f.is_open()) {
        Logger::Main("ISFP-xLink:Plane2D:failed to open " + path + "\n");
        textures_[file] = 0;
        return 0;
    }
    std::vector<unsigned char> data((std::istreambuf_iterator<char>(f)),
                                    std::istreambuf_iterator<char>());
    if (data.empty()) {
        Logger::Main("ISFP-xLink:Plane2D:empty icon " + path + "\n");
        textures_[file] = 0;
        return 0;
    }

    int w = 0, h = 0, n = 0;
    unsigned char* pixels = stbi_load_from_memory(data.data(), (int)data.size(),
                                                  &w, &h, &n, 4);
    if (!pixels || w <= 0 || h <= 0) {
        Logger::Main("ISFP-xLink:Plane2D:decode failed " + path + "\n");
        if (pixels) stbi_image_free(pixels);
        textures_[file] = 0;
        return 0;
    }

    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, pixels);
    stbi_image_free(pixels);

    textures_[file] = tex;
    Logger::Main("ISFP-xLink:Plane2D:loaded " + file + " (" +
                 std::to_string(w) + "x" + std::to_string(h) + ")\n");
    return tex;
}

bool PlaneIcon2D::HasTexture(PlaneIconCategory cat) const {
    auto it = textures_.find(GetPlaneIconFile(cat));
    return it != textures_.end() && it->second != 0;
}

bool PlaneIcon2D::Draw(ImDrawList* dl, const ImVec2& center, float angle_rad,
                       PlaneIconCategory cat, unsigned int tint, float size,
                       bool shadow) {
    if (!initialized_ || !dl || size <= 0.0f) return false;
    std::string key = PlaneIconKey(cat);
    unsigned int tex = Load(GetPlaneIconFile(cat));
    if (tex == 0) return false;

    float angle = angle_rad + GetPlaneIconYawOffset(key) * 3.14159265358979323846f / 180.0f;
    if (shadow) {
        ImVec2 off(center.x, center.y + size * 0.06f);
        DrawPlaneImageQuad(dl, tex, off, size * 0.98f, angle,
                           IM_COL32(0, 0, 0, 110), false);
    }
    DrawPlaneImageQuad(dl, tex, center, size, angle, tint, false);
    return true;
}

}
