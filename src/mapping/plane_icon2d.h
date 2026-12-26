#ifndef ISFP_PLANE_ICON2D_H
#define ISFP_PLANE_ICON2D_H

#include "plane_assets.h"

#include <string>
#include <unordered_map>

struct ImDrawList;
struct ImVec2;

namespace ISFP {

void DrawPlaneImageQuad(ImDrawList* dl, unsigned int texture, const ImVec2& center,
                        float size, float angle_rad, unsigned int tint, bool flip_v);

class PlaneIcon2D {
public:
    bool Initialize(const std::string& iconDir);
    void Shutdown();

    bool Draw(ImDrawList* dl, const ImVec2& center, float angle_rad,
              PlaneIconCategory cat, unsigned int tint, float size, bool shadow);
    bool HasTexture(PlaneIconCategory cat) const;

private:
    unsigned int Load(const std::string& file);
    std::string dir_;
    std::unordered_map<std::string, unsigned int> textures_;
    bool initialized_ = false;
};

}

#endif
