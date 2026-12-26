#ifndef ISFP_PLANE_ASSETS_H
#define ISFP_PLANE_ASSETS_H

#include <string>

namespace ISFP {

struct PlaneAssetPaths {
    std::string data_dir;
    std::string icon_dir;
    std::string model_dir;
};

const PlaneAssetPaths& GetPlaneAssetPaths();

enum class PlaneIconCategory { Plane, Twin, Quad, Single, Heli };

std::string NormalizeIcao(const std::string& icao);
PlaneIconCategory GetPlaneIconCategory(const std::string& icao, int num_engines);
const char* PlaneIconKey(PlaneIconCategory cat);
std::string GetPlaneIconFile(PlaneIconCategory cat);
float GetPlaneIconYawOffset(const std::string& key);

std::string GetPlane3DModelFile(const std::string& icao);
float GetPlane3DModelYawOffset(const std::string& fileName);

}

#endif
