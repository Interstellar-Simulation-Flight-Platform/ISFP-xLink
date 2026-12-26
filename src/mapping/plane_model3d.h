#ifndef ISFP_PLANE_MODEL3D_H
#define ISFP_PLANE_MODEL3D_H

#include <memory>
#include <string>
#include <vector>

namespace ISFP {

struct PlaneMeshRange {
    int first_index = 0;
    int index_count = 0;
    float color[4] = {0.80f, 0.80f, 0.80f, 1.0f};
};

struct PlaneModel {
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<unsigned int> indices;
    std::vector<PlaneMeshRange> ranges;
    float dims[3] = {0.0f, 0.0f, 0.0f};
    int triangle_count = 0;
    int vertex_count = 0;
};

struct PlaneModelLoadResult {
    std::string file;
    std::shared_ptr<PlaneModel> model;
    std::string error;
    double parse_ms = 0.0;
};

std::shared_ptr<PlaneModelLoadResult> LoadPlaneModel(const std::string& file,
                                                     const std::string& path,
                                                     float yaw_offset_deg);

}

#endif
