#ifndef ISFP_PLANE_RENDER3D_H
#define ISFP_PLANE_RENDER3D_H

#include "plane_model3d.h"

#include <future>
#include <memory>
#include <string>

namespace ISFP {

class Plane3DRenderer {
public:
    Plane3DRenderer();
    ~Plane3DRenderer();

    bool Initialize(const std::string& modelDir);
    void Shutdown();

    void SetModelFile(const std::string& fileName);
    bool HasModel() const { return model_ && !model_->indices.empty(); }
    const std::string& CurrentFile() const { return current_file_; }

    unsigned int GetTexture(float tilt, float pixelSize, int& outW, int& outH);

private:
    bool EnsureGL();
    bool EnsureFBO(int size);
    void DestroyFBO();
    void PollLoad();
    void StartLoad(const std::string& file);
    void Render(float tilt, int size);

    std::string model_dir_;
    std::string current_file_;
    std::string requested_file_;
    std::string failed_file_;
    std::shared_ptr<PlaneModelLoadResult> result_;
    std::shared_ptr<PlaneModel> model_;

    std::future<std::shared_ptr<PlaneModelLoadResult>> future_;
    bool loading_ = false;

    bool gl_checked_ = false;
    bool gl_ok_ = false;
    unsigned int fbo_ = 0;
    unsigned int color_tex_ = 0;
    unsigned int depth_rbo_ = 0;
    int fbo_size_ = 0;
    bool cache_valid_ = false;
    float cached_tilt_ = -1.0f;
};

}

#endif
