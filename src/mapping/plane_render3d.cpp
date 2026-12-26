#include "plane_render3d.h"
#include "plane_assets.h"
#include "logger.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>

#ifndef GL_FRAMEBUFFER_EXT
#define GL_FRAMEBUFFER_EXT 0x8D40
#endif
#ifndef GL_COLOR_ATTACHMENT0_EXT
#define GL_COLOR_ATTACHMENT0_EXT 0x8CE0
#endif
#ifndef GL_DEPTH_ATTACHMENT_EXT
#define GL_DEPTH_ATTACHMENT_EXT 0x8D00
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE_EXT
#define GL_FRAMEBUFFER_COMPLETE_EXT 0x8CD5
#endif
#ifndef GL_RENDERBUFFER_EXT
#define GL_RENDERBUFFER_EXT 0x8D41
#endif
#ifndef GL_DEPTH_COMPONENT24
#define GL_DEPTH_COMPONENT24 0x81A6
#endif
#ifndef GL_DEPTH_COMPONENT16
#define GL_DEPTH_COMPONENT16 0x81A5
#endif
#ifndef GL_FRAMEBUFFER_BINDING_EXT
#define GL_FRAMEBUFFER_BINDING_EXT 0x8CA6
#endif
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

namespace ISFP {

typedef void (APIENTRY *PFN_GLGENFRAMEBUFFERS)(GLsizei, GLuint*);
typedef void (APIENTRY *PFN_GLBINDFRAMEBUFFER)(GLenum, GLuint);
typedef void (APIENTRY *PFN_GLDELETEFRAMEBUFFERS)(GLsizei, const GLuint*);
typedef void (APIENTRY *PFN_GLFRAMEBUFFERTEXTURE2D)(GLenum, GLenum, GLenum, GLuint, GLint);
typedef void (APIENTRY *PFN_GLGENRENDERBUFFERS)(GLsizei, GLuint*);
typedef void (APIENTRY *PFN_GLBINDRENDERBUFFER)(GLenum, GLuint);
typedef void (APIENTRY *PFN_GLDELETERENDERBUFFERS)(GLsizei, const GLuint*);
typedef void (APIENTRY *PFN_GLRENDERBUFFERSTORAGE)(GLenum, GLenum, GLsizei, GLsizei);
typedef void (APIENTRY *PFN_GLFRAMEBUFFERRENDERBUFFER)(GLenum, GLenum, GLenum, GLuint);
typedef GLenum (APIENTRY *PFN_GLCHECKFRAMEBUFFERSTATUS)(GLenum);

namespace {
PFN_GLGENFRAMEBUFFERS p_glGenFramebuffers = nullptr;
PFN_GLBINDFRAMEBUFFER p_glBindFramebuffer = nullptr;
PFN_GLDELETEFRAMEBUFFERS p_glDeleteFramebuffers = nullptr;
PFN_GLFRAMEBUFFERTEXTURE2D p_glFramebufferTexture2D = nullptr;
PFN_GLGENRENDERBUFFERS p_glGenRenderbuffers = nullptr;
PFN_GLBINDRENDERBUFFER p_glBindRenderbuffer = nullptr;
PFN_GLDELETERENDERBUFFERS p_glDeleteRenderbuffers = nullptr;
PFN_GLRENDERBUFFERSTORAGE p_glRenderbufferStorage = nullptr;
PFN_GLFRAMEBUFFERRENDERBUFFER p_glFramebufferRenderbuffer = nullptr;
PFN_GLCHECKFRAMEBUFFERSTATUS p_glCheckFramebufferStatus = nullptr;

template <typename T>
T LoadProc(const char* name) {
    return reinterpret_cast<T>(wglGetProcAddress(name));
}
}

Plane3DRenderer::Plane3DRenderer() = default;

Plane3DRenderer::~Plane3DRenderer() {
    Shutdown();
}

bool Plane3DRenderer::Initialize(const std::string& modelDir) {
    model_dir_ = modelDir;
    if (!std::filesystem::is_directory(std::filesystem::u8path(model_dir_))) {
        Logger::Main("ISFP-xLink:Plane3D:model directory missing: " + model_dir_ + "\n");
    }
    return true;
}

void Plane3DRenderer::SetModelFile(const std::string& fileName) {
    if (fileName == requested_file_) return;
    requested_file_ = fileName;
    failed_file_.clear();
    cache_valid_ = false;
    if (fileName.empty()) {
        model_.reset();
        result_.reset();
        current_file_.clear();
    }
}

void Plane3DRenderer::Shutdown() {
    if (future_.valid()) future_.wait();
    if (wglGetCurrentContext()) {
        DestroyFBO();
    }
    fbo_ = color_tex_ = depth_rbo_ = 0;
    fbo_size_ = 0;
    loading_ = false;
    model_.reset();
    result_.reset();
}

bool Plane3DRenderer::EnsureGL() {
    if (gl_checked_) return gl_ok_;
    gl_checked_ = true;
    p_glGenFramebuffers = LoadProc<PFN_GLGENFRAMEBUFFERS>("glGenFramebuffersEXT");
    p_glBindFramebuffer = LoadProc<PFN_GLBINDFRAMEBUFFER>("glBindFramebufferEXT");
    p_glDeleteFramebuffers = LoadProc<PFN_GLDELETEFRAMEBUFFERS>("glDeleteFramebuffersEXT");
    p_glFramebufferTexture2D = LoadProc<PFN_GLFRAMEBUFFERTEXTURE2D>("glFramebufferTexture2DEXT");
    p_glGenRenderbuffers = LoadProc<PFN_GLGENRENDERBUFFERS>("glGenRenderbuffersEXT");
    p_glBindRenderbuffer = LoadProc<PFN_GLBINDRENDERBUFFER>("glBindRenderbufferEXT");
    p_glDeleteRenderbuffers = LoadProc<PFN_GLDELETERENDERBUFFERS>("glDeleteRenderbuffersEXT");
    p_glRenderbufferStorage = LoadProc<PFN_GLRENDERBUFFERSTORAGE>("glRenderbufferStorageEXT");
    p_glFramebufferRenderbuffer = LoadProc<PFN_GLFRAMEBUFFERRENDERBUFFER>("glFramebufferRenderbufferEXT");
    p_glCheckFramebufferStatus = LoadProc<PFN_GLCHECKFRAMEBUFFERSTATUS>("glCheckFramebufferStatusEXT");
    gl_ok_ = p_glGenFramebuffers && p_glBindFramebuffer && p_glDeleteFramebuffers &&
             p_glFramebufferTexture2D && p_glGenRenderbuffers && p_glBindRenderbuffer &&
             p_glDeleteRenderbuffers && p_glRenderbufferStorage &&
             p_glFramebufferRenderbuffer && p_glCheckFramebufferStatus;
    if (!gl_ok_) {
        Logger::Main("ISFP-xLink:Plane3D:FBO extensions unavailable, using 2D icon\n");
    }
    return gl_ok_;
}

bool Plane3DRenderer::EnsureFBO(int size) {
    if (fbo_ != 0 && fbo_size_ == size) return true;
    DestroyFBO();

    glGenTextures(1, &color_tex_);
    glBindTexture(GL_TEXTURE_2D, color_tex_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, size, size, 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, nullptr);

    p_glGenRenderbuffers(1, &depth_rbo_);
    p_glBindRenderbuffer(GL_RENDERBUFFER_EXT, depth_rbo_);
    p_glRenderbufferStorage(GL_RENDERBUFFER_EXT, GL_DEPTH_COMPONENT24, size, size);

    p_glGenFramebuffers(1, &fbo_);
    p_glBindFramebuffer(GL_FRAMEBUFFER_EXT, fbo_);
    p_glFramebufferTexture2D(GL_FRAMEBUFFER_EXT, GL_COLOR_ATTACHMENT0_EXT,
                             GL_TEXTURE_2D, color_tex_, 0);
    p_glFramebufferRenderbuffer(GL_FRAMEBUFFER_EXT, GL_DEPTH_ATTACHMENT_EXT,
                                GL_RENDERBUFFER_EXT, depth_rbo_);
    GLenum status = p_glCheckFramebufferStatus(GL_FRAMEBUFFER_EXT);
    p_glBindFramebuffer(GL_FRAMEBUFFER_EXT, 0);
    if (status != GL_FRAMEBUFFER_COMPLETE_EXT) {
        Logger::Main("ISFP-xLink:Plane3D:FBO incomplete (0x" +
                     std::to_string((unsigned int)status) + "), using 2D icon\n");
        DestroyFBO();
        gl_ok_ = false;
        return false;
    }
    fbo_size_ = size;
    cache_valid_ = false;
    return true;
}

void Plane3DRenderer::DestroyFBO() {
    if (depth_rbo_ && p_glDeleteRenderbuffers) {
        p_glDeleteRenderbuffers(1, &depth_rbo_);
        depth_rbo_ = 0;
    }
    if (color_tex_) {
        glDeleteTextures(1, &color_tex_);
        color_tex_ = 0;
    }
    if (fbo_ && p_glDeleteFramebuffers) {
        p_glDeleteFramebuffers(1, &fbo_);
        fbo_ = 0;
    }
    fbo_size_ = 0;
}

void Plane3DRenderer::StartLoad(const std::string& file) {
    loading_ = true;
    std::string path = model_dir_ + "\\" + file;
    float yaw = GetPlane3DModelYawOffset(file);
    future_ = std::async(std::launch::async,
                         [file, path, yaw]() {
                             return LoadPlaneModel(file, path, yaw);
                         });
}

void Plane3DRenderer::PollLoad() {
    if (loading_) {
        if (!future_.valid()) {
            loading_ = false;
        } else if (future_.wait_for(std::chrono::milliseconds(0)) ==
                   std::future_status::ready) {
            auto res = future_.get();
            loading_ = false;
            if (res && res->file != requested_file_) {
                return;
            }
            if (res && res->model) {
                result_ = res;
                model_ = res->model;
                current_file_ = res->file;
                cache_valid_ = false;
                Logger::Main("ISFP-xLink:Plane3D:loaded " + res->file + " (" +
                             std::to_string(res->model->triangle_count) +
                             " tris, " + std::to_string((int)res->parse_ms) + " ms)\n");
            } else {
                failed_file_ = res ? res->file : requested_file_;
                if (res) {
                    Logger::Main("ISFP-xLink:Plane3D:load failed " + res->file +
                                 ": " + res->error + "\n");
                }
            }
        }
    }
    if (!requested_file_.empty() && !loading_ &&
        requested_file_ != current_file_ && requested_file_ != failed_file_) {
        StartLoad(requested_file_);
    }
}

unsigned int Plane3DRenderer::GetTexture(float tilt, float pixelSize,
                                         int& outW, int& outH) {
    outW = outH = 0;
    PollLoad();
    if (!model_ || current_file_ != requested_file_) return 0;
    if (!EnsureGL()) return 0;

    int size = (int)(pixelSize + 0.5f);
    size = std::clamp(size, 96, 384);
    size = ((size + 31) / 32) * 32;
    if (!EnsureFBO(size)) return 0;

    float q = std::round(std::clamp(tilt, 0.0f, 1.0f) * 50.0f) / 50.0f;
    if (!cache_valid_ || q != cached_tilt_) {
        Render(q, size);
        cached_tilt_ = q;
        cache_valid_ = true;
    }
    outW = outH = size;
    return color_tex_;
}

void Plane3DRenderer::Render(float tilt, int size) {
    GLint prev_fbo = 0;
    GLint prev_viewport[4] = {};
    glGetIntegerv(GL_FRAMEBUFFER_BINDING_EXT, &prev_fbo);
    glGetIntegerv(GL_VIEWPORT, prev_viewport);
    p_glBindFramebuffer(GL_FRAMEBUFFER_EXT, fbo_);
    glViewport(0, 0, size, size);

    glPushAttrib(GL_ENABLE_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT |
                 GL_LIGHTING_BIT | GL_POLYGON_BIT | GL_TEXTURE_BIT |
                 GL_VIEWPORT_BIT);
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_ALPHA_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_TEXTURE_2D);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glEnable(GL_NORMALIZE);
    glShadeModel(GL_SMOOTH);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, 1);

    GLfloat amb[4] = {0.35f, 0.35f, 0.40f, 1.0f};
    GLfloat dif[4] = {0.85f, 0.85f, 0.82f, 1.0f};
    GLfloat spec[4] = {0.12f, 0.12f, 0.12f, 1.0f};
    GLfloat pos[4] = {-0.35f, 0.70f, 0.75f, 0.0f};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, dif);
    glLightfv(GL_LIGHT0, GL_SPECULAR, spec);

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(-0.75, 0.75, -0.75, 0.75, -2.0, 2.0);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glLightfv(GL_LIGHT0, GL_POSITION, pos);
    glRotatef(-(90.0f - 40.0f * tilt), 1.0f, 0.0f, 0.0f);

    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    glVertexPointer(3, GL_FLOAT, 0, model_->positions.data());
    glNormalPointer(GL_FLOAT, 0, model_->normals.data());
    for (const auto& r : model_->ranges) {
        if (r.index_count <= 0) continue;
        glColor4f(r.color[0], r.color[1], r.color[2], r.color[3]);
        glDrawElements(GL_TRIANGLES, r.index_count, GL_UNSIGNED_INT,
                       model_->indices.data() + r.first_index);
    }
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_VERTEX_ARRAY);

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopClientAttrib();
    glPopAttrib();

    glViewport(prev_viewport[0], prev_viewport[1], prev_viewport[2], prev_viewport[3]);
    p_glBindFramebuffer(GL_FRAMEBUFFER_EXT, (GLuint)prev_fbo);
}

}
