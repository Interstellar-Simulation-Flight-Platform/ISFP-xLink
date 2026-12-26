#include "plane_model3d.h"
#include "logger.h"

#include <nlohmann/json.hpp>
#define TINYGLTF_NO_INCLUDE_JSON
#define TINYGLTF_NO_STB_IMAGE
#define TINYGLTF_NO_STB_IMAGE_WRITE
#include <tinygltf/tiny_gltf.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace ISFP {

namespace {

constexpr float kPi = 3.14159265358979323846f;

struct Mat4 {
    float m[16];
};

Mat4 Identity() {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 Multiply(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k)
                sum += a.m[k * 4 + row] * b.m[col * 4 + k];
            r.m[col * 4 + row] = sum;
        }
    }
    return r;
}

Mat4 NodeMatrix(const tinygltf::Node& node) {
    if (node.matrix.size() == 16) {
        Mat4 r{};
        for (int i = 0; i < 16; ++i) r.m[i] = (float)node.matrix[i];
        return r;
    }
    float tx = 0.0f, ty = 0.0f, tz = 0.0f;
    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
    float sx = 1.0f, sy = 1.0f, sz = 1.0f;
    if (node.translation.size() == 3) {
        tx = (float)node.translation[0];
        ty = (float)node.translation[1];
        tz = (float)node.translation[2];
    }
    if (node.rotation.size() == 4) {
        qx = (float)node.rotation[0];
        qy = (float)node.rotation[1];
        qz = (float)node.rotation[2];
        qw = (float)node.rotation[3];
    }
    if (node.scale.size() == 3) {
        sx = (float)node.scale[0];
        sy = (float)node.scale[1];
        sz = (float)node.scale[2];
    }
    const float xx = qx * qx, yy = qy * qy, zz = qz * qz;
    const float xy = qx * qy, xz = qx * qz, yz = qy * qz;
    const float wx = qw * qx, wy = qw * qy, wz = qw * qz;
    Mat4 r = Identity();
    r.m[0] = (1.0f - 2.0f * (yy + zz)) * sx;
    r.m[1] = (2.0f * (xy + wz)) * sx;
    r.m[2] = (2.0f * (xz - wy)) * sx;
    r.m[4] = (2.0f * (xy - wz)) * sy;
    r.m[5] = (1.0f - 2.0f * (xx + zz)) * sy;
    r.m[6] = (2.0f * (yz + wx)) * sy;
    r.m[8] = (2.0f * (xz + wy)) * sz;
    r.m[9] = (2.0f * (yz - wx)) * sz;
    r.m[10] = (1.0f - 2.0f * (xx + yy)) * sz;
    r.m[12] = tx;
    r.m[13] = ty;
    r.m[14] = tz;
    return r;
}

void TransformPoint(const Mat4& m, const float in[3], float out[3]) {
    out[0] = m.m[0] * in[0] + m.m[4] * in[1] + m.m[8] * in[2] + m.m[12];
    out[1] = m.m[1] * in[0] + m.m[5] * in[1] + m.m[9] * in[2] + m.m[13];
    out[2] = m.m[2] * in[0] + m.m[6] * in[1] + m.m[10] * in[2] + m.m[14];
}

void TransformDir(const Mat4& m, const float in[3], float out[3]) {
    out[0] = m.m[0] * in[0] + m.m[4] * in[1] + m.m[8] * in[2];
    out[1] = m.m[1] * in[0] + m.m[5] * in[1] + m.m[9] * in[2];
    out[2] = m.m[2] * in[0] + m.m[6] * in[1] + m.m[10] * in[2];
}

int ComponentSize(int type) {
    switch (type) {
    case TINYGLTF_COMPONENT_TYPE_BYTE:
    case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE: return 1;
    case TINYGLTF_COMPONENT_TYPE_SHORT:
    case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: return 2;
    case TINYGLTF_COMPONENT_TYPE_INT:
    case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT:
    case TINYGLTF_COMPONENT_TYPE_FLOAT: return 4;
    case TINYGLTF_COMPONENT_TYPE_DOUBLE: return 8;
    default: return 0;
    }
}

int TypeComponents(int type) {
    switch (type) {
    case TINYGLTF_TYPE_SCALAR: return 1;
    case TINYGLTF_TYPE_VEC2: return 2;
    case TINYGLTF_TYPE_VEC3: return 3;
    case TINYGLTF_TYPE_VEC4: return 4;
    case TINYGLTF_TYPE_MAT2: return 4;
    case TINYGLTF_TYPE_MAT3: return 9;
    case TINYGLTF_TYPE_MAT4: return 16;
    default: return 0;
    }
}

bool AccessorRaw(const tinygltf::Model& model, int index,
                 const unsigned char*& data, int& stride, int& count,
                 int& components, int& component_type) {
    if (index < 0 || index >= (int)model.accessors.size()) return false;
    const tinygltf::Accessor& acc = model.accessors[index];
    if (acc.bufferView < 0 || acc.bufferView >= (int)model.bufferViews.size())
        return false;
    if (acc.sparse.isSparse) return false;
    const tinygltf::BufferView& bv = model.bufferViews[acc.bufferView];
    if (bv.buffer < 0 || bv.buffer >= (int)model.buffers.size()) return false;
    const tinygltf::Buffer& buf = model.buffers[bv.buffer];
    components = TypeComponents(acc.type);
    component_type = acc.componentType;
    int csize = ComponentSize(acc.componentType);
    if (components <= 0 || csize <= 0) return false;
    stride = bv.byteStride > 0 ? (int)bv.byteStride : components * csize;
    size_t offset = bv.byteOffset + acc.byteOffset;
    if (offset >= buf.data.size()) return false;
    if (acc.count <= 0) return false;
    size_t need = (size_t)stride * (size_t)(acc.count - 1) +
                  (size_t)(components * csize);
    if (offset + need > buf.data.size()) return false;
    data = buf.data.data() + offset;
    count = acc.count;
    return true;
}

float ReadFloat(const unsigned char* p, int type) {
    if (type == TINYGLTF_COMPONENT_TYPE_FLOAT) {
        float v;
        std::memcpy(&v, p, sizeof(float));
        return v;
    }
    if (type == TINYGLTF_COMPONENT_TYPE_DOUBLE) {
        double v;
        std::memcpy(&v, p, sizeof(double));
        return (float)v;
    }
    return 0.0f;
}

unsigned int ReadIndex(const unsigned char* p, int type) {
    switch (type) {
    case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE: return *p;
    case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: {
        unsigned short v;
        std::memcpy(&v, p, sizeof(v));
        return v;
    }
    case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT: {
        unsigned int v;
        std::memcpy(&v, p, sizeof(v));
        return v;
    }
    default: return 0;
    }
}

struct PrimitiveData {
    std::vector<float> pos;
    std::vector<float> nrm;
    std::vector<unsigned int> idx;
};

bool ReadPrimitive(const tinygltf::Model& model, const tinygltf::Primitive& prim,
                   PrimitiveData& out) {
    auto posIt = prim.attributes.find("POSITION");
    if (posIt == prim.attributes.end()) return false;
    const unsigned char* pdata = nullptr;
    int pstride = 0, pcount = 0, pcomp = 0, ptype = 0;
    if (!AccessorRaw(model, posIt->second, pdata, pstride, pcount, pcomp, ptype))
        return false;
    if (pcomp != 3 || pcount <= 0) return false;

    out.pos.resize((size_t)pcount * 3);
    for (int i = 0; i < pcount; ++i) {
        const unsigned char* p = pdata + (size_t)i * pstride;
        out.pos[i * 3 + 0] = ReadFloat(p, ptype);
        out.pos[i * 3 + 1] = ReadFloat(p + 4, ptype);
        out.pos[i * 3 + 2] = ReadFloat(p + 8, ptype);
    }

    auto nrmIt = prim.attributes.find("NORMAL");
    if (nrmIt != prim.attributes.end()) {
        const unsigned char* ndata = nullptr;
        int nstride = 0, ncount = 0, ncomp = 0, ntype = 0;
        if (AccessorRaw(model, nrmIt->second, ndata, nstride, ncount, ncomp, ntype) &&
            ncomp == 3 && ncount == pcount) {
            out.nrm.resize((size_t)ncount * 3);
            for (int i = 0; i < ncount; ++i) {
                const unsigned char* p = ndata + (size_t)i * nstride;
                out.nrm[i * 3 + 0] = ReadFloat(p, ntype);
                out.nrm[i * 3 + 1] = ReadFloat(p + 4, ntype);
                out.nrm[i * 3 + 2] = ReadFloat(p + 8, ntype);
            }
        }
    }

    std::vector<unsigned int> raw;
    if (prim.indices >= 0) {
        const unsigned char* idata = nullptr;
        int istride = 0, icount = 0, icomp = 0, itype = 0;
        if (!AccessorRaw(model, prim.indices, idata, istride, icount, icomp, itype))
            return false;
        if (icomp != 1) return false;
        raw.resize((size_t)icount);
        for (int i = 0; i < icount; ++i)
            raw[i] = ReadIndex(idata + (size_t)i * istride, itype);
    } else {
        raw.resize((size_t)pcount);
        for (int i = 0; i < pcount; ++i) raw[i] = (unsigned int)i;
    }

    const int mode = prim.mode < 0 ? TINYGLTF_MODE_TRIANGLES : prim.mode;
    if (mode == TINYGLTF_MODE_TRIANGLES) {
        out.idx.reserve(raw.size());
        for (size_t i = 0; i + 2 < raw.size(); i += 3) {
            out.idx.push_back(raw[i]);
            out.idx.push_back(raw[i + 1]);
            out.idx.push_back(raw[i + 2]);
        }
    } else if (mode == TINYGLTF_MODE_TRIANGLE_STRIP) {
        for (size_t i = 0; i + 2 < raw.size(); ++i) {
            if (i & 1) {
                out.idx.push_back(raw[i + 1]);
                out.idx.push_back(raw[i]);
                out.idx.push_back(raw[i + 2]);
            } else {
                out.idx.push_back(raw[i]);
                out.idx.push_back(raw[i + 1]);
                out.idx.push_back(raw[i + 2]);
            }
        }
    } else if (mode == TINYGLTF_MODE_TRIANGLE_FAN) {
        for (size_t i = 1; i + 1 < raw.size(); ++i) {
            out.idx.push_back(raw[0]);
            out.idx.push_back(raw[i]);
            out.idx.push_back(raw[i + 1]);
        }
    } else {
        return false;
    }
    return !out.idx.empty();
}

void ComputeNormals(const std::vector<float>& pos, const std::vector<unsigned int>& idx,
                    std::vector<float>& nrm) {
    const size_t vcount = pos.size() / 3;
    nrm.assign(pos.size(), 0.0f);
    for (size_t i = 0; i + 2 < idx.size(); i += 3) {
        unsigned int a = idx[i], b = idx[i + 1], c = idx[i + 2];
        if (a >= vcount || b >= vcount || c >= vcount) continue;
        float e1[3] = {pos[b * 3] - pos[a * 3], pos[b * 3 + 1] - pos[a * 3 + 1],
                       pos[b * 3 + 2] - pos[a * 3 + 2]};
        float e2[3] = {pos[c * 3] - pos[a * 3], pos[c * 3 + 1] - pos[a * 3 + 1],
                       pos[c * 3 + 2] - pos[a * 3 + 2]};
        float n[3] = {e1[1] * e2[2] - e1[2] * e2[1],
                      e1[2] * e2[0] - e1[0] * e2[2],
                      e1[0] * e2[1] - e1[1] * e2[0]};
        for (unsigned int v : {a, b, c}) {
            nrm[v * 3] += n[0];
            nrm[v * 3 + 1] += n[1];
            nrm[v * 3 + 2] += n[2];
        }
    }
    for (size_t i = 0; i < vcount; ++i) {
        float x = nrm[i * 3], y = nrm[i * 3 + 1], z = nrm[i * 3 + 2];
        float len = std::sqrt(x * x + y * y + z * z);
        if (len > 1e-8f) {
            nrm[i * 3] = x / len;
            nrm[i * 3 + 1] = y / len;
            nrm[i * 3 + 2] = z / len;
        } else {
            nrm[i * 3] = 0.0f;
            nrm[i * 3 + 1] = 1.0f;
            nrm[i * 3 + 2] = 0.0f;
        }
    }
}

}

std::shared_ptr<PlaneModelLoadResult> LoadPlaneModel(const std::string& file,
                                                     const std::string& path,
                                                     float yaw_offset_deg) {
    auto result = std::make_shared<PlaneModelLoadResult>();
    result->file = file;
    auto t0 = std::chrono::steady_clock::now();

    std::ifstream input(std::filesystem::u8path(path), std::ios::binary);
    std::vector<unsigned char> bytes;
    if (input.is_open()) {
        bytes.assign(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
    }
    if (bytes.empty()) {
        result->error = "failed to read file";
        result->parse_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0).count();
        return result;
    }

    tinygltf::Model gltf;
    tinygltf::TinyGLTF loader;
    loader.SetImageLoader(
        [](tinygltf::Image* image, const int, std::string*, std::string*,
           int, int, const unsigned char*, int, void*) {
            if (image) {
                image->width = 0;
                image->height = 0;
                image->component = 0;
                image->bits = 8;
                image->pixel_type = TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE;
            }
            return true;
        },
        nullptr);
    std::string err, warn;
    bool ok = loader.LoadBinaryFromMemory(&gltf, &err, &warn, bytes.data(),
                                          (unsigned int)bytes.size(),
                                          std::filesystem::u8path(path).parent_path().u8string());
    if (!ok) {
        result->error = err.empty() ? "glTF load failed" : err;
        result->parse_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0).count();
        return result;
    }

    auto model = std::make_shared<PlaneModel>();
    const Mat4 identity = Identity();

    auto walk = [&](auto&& self, int nodeIndex, const Mat4& parent) -> void {
        if (nodeIndex < 0 || nodeIndex >= (int)gltf.nodes.size()) return;
        const tinygltf::Node& node = gltf.nodes[nodeIndex];
        Mat4 world = Multiply(parent, NodeMatrix(node));
        if (node.mesh >= 0 && node.mesh < (int)gltf.meshes.size()) {
            const tinygltf::Mesh& mesh = gltf.meshes[node.mesh];
            for (const auto& prim : mesh.primitives) {
                PrimitiveData pd;
                if (!ReadPrimitive(gltf, prim, pd)) continue;
                if (pd.nrm.size() != pd.pos.size())
                    ComputeNormals(pd.pos, pd.idx, pd.nrm);

                const size_t vcount = pd.pos.size() / 3;
                for (size_t i = 0; i < vcount; ++i) {
                    float in[3] = {pd.pos[i * 3], pd.pos[i * 3 + 1], pd.pos[i * 3 + 2]};
                    float out[3];
                    TransformPoint(world, in, out);
                    model->positions.push_back(out[0]);
                    model->positions.push_back(out[1]);
                    model->positions.push_back(out[2]);
                }
                for (size_t i = 0; i < vcount; ++i) {
                    float in[3] = {pd.nrm[i * 3], pd.nrm[i * 3 + 1], pd.nrm[i * 3 + 2]};
                    float out[3];
                    TransformDir(world, in, out);
                    float len = std::sqrt(out[0] * out[0] + out[1] * out[1] +
                                          out[2] * out[2]);
                    if (len > 1e-8f) {
                        out[0] /= len;
                        out[1] /= len;
                        out[2] /= len;
                    } else {
                        out[0] = 0.0f;
                        out[1] = 1.0f;
                        out[2] = 0.0f;
                    }
                    model->normals.push_back(out[0]);
                    model->normals.push_back(out[1]);
                    model->normals.push_back(out[2]);
                }

                PlaneMeshRange range;
                range.first_index = (int)model->indices.size();
                const unsigned int base = (unsigned int)(model->positions.size() / 3 - vcount);
                model->indices.reserve(model->indices.size() + pd.idx.size());
                for (unsigned int v : pd.idx)
                    model->indices.push_back(base + v);
                range.index_count = (int)pd.idx.size();

                if (prim.material >= 0 && prim.material < (int)gltf.materials.size()) {
                    const auto& factor =
                        gltf.materials[prim.material].pbrMetallicRoughness.baseColorFactor;
                    if (factor.size() == 4) {
                        range.color[0] = (float)factor[0];
                        range.color[1] = (float)factor[1];
                        range.color[2] = (float)factor[2];
                        range.color[3] = (float)factor[3];
                    }
                }
                if (range.index_count > 0) model->ranges.push_back(range);
            }
        }
        for (int child : node.children) self(self, child, world);
    };

    int sceneIndex = gltf.defaultScene;
    if (sceneIndex < 0 || sceneIndex >= (int)gltf.scenes.size()) {
        for (int i = 0; i < (int)gltf.scenes.size(); ++i) {
            if (!gltf.scenes[i].nodes.empty()) {
                sceneIndex = i;
                break;
            }
        }
    }
    if (sceneIndex >= 0 && sceneIndex < (int)gltf.scenes.size()) {
        for (int nodeIndex : gltf.scenes[sceneIndex].nodes)
            walk(walk, nodeIndex, identity);
    }
    if (model->indices.empty() || model->positions.empty()) {
        result->error = "no triangle geometry";
        result->parse_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0).count();
        return result;
    }

    const float yaw = yaw_offset_deg * kPi / 180.0f;
    const float cy = std::cos(yaw);
    const float sy = std::sin(yaw);
    const size_t vcount = model->positions.size() / 3;
    for (size_t i = 0; i < vcount; ++i) {
        float x = model->positions[i * 3 + 0];
        float z = model->positions[i * 3 + 2];
        model->positions[i * 3 + 0] = x * cy + z * sy;
        model->positions[i * 3 + 2] = -x * sy + z * cy;
        float nx = model->normals[i * 3 + 0];
        float nz = model->normals[i * 3 + 2];
        model->normals[i * 3 + 0] = nx * cy + nz * sy;
        model->normals[i * 3 + 2] = -nx * sy + nz * cy;
    }

    float mn[3] = {1e30f, 1e30f, 1e30f};
    float mx[3] = {-1e30f, -1e30f, -1e30f};
    for (size_t i = 0; i < vcount; ++i) {
        for (int k = 0; k < 3; ++k) {
            float v = model->positions[i * 3 + k];
            if (v < mn[k]) mn[k] = v;
            if (v > mx[k]) mx[k] = v;
        }
    }
    float dim[3] = {mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]};
    float horiz = dim[0] > dim[2] ? dim[0] : dim[2];
    if (horiz <= 1e-6f) {
        result->error = "degenerate bounding box";
        result->parse_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0).count();
        return result;
    }
    const float scale = 1.0f / horiz;
    const float cx = (mn[0] + mx[0]) * 0.5f;
    const float cyy = (mn[1] + mx[1]) * 0.5f;
    const float cz = (mn[2] + mx[2]) * 0.5f;
    for (size_t i = 0; i < vcount; ++i) {
        model->positions[i * 3 + 0] = (model->positions[i * 3 + 0] - cx) * scale;
        model->positions[i * 3 + 1] = (model->positions[i * 3 + 1] - cyy) * scale;
        model->positions[i * 3 + 2] = (model->positions[i * 3 + 2] - cz) * scale;
    }
    model->dims[0] = dim[0] * scale;
    model->dims[1] = dim[1] * scale;
    model->dims[2] = dim[2] * scale;
    model->vertex_count = (int)vcount;
    model->triangle_count = (int)(model->indices.size() / 3);

    result->model = model;
    result->parse_ms = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - t0).count();
    return result;
}

}
