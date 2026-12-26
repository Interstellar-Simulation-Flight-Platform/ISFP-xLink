#include "taxi_nav.h"
#include "logger.h"
#include <XPLMScenery.h>
#include <XPLMDisplay.h>
#include <GL/gl.h>
#include <cmath>
#include <cstring>
#include <string>
#include <algorithm>

#undef min
#undef max

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ISFP {

TaxiNav* g_taxi_nav = nullptr;

static const double DEG2RAD = M_PI / 180.0;
static const double RAD2DEG = 180.0 / M_PI;

// Load the OBJ light fixture for the Dots style. The asset is deployed next
// to the .xpl under taxi_lights/; the .xpl location is resolved through the
// plugin registry (with a fixed fallback path). XPLMLoadObject needs an
// X-Plane-root-relative path.
bool TaxiNav::TryLoadDotObj() {
    if (dot_obj_) return true;

    std::string rel;
    char self_path[512] = {};
    XPLMPluginID self = XPLMFindPluginBySignature(PLUGIN_SIGNATURE);
    if (self != XPLM_NO_PLUGIN_ID) {
        XPLMGetPluginInfo(self, nullptr, self_path, nullptr, nullptr);
    }
    if (self_path[0]) {
        std::string p = self_path;
        std::replace(p.begin(), p.end(), '\\', '/');
        char xp_root[512] = {};
        XPLMGetSystemPath(xp_root);
        std::string root = xp_root;
        std::replace(root.begin(), root.end(), '\\', '/');
        if (!root.empty() && root.back() != '/') root += '/';
        std::string p_lower = p, root_lower = root;
        std::transform(p_lower.begin(), p_lower.end(), p_lower.begin(), ::tolower);
        std::transform(root_lower.begin(), root_lower.end(), root_lower.begin(), ::tolower);
        // The path may come back absolute; strip the X-Plane root if present
        if (!root_lower.empty() && p_lower.find(root_lower) == 0) {
            p = p.substr(root.length());
        }
        size_t slash = p.find_last_of('/');
        if (slash != std::string::npos) {
            rel = p.substr(0, slash + 1) + "taxi_lights/light_dot.obj";
        }
    }
    if (rel.empty()) {
        rel = "Resources/plugins/ISFP_xLink/win_x64/taxi_lights/light_dot.obj";
    }

    dot_obj_ = XPLMLoadObject(rel.c_str());
    if (dot_obj_) {
        Logger::Main(("ISFP-xLink:TaxiNav:光点OBJ已加载: " + rel + "\n").c_str());
    } else {
        Logger::Main("ISFP-xLink:TaxiNav:光点OBJ加载失败,光点样式回退为平面贴片\n");
    }
    return dot_obj_ != nullptr;
}

TaxiNav::~TaxiNav() { Shutdown(); }

// Creates the terrain probe and registers the draw callback
bool TaxiNav::Initialize() {
    if (initialized_) return true;

    probe_ = XPLMCreateProbe(xplm_ProbeY);
    if (!probe_) {
        Logger::Main("ISFP-xLink:TaxiNav:Probe创建失败\n");
        return false;
    }
    // xplm_Phase_Modern3D: the only 3D scene phase still called under the
    // XP11.50+ Vulkan/Metal backends (legacy xplm_Phase_Objects is not)
    if (!XPLMRegisterDrawCallback(DrawCB, xplm_Phase_Modern3D, 1, this)) {
        Logger::Main("ISFP-xLink:TaxiNav:DrawCallback注册失败\n");
        XPLMDestroyProbe(probe_);
        probe_ = nullptr;
        return false;
    }

    initialized_ = true;
    Logger::Main("ISFP-xLink:TaxiNav:初始化完成\n");
    return true;
}

// Unregisters the callback and releases the probe
void TaxiNav::Shutdown() {
    if (!initialized_) return;
    Hide();
    XPLMUnregisterDrawCallback(DrawCB, xplm_Phase_Modern3D, 1, this);
    if (probe_) { XPLMDestroyProbe(probe_); probe_ = nullptr; }
    if (dot_obj_) { XPLMUnloadObject(dot_obj_); dot_obj_ = nullptr; }
    initialized_ = false;
    Logger::Main("ISFP-xLink:TaxiNav:已关闭\n");
}

// Show at the aircraft's current position, or hide
void TaxiNav::Toggle() {
    if (shown_) Hide();
    else Show();
}

// Cycle the centerline marker style (arrows <-> dots)
void TaxiNav::ToggleStyle() {
    style_ = (style_ == GuidanceStyle::Arrows) ? GuidanceStyle::Dots
                                               : GuidanceStyle::Arrows;
    Logger::Main(style_ == GuidanceStyle::Dots
        ? "ISFP-xLink:TaxiNav:指引样式 -> 光点\n"
        : "ISFP-xLink:TaxiNav:指引样式 -> 箭头\n");
}

// Show: the demo path follows the aircraft pose; a planned route is
// already loaded by LoadRoute and is shown as-is
void TaxiNav::Show() {
    if (!initialized_ || shown_) return;

    if (source_ == PathSource::Demo) {
        static XPLMDataRef dr_x = XPLMFindDataRef("sim/flightmodel/position/local_x");
        static XPLMDataRef dr_y = XPLMFindDataRef("sim/flightmodel/position/local_y");
        static XPLMDataRef dr_z = XPLMFindDataRef("sim/flightmodel/position/local_z");
        static XPLMDataRef dr_psi = XPLMFindDataRef("sim/flightmodel/position/psi");
        if (!dr_x || !dr_y || !dr_z) return;

        origin_x_ = XPLMGetDatad(dr_x);
        origin_y_ = XPLMGetDatad(dr_y);
        origin_z_ = XPLMGetDatad(dr_z);
        base_hdg_ = dr_psi ? static_cast<float>(XPLMGetDataf(dr_psi)) : 0.0f;

        BuildPath();
        visible_len_ = 400.0; // demo default
    }
    // Route source: path already loaded by LoadRoute() (samples absolute)

    TryLoadDotObj();
    shown_ = true;
    march_offset_ = 0.0;

    XPLMCreateFlightLoop_t fl = { 0 };
    fl.structSize = sizeof(fl);
    fl.phase = xplm_FlightLoop_Phase_AfterFlightModel;
    fl.callbackFunc = FlightLoopCB;
    fl.refcon = this;
    flight_loop_ = XPLMCreateFlightLoop(&fl);
    if (flight_loop_) XPLMScheduleFlightLoop(flight_loop_, -1.0f, 1);

    Logger::Main("ISFP-xLink:TaxiNav:显示\n");
}

// Stops rendering
void TaxiNav::Hide() {
    if (flight_loop_) {
        XPLMDestroyFlightLoop(flight_loop_);
        flight_loop_ = nullptr;
    }
    if (shown_) {
        shown_ = false;
        Logger::Main("ISFP-xLink:TaxiNav:隐藏\n");
    }
}

// Samples the straight -> right-turn -> straight path (starting ahead of
// the nose, aligned to the aircraft heading) and probes ground height
void TaxiNav::BuildPath() {
    path_.clear();
    const double arc = 20.0 * M_PI / 2.0; // quarter-circle length (R=20)
    path_len_ = 40.0 + arc + 40.0;
    const size_t n = static_cast<size_t>(path_len_ / kStep) + 1;
    path_.reserve(n);

    for (size_t i = 0; i < n; ++i) {
        double s = (i < n - 1) ? (i * kStep) : path_len_;
        double x, z, hdg;
        if (s < 40.0) {
            // Segment 1: straight ahead, starting kStartOffset past the nose
            x = 0.0; z = -(24.0 + s); hdg = 0.0;
        } else if (s < 40.0 + arc) {
            // Arc: right turn from forward to starboard, center (20, -64)
            double a = (s - 40.0) / 20.0;
            x = 20.0 - 20.0 * std::cos(a);
            z = -(24.0 + 40.0 + 20.0 * std::sin(a));
            hdg = a;
        } else {
            // Segment 2: starboard direction
            double d = s - 40.0 - arc;
            x = 20.0 + d;
            z = -(24.0 + 40.0 + 20.0);
            hdg = M_PI / 2.0;
        }

        // Rotate the path-local offset into the world by the aircraft
        // heading so the path leads away from the nose direction
        double h = base_hdg_ * DEG2RAD;
        double e = x, nn = -z; // path frame: east / north offsets
        XPLMProbeInfo_t pi;
        pi.structSize = sizeof(pi);
        float gy = static_cast<float>(origin_y_);
        if (probe_ && XPLMProbeTerrainXYZ(probe_,
                                static_cast<float>(origin_x_ + x), 5000.0f,
                                static_cast<float>(origin_z_ + z), &pi)
                == xplm_ProbeHitTerrain) {
            gy = pi.locationY;
        }

        PathSample ps;
        ps.x = e * std::cos(h) + nn * std::sin(h);
        ps.z = e * std::sin(h) - nn * std::cos(h);
        float hdg_deg = base_hdg_ + static_cast<float>(hdg * RAD2DEG);
        while (hdg_deg >= 360.0f) hdg_deg -= 360.0f;
        while (hdg_deg < 0.0f) hdg_deg += 360.0f;
        ps.heading = hdg_deg;
        ps.y = gy;
        ps.s = s;
        path_.push_back(ps);
    }
}

// Build path_ from a planned route polyline (X-Plane local coords, origin
// is zero): merge each turn region into a single tangent arc, sample the
// centerline every ~2 m and probe the terrain every ~5 m. Samples are
// absolute, so PoseAt works unchanged.
void TaxiNav::BuildRoutePath(const std::vector<RoutePoint>& poly) {
    path_.clear();
    path_len_ = 0.0;
    if (poly.size() < 2) return;

    // ---- Pass 1: turn clustering. A turn region (one or several consecutive
    //      same-sign corners — apt.dat junctions often produce two fillet
    //      points joined by a short connector) is replaced by a SINGLE arc
    //      tangent to the entry and exit straights, so every turn renders as
    //      one smooth curve instead of arc-segment-arc chains. ----
    std::vector<RoutePoint> dense;
    dense.push_back(poly.front());
    const double kTurnThresh = 0.14; // rad (~8 deg): below counts as straight
    const int m = (int)poly.size();

    auto turn_at = [&](int i) {
        // signed turn angle at interior vertex i, 0 when degenerate
        double d1 = std::hypot(poly[i].x - poly[i - 1].x, poly[i].z - poly[i - 1].z);
        double d2 = std::hypot(poly[i + 1].x - poly[i].x, poly[i + 1].z - poly[i].z);
        if (d1 < 1e-6 || d2 < 1e-6) return 0.0;
        double u1x = (poly[i].x - poly[i - 1].x) / d1, u1z = (poly[i].z - poly[i - 1].z) / d1;
        double u2x = (poly[i + 1].x - poly[i].x) / d2, u2z = (poly[i + 1].z - poly[i].z) / d2;
        return std::atan2(u1x * u2z - u1z * u2x, u1x * u2x + u1z * u2z);
    };
    auto emit_straight = [&](const RoutePoint& p) {
        // drop redundant subdivision points on an already-straight run
        if (dense.size() >= 2) {
            const RoutePoint& a = dense[dense.size() - 2];
            const RoutePoint& b = dense.back();
            double abx = b.x - a.x, abz = b.z - a.z;
            double bpx = p.x - b.x, bpz = p.z - b.z;
            double lab = std::hypot(abx, abz), lbp = std::hypot(bpx, bpz);
            if (lbp < 3.0 && lab > 1e-6 && lbp > 1e-6 &&
                (abx * bpx + abz * bpz) / (lab * lbp) > 0.99) {
                return; // collinear continuation
            }
        }
        dense.push_back(p);
    };

    int j = 1;
    while (j < m) {
        double tj = (j < m - 1) ? turn_at(j) : 0.0;
        if (j == m - 1 || std::fabs(tj) < kTurnThresh) {
            emit_straight(poly[j]);
            ++j;
            continue;
        }

        // ---- Turn region [j..k]: consecutive same-sign turns ----
        const double sign = (tj > 0.0) ? 1.0 : -1.0;
        int k = j;
        while (k + 1 <= m - 2) {
            double t2 = turn_at(k + 1);
            if (std::fabs(t2) < kTurnThresh || (t2 > 0.0 ? 1.0 : -1.0) != sign) break;
            ++k;
        }

        // Fit ONE arc tangent to the entry straight (last emitted point ->
        // poly[j]) and the exit straight (poly[k] -> poly[k+1]); the virtual
        // corner is the intersection of those two lines
        const double inx = dense.back().x, inz = dense.back().z;
        double l1x = poly[j].x - inx, l1z = poly[j].z - inz;
        double l2x = poly[k + 1].x - poly[k].x, l2z = poly[k + 1].z - poly[k].z;
        double l1 = std::hypot(l1x, l1z), l2 = std::hypot(l2x, l2z);
        bool fitted = false;
        double den = l1x * l2z - l1z * l2x;
        if (l1 > 1e-6 && l2 > 1e-6 && std::fabs(den) > 1e-9) {
            double s = ((poly[k].x - inx) * l2z - (poly[k].z - inz) * l2x) / den;
            if (s > 1e-6) {
                double cxv = inx + l1x * s, czv = inz + l1z * s;
                // The corner must sit near the turn region: apt.dat legs run
                // hundreds of meters, so a shallow crossing or a gentle curve
                // makes the entry/exit tangents intersect far away — the arc
                // then flung the corridor along that far direction and it
                // never stopped at the destination.
                const double near_cap = std::max(100.0, 1.5 * std::min(l1, l2));
                double d_cj = std::hypot(cxv - poly[j].x, czv - poly[j].z);
                double d_ck = std::hypot(cxv - poly[k].x, czv - poly[k].z);
                double exit_run = std::hypot(poly[k + 1].x - cxv, poly[k + 1].z - czv);
                double u1x = l1x / l1, u1z = l1z / l1;
                double u2x = l2x / l2, u2z = l2z / l2;
                double ct = std::atan2(u1x * u2z - u1z * u2x, u1x * u2x + u1z * u2z);
                if (d_cj <= near_cap && d_ck <= near_cap && exit_run > 1e-6 &&
                    std::fabs(ct) > kTurnThresh && (ct > 0.0 ? 1.0 : -1.0) == sign) {
                    double r = kRouteTurnRadius;
                    double T = r * std::tan(std::fabs(ct) * 0.5);
                    // tan(ct/2) explodes toward 180 deg (near-U-turns where a
                    // route arrives and the tail doubles back): without an
                    // absolute cap the tangent offsets ran hundreds of meters
                    // past the destination and hairpinned back.
                    const double Tmax = std::min(0.6 * exit_run, 2.0 * kRouteTurnRadius);
                    if (T > Tmax) { T = Tmax; r = T / std::tan(std::fabs(ct) * 0.5); }

                    // Snapshot: the trim below may pop already-emitted points;
                    // if the arc is rejected afterwards they must be restored
                    // so the fallback never leaves a gap in the polyline.
                    const size_t dense_snap = dense.size();
                    while (dense.size() > 1) {
                        const RoutePoint& b = dense.back();
                        double dx = cxv - b.x, dz = czv - b.z;
                        double along = dx * u1x + dz * u1z;      // distance to corner
                        double perp = std::fabs(dx * u1z - dz * u1x);
                        if (along >= T || perp > 0.5) {
                            if (along < T) { // blocked by a non-collinear point
                                T = std::max(along * 0.8, 0.6);
                                r = T / std::tan(std::fabs(ct) * 0.5);
                            }
                            break;
                        }
                        dense.pop_back();
                    }
                    if (T <= 0.5) {
                        dense.resize(dense_snap); // arc rejected: undo the trim
                    } else {
                        double sxv = cxv - u1x * T, szv = czv - u1z * T;
                        double exv = cxv + u2x * T, ezv = czv + u2z * T;
                        // Center on the INNER side of the turn: rotating the
                        // radial vector (start-center) by ct must land on the
                        // arc end. The old dot-product flip picked the OUTER
                        // side, sweeping the arc the wrong way around — the
                        // loop-and-jump read as sharp corners with rails
                        // crossing and arrows pointing off-path.
                        double sgn = (ct > 0.0) ? 1.0 : -1.0;
                        double mx = -u1z * sgn, mz = u1x * sgn;
                        double ccx = sxv + mx * r, ccz = szv + mz * r;
                        // Fidelity gate: nav_disp's polyline is authoritative.
                        // Keep the fitted arc only when it stays within
                        // kArcMaxDev of every original turn-region vertex -
                        // deeper corner cuts (gentle curves with long legs,
                        // large junctions) are rejected and the exact network
                        // path is followed instead.
                        double max_dev = 0.0;
                        for (int q = j; q <= k; ++q)
                            max_dev = std::max(max_dev,
                                std::fabs(std::hypot(poly[q].x - ccx, poly[q].z - ccz) - r));
                        if (max_dev > kArcMaxDev) {
                            dense.resize(dense_snap); // reject: undo the trim
                        } else {
                            dense.push_back({ sxv, szv });
                            double a0 = std::atan2(szv - ccz, sxv - ccx);
                            int steps = std::max(2, (int)std::ceil(std::fabs(ct) * r / 1.0));
                            for (int q = 1; q < steps; ++q) {
                                double ang = a0 + ct * ((double)q / steps);
                                dense.push_back({ ccx + r * std::cos(ang), ccz + r * std::sin(ang) });
                            }
                            dense.push_back({ exv, ezv });
                            fitted = true;
                        }
                    }
                }
            }
        }
        if (!fitted) {
            // geometry did not allow a single arc: keep the original vertices
            for (int q = j; q <= k; ++q) dense.push_back(poly[q]);
        }
        j = k + 1; // the exit vertex is handled by the next iteration
    }
    if (dense.size() < 2) return;

    // ---- Pass 2: sample every ~2 m, probe terrain every ~5 m ----
    static XPLMDataRef dr_y = XPLMFindDataRef("sim/flightmodel/position/local_y");
    float gy = dr_y ? (float)XPLMGetDatad(dr_y) : 0.0f; // fallback before first probe hit
    double since_probe = 1e9;
    float last_hdg = 0.0f;
    path_.reserve(dense.size() * 2);

    for (size_t i = 0; i + 1 < dense.size(); ++i) {
        double dx = dense[i + 1].x - dense[i].x;
        double dz = dense[i + 1].z - dense[i].z;
        double seg = std::hypot(dx, dz);
        if (seg < 1e-6) continue;
        float hdg = (float)(std::atan2(dx, -dz) * RAD2DEG); // 0 = north (z = -north)
        while (hdg < 0.0f) hdg += 360.0f;
        while (hdg >= 360.0f) hdg -= 360.0f;
        last_hdg = hdg;
        int steps = std::max(1, (int)std::ceil(seg / 2.0));
        double step = seg / steps;
        const double seg_start = path_len_;
        for (int k = 0; k < steps; ++k) {
            double u = (double)k / steps;
            double x = dense[i].x + dx * u;
            double z = dense[i].z + dz * u;
            if (since_probe >= 5.0 && probe_) {
                XPLMProbeInfo_t pi;
                pi.structSize = sizeof(pi);
                if (XPLMProbeTerrainXYZ(probe_, (float)x, 5000.0f, (float)z, &pi)
                        == xplm_ProbeHitTerrain) {
                    gy = pi.locationY;
                }
                since_probe = 0.0;
            }
            PathSample ps;
            ps.x = x;
            ps.z = z;
            ps.heading = hdg;
            ps.y = gy;
            ps.s = seg_start + seg * u;
            path_.push_back(ps);
            since_probe += step;
        }
        path_len_ = seg_start + seg;
    }
    // Final vertex
    PathSample ps;
    ps.x = dense.back().x;
    ps.z = dense.back().z;
    ps.heading = last_hdg;
    ps.y = gy;
    ps.s = path_len_;
    path_.push_back(ps);
}

// Cut the first `meters` off the path start (route mode trims kStartOffset
// so the corridor begins ahead of the nose instead of rendering under the
// aircraft and clipping into the cockpit view). The boundary sample is
// interpolated so the visible corridor starts exactly at the offset.
void TaxiNav::TrimPathStart(double meters) {
    if (path_.size() < 3 || meters <= 0.0) return;

    // Walk segments until the cut point is crossed
    double acc = 0.0;
    size_t idx = 0;
    while (idx + 1 < path_.size() && acc < meters) {
        const PathSample& a = path_[idx];
        const PathSample& b = path_[idx + 1];
        acc += std::hypot(b.x - a.x, b.z - a.z);
        ++idx;
    }
    if (acc < meters) { // whole path shorter than the offset
        path_.clear();
        path_len_ = 0.0;
        return;
    }

    // Interpolate the boundary sample between idx-1 and idx
    const PathSample& a = path_[idx - 1];
    const PathSample& b = path_[idx];
    double seg = std::hypot(b.x - a.x, b.z - a.z);
    double u = (seg > 1e-6) ? (1.0 - (acc - meters) / seg) : 0.0;
    u = std::clamp(u, 0.0, 1.0);
    PathSample cut;
    cut.x = a.x + (b.x - a.x) * u;
    cut.z = a.z + (b.z - a.z) * u;
    cut.y = a.y + (b.y - a.y) * u;
    float dh = b.heading - a.heading;
    while (dh > 180.0f) dh -= 360.0f;
    while (dh < -180.0f) dh += 360.0f;
    cut.heading = a.heading + dh * static_cast<float>(u);

    path_.erase(path_.begin(), path_.begin() + idx); // drop samples before the cut
    path_.front() = cut;
    path_len_ -= meters;
    if (path_len_ < 0.0) path_len_ = 0.0;
    for (auto& ps : path_) // rebase arc lengths to the new start
        ps.s = std::max(0.0, ps.s - meters);
}

// Replace the path with a planned taxi route (from the nav display) and
// show it; corners filleted + terrain probed, full length visible
void TaxiNav::LoadRoute(const std::vector<RoutePoint>& poly) {
    if (!initialized_ || poly.size() < 2) return;

    origin_x_ = origin_y_ = origin_z_ = 0.0; // route samples are absolute
    base_hdg_ = 0.0f;
    BuildRoutePath(poly);
    if (path_.size() < 2) return;

    // Start the corridor ahead of the nose: the first leg runs from the
    // aircraft's own position, which rendered the decal under the fuselage
    TrimPathStart(kStartOffset);
    if (path_.size() < 2) return;

    visible_len_ = path_len_; // whole route visible
    march_offset_ = 0.0;
    source_ = PathSource::Route;

    if (!shown_) Show(); // skips the demo BuildPath for Route source
    Logger::Main(("ISFP-xLink:TaxiNav:滑行路线已加载, 总长 " +
                  std::to_string((int)path_len_) + " m, 样本 " +
                  std::to_string(path_.size()) + "\n").c_str());
}

// Drop the planned route; the corridor returns to demo mode
void TaxiNav::ClearRoute() {
    if (source_ == PathSource::Demo) return;
    source_ = PathSource::Demo;
    if (shown_) Hide();
    Logger::Main("ISFP-xLink:TaxiNav:滑行路线已清除\n");
}

// Interpolated pose at arc length s. Samples carry their own arc length
// (spacing differs: demo 0.25 m, planned routes ~2 m) — the segment is
// located by binary search on that field. The old fixed-step index math
// (s / kStep) was 8x off for route paths, extrapolating along the last
// segment: the corridor never stopped and ran to infinity.
void TaxiNav::PoseAt(double s, double& x, double& y, double& z, float& heading) const {
    if (path_.size() < 2) return;
    double sc = std::clamp(s, 0.0, path_.back().s);
    size_t lo = 0, hi = path_.size() - 1;
    while (lo + 1 < hi) {
        size_t mid = lo + (hi - lo) / 2;
        if (path_[mid].s <= sc) lo = mid; else hi = mid;
    }
    const PathSample& a = path_[lo];
    const PathSample& b = path_[lo + 1];
    double seg = b.s - a.s;
    double frac = (seg > 1e-9) ? (sc - a.s) / seg : 0.0;

    float dh = b.heading - a.heading;
    while (dh > 180.0f) dh -= 360.0f;
    while (dh < -180.0f) dh += 360.0f;

    x = origin_x_ + a.x + (b.x - a.x) * frac;
    y = a.y + (b.y - a.y) * frac + 0.05;
    z = origin_z_ + a.z + (b.z - a.z) * frac;
    heading = a.heading + dh * static_cast<float>(frac);
}

// Renders the corridor: hatch+rails+arrows (Arrows style) or a chain of
// OBJ light fixtures (Dots style) — the decal banding is arrows-only
void TaxiNav::DrawCorridor() const {
    if (path_.empty()) return;
    const double L = std::min(path_len_, visible_len_);
    if (L < 1.0) return;

    // Save state we are going to touch and set up decal rendering
    glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    const float A = std::clamp(opacity_, 0.0f, 1.0f);
    double x = 0.0, y = 0.0, z = 0.0;
    float hdg = 0.0f;

    if (style_ == GuidanceStyle::Arrows) {
        // Starboard unit vector for a world heading h (deg): (cos h, sin h)
        auto lateral = [](double x, double z, float hdg, double off,
                          double& ox, double& oz) {
            double hr = hdg * DEG2RAD;
            ox = x + std::cos(hr) * off;
            oz = z + std::sin(hr) * off;
        };

        // ---- Hatch fill: translucent band + diagonal slashes ----
        glColor4f(0.27f, 0.63f, 1.0f, A * 0.22f);
        glBegin(GL_QUADS);
        for (double s = 0.0; s < L; s += kSegLen) {
            double s2 = std::min(s + kSegLen, L);
            PoseAt(s, x, y, z, hdg);
            double l1x, l1z, r1x, r1z;
            lateral(x, z, hdg, -corridor_half_, l1x, l1z);
            lateral(x, z, hdg, corridor_half_, r1x, r1z);
            PoseAt(s2, x, y, z, hdg);
            double l2x, l2z, r2x, r2z;
            lateral(x, z, hdg, -corridor_half_, l2x, l2z);
            lateral(x, z, hdg, corridor_half_, r2x, r2z);
            glVertex3d(l1x, y, l1z); glVertex3d(r1x, y, r1z);
            glVertex3d(r2x, y, r2z); glVertex3d(l2x, y, l2z);
        }
        glEnd();

        glColor4f(0.27f, 0.63f, 1.0f, A * 0.38f);
        glBegin(GL_QUADS);
        for (double s = 0.0; s < L; s += kSegLen) {
            // One diagonal slash per segment: leans forward across the corridor
            double sA = s, sB = std::min(s + 0.9, L), sC = std::min(s + 0.9 + 1.1, L),
                   sD = std::min(s + 1.1, L);
            PoseAt(sA, x, y, z, hdg);
            double lx, lz, rx, rz;
            lateral(x, z, hdg, -corridor_half_, lx, lz);
            glVertex3d(lx, y, lz);
            PoseAt(sD, x, y, z, hdg);
            lateral(x, z, hdg, -corridor_half_, lx, lz);
            glVertex3d(lx, y, lz);
            PoseAt(sC, x, y, z, hdg);
            lateral(x, z, hdg, corridor_half_, rx, rz);
            glVertex3d(rx, y, rz);
            PoseAt(sB, x, y, z, hdg);
            lateral(x, z, hdg, corridor_half_, rx, rz);
            glVertex3d(rx, y, rz);
        }
        glEnd();

        // ---- Edge rails: thin solid strips along both sides ----
        glColor4f(0.27f, 0.63f, 1.0f, A);
        glBegin(GL_QUADS);
        for (int side = -1; side <= 1; side += 2) {
            for (double s = 0.0; s < L; s += kSegLen) {
                double s2 = std::min(s + kSegLen, L);
                double half = kRailWidth * 0.5;
                PoseAt(s, x, y, z, hdg);
                double i1x, i1z, o1x, o1z;
                lateral(x, z, hdg, side * corridor_half_ - half, i1x, i1z);
                lateral(x, z, hdg, side * corridor_half_ + half, o1x, o1z);
                PoseAt(s2, x, y, z, hdg);
                double i2x, i2z, o2x, o2z;
                lateral(x, z, hdg, side * corridor_half_ - half, i2x, i2z);
                lateral(x, z, hdg, side * corridor_half_ + half, o2x, o2z);
                glVertex3d(i1x, y + 0.01, i1z); glVertex3d(o1x, y + 0.01, o1z);
                glVertex3d(o2x, y + 0.01, o2z); glVertex3d(i2x, y + 0.01, i2z);
            }
        }
        glEnd();

        // ---- Marching arrows: head triangle + tail rectangle per arrow ----
        const int count = std::max(1, static_cast<int>(std::lround(L / arrow_spacing_)));
        const double spacing = L / count;
        // Arrow local outline (lateral, forward): 7 points, 5 triangles
        const double tip[2] = { 0.0, kArrowLen * 0.53 };
        const double hr[2] = { kArrowWidth * 0.5, kArrowLen * 0.03 };
        const double hl[2] = { -kArrowWidth * 0.5, kArrowLen * 0.03 };
        const double tr[2] = { kArrowWidth * 0.16, kArrowLen * 0.03 };
        const double br[2] = { kArrowWidth * 0.16, -kArrowLen * 0.47 };
        const double bl[2] = { -kArrowWidth * 0.16, -kArrowLen * 0.47 };
        const double tl[2] = { -kArrowWidth * 0.16, kArrowLen * 0.03 };

        glColor4f(0.27f, 0.63f, 1.0f, A);
        glBegin(GL_TRIANGLES);
        for (int i = 0; i < count; ++i) {
            double s = std::fmod(i * spacing + march_offset_, L);
            PoseAt(s, x, y, z, hdg);
            double hr2 = hdg * DEG2RAD;
            double fx = std::sin(hr2), fz = -std::cos(hr2); // forward
            double rx = std::cos(hr2), rz = std::sin(hr2);  // starboard
            auto world = [&](const double* p, double* out) {
                out[0] = x + rx * p[0] + fx * p[1];
                out[1] = y + 0.07;
                out[2] = z + rz * p[0] + fz * p[1];
            };
            const double* t1[3] = { tip, hr, hl };
            const double* t2[3] = { tr, br, bl };
            const double* t3[3] = { tr, bl, tl };
            for (auto* tri3 : { t1, t2, t3 }) {
                for (int k = 0; k < 3; ++k) {
                    double w[3];
                    world(tri3[k], w);
                    glVertex3dv(w);
                }
            }
        }
        glEnd();
    } else if (dot_obj_) {
        // OBJ light fixtures: one XPLMDrawObjects call with N positions,
        // marching along the path with the same clock as the arrows.
        const int dcount = std::max(1, static_cast<int>(std::lround(L / dot_spacing_)));
        const double dspacing = L / dcount;
        dot_infos_.assign(dcount, XPLMDrawInfo_t{});
        for (int i = 0; i < dcount; ++i) {
            double s = std::fmod(i * dspacing + march_offset_, L);
            double dx, dy, dz;
            float dh;
            PoseAt(s, dx, dy, dz, dh);
            XPLMDrawInfo_t& di = dot_infos_[i];
            di.structSize = sizeof(di);
            di.x = static_cast<float>(dx);
            di.y = static_cast<float>(dy);
            di.z = static_cast<float>(dz);
            di.pitch = 0.0f;
            di.heading = dh;
            di.roll = 0.0f;
        }
        XPLMDrawObjects(dot_obj_, dcount, dot_infos_.data(), 0, 1);

        // ---- Additive glow bloom around each fixture ----
        // Two concentric ground-aligned fans per dot, additive blended so
        // overlapping halos brighten instead of occluding; still depth
        // tested against terrain so buildings occlude the bloom.
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        const int kGlowSeg = 12;
        glBegin(GL_TRIANGLES);
        for (int i = 0; i < dcount; ++i) {
            const XPLMDrawInfo_t& di = dot_infos_[i];
            for (int ring = 0; ring < 2; ++ring) {
                const double r = ring ? 0.30 : 0.60;
                glColor4f(0.45f, 0.70f, 1.0f, ring ? A * 0.38f : A * 0.16f);
                for (int k = 0; k < kGlowSeg; ++k) {
                    double a0 = 2.0 * M_PI * k / kGlowSeg;
                    double a1 = 2.0 * M_PI * (k + 1) / kGlowSeg;
                    glVertex3d(di.x, di.y + 0.03, di.z);
                    glVertex3d(di.x + std::cos(a0) * r, di.y + 0.03, di.z + std::sin(a0) * r);
                    glVertex3d(di.x + std::cos(a1) * r, di.y + 0.03, di.z + std::sin(a1) * r);
                }
            }
        }
        glEnd();
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    } else {
        // Fallback when the OBJ asset is missing: a square halo pad + a
        // brighter diamond core per marker, marching along the path with
        // the same clock as the arrows (raised a notch above the decal
        // layer to avoid z-fighting the ground).
        const int dcount = std::max(1, static_cast<int>(std::lround(L / dot_spacing_)));
        const double dspacing = L / dcount;

        for (int pass = 0; pass < 2; ++pass) {
            // pass 0: halo pad (translucent square), pass 1: diamond core
            const double half = pass ? dot_size_ * 0.5 : dot_size_ * 0.5 * kDotHalo;
            if (pass) glColor4f(0.35f, 0.78f, 1.0f, A);
            else      glColor4f(0.35f, 0.78f, 1.0f, A * 0.28f);
            const double yoff = pass ? 0.085 : 0.075;

            glBegin(GL_TRIANGLES);
            for (int i = 0; i < dcount; ++i) {
                double s = std::fmod(i * dspacing + march_offset_, L);
                PoseAt(s, x, y, z, hdg);
                double hr2 = hdg * DEG2RAD;
                double fx = std::sin(hr2), fz = -std::cos(hr2); // forward
                double rx = std::cos(hr2), rz = std::sin(hr2);  // starboard
                auto world = [&](double pl, double pf) {
                    glVertex3d(x + rx * pl + fx * pf, y + yoff, z + rz * pl + fz * pf);
                };
                if (pass) {
                    // diamond: N, E, S, W corners as two triangles
                    world(0.0, half);  world(half, 0.0);  world(0.0, -half);
                    world(0.0, half);  world(0.0, -half); world(-half, 0.0);
                } else {
                    // square halo, axis-aligned to the path direction
                    world(-half, -half); world(half, -half); world(half, half);
                    world(-half, -half); world(half, half);  world(-half, half);
                }
            }
            glEnd();
        }
    }

    glPopAttrib();
}

// Draw callback trampoline (runs on the render thread while shown)
int TaxiNav::DrawCB(XPLMDrawingPhase inPhase, int inIsBefore, void* inRefcon) {
    TaxiNav* self = static_cast<TaxiNav*>(inRefcon);
    if (self && self->shown_) self->DrawCorridor();
    return 1;
}

// Per-frame update: advance the march
void TaxiNav::Tick(float dt) {
    if (!shown_ || path_.empty()) return;

    // Guard against timing anomalies so the march stays sane
    dt = std::clamp(dt, 0.0f, 0.1f);
    const double L = std::min(path_len_, visible_len_);
    if (L < 1.0) return;
    march_offset_ = std::fmod(march_offset_ + kMarchSpeed * dt, L);
}

// Flight loop trampoline running every frame while shown
float TaxiNav::FlightLoopCB(float inElapsedSinceLastCall,
                            float inElapsedTimeSinceLastFlightLoop,
                            int inCounter, void* inRefcon) {
    // inElapsedTimeSinceLastFlightLoop is total sim uptime for scheduled
    // loops, not a frame delta — only inElapsedSinceLastCall is per-call
    static_cast<TaxiNav*>(inRefcon)->Tick(inElapsedSinceLastCall);
    return -1.0f; // keep running every frame
}

} // namespace ISFP
