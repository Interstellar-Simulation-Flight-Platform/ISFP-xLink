#ifndef NAV_DISPLAY_H
#define NAV_DISPLAY_H

#include "isfp_base.h"
#include <string>
#include <vector>
#include <map>
#include <mutex>
#include <atomic>
#include <thread>
#include <chrono>
#include <memory>

struct ImVec2;
struct ImDrawList;

namespace ISFP {

class PlaneIcon2D;
class Plane3DRenderer;

// ==================== Geo.ISFP-cPak v3 reader (merged from nav_geo_pak) ====
// Reader for the Geo.ISFP-cPak packed airport data source - cPak v3
// ("ISFP-Geo-2026", same container as the current GDE build):
//   header : magic(13) | i32 kdfSaltLen | kdfSalt | i32 ckLen(=32)
//            | ckEnc(32) | i32 entryCount
//   index  : per entry [u16 nameLen | name(utf8) | u64 offset | u64 size
//            | u32 crc32]   (offset absolute from pack start)
//   body   : per entry [u8 nonce[12] || ChaCha20(qCompress(plain), CK, nonce)]
//   tail   : u8 mac[32] = HMAC-SHA256(mk, magic..body end)
//            mk = SHA-256("ISFP-cPak-mac" || RK)
//            RK = SHA-256("ISFP-GeoPak-3" || shardA || shardN(12) || shardB)
//            CK = ChaCha20(random 32B, RK, deriveNonce(kdfSalt))  (wrapped)
// Entries are "<ICAO>/<ICAO>.json". Open() unwraps CK, verifies the pack MAC
// (one streaming pass, constant memory) and parses the index; entry bodies
// are read on demand (seek + decrypt + inflate), one airport at a time.
class NavGeoPak {
public:
    struct Entry {
        std::string name;
        unsigned long long offset = 0;
        unsigned long long size = 0;  // nonce(12) + ciphertext
        unsigned int crc = 0;         // plaintext crc32
    };

    bool Open(const std::string& pakPathUtf8);
    void Close();
    bool IsOpen() const { return !path_.empty(); }
    size_t Count() const { return index_.size(); }

    // Upper-case alnum ICAO (3-4 chars) -> pack entry
    const Entry* Find(const std::string& icao) const;

    // Decrypt + decompress one entry into out (plaintext GeoJSON)
    bool ReadEntry(const Entry& e, std::string& out) const;

private:
    std::string path_;
    std::vector<Entry> index_;
    std::unordered_map<std::string, size_t> byIcao_;
    unsigned char ck_[32];   // per-pack content key (unwrapped at Open)
    bool ck_valid_ = false;
};

// ==================== Airport Geometry Data ====================
// Parsed from apt.dat

// A single polyline segment: either a ground-network edge (ATC taxi route
// from 1202/1206, or an edge of the curated .tgx graph) or the outline of a
// 110 pavement polygon (apt.dat underlay)
struct NavTaxiSegment {
    double lat1, lon1;
    double lat2, lon2;
    std::string name;      // taxiway designator, e.g. "A" (network edges only)
    bool pavement = false; // true: 110 pavement outline, no designator
};

// Runway polygon (simple rectangle from two endpoints + width)
struct NavRunway {
    double lat1, lon1;
    double lat2, lon2;
    float width_m;
    std::string ident; // e.g. "08L/26R"
};

// Named label point (tgx LABELS section): taxiway designators like "A"/"B1"
struct NavTaxiNode {
    double lat, lon;
    std::string name;
};

// Parking stand / gate (from 1300+1301 records)
struct NavGate {
    double lat, lon;
    std::string name; // e.g. "103", "D3"
};

// Full airport geometry
struct NavAirportData {
    bool valid = false;
    std::string icao;
    std::string name;
    double ref_lat = 0.0, ref_lon = 0.0; // airport reference point
    std::vector<NavTaxiSegment> taxi_segments;     // display + routing lines (Geo taxiway LineStrings)
    std::vector<NavTaxiSegment> network_edges;     // ROUTING source: same as taxi_segments for Geo data
    std::vector<NavTaxiSegment> pavement_segments; // apron polygon outlines (Geo apron fill)
    // Full apron polygon rings (lon/lat pairs) for Gaode-style fills
    std::vector<std::vector<std::pair<double, double>>> pavement_rings;
    std::vector<NavRunway> runways;
    std::vector<NavTaxiNode> named_nodes;
    std::vector<NavGate> gates;
    bool has_network = false; // true when taxi_segments is a real taxi network
};

// ==================== Camera State ====================
// Interpolates between top-down orthographic (t=0) and
// tilted perspective third-person view (t=1)

struct NavCamera {
    // Camera follow mode, cycled by the mode button:
    //   Normal: free map, no follow, runway horizontal (heading + 90)
    //   AlwaysNorth: follow aircraft position, north up
    //   Nav: follow aircraft, nose up, closest 3P zoom
    //   Custom: user-rotated view (right-drag), follows aircraft position
    enum class FollowMode { Normal = 0, AlwaysNorth = 1, Nav = 2, Custom = 3 };

    // Zoom: meters per screen pixel at t=0 (top-down)
    float zoom = 4.0f;              // 0.5 = very close, 15 = far / whole airport
    float tilt = 0.0f;              // 0..1, ortho -> perspective blend
    float heading_offset = 0.0f;    // camera rotation around target (deg), 0 = north up
    float cur_rot_ = 0.0f;          // smoothed actual rotation (deg), eases toward target

    // Zoom saved when leaving Normal mode; restored on return
    float pre_follow_zoom_ = 4.0f;
    bool has_pre_follow_zoom_ = false;
    float zoom_anim_target_ = 0.0f; // >0 while animating zoom to this value

    FollowMode mode = FollowMode::Normal;

    // Pan offset from aircraft position when not following (meters, east/north)
    double pan_east = 0.0;
    double pan_north = 0.0;

    // Legacy flag kept for compatibility: true in any follow mode
    bool follow_aircraft = true;

    // Set when the user drags the map while in a follow mode: the view pans
    // freely and stops following the aircraft, but keeps the mode's rotation
    bool follow_paused_ = false;

    // Set when switching into Nav mode: the pan eases to zero so the view
    // animates from the current position to following the aircraft
    bool nav_transition_panning_ = false;

    // Set after a manual wheel zoom in Nav mode so the zoom isn't eased
    // back to the default close-up value
    bool nav_zoom_locked_ = false;

    void Reset() {
        zoom = 4.0f;
        tilt = 0.0f;
        heading_offset = 0.0f;
        pan_east = 0.0;
        pan_north = 0.0;
        mode = FollowMode::Normal;
        follow_aircraft = false;
        follow_paused_ = false;
        nav_transition_panning_ = false;
        nav_zoom_locked_ = false;
        has_pre_follow_zoom_ = false;
        zoom_anim_target_ = 0.0f;
        // cur_rot_ intentionally not reset: the camera eases smoothly
        // back to the new target rotation instead of snapping
    }
};

// ==================== NavDisplay Manager ====================

class NavDisplayManager {
public:
    NavDisplayManager();
    ~NavDisplayManager();

    bool Initialize();
    void Shutdown();

    // Toggle window visibility
    void SetVisible(bool v) { visible_ = v; }
    bool IsVisible() const { return visible_; }
    void ToggleVisible() { visible_ = !visible_; }

    // Called every frame from ImGui Render to draw the nav window
    void Render();

    // Apply wheel input directly (from XPLM wheel callback); +1 = zoom in
    void ApplyWheel(int clicks) { pending_wheel_ += clicks; }

    // True after the user manually picked an ICAO; auto-detect then skips
    bool IsManualIcaoLocked() const { return manual_icao_lock_.load(); }
    void SetManualIcaoLock(bool v) { manual_icao_lock_.store(v); }

    // Request async load of airport data for an ICAO
    void RequestAirport(const std::string& icao);

    // Reload the airport nearest to the aircraft (double-click reset)
    void ReloadCurrentAirport();

    // ---- Map style (Gaode-like theming) ----
    enum class NavMapStyle { Classic = 0, GaodeDay = 1, GaodeNight = 2 };

    // Per-layer palette/widths/LOD thresholds. Classic mirrors the original
    // hardcoded palette (zero regression); GaodeDay/GaodeNight mimic Amap.
    struct NavStyle {
        const char* name_cn;
        const char* name_en;
        unsigned int bg, status_bg, ui_text, debug_text;
        unsigned int runway, runway_center, runway_text;
        unsigned int taxi_casing, taxi_main, taxi_link;
        unsigned int pavement_line_primary, pavement_line, pavement_fill;
        unsigned int route_casing, route_fill, route_passed, route_text;
        unsigned int acft_dot, acft_ring, acft_cone, acft_halo;
        unsigned int gate_dot, gate_text, label_text, label_shadow;
        unsigned int bubble_bg, bubble_text;
        float taxi_main_w, route_w;
        float anchor_y;                            // Nav-mode screen anchor (0.5 = centered)
        float lod_label, lod_stand, lod_stand_txt; // cam_scale thresholds
        bool runway_dashed, acft_dot_style;        // Classic: triangle, no dashes
    };
    const NavStyle& GetStyle() const;
    void CycleStyle();   // Classic -> GaodeDay -> GaodeNight -> Classic (persists)

    // ---- Click-to-plan taxi routing (X-Plane apt.dat ground network) ----

    // One node of the taxi routing graph (ENU cached for A*)
    struct RouteNode {
        double lat, lon;
        double east, north;
        std::vector<std::pair<int, double>> adj; // neighbor index + meters
    };

    // Plan a taxi route from the aircraft to a map point (ENU meters,
    // airport-relative) and hand the polyline to TaxiNav. Returns false
    // with a reason string in err when planning is impossible.
    bool PlanTaxiRoute(double click_east, double click_north, std::string& err);
    bool IsRouteActive() const { return route_active_; }
    // Drop the planned route (world corridor returns to demo behavior)
    void ClearTaxiRoute();

private:
    // Worker thread: read the ICAO entry from the Geo pack and parse it
    static void ParseWorker(NavDisplayManager* self, std::string icao, unsigned int epoch);
    // Parse one airport GeoJSON (Geo.ISFP-cPak entry payload) into out
    static bool ParseGeoJson(const std::string& jsonText, const std::string& icao,
                             NavAirportData& out);

    // ---- Taxi routing helpers (main thread, called from Render) ----
    // Build the routing graph from airport_.network_edges; nodes deduped on
    // the 1e-6 deg grid, edges bidirectional with Euclidean weights
    void BuildRouteGraph(std::vector<RouteNode>& nodes) const;
    // Inverse of ENUToScreen for ground-plane points: intersect the view
    // ray with the ENU z=0 plane (analytic for the fixed-slab camera)
    bool ScreenToENU(const ImVec2& px, const ImVec2& origin, const ImVec2& size,
                     double& east, double& north) const;

    // Planned route state (Render thread only)
    bool route_active_ = false;
    std::vector<std::pair<double, double>> route_enu_; // polyline, ENU meters
    double route_len_m_ = 0.0;
    std::string route_msg_;                            // transient status text
    std::chrono::steady_clock::time_point route_msg_until_{};
    // Single-click planning with double-click disambiguation
    bool click_pending_ = false;
    double click_e_ = 0.0, click_n_ = 0.0;
    std::chrono::steady_clock::time_point click_pending_at_{};
    float click_press_x_ = 0.0f, click_press_y_ = 0.0f;
    bool click_press_valid_ = false;

    // Geo pack data source (<XP root>/Data/Geo.ISFP-cPak), opened in Initialize
    NavGeoPak pak_;
    bool pak_warned_ = false;
    std::string pak_path_; // 解析后的 pak 路径 (RequestAirport 按需重试打开用)

    // Project ENU meters (deg-relative to reference point) to local ENU meters
    void LatLonToENU(double lat, double lon, double& east, double& north) const;

    // Project a world-space segment with near-plane clipping in camera space
    // (depth is linear along the segment, so the crossing is interpolated).
    // Returns false when the segment is fully behind the near plane.
    bool ProjectSegment(double e1, double n1, double e2, double n2,
                        const ImVec2& origin, const ImVec2& size,
                        ImVec2& out1, ImVec2& out2) const;

    // Project ENU meters to window-local pixels using current camera
    // Returns false if behind camera in perspective mode
    bool ENUToScreen(double east, double north,
                     const ImVec2& origin, const ImVec2& size,
                     ImVec2& out) const;

    bool initialized_ = false;
    bool visible_ = false;

    NavCamera camera_;

    // Current airport data (guarded by mutex, swapped atomically)
    std::mutex data_mutex_;
    NavAirportData airport_;
    std::string loaded_icao_;
    std::atomic<bool> loading_{false};
    std::thread parse_thread_;
    unsigned int parse_epoch_ = 0; // increments per request to invalidate stale workers

    // Single-airport residency (user spec): only the CURRENT airport's Geo
    // data is held in memory - switching destroys it before extracting the
    // next one (no cross-airport cache).
    std::string current_icao_; // last detected nearest airport

    // ICAO whose camera rotation has already been snapped after data load;
    // a new ICAO snaps the rotation to the current mode's target (no easing)
    std::string rot_snap_icao_;

    // Persisted nav window size (pixels), loaded from Settings.json
    int saved_win_w_ = 0;
    int saved_win_h_ = 0;
    bool win_size_loaded_ = false;
    std::chrono::steady_clock::time_point last_win_size_save_{};

    // ICAO picker state: click shows "----", type a code, Enter loads it
    bool icao_editing_ = false;
    bool icao_focus_requested_ = false;
    char icao_input_[8] = {};

    // Set when the user manually picked an airport so the auto-detect in
    // main.cpp does not switch back to the aircraft's nearest airport
    std::atomic<bool> manual_icao_lock_{false};

    // Wheel input queued from the XPLM wheel callback, consumed in Render()
    std::atomic<int> pending_wheel_{0};

    // Per-frame cached transform values (set in Render before drawing)
    double cam_center_east_ = 0.0, cam_center_north_ = 0.0;
    float cam_scale_ = 1.0f;   // pixels per meter
    float cam_cos_ = 1.0f, cam_sin_ = 0.0f;
    float cam_eye_h_ = 100.0f; // virtual eye height for perspective mode

    // Map style + vertical screen anchor (px, >=0 shifts the tracked point
    // below the window center; applied symmetrically in ENUToScreen /
    // ProjectSegment / ScreenToENU)
    NavMapStyle style_ = NavMapStyle::Classic;
    bool style_loaded_ = false;
    float anchor_px_ = 0.0f;

    // Own-aircraft 2D icon / 3D model
    std::unique_ptr<PlaneIcon2D> plane_icon2d_;
    std::unique_ptr<Plane3DRenderer> plane_3d_;
    bool plane_visual_3d_ = false;
    bool plane_cfg_loaded_ = false;
    int plane_mode_cfg_ = 0;
    int plane_trigger_cfg_ = 0;
    float plane_icon_size_cfg_ = 26.0f;
    float plane_model_size_cfg_ = 72.0f;
    bool plane_shadow_cfg_ = true;
    std::string own_icao_;
    int own_engine_count_ = 0;
    std::chrono::steady_clock::time_point own_type_poll_{};
    bool own_type_polled_ = false;
};

extern NavDisplayManager* g_navdisplay;
extern std::atomic<bool> g_navdisplay_enabled;

} // namespace ISFP

#endif // NAV_DISPLAY_H
