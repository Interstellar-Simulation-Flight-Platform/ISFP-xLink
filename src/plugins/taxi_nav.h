#ifndef TAXI_NAV_H
#define TAXI_NAV_H

#include "isfp_base.h"
#include "XPLMScenery.h"
#include <string>
#include <vector>

namespace ISFP {

// Taxi guidance corridor: marching arrows between two edge rails with a
// translucent diagonal hatch fill, following a straight-turn-straight path
// built from the aircraft's position and heading. Rendered through a draw
// callback (legacy OpenGL) instead of OBJ instances so the visible length,
// opacity and spacing can be changed at runtime through the reserved API.
// The centerline markers are either marching arrows or a chain of glowing
// dots (GuidanceStyle) — the two styles are mutually exclusive.
class TaxiNav {
public:
    TaxiNav() = default;
    ~TaxiNav();

    // Centerline marker style; arrows and dots cannot render together
    enum class GuidanceStyle { Arrows = 0, Dots = 1 };

    // Creates the terrain probe and registers the draw callback
    bool Initialize();
    // Unregisters the callback and releases the probe
    void Shutdown();

    // Builds the path at the aircraft's current position and starts rendering
    void Show();
    // Stops rendering and releases per-show data
    void Hide();
    void Toggle();
    bool IsShown() const { return shown_; }

    // Cycles Arrows -> Dots -> Arrows (menu entry for the demo)
    void ToggleStyle();
    GuidanceStyle GetStyle() const { return style_; }
    void SetStyle(GuidanceStyle s) { style_ = s; }

    // ---- Planned taxi route (nav display click-to-plan) ----

    // Path source: the demo corridor built from the aircraft pose, or a
    // planned taxi route pushed by the nav display via LoadRoute
    enum class PathSource { Demo = 0, Route = 1 };
    PathSource GetSource() const { return source_; }

    // One polyline vertex in X-Plane local coords (x east, z south)
    struct RoutePoint { double x, z; };

    // Replace the path with a planned route: corners are filleted, the
    // centerline is sampled and terrain-probed, full length becomes visible
    // and the corridor starts rendering immediately
    void LoadRoute(const std::vector<RoutePoint>& poly);
    // Drop the route; the corridor returns to demo mode (hidden until
    // toggled again from the menu or a new route is planned)
    void ClearRoute();

    // ---- Reserved runtime API (call sites to be finalized later) ----

    // Clamps how much of the path is drawn, in meters from the start
    void SetVisibleLength(double meters) { visible_len_ = meters; }
    double GetVisibleLength() const { return visible_len_; }

    // Overall transparency, 0..1 (1 = fully opaque)
    void SetOpacity(float alpha01) { opacity_ = alpha01; }
    float GetOpacity() const { return opacity_; }

    // Distance between marching arrows, meters
    void SetArrowSpacing(double meters) { arrow_spacing_ = meters; }
    double GetArrowSpacing() const { return arrow_spacing_; }

    // Lateral distance of each edge rail from the path centerline, meters
    void SetRailOffset(double meters) { corridor_half_ = meters; }
    double GetRailOffset() const { return corridor_half_; }

    // Distance between guidance dots, meters (Dots style)
    void SetDotSpacing(double meters) { dot_spacing_ = meters; }
    double GetDotSpacing() const { return dot_spacing_; }

    // Diamond diameter of a guidance dot, meters (Dots style)
    void SetDotSize(double meters) { dot_size_ = meters; }
    double GetDotSize() const { return dot_size_; }

    // Route corner arc radius (also used by the pushback start blend)
    static constexpr double kRouteTurnRadius = 30.0; // meters
    // Fidelity gate: a fitted turn arc is kept only when it stays within this
    // distance of EVERY original turn-region vertex (nav_disp polyline is
    // authoritative); deeper corner cuts fall back to the exact network path
    static constexpr double kArcMaxDev = 2.0; // meters

private:
    struct PathSample {
        double x, z;      // world X/Z (demo: offset from origin; route: absolute)
        float heading;    // true heading, deg (0 = north)
        float y;          // absolute local Y (ground + clearance)
        double s;         // arc length from path start (PoseAt segment lookup)
    };

    // Load the OBJ light fixture used by the Dots style (next to the .xpl,
    // under taxi_lights/). Falls back to flat quads when the asset is absent.
    bool TryLoadDotObj();

    void BuildPath();
    // Build path_ from a planned route polyline (fillets + sampling + probes)
    void BuildRoutePath(const std::vector<RoutePoint>& poly);
    // Cut the first `meters` off the path start (boundary sample interpolated);
    // route mode trims kStartOffset so the corridor begins ahead of the nose
    void TrimPathStart(double meters);
    // Interpolated pose at arc length s (world coords already applied)
    void PoseAt(double s, double& x, double& y, double& z, float& heading) const;
    void DrawCorridor() const;
    void Tick(float dt);

    static int DrawCB(XPLMDrawingPhase inPhase, int inIsBefore, void* inRefcon);
    static float FlightLoopCB(float inElapsedSinceLastCall,
                              float inElapsedTimeSinceLastFlightLoop,
                              int inCounter, void* inRefcon);

    bool initialized_ = false;
    bool shown_ = false;
    XPLMProbeRef probe_ = nullptr;
    XPLMFlightLoopID flight_loop_ = nullptr;

    // OBJ light fixture for the Dots style (null -> flat-quad fallback)
    XPLMObjectRef dot_obj_ = nullptr;
    mutable std::vector<XPLMDrawInfo_t> dot_infos_;

    std::vector<PathSample> path_;
    double path_len_ = 0.0;
    double march_offset_ = 0.0;

    // Runtime-tunable state (see setters above)
    double visible_len_ = 400.0;
    double arrow_spacing_ = 15.75;
    float opacity_ = 0.6f;
    double corridor_half_ = 4.5;
    GuidanceStyle style_ = GuidanceStyle::Arrows;
    PathSource source_ = PathSource::Demo;
    double dot_spacing_ = 7.0;   // dots per meter of path
    double dot_size_ = 0.9;      // diamond diameter, meters

    // Fixed geometry defaults
    static constexpr double kStep = 0.25;        // path sample step, meters
    static constexpr double kStartOffset = 24.0; // path start ahead of aircraft
    static constexpr double kStraight = 40.0;    // each straight segment, meters
    static constexpr double kTurnRadius = 20.0;
    static constexpr double kSegLen = 2.5;       // rail/hatch segment length
    static constexpr double kRailWidth = 0.35;   // edge rail thickness
    static constexpr double kMarchSpeed = 2.25;  // arrow march speed, m/s
    static constexpr double kArrowLen = 5.1;     // arrow length (x1.5 OBJ scale)
    static constexpr double kArrowWidth = 3.0;   // arrow head width
    static constexpr double kDotHalo = 1.6;      // halo half-size = dot_size * this

    // Demo origin in local coords (aircraft position at Show time)
    double origin_x_ = 0.0, origin_y_ = 0.0, origin_z_ = 0.0;
    float base_hdg_ = 0.0f; // aircraft heading at Show time; path aligns to it
};

extern TaxiNav* g_taxi_nav;

} // namespace ISFP

#endif // TAXI_NAV_H
