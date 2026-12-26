#include "wakeflow.h"
#include <cmath>
#include <map>
#include <string>
#include "logger.h"

namespace ISFP
{
    // ==================== WakeFlow: 尾流模拟 ====================
    // Per-aircraft wake turbulence sources, modelled after xPilot's approach
    // (CSL model -> Doc8643 WTC -> lift). On X-Plane 11 there is no sim-side
    // wake dataref API (that is X-Plane 12), so the simulated state is
    // published through isfp/wakeflow/* datarefs for consumers.

    // Simplified Doc8643 wake-turbulence-category lookup by ICAO type
    static const char* WtcOfIcaoType(const std::string& t) {
        static const char* const jumbo[] = { "A388" };              // J
        static const char* const heavy[] = { "B744", "B748", "B772", "B773",
            "B77W", "B77L", "A342", "A343", "A344", "A345", "A346",
            "MD11", "MD11F", "IL76", "AN12", "AN124" };              // H
        static const char* const light[] = { "C152", "C162", "C172", "C182",
            "C206", "C208", "C210", "P28A", "P28B", "PA28", "PA38",
            "DA20", "DA40", "DA42", "SR20", "SR22", "BE58", "B350",
            "C25A", "C25B", "C25C", "C510", "C525", "C550", "C551",
            "C560", "LJ45", "LJ60", "LJ70", "LJ75", "GLF4", "GLF5",
            "GLEX", "GL7T", "FA50", "FA7X", "E55P", "PC12", "TBM9" }; // L
        for (const char* k : jumbo) if (t == k) return "J";
        for (const char* k : heavy) if (t == k) return "H";
        for (const char* k : light) if (t == k) return "L";
        return "M";
    }

    // Rough maximum takeoff mass by WTC, used for the lift estimate
    static float MassOfWtc(const std::string& wtc) {
        if (wtc == "J") return 500000.0f;
        if (wtc == "H") return 250000.0f;
        if (wtc == "L") return 6000.0f;
        return 60000.0f; // M
    }

    // ---- dataref accessors (isfp/wakeflow/*) ----
    static int AccessActiveCount(void*) {
        return static_cast<int>(WakeFlow::Get().ActiveCount());
    }
    static float AccessTotalLift(void*) {
        return WakeFlow::Get().TotalLiftN();
    }

    WakeFlow& WakeFlow::Get() {
        static WakeFlow inst;
        return inst;
    }

    void WakeFlow::Initialize() {
        if (dr_active_ || dr_lift_) return;
        dr_active_ = XPLMRegisterDataAccessor("isfp/wakeflow/active_count",
                        xplmType_Int, 0,
                        AccessActiveCount, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr);
        dr_lift_ = XPLMRegisterDataAccessor("isfp/wakeflow/total_lift_n",
                        xplmType_Float, 0,
                        nullptr, nullptr,
                        AccessTotalLift, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr,
                        nullptr, nullptr);
        Logger::Main("ISFP-xLink:WakeFlow:尾流模拟初始化完成\n");
    }

    void WakeFlow::Shutdown() {
        if (dr_active_) { XPLMUnregisterDataAccessor(dr_active_); dr_active_ = nullptr; }
        if (dr_lift_) { XPLMUnregisterDataAccessor(dr_lift_); dr_lift_ = nullptr; }
        sources_.clear();
    }

    void WakeFlow::Update(const std::string& callsign, double lat, double lon,
                          double alt_msl, float heading_deg, float gs_kts,
                          bool on_ground, const std::string& icao_type) {
        if (callsign.empty()) return;
        (void)gs_kts; // reserved for wake strength scaling
        Source& s = sources_[callsign];
        s.lat = lat;
        s.lon = lon;
        s.alt_msl = alt_msl;
        s.heading = heading_deg;
        s.on_ground = on_ground;
        s.wtc = WtcOfIcaoType(icao_type);
        s.mass_kg = MassOfWtc(s.wtc);

        // Lift: zero on the ground, mass * g airborne (xPilot-style GetLift)
        s.lift_n = on_ground ? 0.0f : s.mass_kg * 9.81f;
    }

    void WakeFlow::Remove(const std::string& callsign) {
        sources_.erase(callsign);
    }

    void WakeFlow::RemoveAll() {
        sources_.clear();
    }

    float WakeFlow::GetLift(const std::string& callsign) const {
        auto it = sources_.find(callsign);
        return it == sources_.end() ? 0.0f : it->second.lift_n;
    }

    float WakeFlow::TotalLiftN() const {
        float sum = 0.0f;
        for (const auto& kv : sources_) sum += kv.second.lift_n;
        return sum;
    }

} // namespace ISFP
