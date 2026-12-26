#ifndef WAKEFLOW_H
#define WAKEFLOW_H

// WakeFlow (src/mapping/wakeflow.cpp): 尾流模拟

#include "isfp_base.h"

namespace ISFP {
    // Wake turbulence simulation (src/mapping/wakeflow.cpp)
    class WakeFlow {
        public:
        static WakeFlow& Get();
        void Initialize();   // registers isfp/wakeflow/* datarefs
        void Shutdown();
        // Feed one rendered plane per tick; icao_type drives the WTC category
        void Update(const std::string& callsign, double lat, double lon,
                    double alt_msl, float heading_deg, float gs_kts,
                    bool on_ground, const std::string& icao_type);
        void Remove(const std::string& callsign);
        void RemoveAll();
        float GetLift(const std::string& callsign) const; // N, 0 on ground
        size_t ActiveCount() const { return sources_.size(); }
        float TotalLiftN() const;
        private:
        WakeFlow() = default;
        struct Source {
            double lat = 0.0, lon = 0.0, alt_msl = 0.0;
            float heading = 0.0f;
            float mass_kg = 60000.0f;
            std::string wtc = "M";
            bool on_ground = true;
            float lift_n = 0.0f;
        };
        std::map<std::string, Source> sources_;
        XPLMDataRef dr_active_ = nullptr;
        XPLMDataRef dr_lift_ = nullptr;
    };

} // namespace ISFP

#endif // WAKEFLOW_H
