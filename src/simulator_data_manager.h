#ifndef SIMULATOR_DATA_MANAGER_H
#define SIMULATOR_DATA_MANAGER_H

// DataRefManager (src/simulator_data_manager.cpp): 本机 X-Plane 数据ref读写

#include "isfp_base.h"

namespace ISFP {
    // DataRef manager class
    class DataRefManager {
    public:
        DataRefManager();
        ~DataRefManager();

        bool Initialize();
        void Shutdown();

        FlightData GetFlightData();

        void SetCom1Freq(int freq);
        void SetCom2Freq(int freq);
        void SetTransponder(int code);

    private:
        void FindDataRefs();

        XPLMDataRef dr_latitude_;
        XPLMDataRef dr_longitude_;
        XPLMDataRef dr_altitude_;
        XPLMDataRef dr_elevation_;
        XPLMDataRef dr_pitch_;
        XPLMDataRef dr_roll_;
        XPLMDataRef dr_heading_;
        XPLMDataRef dr_indicated_airspeed_;
        XPLMDataRef dr_true_airspeed_;
        XPLMDataRef dr_groundspeed_;
        XPLMDataRef dr_vertical_speed_;
        XPLMDataRef dr_altitude_msl_;
        XPLMDataRef dr_altitude_agl_;
        XPLMDataRef dr_mag_heading_;
        XPLMDataRef dr_true_heading_;
        XPLMDataRef dr_com1_freq_;
        XPLMDataRef dr_com2_freq_;
        XPLMDataRef dr_transponder_;
        XPLMDataRef dr_transponder_mode_;
        XPLMDataRef dr_gear_deploy_;
        XPLMDataRef dr_flaps_ratio_;
        XPLMDataRef dr_throttle_ratio_;
    };

    // Global instance (defined in main.cpp)
    extern DataRefManager* g_datarefs;

} // namespace ISFP

#endif // SIMULATOR_DATA_MANAGER_H
