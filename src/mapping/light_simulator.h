#ifndef LIGHT_SIMULATOR_H
#define LIGHT_SIMULATOR_H

// LightSimulator (src/mapping/light_simulator.cpp): CSL 灯光/操纵面模拟

#include "isfp_base.h"

namespace ISFP {
    // ==================== CSL 灯光/操纵面模拟 ====================
    // 一架飞机的每实例控制状态 (数据ref块, 顺序见 light_simulator.cpp)
    struct PlaneLights {
        float gear_ratio = 0.0f;      // libxplanemp/controls/gear_ratio
        float flap_ratio = 0.0f;      // libxplanemp/controls/flap_ratio
        float thrust_ratio = 0.0f;    // libxplanemp/controls/thrust_ratio
        float taxi_lites = 0.0f;      // libxplanemp/controls/taxi_lites_on
        float landing_lites = 0.0f;   // libxplanemp/controls/landing_lites_on
        float beacon_lites = 0.0f;    // libxplanemp/controls/beacon_lites_on
        float strobe_lites = 0.0f;    // libxplanemp/controls/strobe_lites_on
        float nav_lites = 0.0f;       // libxplanemp/controls/nav_lites_on
    };

    // 灯光模拟器 (src/mapping/light_simulator.cpp):
    // 注册 libxplanemp/controls/* 数据ref (xPilot/XPMP2 同名约定, 现有 CSL
    // 包无需改动即可使用), 每帧通过实例浮点块下发每机齿轮/襟翼/灯光状态。
    class LightSimulator {
        public:
        static constexpr int kInstanceDatarefCount = 8;
        static LightSimulator& Get();
        // 必须在第一个 CSL OBJ 加载之前调用 (SDK 要求 OBJ 加载时数据ref已存在)
        bool Initialize();
        void Shutdown();
        bool Ready() const;
        // 传给 XPLMCreateInstance 的名字列表 (含结尾 nullptr, 共 8+1 项)
        const char** InstanceDatarefNames() const;
        // 位姿 -> 灯光/控制状态 (显式包字段优先, 否则启发式; 齿轮带收放动画)
        PlaneLights Compute(const FlightData& pose);
        // 按数据ref顺序打包实例浮点块
        void PackInstanceBlock(const PlaneLights& l,
                               float out[kInstanceDatarefCount]) const;
        void Remove(const std::string& callsign);   // 齿轮动画状态随飞机销毁清理
        void RemoveAll();

        private:
        LightSimulator() = default;
        bool registered_ = false;
        bool enabled_ = false;
        XPLMDataRef dr_[kInstanceDatarefCount] = {};
        struct GearState {
            float ratio = 0.0f;
            double last_t = 0.0;
        };
        std::map<std::string, GearState> gear_state_;
    };

} // namespace ISFP

#endif // LIGHT_SIMULATOR_H
