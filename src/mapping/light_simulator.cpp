#include "light_simulator.h"
#include "config_manager.h"
#include "utils.h"
#include "logger.h"
#include <cmath>
#include <map>
#include <string>
#include <algorithm>

#undef min
#undef max

namespace ISFP
{
    // ==================== LightSimulator: CSL 灯光/操纵面模拟 ====================
    // 对标 xPilot 的方案: 每架飞机的灯光开关状态驱动 CSL 模型灯光。X-Plane 的
    // CSL 包 (X-CSL / Bluebell 等) 按出处的 XPMP2 约定绑定 libxplanemp/controls/*
    // 数据ref, 这里注册同名数据ref, 让现有 CSL 包无需改动即可点亮灯光。
    //
    // 每机差异值通过实例化 API 传递 (XPLMInstance.h): 数据ref名字列表传给
    // XPLMCreateInstance, 每帧把与列表顺序一致的浮点块传给
    // XPLMInstanceSetPosition — 每架飞机各自获得自己的齿轮/襟翼/灯光状态,
    // 不需要任何绘制回调 (xPilot 走 XPMP2 绘制回调设置同一批数据ref)。
    //
    // 状态来源分两级:
    //   1. 网络包显式携带 (lights_known, client 侧发送灯光开关) -> 直接采用;
    //   2. FSD9/API 包不带灯光 -> 按地速分段的启发式推断 (VATSIM 机组常态)。

    // ---- 数据ref名字表 (顺序 = 每实例浮点块顺序) ----
    static const char* const kControlDatarefs[] = {
        "libxplanemp/controls/gear_ratio",        // 0 起落架收放
        "libxplanemp/controls/flap_ratio",        // 1 襟翼
        "libxplanemp/controls/thrust_ratio",      // 2 推力
        "libxplanemp/controls/taxi_lites_on",     // 3 滑行灯
        "libxplanemp/controls/landing_lites_on",  // 4 着陆灯
        "libxplanemp/controls/beacon_lites_on",   // 5 信标灯
        "libxplanemp/controls/strobe_lites_on",   // 6 频闪灯
        "libxplanemp/controls/nav_lites_on",      // 7 导航灯
        nullptr,                                   // 列表以空指针结尾 (SDK 要求)
    };
    static_assert(sizeof(kControlDatarefs) / sizeof(kControlDatarefs[0]) - 1
                  == LightSimulator::kInstanceDatarefCount,
                  "control dataref table must match kInstanceDatarefCount");

    // 全局兜底读取: 每机真实值走实例浮点块, 该访问器仅服务于
    // 实例化路径之外的消费者 (如场景 OBJ 引用同名数据ref)
    static float AccessZeroFloat(void*) { return 0.0f; }

    // 齿轮收放的每机动画状态 (速率限位, 模拟收放过程)
    struct GearState {
        float ratio = 0.0f;
        double last_t = 0.0;
    };

    LightSimulator& LightSimulator::Get() {
        static LightSimulator inst;
        return inst;
    }

    bool LightSimulator::Initialize() {
        if (registered_) return true;

        // 总开关 (Settings.json): 关闭时不注册任何数据ref,
        // 实例按无自定义数据ref创建, 与旧版行为一致
        enabled_ = g_config ? g_config->GetBool("plugin.csl.lights.enabled", true) : true;
        if (!enabled_) {
            Logger::Main("ISFP-xLink:LightSim:灯光模拟已禁用 (plugin.csl.lights.enabled=false)\n");
            registered_ = true; // 只标记一次, 避免每帧重试
            return true;
        }

        // SDK 要求: OBJ 加载前数据ref必须已注册 (即使值走实例块)。
        // 若其他 XPMP2 系插件 (如 xPilot) 已注册同名数据ref, 跳过注册但
        // 仍把名字列入实例列表 — 实例块在绘制时逐机覆盖取值。
        for (int i = 0; i < kInstanceDatarefCount; ++i) {
            dr_[i] = nullptr;
            if (XPLMFindDataRef(kControlDatarefs[i]) != nullptr) {
                Logger::Main(("ISFP-xLink:LightSim:数据ref已被其他插件注册, 跳过: "
                              + std::string(kControlDatarefs[i]) + "\n").c_str());
                continue;
            }
            dr_[i] = XPLMRegisterDataAccessor(kControlDatarefs[i],
                            xplmType_Float, 0,
                            nullptr, nullptr,
                            AccessZeroFloat, nullptr,
                            nullptr, nullptr,
                            nullptr, nullptr,
                            nullptr, nullptr,
                            nullptr, nullptr,
                            nullptr, nullptr);
        }
        registered_ = true;
        Logger::Main("ISFP-xLink:LightSim:灯光模拟初始化完成 (8 项控制数据ref)\n");
        return true;
    }

    void LightSimulator::Shutdown() {
        if (!registered_) return;
        if (enabled_) {
            for (int i = 0; i < kInstanceDatarefCount; ++i) {
                if (dr_[i]) {
                    XPLMUnregisterDataAccessor(dr_[i]);
                    dr_[i] = nullptr;
                }
            }
        }
        gear_state_.clear();
        registered_ = false;
        enabled_ = false;
    }

    bool LightSimulator::Ready() const {
        return registered_ && enabled_;
    }

    const char** LightSimulator::InstanceDatarefNames() const {
        return const_cast<const char**>(kControlDatarefs);
    }

    // 计算一架飞机当前的控制/灯光状态 (显式包数据优先, 否则启发式)
    PlaneLights LightSimulator::Compute(const FlightData& pose) {
        PlaneLights out;
        if (!Ready()) return out;

        const double now = SteadyNowSeconds();
        const float gs = static_cast<float>(pose.groundspeed);

        // ---- 齿轮: FSD 系数据包不带齿轮位置, 按地速推断并做收放动画 ----
        // 地速 <200kt 视为齿轮放下 (起飞/进近/地面), 收放速率 0.25/s ≈ 4s 全程
        const float gear_target = (gs < 200.0f) ? 1.0f : 0.0f;
        if (!pose.callsign.empty()) {
            GearState& st = gear_state_[pose.callsign];
            const float rate = 0.25f * static_cast<float>(std::max(now - st.last_t, 0.0));
            st.last_t = now;
            if (st.ratio < gear_target)
                st.ratio = std::min(gear_target, st.ratio + rate);
            else
                st.ratio = std::max(gear_target, st.ratio - rate);
            out.gear_ratio = st.ratio;
        } else {
            // 无呼号的临时生成 (如 SpawnCSLAircraftAtLocation): 不留状态
            out.gear_ratio = gear_target;
        }

        // ---- 襟翼/推力: 数据包携带则透传 (缺省 0) ----
        out.flap_ratio = pose.flaps_ratio;
        out.thrust_ratio = pose.throttle_ratio;

        if (pose.lights_known) {
            // 显式开关状态 (client 发送的灯光字段)
            out.taxi_lites    = pose.lights_taxi    ? 1.0f : 0.0f;
            out.landing_lites = pose.lights_landing ? 1.0f : 0.0f;
            out.beacon_lites  = pose.lights_beacon  ? 1.0f : 0.0f;
            out.strobe_lites  = pose.lights_strobe  ? 1.0f : 0.0f;
            out.nav_lites     = pose.lights_nav     ? 1.0f : 0.0f;
            return out;
        }

        // ---- 启发式灯光 (FSD9/API 包不含灯光开关), 贴合 VATSIM 机组常态:
        // 导航灯上电常开; 信标灯随启动/移动点亮; 滑行灯/着陆灯/频闪灯按
        // 地速分段在滑行、起飞/着陆之间切换 ----
        const bool gear_down = gs < 200.0f;
        out.nav_lites     = 1.0f;
        out.beacon_lites  = (gs > 1.0f)  ? 1.0f : 0.0f;
        out.taxi_lites    = (gear_down && gs <= 25.0f) ? 1.0f : 0.0f;
        out.landing_lites = (gear_down && gs > 25.0f && gs < 250.0f) ? 1.0f : 0.0f;
        out.strobe_lites  = (gear_down && gs > 15.0f) ? 1.0f : 0.0f;
        return out;
    }

    // 按数据ref名字表顺序打包每实例浮点块
    void LightSimulator::PackInstanceBlock(const PlaneLights& l,
                                           float out[kInstanceDatarefCount]) const {
        out[0] = l.gear_ratio;
        out[1] = l.flap_ratio;
        out[2] = l.thrust_ratio;
        out[3] = l.taxi_lites;
        out[4] = l.landing_lites;
        out[5] = l.beacon_lites;
        out[6] = l.strobe_lites;
        out[7] = l.nav_lites;
    }

    void LightSimulator::Remove(const std::string& callsign) {
        gear_state_.erase(callsign);
    }

    void LightSimulator::RemoveAll() {
        gear_state_.clear();
    }

} // namespace ISFP
