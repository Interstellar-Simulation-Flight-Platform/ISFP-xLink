#ifndef CSL_MANAGER_H
#define CSL_MANAGER_H

// CSLAircraft / CSLManager (src/mapping/csl_manager.cpp, 部分插值实现位于
// src/mapping/pos_simulator.cpp): CSL 模型生命周期 + 双样本插值管线

#include "isfp_base.h"

namespace ISFP {
    // CSL Struct
    struct CSLConfig
    {
        std::string csl_path;
        std::vector<std::string> aircraft_mapped;
    };

    // CSL Aircraft
    class CSLAircraft {
        public:
        CSLAircraft();
        ~CSLAircraft();
        bool LoadModel(const char* objFilePath);
        void UpdatePosition(const FlightData& data);
        void Hide();
        void Destroy();

        const std::string& GetCallsign() const { return m_callsign; }
        double GetLatitude() const { return m_latitude; }
        double GetLongitude() const { return m_longitude; }
        double GetAltitude() const { return m_altitude; }
    private:
        XPLMObjectRef obj_ = nullptr;
        XPLMInstanceRef instance_ = nullptr;
        XPLMProbeRef terrain_probe_ = nullptr;
        XPLMDrawInfo_t draw_info_;
        // 地面高程探针缓存: 每 0.1s 探测一次, 其余帧复用上次结果
        double probe_last_t_ = -1.0;
        double probe_ground_y_ = -1e9;
        int probe_last_result_ = -1;
        float probe_last_y_ = 0.0f;

        std::string m_callsign; // 模型的呼号
        double m_latitude;      // 模型实际纬度
        double m_longitude;     // 模型实际经度
        double m_altitude;      // 模型实际高度（米）
        double cg_offset_m_ = -1.0; // 模型原点离地高度, -1 表示尚未确定
    };

    // ==================== CSL Dual-Sample Interpolation ====================
    // One network sample of an online plane, stamped with the local
    // steady-clock time at which the packet arrived.
    struct PlaneSample {
        double t = 0.0;                          // SteadyNowSeconds() at receive
        double lat = 0.0, lon = 0.0;             // deg
        double alt_msl = 0.0;                    // 米, MSL
        double heading = 0.0;                    // deg, continuous (unwrapped across samples)
        double gs_kts = 0.0;                     // groundspeed, knots
        double pitch = 0.0, bank = 0.0;          // deg
        // 灯光开关快照 (插值时从活动段的新样本复制到位姿, 不做插值);
        // 包未携带时 lights_known=false, 由启发式接管
        bool lights_known = false;
        bool lights_nav = false, lights_taxi = false, lights_landing = false;
        bool lights_beacon = false, lights_strobe = false;
        float flap_ratio = 0.0f, thrust_ratio = 0.0f;
        bool on_ground = false;
    };

    // Per-plane runtime state (keyed by callsign, owned by CSLManager)
    struct PlaneRt {
        std::deque<PlaneSample> samples;         // oldest -> newest, max 3 kept
        CSLAircraft* ac = nullptr;               // rendered model (null while load failed)
        std::string model, airline, family;      // CSL mapping inputs
        double last_seen = 0.0;                  // steady seconds of newest sample
        bool hidden = false;                     // model currently hidden (stale data)
        bool model_missing_logged_ = false;      // aircraft 为空时只记一次诊断日志
    };

    // CSL Manager
    class CSLManager{
    public:
        CSLManager();
        ~CSLManager();
        bool Initialize();
        bool Start();
        void Stop();
        void Shutdown();
        void DestroyAllAircraft();

        // ---- Dual-sample interpolation pipeline (X-Plane main thread only) ----
        // Reconcile the newest player list into the per-callsign sample buffers.
        void UpdatePlayerSamples(const std::vector<FlightData>& players, double now_s);
        // Compute interpolated poses on the delayed render clock and push them
        // to the CSL instances; also refreshes g_draw_players for labels.
        // 作用: 在渲染时钟上插值并更新 CSL 实例位置
        // 调用时机: 每帧 (CSLFrameLoopCallback)
        void TickInterpolation(double now_s);

        CSLAircraft* CreateAircraftByModelName(const std::string& model_name, const std::string& airline_code = "", const std::string& aircraft_family = "");

        size_t GetAircraftCount() const;

        // Drop the cached CSL_Config.json and re-read it from disk
        void ReloadConfigCache();

    private:
        bool initialized_ = false;
        bool running_ = false;

        // Online planes keyed by callsign; owns the CSLAircraft instances
        std::map<std::string, PlaneRt> planes_;

        // Render clock: rendered time = now - render_delay_. The delay tracks
        // the sample interval so the renderer stays between the two newest
        // samples of each plane (interpolation instead of extrapolation).
        double last_packet_t_ = 0.0;
        double packet_interval_ema_ = 5.0;
        int ema_updates_ = 0;                    // EMA 快速锁定计数 (前 2 次直接置值)
        double sample_interval_ema_ = 5.0;       // 位置样本间隔 (上游 ~5s 一次)
        int sample_ema_updates_ = 0;
        double render_delay_ = 6.0;              // 当前生效的渲染延迟 (平滑跟随 target_delay_)
        double target_delay_ = 6.0;              // 由样本间隔 EMA 算出的目标延迟
        double last_tick_s_ = 0.0;               // 上次 TickInterpolation 时间 (帧间隔计算)
        double last_render_t_ = 0.0;             // 上一帧渲染时钟 (单调保护)

        // 未发机型飞机的兜底映射模型 (plugin.csl.fallback_model, 惰性加载;
        // 空串 = 不兜底仅显示标签)
        std::string fallback_model_;
        bool fallback_loaded_ = false;

        // CSL config cache (avoids re-parsing CSL_Config.json per spawned plane)
        bool cfg_cached_ = false;
        std::string cfg_csl_path_;
        json cfg_aircraft_map_;
        void EnsureConfigCache();
    };

    // CSL Config management
    std::string GetConfigFilePath();
    bool LoadCSLConfig(CSLConfig& outCfg);
    void SaveCSLConfig(const CSLConfig& cfg);
    void ValidateAndUpdateCSLConfig();

    // Profiles path helper
    std::string GetProfilesPath();

    // Global instances (defined in main.cpp)
    extern CSLManager* g_csl;
    extern std::atomic<bool> g_csl_enabled;

} // namespace ISFP

#endif // CSL_MANAGER_H
