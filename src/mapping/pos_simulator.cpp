#include "csl_manager.h"
#include "config_manager.h"
#include "wakeflow.h"
#include "light_simulator.h"
#include <XPLMGraphics.h>
#include <XPLMScenery.h>
#include "utils.h"
#include <cmath>
#include <algorithm>
#include <cctype>
#include <string>
#include <corecrt_math_defines.h>
#include "logger.h"

#undef min
#undef max

namespace ISFP
{
    // ==================== Interpolation timing policy ====================
    // The rendered clock lags real time by one packet interval (+25% margin),
    // so the renderer normally sits BETWEEN the two newest samples of each
    // plane: smooth Hermite interpolation instead of extrapolation.
    static constexpr double kStaleHideS    = 12.0; // no update this long -> hide model
    static constexpr double kStaleDestroyS = 30.0; // no update this long -> destroy it
    // max dead-reckon past newest sample. 上游源 (VATSIM 系) 对远机约 5s
    // 才更新一次位置, 推算窗口须覆盖整个更新间隔 (否则末端冻结再跳变)
    static constexpr double kExtrapMaxS    = 6.0;

    // ==================== Small math helpers ====================
    static double NormHeadingDeg(double h) {
        h = fmod(h, 360.0);
        if (h < 0) h += 360.0;
        return h;
    }
    // Shortest signed difference between two headings, [-180, 180]
    static double WrapDeltaDeg(double d) {
        d = fmod(d + 180.0, 360.0);
        if (d < 0) d += 360.0;
        return d - 180.0;
    }
    static double ClampD(double v, double lo, double hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }
    static double LerpD(double a, double b, double u) { return a + (b - a) * u; }
    // 灯光开关快照: 样本 -> 位姿 (开关量不做插值)
    static void CopyLights(const PlaneSample& s, FlightData& out) {
        out.lights_known = s.lights_known;
        out.lights_nav = s.lights_nav;
        out.lights_taxi = s.lights_taxi;
        out.lights_landing = s.lights_landing;
        out.lights_beacon = s.lights_beacon;
        out.lights_strobe = s.lights_strobe;
        out.flaps_ratio = s.flap_ratio;
        out.throttle_ratio = s.thrust_ratio;
        out.on_ground = s.on_ground;
    }

    // ==================== Pose interpolation ====================
    // Build the visual pose of a plane at render time t (steady seconds).
    // Between two samples the position follows a cubic Hermite spline in
    // local ENU meters, with velocity tangents taken from each sample's
    // heading/groundspeed: the path is C1-smooth through the sample points
    // (no corner at packet arrival). Altitude uses Hermite with segment
    // climb-rate tangents; heading (unwrapped) and pitch/bank lerp linearly.
    static void InterpolatePose(const PlaneRt& rt, double t, FlightData& out) {
        const auto& s = rt.samples;
        const PlaneSample& newest = s.back();

        if (s.size() < 2 || t >= newest.t) {
            // Before the 2nd sample: hold. Past the newest sample (late/lost
            // packet): bounded dead reckoning along the last known vector.
            double dt = (s.size() < 2) ? 0.0 : ClampD(t - newest.t, 0.0, kExtrapMaxS);
            double lat = newest.lat, lon = newest.lon;
            if (dt > 0.0) {
                PredictAircraftPosition(lat, lon,
                    (float)NormHeadingDeg(newest.heading),
                    (float)newest.gs_kts, dt);
            }
            double vs_mps = 0.0;
            if (s.size() >= 2) {
                const PlaneSample& prev = s[s.size() - 2];
                double seg_t = newest.t - prev.t;
                if (seg_t > 0.25) {
                    vs_mps = ClampD((newest.alt_msl - prev.alt_msl) / seg_t, -30.0, 30.0);
                }
            }
            out.latitude = lat;
            out.longitude = lon;
            out.altitude_msl = newest.alt_msl + vs_mps * dt;
            out.heading = NormHeadingDeg(newest.heading);
            out.pitch = newest.pitch;
            out.bank = newest.bank;
            out.groundspeed = newest.gs_kts;
            CopyLights(newest, out);
            return;
        }

        // t lies inside the sample history: pick the segment [i, i+1]
        size_t i = 0;
        while (i + 2 < s.size() && t > s[i + 1].t) ++i;
        const PlaneSample& A = s[i];
        const PlaneSample& B = s[i + 1];
        double T = B.t - A.t;
        if (T <= 0.0) {
            out.latitude = B.lat;
            out.longitude = B.lon;
            out.altitude_msl = B.alt_msl;
            out.heading = NormHeadingDeg(B.heading);
            out.pitch = B.pitch;
            out.bank = B.bank;
            out.groundspeed = B.gs_kts;
            CopyLights(B, out);
            return;
        }
        double u = ClampD((t - A.t) / T, 0.0, 1.0);

        // --- Position: Hermite in local ENU meters ---
        const double KTS2MPS = 0.514444;
        const double DEG2M = 111320.0;
        double mid_lat = 0.5 * (A.lat + B.lat);
        double m_per_deg_lat = DEG2M;
        double m_per_deg_lon = DEG2M * cos(mid_lat * M_PI / 180.0);
        double de = (B.lon - A.lon) * m_per_deg_lon;
        double dn = (B.lat - A.lat) * m_per_deg_lat;

        // Velocity tangents, damped against the chord rate so a bad heading
        // or speed report cannot make the spline loop or overshoot.
        // 端点速度来源分两种: 稠密段 (T<=1.5s) 用包内 gs/heading (转弯
        // 响应快); 稀疏段 (T>1.5s, 上游 ~5s 才更新一次位置) 用弦速度 —
        // 此时包内 gs 与 位移/间隔 不匹配, Hermite 端点速度过低会让飞机
        // 在每个真实更新之间 冲刺-静止-冲刺 (5s 刷新式移动的另一半根因)
        double chord_rate = sqrt(de * de + dn * dn) / T;
        double tan_cap = 1.5 * chord_rate + 0.5;
        auto tangent_gs = [&](const PlaneSample& sm, double& te, double& tn) {
            double v = sm.gs_kts * KTS2MPS;
            double hdg = NormHeadingDeg(sm.heading) * M_PI / 180.0;
            te = v * sin(hdg);
            tn = v * cos(hdg);
            double mag = sqrt(te * te + tn * tn);
            if (mag > tan_cap && mag > 0.0) { te *= tan_cap / mag; tn *= tan_cap / mag; }
        };
        double vAe, vAn, vBe, vBn;
        if (T > 1.5) {
            double inv = 1.0 / T;
            vAe = vBe = de * inv;
            vAn = vBn = dn * inv;
        } else {
            tangent_gs(A, vAe, vAn);
            tangent_gs(B, vBe, vBn);
        }

        double u2 = u * u, u3 = u2 * u;
        double h00 = 2 * u3 - 3 * u2 + 1;
        double h10 = u3 - 2 * u2 + u;
        double h01 = -2 * u3 + 3 * u2;
        double h11 = u3 - u2;
        double e = h10 * T * vAe + h01 * de + h11 * T * vBe;
        double n = h10 * T * vAn + h01 * dn + h11 * T * vBn;

        out.latitude  = A.lat + n / m_per_deg_lat;
        out.longitude = A.lon + e / m_per_deg_lon;

        // --- Altitude: Hermite with segment climb-rate tangents ---
        auto seg_vs = [&](const PlaneSample& p, const PlaneSample& q) {
            double dt = q.t - p.t;
            return dt > 0.25 ? ClampD((q.alt_msl - p.alt_msl) / dt, -30.0, 30.0) : 0.0;
        };
        double vsA = (i > 0) ? seg_vs(s[i - 1], A) : seg_vs(A, B);
        double vsB = seg_vs(A, B);
        double alt = h00 * A.alt_msl + h10 * T * vsA + h01 * B.alt_msl + h11 * T * vsB;
        double lo = std::min(A.alt_msl, B.alt_msl) - 30.0;
        double hi = std::max(A.alt_msl, B.alt_msl) + 30.0;
        out.altitude_msl = ClampD(alt, lo, hi);

        // --- Attitude: unwrapped heading + pitch/bank lerp ---
        out.heading = NormHeadingDeg(LerpD(A.heading, B.heading, u));
        out.pitch = LerpD(A.pitch, B.pitch, u);
        out.bank = LerpD(A.bank, B.bank, u);
        out.groundspeed = LerpD(A.gs_kts, B.gs_kts, u);
        CopyLights(B, out);
    }

    // 机型 -> 模型坐标原点离地高度, 单位米。CSL 模型的坐标原点常在机身
    // 中部而不是机轮着地面, 按机型量级换算位置高度。
    static double GuessCgOffsetMeters(const std::string& model) {
        std::string m = model;
        for (char& c : m) c = (char)toupper((unsigned char)c);
        if (m.empty()) return 2.5;
        auto starts = [&m](const char* p) { return m.rfind(p, 0) == 0; };
        // 四发及以上重型
        if (starts("A388") || starts("A34") || starts("A38") || starts("A124") ||
            starts("A225") || starts("B74") || starts("B70") || starts("IL96") ||
            starts("C5M") || starts("KC10") || starts("AN12"))
            return 6.0;
        // 三发
        if (starts("MD11") || starts("DC10") || starts("L101") || starts("B72"))
            return 4.0;
        // 涡桨支线与公务机
        if (starts("AT4") || starts("AT7") || starts("ATR") || starts("DH8") ||
            starts("DHC") || starts("SF34") || starts("SB20") || starts("JS") ||
            starts("B350") || starts("C208") || starts("PC12") || starts("TBM") ||
            starts("BE20") || starts("C90") || starts("C525") || starts("C560"))
            return 2.0;
        // 单发轻型
        if (starts("C152") || starts("C172") || starts("C182") || starts("C206") ||
            starts("PA28") || starts("PA32") || starts("PA46") || starts("SR20") ||
            starts("SR22") || starts("DA40") || starts("DA42") || starts("M20") ||
            starts("BE36"))
            return 1.5;
        // 双发喷气客机与公务机
        return 2.5;
    }

    // 单机位置更新: 世界坐标转本地坐标, 并按地面高程与模型原点偏移修正高度。
    // 每帧在插值渲染时钟上调用一次, 传入该机的插值位姿。
    void CSLAircraft::UpdatePosition(const FlightData& data) {
        if (!instance_ || !data.valid) return;

        const double altitude_m = data.altitude_msl; // 米
        double local_x, local_y, local_z;
        XPLMWorldToLocal(data.latitude, data.longitude, altitude_m, &local_x, &local_y, &local_z);

        if (cg_offset_m_ < 0.0) {
            cg_offset_m_ = GuessCgOffsetMeters(
                data.aircraft.empty() ? data.aircraft_family : data.aircraft);
        }

        // 地面高程取地形探针, 明显超出合理范围的值视为未命中
        // 探针每 0.1s 才探测一次, 其余帧复用缓存结果
        const double probe_now = XPLMGetElapsedTime();
        if (terrain_probe_ &&
            (probe_last_t_ < 0.0 || probe_now - probe_last_t_ >= 0.1)) {
            double probe_x, probe_y0, probe_z;
            XPLMWorldToLocal(data.latitude, data.longitude, 0.0, &probe_x, &probe_y0, &probe_z);
            XPLMProbeInfo_t pi;
            pi.structSize = sizeof(pi);
            probe_last_result_ = (int)XPLMProbeTerrainXYZ(terrain_probe_, (float)probe_x, 5000.0f,
                                                          (float)probe_z, &pi);
            probe_last_y_ = pi.locationY;
            if (probe_last_result_ == xplm_ProbeHitTerrain &&
                pi.locationY > -500.0f && pi.locationY < 9000.0f) {
                probe_ground_y_ = (double)pi.locationY;
            } else {
                probe_ground_y_ = -1e9;
            }
            probe_last_t_ = probe_now;
        }
        const double ground_y = probe_ground_y_;

        if (ground_y > -1e8) {
            // 地面状态下以探针高程为准: 各客户端的报高基准不一致, 停场
            // 也可能偏高十几米, 不能用上报高度做地面基准
            const double target_y = ground_y + cg_offset_m_;
            const double agl_m = local_y - ground_y;
            const bool on_ground = data.on_ground ||
                agl_m < 8.0 ||
                (data.groundspeed < 30.0 && agl_m < 200.0);
            if (on_ground || std::fabs(local_y - target_y) < 0.5) {
                local_y = target_y;
            } else if (local_y < ground_y + 0.5) {
                local_y = ground_y + 0.5;
            }
        }

        draw_info_.x = (float)local_x;
        draw_info_.y = (float)local_y;
        draw_info_.z = (float)local_z;

        draw_info_.pitch = static_cast<float>(data.pitch);
        draw_info_.heading = static_cast<float>(data.heading);
        draw_info_.roll = static_cast<float>(data.bank);

        // 每实例控制块: 齿轮/襟翼/推力/灯光, 顺序与 LoadModel 的
        // 数据ref名字列表一致 (light_simulator.cpp)
        const PlaneLights lights = LightSimulator::Get().Compute(data);
        float inst_block[LightSimulator::kInstanceDatarefCount];
        LightSimulator::Get().PackInstanceBlock(lights, inst_block);
        XPLMInstanceSetPosition(instance_, &draw_info_, inst_block);
    }

    // ==================== Dual-Sample Interpolation Pipeline ====================

    // Reconcile the newest player list into the per-callsign sample buffers.
    // New planes get a state entry (and a model); planes that vanished keep
    // their state for a grace period handled by TickInterpolation.
    void CSLManager::UpdatePlayerSamples(const std::vector<FlightData>& players, double now_s) {
        if (!initialized_) return;

        double packet_t = last_packet_t_;
        bool any_new = false;

        for (const auto& p : players) {
            if (!p.valid || p.callsign.empty()) continue;

            PlaneRt& rt = planes_[p.callsign];

            // 样本折叠: 上游源对同一飞机的相邻包位置往往完全相同 (真实
            // 位移约 5s 一次)。逐包推送会让插值器在相同位置之间静止,
            // 位移发生时又在 1s 内冲完 5s 航程 = "5s 刷新式移动"。
            // 只推送 真实位移/高度/航向变化 的样本 (长时间不变时兜底
            // 每 30s 推一个, 保持姿态数据新鲜)。
            const PlaneSample* back =
                rt.samples.empty() ? nullptr : &rt.samples.back();
            bool pos_changed =
                !back ||
                std::fabs(p.latitude - back->lat) * 111320.0 > 2.0 ||
                std::fabs((p.longitude - back->lon) * 111320.0 *
                          std::cos(p.latitude * (M_PI / 180.0))) > 2.0 ||
                std::fabs(p.altitude_msl - back->alt_msl) > 1.0 ||
                std::fabs(WrapDeltaDeg(NormHeadingDeg(p.heading) -
                                       NormHeadingDeg(back->heading))) > 3.0;
            bool long_static =
                back && (p.last_update_time - back->t) > 30.0;
            bool is_new_sample = pos_changed || long_static;
            if (is_new_sample) {
                PlaneSample s;
                s.t = p.last_update_time;
                s.lat = p.latitude;
                s.lon = p.longitude;
                s.alt_msl = p.altitude_msl;
                s.gs_kts = p.groundspeed;
                s.pitch = p.pitch;
                s.bank = p.bank;
                // 灯光开关快照: 包内显式字段随包更新; 未携带时沿用上一样本
                // (灯光包与位置包频率不同, 显式状态粘滞)
                if (p.lights_known || rt.samples.empty()
                    || !rt.samples.back().lights_known) {
                    s.lights_known = p.lights_known;
                    s.lights_nav = p.lights_nav;
                    s.lights_taxi = p.lights_taxi;
                    s.lights_landing = p.lights_landing;
                    s.lights_beacon = p.lights_beacon;
                    s.lights_strobe = p.lights_strobe;
                    s.flap_ratio = p.flaps_ratio;
                    s.thrust_ratio = p.throttle_ratio;
                    s.on_ground = p.on_ground;
                } else {
                    const PlaneSample& prev = rt.samples.back();
                    s.lights_known = true;
                    s.lights_nav = prev.lights_nav;
                    s.lights_taxi = prev.lights_taxi;
                    s.lights_landing = prev.lights_landing;
                    s.lights_beacon = prev.lights_beacon;
                    s.lights_strobe = prev.lights_strobe;
                    s.flap_ratio = prev.flap_ratio;
                    s.thrust_ratio = prev.thrust_ratio;
                    s.on_ground = prev.on_ground;
                }
                // Unwrap the heading so lerp between samples is continuous
                if (rt.samples.empty()) {
                    s.heading = NormHeadingDeg(p.heading);
                } else {
                    double prev = rt.samples.back().heading;
                    s.heading = prev + WrapDeltaDeg(NormHeadingDeg(p.heading) - NormHeadingDeg(prev));
                }

                // 静止后起步: 上一个真实样本可能已在 30s 前, 直接用它插值
                // 会让飞机一步滑到半途; 插一个同位置的虚拟样本把线性段收窄
                if (!rt.samples.empty()) {
                    double gap = s.t - rt.samples.back().t;
                    if (gap > 3.0 * sample_interval_ema_ && gap > 3.0) {
                        PlaneSample hold = rt.samples.back();
                        hold.t = s.t - sample_interval_ema_;
                        if (rt.samples.size() >= 3) rt.samples.pop_front();
                        rt.samples.push_back(hold);
                    }
                    // 记录样本间隔: 渲染延迟按它对齐
                    double sdt = s.t - rt.samples.back().t;
                    if (sdt > 0.5 && sdt < 15.0) {
                        if (sample_ema_updates_ < 2) {
                            sample_interval_ema_ = sdt;
                            sample_ema_updates_++;
                        } else {
                            sample_interval_ema_ = 0.7 * sample_interval_ema_ + 0.3 * sdt;
                        }
                    }
                }

                if (rt.samples.size() >= 3) rt.samples.pop_front();
                rt.samples.push_back(s);
            }

            // 包到达状态与样本推送解耦: last_seen/hidden 跟随包 (停机坪
            // 飞机位置长期不变但数据仍在到达); 渲染时钟节拍 (EMA) 也按
            // 包间隔度量, 而非真实位移间隔
            rt.last_seen = p.last_update_time;
            rt.hidden = false;
            if (p.last_update_time > packet_t) {
                packet_t = p.last_update_time;
                any_new = true;
            }

            rt.model = p.aircraft;
            rt.airline = ExtractAirlineCode(p.callsign);
            rt.family = p.aircraft_family;
            if (rt.model.empty() && !rt.model_missing_logged_) {
                rt.model_missing_logged_ = true;
                Logger::CSL(("ISFP-xLink:CSL:" + p.callsign +
                             " aircraft 字段为空 (客户端未发机型) -> 使用兜底模型\n")
                                .c_str());
            }
            // 兜底: 客户端未发机型 (PCC 解析未完成) 时用默认映射模型显示,
            // xPilot 同款策略; plugin.csl.fallback_model 置空串则仅显示标签
            if (rt.model.empty()) {
                if (!fallback_loaded_) {
                    fallback_loaded_ = true;
                    fallback_model_ = g_config
                        ? g_config->GetString("plugin.csl.fallback_model", "A320")
                        : "A320";
                }
                rt.model = fallback_model_;
            }

            // (Re)create the model once we have a sample; retried on later
            // packets so a missing CSL pack can be installed without a reconnect.
            // 新鲜度门禁: 最新样本超过 10s 不再生成 (陈旧条目只等待清理,
            // 不做 无效生成->立即清理 的死循环)
            if (!rt.ac && running_ && !rt.samples.empty() &&
                (now_s - rt.last_seen) < 10.0) {
                rt.ac = CreateAircraftByModelName(rt.model, rt.airline, rt.family);
            }
        }

        if (any_new) {
            // All planes arrive in one packet -> a single global clock.
            // Track the update interval to place the render delay.
            if (last_packet_t_ > 0.0) {
                double dt = packet_t - last_packet_t_;
                if (dt > 0.5 && dt < 30.0) {
                    // 前两次测量直接锁定 (否则 5.0 初值要 ~10 个包才收敛,
                    // 期间渲染时钟落后样本窗 -> 每秒瞬移)
                    if (ema_updates_ < 2) {
                        packet_interval_ema_ = dt;
                        ema_updates_++;
                    } else {
                        packet_interval_ema_ = 0.7 * packet_interval_ema_ + 0.3 * dt;
                    }
                }
            }
            last_packet_t_ = packet_t;
            // 渲染延迟按样本间隔对齐: 滞后一个样本周期才能让渲染时钟始终
            // 落在最近两个样本之间;
            // 若按包到达间隔 (~1s) 算, 延迟 1.25s 远小于 5s 样本间隔,
            // 大部分时间只能外推, 新样本到达时回拉 → 每 5 秒一卡一跳
            target_delay_ = ClampD(sample_interval_ema_ * 1.25, 1.25, 12.0);
        }
    }

    // Compute interpolated poses on the delayed render clock and push them to
    // the CSL instances. Also refreshes g_draw_players so the callsign labels
    // stay glued to the rendered (delayed) models instead of the raw samples.
    void CSLManager::TickInterpolation(double now_s) {
        if (!initialized_ || !running_) return;

        // 渲染延迟平滑跟随目标值: 限制变化速率, 保证渲染时钟单调不减。
        // 样本间隔 EMA 每次更新都会让 target_delay 抖动 ±0.2s, 若直接
        // 写进 render_delay_ 则 render_t = now - delay 会瞬间前跳/后退,
        // 飞机位置表现为瞬移回退。限速后 delay 每秒最多变 0.15s,
        // render_t 仍以 0.85x 以上速度前进, 永不回退。
        const double frame_dt = (last_tick_s_ > 0.0)
            ? ClampD(now_s - last_tick_s_, 0.0, 0.25) : 0.0;
        last_tick_s_ = now_s;
        const double max_delay_step = 0.15 * frame_dt;
        if (render_delay_ < target_delay_) {
            render_delay_ = std::min(target_delay_, render_delay_ + max_delay_step);
        } else if (render_delay_ > target_delay_) {
            render_delay_ = std::max(target_delay_, render_delay_ - max_delay_step);
        }

        double render_t = now_s - render_delay_;
        // 单调保护: 渲染时钟绝不回退
        if (render_t < last_render_t_) render_t = last_render_t_;
        last_render_t_ = render_t;

        std::vector<FlightData> draw_list;
        draw_list.reserve(planes_.size());

        for (auto it = planes_.begin(); it != planes_.end(); ) {
            PlaneRt& rt = it->second;
            const double age = now_s - rt.last_seen;

            if (age > kStaleDestroyS) {
                // Plane gone from the player list for good
                // 诊断: 按包频率 age 应 ≈1-2s, 超过 30 说明 last_seen 冻结
                static double s_last_stale_dbg = -1e9;
                if (now_s - s_last_stale_dbg > 2.0) {
                    s_last_stale_dbg = now_s;
                    Logger::CSL(("ISFP-xLink:CSL:stale-destroy callsign=" + it->first +
                                 " age=" + std::to_string(age) +
                                 " last_seen=" + std::to_string(rt.last_seen) +
                                 " now=" + std::to_string(now_s) +
                                 " samples=" + std::to_string(rt.samples.size()) + "\n")
                                    .c_str());
                }
                delete rt.ac;
                WakeFlow::Get().Remove(it->first);
                LightSimulator::Get().Remove(it->first);
                it = planes_.erase(it);
                continue;
            }
            if (rt.ac && age > kStaleHideS) {
                // Data stopped arriving (client lag) -> hide until it resumes
                if (!rt.hidden) {
                    rt.ac->Hide();
                    rt.hidden = true;
                }
                ++it;
                continue;
            }
            if (rt.samples.empty()) {
                ++it;
                continue;
            }

            FlightData pose;
            pose.valid = true;
            pose.callsign = it->first;
            // 机型名供模型原点偏移推断使用
            pose.aircraft = rt.model;
            pose.aircraft_family = rt.family;
            InterpolatePose(rt, render_t, pose);
            // 无模型飞机 (aircraft 为空 / 映射失败) 也加入标签列表:
            // 原做法直接跳过, 其标签只剩网络线程的原始写入, 每秒闪现一次
            if (rt.ac) {
                rt.ac->UpdatePosition(pose);
                rt.hidden = false;
            }
            draw_list.push_back(pose);

            // Feed the wake simulation with the rendered pose
            WakeFlow::Get().Update(pose.callsign, pose.latitude, pose.longitude,
                                   pose.altitude_msl, (float)pose.heading,
                                   (float)pose.groundspeed,
                                   pose.groundspeed < 3.0f, rt.model);

            ++it;
        }

        {
            std::lock_guard<std::mutex> lock(g_draw_mutex);
            g_draw_players = draw_list;
        }

        // 诊断: 渲染时钟与样本时间窗的关系 (3s 节流, 取第一架有模型的飞机)。
        // 正常: delay ≈ 6.25, render_t 位于 [oldest, newest] 区间内且随时间推进。
        // 本函数每帧调用, frame_dt 为每帧插值间隔, 正常约 0.016s (60FPS)。
        // 若 delay 巨大 / render_t 超出样本窗 → 位置只能靠钳位驻留 = 瞬移。
        static double s_last_interp_dbg = -1e9;
        static double s_prev_tick_now = -1.0;
        if (now_s - s_last_interp_dbg > 3.0 && !planes_.empty()) {
            s_last_interp_dbg = now_s;
            double frame_dt = (s_prev_tick_now > 0) ? now_s - s_prev_tick_now : -1.0;
            for (const auto& kv : planes_) {
                if (!kv.second.samples.empty()) {
                    const auto& sm = kv.second.samples;
                    char dbg[256];
                    snprintf(dbg, sizeof(dbg),
                             "interp: now=%.2f frame_dt=%.2f delay=%.2f render_t=%.2f "
                             "oldest=%.2f newest=%.2f n=%d age=%.2f ac=%d callsign=%s",
                             now_s, frame_dt, render_delay_, render_t,
                             sm.front().t, sm.back().t, (int)sm.size(),
                             now_s - kv.second.last_seen,
                             kv.second.ac ? 1 : 0,
                             kv.first.c_str());
                    Logger::CSL(dbg);
                    break;
                }
            }
        }
        s_prev_tick_now = now_s;
    }

} // namespace ISFP
