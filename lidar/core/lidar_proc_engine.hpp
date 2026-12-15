#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "calibration.hpp"
#include "imu_deskewer.hpp"
#include "l2_raw_reader.hpp"
#include "lidar_odo_icp.hpp"
#include "math3d.hpp"
#include "odm_log_reader.hpp"
#include "shm_ring.hpp"
#include "surface_analyzer.hpp"

namespace lidar_core {

struct ProcStepOutput {
    uint64_t deskew_seq = 0;
    uint32_t slot_idx = 0;
    uint64_t t_ref_ns = 0;
    OdoStepResult odo{};
    SurfaceFrameResult surface{};
    double v_lidar_m_s = 0.0;
    bool wheel_lidar_mismatch = false;
    bool slip_suspected = false;
    bool used_f9r_imu = false;
    bool used_odm = false;
    bool stationary = false;
    uint32_t flags = 0;
    std::string odo_json;
    std::string surface_json;
    std::string ptr_json;
};

namespace proc_detail {

inline bool parseNumberAfter(const std::string& s, std::size_t& pos, double& out) {
    while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\n' || s[pos] == '\r' || s[pos] == ',')) {
        ++pos;
    }
    if (pos >= s.size()) return false;
    const char* start = s.c_str() + pos;
    char* end = nullptr;
    double val = std::strtod(start, &end);
    if (end == start || !std::isfinite(val)) return false;
    pos = static_cast<std::size_t>(end - s.c_str());
    out = val;
    return true;
}

inline bool extractJsonVec3(const std::string& json, const char* key, Vec3d& out) {
    std::string needle = std::string("\"") + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) return false;
    pos = json.find('[', pos + needle.size());
    if (pos == std::string::npos) return false;
    ++pos;
    double v0 = 0.0, v1 = 0.0, v2 = 0.0;
    if (!parseNumberAfter(json, pos, v0)) return false;
    if (!parseNumberAfter(json, pos, v1)) return false;
    if (!parseNumberAfter(json, pos, v2)) return false;
    out = {v0, v1, v2};
    return true;
}

inline std::vector<std::array<double, 7>> extractGyroBatch(const std::string& json) {
    std::vector<std::array<double, 7>> out;
    std::size_t pos = json.find("\"batch\"");
    if (pos == std::string::npos) return out;
    pos = json.find('[', pos + 7);
    if (pos == std::string::npos) return out;
    ++pos;
    while (pos < json.size()) {
        while (pos < json.size() && (json[pos] == ' ' || json[pos] == ',' || json[pos] == '\n' || json[pos] == '\r')) {
            ++pos;
        }
        if (pos >= json.size() || json[pos] == ']') break;
        if (json[pos] != '[') {
            ++pos;
            continue;
        }
        ++pos;
        std::array<double, 7> row{};
        bool ok = true;
        for (int k = 0; k < 7; ++k) {
            if (!parseNumberAfter(json, pos, row[static_cast<std::size_t>(k)])) {
                ok = false;
                break;
            }
        }
        std::size_t close_b = json.find(']', pos);
        if (close_b == std::string::npos) break;
        pos = close_b + 1;
        if (ok) out.push_back(row);
    }
    return out;
}

inline Quatd quatFromMat3(const Mat3d& R) {
    Vec3d aa = logSO3(R);
    double theta = aa.norm();
    if (theta < 1e-9) {
        return Quatd{1.0, 0.5 * aa.x, 0.5 * aa.y, 0.5 * aa.z}.normalized();
    }
    double half = 0.5 * theta;
    double s = std::sin(half) / theta;
    return Quatd{std::cos(half), aa.x * s, aa.y * s, aa.z * s}.normalized();
}

} // namespace proc_detail

/// Stateful real-time processing core for service 9224 LIDAR-PROC:
/// consumes Zone-1 raw LiDAR SHM + ODM + 9016 F9R batch (strictly never FUSION!),
/// performs CoR-B motion deskewing, 12x12 m SurfacePatch analysis, LIDAR-ODO,
/// cross-checked ZUPT, and publishes DeskewedLidarRingShm + JSON payloads.
class LidarProcEngine {
public:
    explicit LidarProcEngine(double window_s = 0.1136)
        : window_s_(window_s) {}

    void init(const RobotLidarCalibration& calib) {
        calib_ = calib;
        l2_imu_.setR_BL(calib_.T_BL.R);
        f9r_imu_.setR_BL(Mat3d::identity());
        f9r_imu_.enableAccelLeveling(true, 0.0, 0.0);
        resetOdometry();
    }

    void resetOdometry() {
        f9r_imu_.reset();
        f9r_imu_.setR_BL(Mat3d::identity());
        f9r_imu_.enableAccelLeveling(true, f9r_pitch_bias_rad_, f9r_roll_bias_rad_);
        if (has_f9r_bias_) {
            f9r_imu_.setInitialBiasL(f9r_bias_rad_s_, true);
        }
        l2_imu_.reset();
        l2_imu_.setR_BL(calib_.T_BL.R);
        surface_.reset();
        icp_.reset();
        sweep_slices_.clear();
        sweep_leveled_.clear();
        sweep_start_s_ = -1.0;
        last_point_slice_s_ = -1.0;
        t_prev_ref_s_ = -1.0;
        fallback_v_m_s_ = 0.0;
        frame_idx_ = 0;
        total_spikes_ = 0;
        zupt_broken_by_motion_ = false;
        stat_probe_counter_ = 0;
        stat_still_streak_ = 0;
        zupt_anchor_pose_ = SE3d::identity();
    }

    void pushOdm(double mono_s, double v_axle_m_s, int64_t left_steps, int64_t right_steps, bool is_stationary) {
        if (!live_odm_.odm.empty() && mono_s <= live_odm_.odm.back().mono_s) {
            mono_s = live_odm_.odm.back().mono_s + 1e-6;
        }
        live_odm_.odm.push_back({mono_s, v_axle_m_s, left_steps, right_steps, is_stationary});
        if (live_odm_.odm.size() > 256) {
            live_odm_.odm.erase(live_odm_.odm.begin(), live_odm_.odm.begin() + 128);
        }
        latest_odm_stat_ = is_stationary;
    }

    bool pushOdmJson(const std::string& json, double fallback_mono_s) {
        double lspd = 0.0, rspd = 0.0;
        if (!detail::extractJsonDouble(json, "left_speed", lspd) ||
            !detail::extractJsonDouble(json, "right_speed", rspd)) {
            return false;
        }
        int64_t lsteps = 0, rsteps = 0, host_ns = 0;
        detail::extractJsonInt64(json, "left_steps", lsteps);
        detail::extractJsonInt64(json, "right_steps", rsteps);
        double mono_s = fallback_mono_s;
        if (detail::extractJsonInt64(json, "host_mono_ns", host_ns) && host_ns > 0) {
            mono_s = static_cast<double>(host_ns) * 1e-9;
        }

        double v_axle = ((lspd + rspd) * 0.5) / (OdmLogTimeline::kOdmScaleFactor * 1000.0);
        bool stationary = false;
        if (have_prev_steps_) {
            if (lsteps != prev_left_steps_ || rsteps != prev_right_steps_ || std::fabs(v_axle) > 0.020) {
                last_steps_change_s_ = mono_s;
                stationary = false;
            } else {
                stationary = ((mono_s - last_steps_change_s_) >= 0.080) && (std::fabs(v_axle) < 0.020);
            }
        } else {
            have_prev_steps_ = true;
            last_steps_change_s_ = mono_s;
            stationary = (std::fabs(v_axle) < 0.020);
        }
        prev_left_steps_ = lsteps;
        prev_right_steps_ = rsteps;
        if (stationary) v_axle = 0.0;

        pushOdm(mono_s, v_axle, lsteps, rsteps, stationary);
        return true;
    }

    bool pushF9rGyroJson(const std::string& json, double fallback_mono_s) {
        Vec3d bias_deg{};
        double pb_deg = 0.0, rb_deg = 0.0;
        if (proc_detail::extractJsonVec3(json, "bias_deg_s", bias_deg)) {
            f9r_bias_rad_s_ = bias_deg * kDegToRad;
            has_f9r_bias_ = true;
            if (detail::extractJsonDouble(json, "pitch_bias", pb_deg)) {
                // Convert light_fusion (+ nose up) to RH CoR B (- nose up)
                f9r_pitch_bias_rad_ = -pb_deg * kDegToRad;
            }
            if (detail::extractJsonDouble(json, "roll_bias", rb_deg)) {
                f9r_roll_bias_rad_ = rb_deg * kDegToRad;
            }
            f9r_imu_.setInitialBiasL(f9r_bias_rad_s_, true);
            f9r_imu_.enableAccelLeveling(true, f9r_pitch_bias_rad_, f9r_roll_bias_rad_);
        }

        auto batch = proc_detail::extractGyroBatch(json);
        if (!batch.empty()) {
            for (const auto& row : batch) {
                L2ImuSample s{};
                s.mono_s = row[0];
                s.q = Quatd{};
                s.gyro_L = {row[1] * kDegToRad, row[2] * kDegToRad, row[3] * kDegToRad};
                s.accel_L = {row[4], row[5], row[6]};
                f9r_imu_.pushImu(s, false);
                last_f9r_mono_s_ = s.mono_s;
            }
            return true;
        }

        // Backward-compatible fallback if GYRO arrives without "batch"
        double wz_cw_deg = 0.0, ts = fallback_mono_s;
        if (!detail::extractJsonDouble(json, "wz", wz_cw_deg)) return false;
        detail::extractJsonDouble(json, "ts", ts);
        L2ImuSample s{};
        s.mono_s = (ts > 0.0) ? ts : fallback_mono_s;
        s.q = Quatd{};
        s.gyro_L = {0.0, 0.0, -wz_cw_deg * kDegToRad};
        s.accel_L = {0.0, 0.0, 9.81};
        detail::extractJsonDouble(json, "ax", s.accel_L.x);
        detail::extractJsonDouble(json, "ay", s.accel_L.y);
        detail::extractJsonDouble(json, "az", s.accel_L.z);
        f9r_imu_.pushImu(s, false);
        last_f9r_mono_s_ = s.mono_s;
        return true;
    }

    bool processRawSlot(const RawLidarSlot& slot,
                        ShmRingAccessor<DeskewedLidarRingShm>* out_ring_acc,
                        ProcStepOutput& out_step) {
        if (slot.record_type == static_cast<uint8_t>(RawRecordType::Imu) &&
            slot.payload_size == sizeof(L2ImuPacket)) {
            L2ImuPacket pkt{};
            std::memcpy(&pkt, slot.payload, sizeof(pkt));
            L2ImuSample sample{};
            sample.mono_s = static_cast<double>(slot.mono_ts_ns) * 1e-9;
            sample.q = Quatd{pkt.quaternion[0], pkt.quaternion[1], pkt.quaternion[2], pkt.quaternion[3]}.normalized();
            sample.gyro_L = {pkt.angular_velocity[0], pkt.angular_velocity[1], pkt.angular_velocity[2]};
            sample.accel_L = {pkt.linear_acceleration[0], pkt.linear_acceleration[1], pkt.linear_acceleration[2]};
            double v_odm = 0.0;
            bool odm_stat = false;
            bool got_odm = live_odm_.interpolateOdm(sample.mono_s, v_odm, odm_stat);
            l2_imu_.pushImu(sample, got_odm && odm_stat);
            return false;
        }

        if (slot.record_type != static_cast<uint8_t>(RawRecordType::Point) ||
            slot.payload_size != sizeof(L2PointPacket)) {
            return false;
        }

        L2PointPacket pkt{};
        std::memcpy(&pkt, slot.payload, sizeof(pkt));
        L2Slice slice{};
        decodeSlice(pkt, slot.mono_ts_ns, slice);

        // Flush stale sweep/ICP/surface state across spin-up or UDP replay gaps (> 1.5 s).
        if (last_point_slice_s_ > 0.0 &&
            (slice.t_end_s - last_point_slice_s_ > 1.5 || slice.t_end_s < last_point_slice_s_ - 0.5)) {
            resetOdometry();
        }
        last_point_slice_s_ = slice.t_end_s;

        const bool use_f9r = (last_f9r_mono_s_ > 0.0) &&
                             (std::fabs(slice.t_end_s - last_f9r_mono_s_) < 0.35);
        const L2ImuTracker& active_imu = use_f9r ? f9r_imu_ : l2_imu_;

        LeveledSlice leveled{};
        MotionDeskewer::levelSlice(slice, calib_, active_imu, leveled);

        if (sweep_start_s_ < 0.0) sweep_start_s_ = slice.t_start_s;
        sweep_slices_.push_back(slice);
        sweep_leveled_.push_back(leveled);

        if ((slice.t_end_s - sweep_start_s_) < window_s_) {
            return false;
        }

        const double t_ref = slice.t_end_s;
        const double t_win_start = sweep_slices_.front().t_start_s;

        double v_odm_now = 0.0;
        bool stat_now = false;
        const bool have_odm_now = live_odm_.interpolateOdm(t_ref, v_odm_now, stat_now);

        // Cross-checked ZUPT (VS-Q2): never freeze blindly on wheels when IMU or ICP sees motion.
        if (!have_odm_now || !stat_now) {
            zupt_broken_by_motion_ = false;
            stat_probe_counter_ = 0;
            stat_still_streak_ = 0;
        }
        bool zup_freeze = false;
        const double omega_norm = active_imu.omegaAt(t_ref).norm();
        if (have_odm_now && stat_now) {
            if (omega_norm >= 0.025) {
                zup_freeze = false;
                stat_still_streak_ = 0;
            } else if (zupt_broken_by_motion_) {
                zup_freeze = false;
            } else {
                if (stat_probe_counter_ == 0) {
                    zupt_anchor_pose_ = icp_.currentPose();
                }
                ++stat_probe_counter_;
                zup_freeze = ((stat_probe_counter_ % 5) != 0);
            }
        }

        std::vector<DeskewedPoint> deskewed;
        SE3d T_pred;
        const bool use_odm_for_deskew = have_odm_now && !zupt_broken_by_motion_;
        MotionDeskewer::deskewWindow(
            sweep_slices_, t_prev_ref_s_, t_ref, calib_, active_imu,
            &live_odm_, use_odm_for_deskew, fallback_v_m_s_, deskewed, T_pred);

        OdoStepResult odo = icp_.processScan(deskewed, T_pred, true, zup_freeze);
        if (have_odm_now && stat_now && !zup_freeze) {
            const double d_trans = odo.delta_B.t.norm();
            const double cum_drift = (odo.pose_W_B.t - zupt_anchor_pose_.t).norm();
            if (d_trans > 0.015 || cum_drift > 0.040) {
                zupt_broken_by_motion_ = true;
                stat_still_streak_ = 0;
            } else if (d_trans < 0.008 && omega_norm < 0.020) {
                if (++stat_still_streak_ >= 5) {
                    zupt_broken_by_motion_ = false;
                    zupt_anchor_pose_ = odo.pose_W_B;
                }
            } else {
                stat_still_streak_ = 0;
            }
        }

        const double dt_step = (t_prev_ref_s_ > 0.0) ? (t_ref - t_prev_ref_s_) : 0.0;
        double v_lidar = 0.0;
        if (dt_step > 0.01 && dt_step < 0.5) {
            v_lidar = odo.delta_B.t.x / dt_step;
            fallback_v_m_s_ = std::clamp(v_lidar, -2.5, 3.0);
        }
        const bool wheel_lidar_mismatch = (!odo.degenerate_trans && have_odm_now &&
                                           std::fabs(v_lidar - v_odm_now) > 0.25);
        const bool slip_suspected = (!odo.degenerate_trans && have_odm_now &&
                                     std::fabs(v_odm_now) > 0.20 && std::fabs(v_lidar) < 0.05);

        if (frame_idx_ > 0 && !zup_freeze) {
            surface_.warpByMotion(odo.delta_B);
        }
        const double dt_motion = (dt_step > 0.01 && dt_step < 0.5)
                                     ? dt_step
                                     : std::max(0.02, t_ref - t_win_start);
        const Vec3d d_rot_win = logSO3(odo.delta_B.R);
        const std::size_t n_lev = std::min(sweep_leveled_.size(), sweep_slices_.size());
        for (std::size_t i = 0; i < n_lev; ++i) {
            if (!zup_freeze && frame_idx_ > 0) {
                const double t_s = 0.5 * (sweep_slices_[i].t_start_s + sweep_slices_[i].t_end_s);
                const double frac = std::clamp((t_ref - t_s) / dt_motion, 0.0, 1.0);
                const SE3d T_to_ref = SE3d{
                    expSO3({0.0, 0.0, frac * d_rot_win.z}),
                    {frac * odo.delta_B.t.x, frac * odo.delta_B.t.y, 0.0}}.inverse();
                LeveledSlice shifted = sweep_leveled_[i];
                for (uint32_t j = 0; j < shifted.point_num && j < 300u; ++j) {
                    if (!shifted.slots[j].valid) continue;
                    const double orig_z = shifted.slots[j].p_B_leveled.z;
                    Vec3d p_ref = T_to_ref.transformPoint(shifted.slots[j].p_B_leveled);
                    p_ref.z = orig_z;
                    shifted.slots[j].p_B_leveled = p_ref;
                }
                total_spikes_ += surface_.ingestSlice(shifted, true);
            } else {
                total_spikes_ += surface_.ingestSlice(sweep_leveled_[i], !zup_freeze);
            }
        }
        SurfaceFrameResult surf_res = surface_.finalizeFrame(calib_, total_spikes_);
        total_spikes_ = 0;

        uint32_t flags = 0;
        if (odo.degenerate_trans) flags |= kFlagDegenTrans;
        if (odo.degenerate_rot) flags |= kFlagDegenRot;
        if (wheel_lidar_mismatch) flags |= kFlagWheelLidarMismatch;
        if (slip_suspected) flags |= kFlagSlipSuspected;
        if (use_f9r) flags |= kFlagUsedF9rImu;
        if (use_odm_for_deskew) flags |= kFlagUsedOdm;
        if (zup_freeze) flags |= kFlagStationary;

        const uint64_t t_ref_ns = static_cast<uint64_t>(std::llround(t_ref * 1e9));
        const uint64_t t_start_ns = static_cast<uint64_t>(std::llround(t_win_start * 1e9));
        Quatd dq = proc_detail::quatFromMat3(odo.delta_B.R);
        Quatd pq = proc_detail::quatFromMat3(odo.pose_W_B.R);

        uint64_t written_seq = 0;
        uint32_t written_slot = 0;
        if (out_ring_acc != nullptr && out_ring_acc->isOpen()) {
            written_seq = out_ring_acc->writeSlot([&](DeskewedScanSlot& dst, uint64_t seq) {
                (void)seq;
                dst.t_ref_ns = t_ref_ns;
                dst.t_start_ns = t_start_ns;
                dst.flags = flags;
                dst.delta_t[0] = odo.delta_B.t.x;
                dst.delta_t[1] = odo.delta_B.t.y;
                dst.delta_t[2] = odo.delta_B.t.z;
                dst.delta_q[0] = dq.w; dst.delta_q[1] = dq.x; dst.delta_q[2] = dq.y; dst.delta_q[3] = dq.z;
                dst.pose_t[0] = odo.pose_W_B.t.x;
                dst.pose_t[1] = odo.pose_W_B.t.y;
                dst.pose_t[2] = odo.pose_W_B.t.z;
                dst.pose_q[0] = pq.w; dst.pose_q[1] = pq.x; dst.pose_q[2] = pq.y; dst.pose_q[3] = pq.z;
                for (int i = 0; i < 6; ++i) dst.cov_diag[i] = odo.cov_diag[i];
                dst.inlier_ratio = static_cast<float>(odo.inlier_ratio);
                dst.rmse_m = static_cast<float>(odo.rmse_m);
                dst.solve_ms = static_cast<float>(odo.solve_ms);
                dst.v_lidar_m_s = static_cast<float>(v_lidar);

                const std::size_t max_n = DeskewedScanSlot::kMaxPoints;
                const std::size_t n_pts = std::min(deskewed.size(), max_n);
                dst.point_num = static_cast<uint32_t>(n_pts);
                for (std::size_t i = 0; i < n_pts; ++i) {
                    dst.points[i].x = static_cast<float>(deskewed[i].p_B.x);
                    dst.points[i].y = static_cast<float>(deskewed[i].p_B.y);
                    dst.points[i].z = static_cast<float>(deskewed[i].p_B.z);
                    dst.points[i].intensity = deskewed[i].intensity;
                    dst.points[i].t_offset_ns = deskewed[i].t_offset_ns;
                }

                dst.surface.resolution_m = static_cast<float>(surface_.config().cell_size_m);
                dst.surface.min_corridor_cor_m = static_cast<float>(surf_res.min_corridor_dist_cor_m);
                dst.surface.min_corridor_clear_m = static_cast<float>(surf_res.min_corridor_clearance_m);
                dst.surface.traversable_cells = static_cast<uint32_t>(surf_res.traversable_cells);
                dst.surface.hazard_cells = static_cast<uint32_t>(surf_res.hazard_cells);
                dst.surface.obstacle_cells = static_cast<uint32_t>(surf_res.obstacle_cells);
                for (int ix = 0; ix < SurfaceAnalyzer::kGridN; ++ix) {
                    for (int iy = 0; iy < SurfaceAnalyzer::kGridN; ++iy) {
                        const int idx = ix * SurfaceAnalyzer::kGridN + iy;
                        const auto& c = surface_.cell(ix, iy);
                        dst.surface.cls[idx] = static_cast<uint8_t>(c.cls);
                        dst.surface.z_mm[idx] = static_cast<int16_t>(
                            std::clamp(std::llround(c.ground_mean_z * 1000.0), -32767LL, 32767LL));
                        dst.surface.roughness_mm[idx] = static_cast<uint8_t>(
                            std::clamp(std::llround(surface_.effectiveRoughnessM(ix, iy) * 1000.0), 0LL, 255LL));
                    }
                }
                const std::size_t nb = std::min<std::size_t>(
                    surf_res.boundary_points.size(), SurfacePatchPod::kMaxBoundaryPts);
                dst.surface.boundary_count = static_cast<uint32_t>(nb);
                for (std::size_t i = 0; i < nb; ++i) {
                    dst.surface.boundary_xyz[i][0] = static_cast<float>(surf_res.boundary_points[i].p_B.x);
                    dst.surface.boundary_xyz[i][1] = static_cast<float>(surf_res.boundary_points[i].p_B.y);
                    dst.surface.boundary_xyz[i][2] = static_cast<float>(surf_res.boundary_points[i].p_B.z);
                }
            });
            if (written_seq > 0) {
                written_slot = static_cast<uint32_t>(written_seq % DeskewedLidarRingShm::kCapacity);
            }
        }

        Vec3d d_axis = logSO3(odo.delta_B.R);
        double odo_r = 0.0, odo_p = 0.0, odo_yaw = 0.0;
        mat3ToRPY(odo.pose_W_B.R, odo_r, odo_p, odo_yaw);

        out_step.deskew_seq = written_seq;
        out_step.slot_idx = written_slot;
        out_step.t_ref_ns = t_ref_ns;
        out_step.odo = odo;
        out_step.surface = surf_res;
        out_step.v_lidar_m_s = v_lidar;
        out_step.wheel_lidar_mismatch = wheel_lidar_mismatch;
        out_step.slip_suspected = slip_suspected;
        out_step.used_f9r_imu = use_f9r;
        out_step.used_odm = use_odm_for_deskew;
        out_step.stationary = zup_freeze;
        out_step.flags = flags;

        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(5)
                << "{\"ts_mono\":" << t_ref
                << ",\"t_ref_ns\":" << t_ref_ns
                << ",\"dt_s\":" << dt_step
                << ",\"dx\":" << odo.delta_B.t.x
                << ",\"dy\":" << odo.delta_B.t.y
                << ",\"dz\":" << odo.delta_B.t.z
                << ",\"droll\":" << d_axis.x
                << ",\"dpitch\":" << d_axis.y
                << ",\"dyaw\":" << d_axis.z
                << ",\"pose_x\":" << odo.pose_W_B.t.x
                << ",\"pose_y\":" << odo.pose_W_B.t.y
                << ",\"pose_z\":" << odo.pose_W_B.t.z
                << ",\"pose_yaw\":" << odo_yaw
                << ",\"v_lidar\":" << v_lidar
                << ",\"v_odm\":" << (have_odm_now ? v_odm_now : 0.0)
                << ",\"inlier_ratio\":" << odo.inlier_ratio
                << ",\"rmse_m\":" << odo.rmse_m
                << ",\"solve_ms\":" << odo.solve_ms
                << ",\"degenerate_trans\":" << (odo.degenerate_trans ? "true" : "false")
                << ",\"degenerate_rot\":" << (odo.degenerate_rot ? "true" : "false")
                << ",\"wheel_lidar_mismatch\":" << (wheel_lidar_mismatch ? "true" : "false")
                << ",\"slip_suspected\":" << (slip_suspected ? "true" : "false")
                << ",\"stationary\":" << (zup_freeze ? "true" : "false")
                << ",\"used_f9r_imu\":" << (use_f9r ? "true" : "false")
                << ",\"cov_diag\":[" << odo.cov_diag[0] << "," << odo.cov_diag[1] << ","
                << odo.cov_diag[2] << "," << odo.cov_diag[3] << ","
                << odo.cov_diag[4] << "," << odo.cov_diag[5] << "]}";
            out_step.odo_json = oss.str();
        }
        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(3)
                << "{\"ts_mono\":" << t_ref
                << ",\"t_ref_ns\":" << t_ref_ns
                << ",\"min_corridor_cor_m\":" << surf_res.min_corridor_dist_cor_m
                << ",\"min_corridor_clear_m\":" << surf_res.min_corridor_clearance_m
                << ",\"traversable_cells\":" << surf_res.traversable_cells
                << ",\"hazard_cells\":" << surf_res.hazard_cells
                << ",\"obstacle_cells\":" << surf_res.obstacle_cells
                << ",\"boundary_count\":" << surf_res.boundary_points.size()
                << ",\"spikes_filtered\":" << surf_res.slice_spikes_filtered
                << ",\"shm_seq\":" << written_seq
                << ",\"shm_slot\":" << written_slot << "}";
            out_step.surface_json = oss.str();
        }
        {
            std::ostringstream oss;
            oss << "{\"seq\":" << written_seq
                << ",\"slot\":" << written_slot
                << ",\"t_ref_ns\":" << t_ref_ns
                << ",\"point_num\":" << std::min<std::size_t>(deskewed.size(), DeskewedScanSlot::kMaxPoints)
                << ",\"flags\":" << flags << "}";
            out_step.ptr_json = oss.str();
        }

        ++frame_idx_;
        t_prev_ref_s_ = t_ref;
        sweep_slices_.clear();
        sweep_leveled_.clear();
        sweep_start_s_ = -1.0;
        return true;
    }

    uint64_t frameCount() const noexcept { return frame_idx_; }
    SE3d currentPose() const noexcept { return icp_.currentPose(); }

private:
    double window_s_ = 0.1136;
    RobotLidarCalibration calib_{};
    L2ImuTracker f9r_imu_{};
    L2ImuTracker l2_imu_{};
    OdmLogTimeline live_odm_{};
    SurfaceAnalyzer surface_{};
    PointToPlaneIcp icp_{};

    std::vector<L2Slice> sweep_slices_;
    std::vector<LeveledSlice> sweep_leveled_;
    double sweep_start_s_ = -1.0;
    double last_point_slice_s_ = -1.0;
    double t_prev_ref_s_ = -1.0;
    double fallback_v_m_s_ = 0.0;
    uint64_t frame_idx_ = 0;
    int total_spikes_ = 0;

    bool have_prev_steps_ = false;
    int64_t prev_left_steps_ = 0;
    int64_t prev_right_steps_ = 0;
    double last_steps_change_s_ = 0.0;
    bool latest_odm_stat_ = true;

    bool has_f9r_bias_ = false;
    Vec3d f9r_bias_rad_s_{};
    double f9r_pitch_bias_rad_ = 0.0;
    double f9r_roll_bias_rad_ = 0.0;
    double last_f9r_mono_s_ = -1.0;

    bool zupt_broken_by_motion_ = false;
    int stat_probe_counter_ = 0;
    int stat_still_streak_ = 0;
    SE3d zupt_anchor_pose_ = SE3d::identity();
};

} // namespace lidar_core
