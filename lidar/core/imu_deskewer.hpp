#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>

#include "calibration.hpp"
#include "l2_raw_reader.hpp"
#include "math3d.hpp"
#include "odm_log_reader.hpp"

namespace lidar_core {

struct LeveledSlicePoint {
    bool valid = false;
    Vec3d p_B_leveled{};   // Robot CoR frame B rotated by dynamic (roll, pitch) to gravity-leveled B.
    Vec3d p_B_raw{};       // Un-leveled CoR frame B point (before dynamic roll/pitch correction).
    float range_m = 0.0f;
    uint8_t intensity = 0;
    double t_abs_s = 0.0;
};

struct LeveledSlice {
    uint32_t seq = 0;
    double t_start_s = 0.0;
    double t_end_s = 0.0;
    uint32_t point_num = 0;
    std::array<LeveledSlicePoint, 300> slots{};
};

struct DeskewedPoint {
    Vec3d p_B{};           // Deskewed point in CoR frame B at reference timestamp t_ref.
    float intensity = 0.0f;
    int32_t t_offset_ns = 0; // Offset (t_point - t_ref) in ns for B6-Q3 SHM Age channel compatibility.
    bool in_self_mask = false;
};

/// Tracks Unitree L2 internal IMU angular velocities mapped into Robot CoR frame B,
/// performs online ZUPT gyro bias estimation, and estimates dynamic roll/pitch
/// via a complementary gyro integrator for slice leveling.
class L2ImuTracker {
public:
    explicit L2ImuTracker(const Mat3d& R_BL = Mat3d::identity())
        : R_BL_(R_BL) {}

    void setR_BL(const Mat3d& R_BL) { R_BL_ = R_BL; }

    void setInitialBiasL(const Vec3d& bias_L, bool lock = true) {
        bias_L_ = bias_L;
        bias_locked_ = lock;
        bias_count_ = lock ? 100 : 0;
        bias_sum_L_ = lock ? (bias_L * 100.0) : Vec3d{0.0, 0.0, 0.0};
    }

    void enableAccelLeveling(bool enable, double pitch_bias_rad = 0.0, double roll_bias_rad = 0.0) {
        accel_leveling_ = enable;
        pitch_bias_rad_ = pitch_bias_rad;
        roll_bias_rad_ = roll_bias_rad;
    }

    void reset() {
        history_.clear();
        bias_L_ = {0.0, 0.0, 0.0};
        bias_sum_L_ = {0.0, 0.0, 0.0};
        bias_count_ = 0;
        bias_locked_ = false;
        roll_rad_ = 0.0;
        pitch_rad_ = 0.0;
        yaw_gyro_rad_ = 0.0;
        last_imu_s_ = -1.0;
    }

    void pushImu(const L2ImuSample& sample, bool odm_stationary) {
        // Estimate/adapt gyro bias ONLY when stationary (ODM ZUPT), never while moving.
        if (odm_stationary) {
            if (!bias_locked_) {
                if (sample.gyro_L.norm() < 0.12) {
                    bias_sum_L_ += sample.gyro_L;
                    ++bias_count_;
                    bias_L_ = bias_sum_L_ / static_cast<double>(bias_count_);
                    if (bias_count_ >= 100) {
                        bias_locked_ = true;
                    }
                }
            } else if (!accel_leveling_) {
                // Online bias adaptation only for drifting IMUs (L2); keep calibrated F9R bias locked.
                Vec3d diff = sample.gyro_L - bias_L_;
                if (diff.norm() < 0.015) {
                    bias_L_ = bias_L_ * 0.995 + sample.gyro_L * 0.005;
                }
            }
        }

        Vec3d omega_B = R_BL_ * (sample.gyro_L - bias_L_);
        Vec3d acc_B = R_BL_ * sample.accel_L;
        const double acc_norm = acc_B.norm();

        if (last_imu_s_ < 0.0 && accel_leveling_ && std::fabs(acc_norm - 9.81) < 1.8) {
            roll_rad_ = std::clamp(std::atan2(acc_B.y, acc_B.z) - roll_bias_rad_,
                                   -35.0 * kDegToRad, 35.0 * kDegToRad);
            pitch_rad_ = std::clamp(-std::atan2(acc_B.x, std::hypot(acc_B.y, acc_B.z)) - pitch_bias_rad_,
                                    -35.0 * kDegToRad, 35.0 * kDegToRad);
        } else if (last_imu_s_ > 0.0) {
            double dt = sample.mono_s - last_imu_s_;
            if (dt > 0.0 && dt < 0.10) {
                if (accel_leveling_ && std::fabs(acc_norm - 9.81) < 1.8) {
                    double acc_roll = std::atan2(acc_B.y, acc_B.z) - roll_bias_rad_;
                    double acc_pitch = -std::atan2(acc_B.x, std::hypot(acc_B.y, acc_B.z)) - pitch_bias_rad_;
                    constexpr double kAlpha = 0.985;
                    roll_rad_ = std::clamp(kAlpha * (roll_rad_ + omega_B.x * dt) + (1.0 - kAlpha) * acc_roll,
                                           -35.0 * kDegToRad, 35.0 * kDegToRad);
                    pitch_rad_ = std::clamp(kAlpha * (pitch_rad_ + omega_B.y * dt) + (1.0 - kAlpha) * acc_pitch,
                                            -35.0 * kDegToRad, 35.0 * kDegToRad);
                    if (!odm_stationary || std::fabs(omega_B.z) >= 0.05) {
                        yaw_gyro_rad_ += omega_B.z * dt;
                    }
                } else if (odm_stationary && omega_B.norm() < 0.05) {
                    // Gently relax roll/pitch toward neutral horizon when fully stopped on flat ground.
                    const double decay_stat = std::exp(-dt / 4.0);
                    roll_rad_ *= decay_stat;
                    pitch_rad_ *= decay_stat;
                } else {
                    // Integrate dynamic roll/pitch with 20 s complementary leak for ramp/slope tracking.
                    const double decay = std::exp(-dt / 20.0);
                    roll_rad_ = std::clamp(roll_rad_ * decay + omega_B.x * dt, -35.0 * kDegToRad, 35.0 * kDegToRad);
                    pitch_rad_ = std::clamp(pitch_rad_ * decay + omega_B.y * dt, -35.0 * kDegToRad, 35.0 * kDegToRad);
                    yaw_gyro_rad_ += omega_B.z * dt;
                }
            }
        }
        last_imu_s_ = sample.mono_s;

        history_.push_back({sample.mono_s, omega_B, roll_rad_, pitch_rad_});
        while (history_.size() > 2500) {
            history_.pop_front();
        }
    }

    /// Interpolate body angular rate omega_B [rad/s] at timestamp t_s.
    Vec3d omegaAt(double t_s) const {
        if (history_.empty()) return {0.0, 0.0, 0.0};
        auto it = std::lower_bound(
            history_.begin(), history_.end(), t_s,
            [](const Entry& e, double t) { return e.mono_s < t; });
        if (it == history_.begin()) return it->omega_B;
        if (it == history_.end()) return history_.back().omega_B;
        const auto& b = *it;
        const auto& a = *(it - 1);
        double dt = b.mono_s - a.mono_s;
        if (dt <= 1e-9 || dt > 0.10) return (std::fabs(t_s - a.mono_s) <= std::fabs(b.mono_s - t_s)) ? a.omega_B : b.omega_B;
        double alpha = (t_s - a.mono_s) / dt;
        return a.omega_B + (b.omega_B - a.omega_B) * alpha;
    }

    /// Attitude (roll, pitch) at t_s, returning R_level = R_y(pitch) * R_x(roll) which levels B into horizontal gravity frame.
    void attitudeAt(double t_s, double& roll_out, double& pitch_out) const {
        if (history_.empty()) {
            roll_out = 0.0;
            pitch_out = 0.0;
            return;
        }
        auto it = std::lower_bound(
            history_.begin(), history_.end(), t_s,
            [](const Entry& e, double t) { return e.mono_s < t; });
        if (it == history_.begin()) {
            roll_out = it->roll_rad;
            pitch_out = it->pitch_rad;
            return;
        }
        if (it == history_.end()) {
            roll_out = history_.back().roll_rad;
            pitch_out = history_.back().pitch_rad;
            return;
        }
        const auto& b = *it;
        const auto& a = *(it - 1);
        double dt = b.mono_s - a.mono_s;
        if (dt <= 1e-9 || dt > 0.10) {
            roll_out = a.roll_rad;
            pitch_out = a.pitch_rad;
            return;
        }
        double alpha = (t_s - a.mono_s) / dt;
        roll_out = a.roll_rad + alpha * (b.roll_rad - a.roll_rad);
        pitch_out = a.pitch_rad + alpha * (b.pitch_rad - a.pitch_rad);
    }

    Mat3d levelRotationAt(double t_s) const {
        double r = 0.0, p = 0.0;
        attitudeAt(t_s, r, p);
        return rpyToMat3(r, p, 0.0);
    }

    /// Integrate SE(3) pose trajectory over small uniform sub-steps in [t_a, t_b].
    /// T_out satisfies p_W(t_b) = T_ab * p_B(t_b) relative to t_a.
    SE3d integrateMotion(double t_a, double t_b, double v_axle_m_s) const {
        if (std::fabs(t_b - t_a) < 1e-9) return SE3d::identity();
        const int steps = std::max(4, static_cast<int>(std::ceil(std::fabs(t_b - t_a) / 0.002)));
        const double dt = (t_b - t_a) / static_cast<double>(steps);
        SE3d T = SE3d::identity();
        for (int i = 0; i < steps; ++i) {
            double t_mid = t_a + (static_cast<double>(i) + 0.5) * dt;
            Vec3d w = omegaAt(t_mid);
            Vec6d xi{v_axle_m_s * dt, 0.0, 0.0, w.x * dt, w.y * dt, w.z * dt};
            T = T * expSE3(xi);
        }
        return T;
    }

    double currentRollDeg() const { return roll_rad_ * kRadToDeg; }
    double currentPitchDeg() const { return pitch_rad_ * kRadToDeg; }
    double currentYawGyroDeg() const { return yaw_gyro_rad_ * kRadToDeg; }
    Vec3d biasL() const { return bias_L_; }

private:
    struct Entry {
        double mono_s = 0.0;
        Vec3d omega_B{};
        double roll_rad = 0.0;
        double pitch_rad = 0.0;
    };

    Mat3d R_BL_ = Mat3d::identity();
    std::deque<Entry> history_;
    Vec3d bias_L_{0.0, 0.0, 0.0};
    Vec3d bias_sum_L_{0.0, 0.0, 0.0};
    std::size_t bias_count_ = 0;
    bool bias_locked_ = false;
    double roll_rad_ = 0.0;
    double pitch_rad_ = 0.0;
    double yaw_gyro_rad_ = 0.0;
    double last_imu_s_ = -1.0;
    bool accel_leveling_ = false;
    double pitch_bias_rad_ = 0.0;
    double roll_bias_rad_ = 0.0;
};

class MotionDeskewer {
public:
    /// Transform one slice into CoR frame B and align with dynamic horizon (no velocity deskew needed in 2.34 ms).
    static void levelSlice(const L2Slice& slice,
                           const RobotLidarCalibration& calib,
                           const L2ImuTracker& imu,
                           LeveledSlice& out) {
        out.seq = slice.seq;
        out.t_start_s = slice.t_start_s;
        out.t_end_s = slice.t_end_s;
        out.point_num = slice.point_num;

        const double t_mid = 0.5 * (slice.t_start_s + slice.t_end_s);
        const Mat3d R_level = imu.levelRotationAt(t_mid);

        for (uint32_t j = 0; j < slice.point_num && j < 300u; ++j) {
            const auto& s = slice.slots[j];
            auto& dst = out.slots[j];
            dst.valid = false;
            dst.range_m = s.range_m;
            dst.intensity = s.intensity;
            dst.t_abs_s = s.t_abs_s;
            if (!s.valid) continue;

            Vec3d p_B = calib.T_BL.transformPoint(s.p_L);
            if (calib.isInSelfMask(p_B)) continue;

            dst.p_B_raw = p_B;
            dst.p_B_leveled = R_level * p_B;
            dst.valid = true;
        }
        for (uint32_t j = slice.point_num; j < 300u; ++j) {
            out.slots[j].valid = false;
        }
    }

    /// Deskew a full ~100 ms window of slices to reference timestamp t_ref (end of window)
    /// in Robot CoR frame B using L2 IMU rotation + ODM (or fallback) linear velocity.
    static void deskewWindow(const std::vector<L2Slice>& slices,
                             double t_prev_ref,
                             double t_ref,
                             const RobotLidarCalibration& calib,
                             const L2ImuTracker& imu,
                             const OdmLogTimeline* odm,
                             bool use_odm,
                             double fallback_v_m_s,
                             std::vector<DeskewedPoint>& out_points,
                             SE3d& out_T_pred) {
        out_points.clear();
        if (slices.empty()) {
            out_T_pred = SE3d::identity();
            return;
        }

        // Sample velocity function (either ODM or constant fallback from previous LIDAR-ODO step).
        auto sampleVel = [&](double t_s) -> double {
            if (use_odm && odm != nullptr) {
                double v = 0.0;
                bool stat = false;
                if (odm->interpolateOdm(t_s, v, stat)) {
                    return v;
                }
            }
            return fallback_v_m_s;
        };

        // Integrate continuous trajectory T(t) from window start to t_ref in 2 ms increments,
        // so both rotation and the 37 cm CoR lever arm are compensated continuously.
        const double t_win_start = slices.front().t_start_s;
        const int n_steps = std::max(8, static_cast<int>(std::ceil(std::max(0.0, t_ref - t_win_start) / 0.002)));
        const double dt = (t_ref > t_win_start) ? (t_ref - t_win_start) / static_cast<double>(n_steps) : 0.0;

        std::vector<double> traj_t(static_cast<std::size_t>(n_steps) + 1);
        std::vector<SE3d> traj_T(static_cast<std::size_t>(n_steps) + 1);
        traj_t[0] = t_win_start;
        traj_T[0] = SE3d::identity();
        for (int i = 0; i < n_steps; ++i) {
            double t_mid = t_win_start + (static_cast<double>(i) + 0.5) * dt;
            Vec3d w = imu.omegaAt(t_mid);
            double v = sampleVel(t_mid);
            Vec6d xi{v * dt, 0.0, 0.0, w.x * dt, w.y * dt, w.z * dt};
            traj_t[i + 1] = t_win_start + static_cast<double>(i + 1) * dt;
            traj_T[i + 1] = traj_T[i] * expSE3(xi);
        }
        const SE3d T_ref_inv = traj_T.back().inverse();

        // Compute predicted motion from t_prev_ref to t_ref for ICP initialization.
        if (t_prev_ref > 0.0 && t_ref > t_prev_ref) {
            double t_lo = t_prev_ref;
            const int p_steps = std::max(6, static_cast<int>(std::ceil((t_ref - t_lo) / 0.003)));
            const double pdt = (t_ref - t_lo) / static_cast<double>(p_steps);
            SE3d Tp = SE3d::identity();
            for (int i = 0; i < p_steps; ++i) {
                double t_mid = t_lo + (static_cast<double>(i) + 0.5) * pdt;
                Vec3d w = imu.omegaAt(t_mid);
                double v = sampleVel(t_mid);
                Tp = Tp * expSE3({v * pdt, 0.0, 0.0, w.x * pdt, w.y * pdt, w.z * pdt});
            }
            out_T_pred = Tp;
        } else {
            out_T_pred = SE3d::identity();
        }

        // Helper to interpolate T_{ref <- B(t)} cleanly.
        auto getT_ref_t = [&](double t_s) -> SE3d {
            if (dt <= 1e-9 || t_s >= t_ref) return SE3d::identity();
            if (t_s <= t_win_start) return T_ref_inv;
            double fidx = (t_s - t_win_start) / dt;
            std::size_t idx = std::min(static_cast<std::size_t>(fidx), traj_T.size() - 2);
            double alpha = std::clamp(fidx - static_cast<double>(idx), 0.0, 1.0);
            SE3d T_t = traj_T[idx] * expSE3(logSE3(traj_T[idx].inverse() * traj_T[idx + 1]) * alpha);
            return T_ref_inv * T_t;
        };

        out_points.reserve(slices.size() * 160);
        for (const auto& sl : slices) {
            // Evaluate slice-level deskew transform at slice endpoints & linearize per point for speed.
            const SE3d T_sl_start = getT_ref_t(sl.t_start_s);
            const SE3d T_sl_end = getT_ref_t(sl.t_end_s);
            const Vec6d xi_sl = logSE3(T_sl_start.inverse() * T_sl_end);
            const double sl_span = std::max(1e-6, sl.t_end_s - sl.t_start_s);

            for (uint32_t j = 0; j < sl.point_num && j < 300u; ++j) {
                const auto& s = sl.slots[j];
                if (!s.valid) continue;
                Vec3d p_B = calib.T_BL.transformPoint(s.p_L);
                if (calib.isInSelfMask(p_B)) continue;

                double alpha = std::clamp((s.t_abs_s - sl.t_start_s) / sl_span, 0.0, 1.0);
                SE3d T_pt = T_sl_start * expSE3(Vec6d{
                    xi_sl[0] * alpha, xi_sl[1] * alpha, xi_sl[2] * alpha,
                    xi_sl[3] * alpha, xi_sl[4] * alpha, xi_sl[5] * alpha});

                DeskewedPoint dp;
                dp.p_B = T_pt.transformPoint(p_B);
                dp.intensity = static_cast<float>(s.intensity);
                dp.t_offset_ns = static_cast<int32_t>(std::llround((s.t_abs_s - t_ref) * 1e9));
                dp.in_self_mask = false;
                out_points.push_back(dp);
            }
        }
    }
};

} // namespace lidar_core
