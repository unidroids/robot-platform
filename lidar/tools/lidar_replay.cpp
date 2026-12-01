#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "anchor_block_store.hpp"
#include "calibration.hpp"
#include "f9r_ubx_reader.hpp"
#include "imu_deskewer.hpp"
#include "l2_raw_reader.hpp"
#include "lidar_odo_icp.hpp"
#include "math3d.hpp"
#include "odm_log_reader.hpp"
#include "surface_analyzer.hpp"

using namespace lidar_core;

namespace {

struct ReplayArgs {
    std::string raw_path;
    std::string calib_path;
    std::string logger_path;
    std::string f9r_bin_path;
    std::string out_dir;
    double start_s = 0.0;        // Relative offset from start of raw file (s)
    double duration_s = 60.0;    // Duration to process (s)
    double lidar_offset_x = 0.37;
    double window_s = 0.114;     // ~1 full L2 revolution (113.6 ms = ~25 slices)
    bool use_odm = true;
    bool unburst = true;
    int dump_patch_every = 25;
    bool test_anchors = false;
};

bool parseArgs(int argc, char** argv, ReplayArgs& args) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--raw") args.raw_path = need("--raw");
        else if (a == "--calib") args.calib_path = need("--calib");
        else if (a == "--logger") args.logger_path = need("--logger");
        else if (a == "--f9r-bin") args.f9r_bin_path = need("--f9r-bin");
        else if (a == "--out-dir") args.out_dir = need("--out-dir");
        else if (a == "--start-s") args.start_s = std::stod(need("--start-s"));
        else if (a == "--duration-s") args.duration_s = std::stod(need("--duration-s"));
        else if (a == "--lidar-offset-x") args.lidar_offset_x = std::stod(need("--lidar-offset-x"));
        else if (a == "--window-s") args.window_s = std::stod(need("--window-s"));
        else if (a == "--no-odm") args.use_odm = false;
        else if (a == "--no-unburst") args.unburst = false;
        else if (a == "--dump-patch-every") args.dump_patch_every = std::stoi(need("--dump-patch-every"));
        else if (a == "--test-anchors") args.test_anchors = true;
        else {
            std::cerr << "Unknown arg: " << a << "\n";
            return false;
        }
    }
    return !args.raw_path.empty() && !args.calib_path.empty() && !args.out_dir.empty();
}

double headingDiffDeg(double a_deg, double b_deg) {
    return std::fmod(a_deg - b_deg + 540.0, 360.0) - 180.0;
}

struct BufferedImu {
    double host_s = 0.0;
    double cap_s = 0.0;
    uint32_t seq = 0;
    L2ImuSample sample{};
};

struct BufferedPt {
    double host_s = 0.0;
    double cap_s = 0.0;
    uint32_t seq = 0;
    uint64_t mono_ns = 0;
    L2PointPacket pkt{};
};

/// Reconstruct true sensor capture timestamps across host PLYLogger blocking pauses (~365-520 ms)
/// using queue-empty anchors where consecutive arrivals match nominal sensor period.
template <typename RecT>
void unburstStream(std::vector<RecT>& recs, double min_clean_dt, double max_clean_dt, const char* tag) {
    const std::size_t n = recs.size();
    if (n < 4) return;

    std::vector<std::size_t> anchors;
    anchors.reserve(n / 4);
    anchors.push_back(0);
    for (std::size_t i = 1; i + 1 < n; ++i) {
        double dt_prev = recs[i].host_s - recs[i - 1].host_s;
        double dt_next = recs[i + 1].host_s - recs[i].host_s;
        if (dt_prev >= min_clean_dt && dt_prev <= max_clean_dt &&
            dt_next >= min_clean_dt && dt_next <= max_clean_dt) {
            anchors.push_back(i);
        }
    }
    anchors.push_back(n - 1);

    // Cumulative modulo-1024 sequence counter so dropped UDP packets keep proportional spacing.
    std::vector<double> cum_seq(n, 0.0);
    for (std::size_t i = 1; i < n; ++i) {
        uint32_t dseq = (recs[i].seq + 1024u - (recs[i - 1].seq % 1024u)) % 1024u;
        if (dseq == 0u || dseq > 50u) dseq = 1u;
        cum_seq[i] = cum_seq[i - 1] + static_cast<double>(dseq);
    }

    int fixed_gaps = 0;
    for (std::size_t a_idx = 0; a_idx + 1 < anchors.size(); ++a_idx) {
        std::size_t ia = anchors[a_idx];
        std::size_t ib = anchors[a_idx + 1];
        double ta = recs[ia].host_s;
        double tb = recs[ib].host_s;
        recs[ia].cap_s = ta;
        recs[ib].cap_s = tb;
        if (ib <= ia + 1) continue;
        if (tb - ta > max_clean_dt * 3.0) ++fixed_gaps;
        double total_seq = std::max(1.0, cum_seq[ib] - cum_seq[ia]);
        for (std::size_t k = ia + 1; k < ib; ++k) {
            double alpha = (cum_seq[k] - cum_seq[ia]) / total_seq;
            recs[k].cap_s = ta + alpha * (tb - ta);
        }
    }
    std::cout << "[UNBURST] " << tag << ": records=" << n << ", clean_anchors=" << anchors.size()
              << ", burst_gaps_reconstructed=" << fixed_gaps << "\n";
}

} // namespace

int main(int argc, char** argv) {
    ReplayArgs args;
    if (!parseArgs(argc, argv, args)) {
        std::cerr << "Usage: lidar_replay --raw <file> --calib <file> --out-dir <dir> "
                  << "[--logger <file>] [--start-s 0] [--duration-s 60] [--no-odm] "
                  << "[--no-unburst] [--dump-patch-every 25] [--test-anchors]\n";
        return 2;
    }

    RobotLidarCalibration calib;
    if (!loadRobotCalibration(args.calib_path, calib, args.lidar_offset_x)) {
        std::cerr << "Failed to load calibration: " << args.calib_path << "\n";
        return 1;
    }

    L2RawReader raw;
    if (!raw.open(args.raw_path)) {
        std::cerr << "Failed to open raw file: " << args.raw_path << "\n";
        return 1;
    }

    LogRecordHeader first_hdr{};
    if (!raw.readNextHeader(first_hdr)) {
        std::cerr << "Empty raw file\n";
        return 1;
    }
    const double file_start_mono_s = static_cast<double>(first_hdr.mono_ts_ns) * 1e-9;
    const double win_start_mono_s = file_start_mono_s + args.start_s;
    const double win_end_mono_s = win_start_mono_s + args.duration_s;
    const double preroll_mono_s = std::max(file_start_mono_s, win_start_mono_s - 6.0);

    OdmLogTimeline log_timeline;
    bool have_logger = false;
    const bool use_f9r = !args.f9r_bin_path.empty();
    if (!args.logger_path.empty()) {
        have_logger = log_timeline.loadLoggerFile(
            args.logger_path, std::max(0.0, win_start_mono_s - 10.0), win_end_mono_s + 5.0, use_f9r);
        std::cout << "[REPLAY] Logger loaded: " << log_timeline.odm.size() << " ODM, "
                  << log_timeline.fusion.size() << " FUSION samples, "
                  << log_timeline.gyro.size() << " GYRO samples\n";
    }

    F9rUbxTimeline f9r_timeline;
    std::vector<BufferedImu> f9r_imus;
    double f9r_fs_hz = 0.0, f9r_corr = 0.0, f9r_resid_ms = 0.0;
    if (use_f9r) {
        if (!have_logger || log_timeline.gyro.empty()) {
            std::cerr << "--f9r-bin requires --logger with GYRO messages for time alignment\n";
            return 1;
        }
        if (!f9r_timeline.loadUbxFile(args.f9r_bin_path)) {
            std::cerr << "Failed to load F9R UBX file: " << args.f9r_bin_path << "\n";
            return 1;
        }
        if (!f9r_timeline.alignToLoggerGyro(log_timeline.gyro, f9r_fs_hz, f9r_corr, f9r_resid_ms)) {
            std::cerr << "Failed to time-align F9R UBX file to logger GYRO\n";
            return 1;
        }
        std::cout << "[F9R] Aligned " << f9r_timeline.samples.size() << " samples: fs="
                  << std::fixed << std::setprecision(4) << f9r_fs_hz
                  << " Hz, corr=" << f9r_corr << ", max_resid=" << std::setprecision(2)
                  << f9r_resid_ms << " ms\n";
        for (std::size_t idx = 0; idx < f9r_timeline.samples.size(); ++idx) {
            const auto& fs = f9r_timeline.samples[idx];
            if (fs.mono_s >= preroll_mono_s && fs.mono_s <= win_end_mono_s + 2.0) {
                BufferedImu bi{};
                bi.host_s = fs.mono_s;
                bi.cap_s = fs.mono_s;
                bi.seq = static_cast<uint32_t>(idx);
                bi.sample = f9r_timeline.toL2ImuSample(idx);
                f9r_imus.push_back(bi);
            }
        }
        std::cout << "[F9R] Window samples=" << f9r_imus.size()
                  << ", init_calib=" << (f9r_timeline.has_init_calib ? "locked" : "none") << "\n";
    }

    // Reopen raw stream: collect initial quiet bias (from 3..18s if available) AND buffer window records.
    raw.open(args.raw_path);
    std::vector<BufferedImu> raw_imus;
    std::vector<BufferedPt> raw_pts;
    std::vector<uint8_t> payload_buf;

    Vec3d init_bias_sum{0.0, 0.0, 0.0};
    int init_bias_cnt = 0;

    LogRecordHeader hdr{};
    while (raw.readNextHeader(hdr)) {
        double mono_s = static_cast<double>(hdr.mono_ts_ns) * 1e-9;
        bool in_init_stat = (args.start_s > 20.0 && mono_s >= file_start_mono_s + 3.0 &&
                             mono_s <= file_start_mono_s + 18.0);
        bool in_window = (mono_s >= preroll_mono_s && mono_s <= win_end_mono_s + 2.0);
        if (!in_init_stat && !in_window) {
            if (mono_s > win_end_mono_s + 2.0) break;
            if (!raw.skipPayload(hdr.payload_size)) break;
            continue;
        }
        if (!raw.readPayload(hdr.payload_size, payload_buf)) break;

        if (hdr.type == static_cast<uint8_t>(RawRecordType::Imu) && hdr.payload_size == sizeof(L2ImuPacket)) {
            L2ImuPacket pkt{};
            std::memcpy(&pkt, payload_buf.data(), sizeof(pkt));
            Vec3d gL{pkt.angular_velocity[0], pkt.angular_velocity[1], pkt.angular_velocity[2]};
            if (in_init_stat && gL.norm() < 0.05 && init_bias_cnt < 2500) {
                init_bias_sum += gL;
                ++init_bias_cnt;
            }
            if (in_window) {
                BufferedImu bi{};
                bi.host_s = mono_s;
                bi.cap_s = mono_s;
                bi.seq = pkt.info.seq;
                bi.sample.mono_s = mono_s;
                bi.sample.q = Quatd{pkt.quaternion[0], pkt.quaternion[1], pkt.quaternion[2], pkt.quaternion[3]}.normalized();
                bi.sample.gyro_L = gL;
                bi.sample.accel_L = {pkt.linear_acceleration[0], pkt.linear_acceleration[1], pkt.linear_acceleration[2]};
                raw_imus.push_back(bi);
            }
        } else if (in_window && hdr.type == static_cast<uint8_t>(RawRecordType::Point) &&
                   hdr.payload_size == sizeof(L2PointPacket)) {
            BufferedPt bp{};
            bp.host_s = mono_s;
            bp.cap_s = mono_s;
            bp.mono_ns = hdr.mono_ts_ns;
            std::memcpy(&bp.pkt, payload_buf.data(), sizeof(bp.pkt));
            bp.seq = bp.pkt.data.info.seq;
            raw_pts.push_back(bp);
        }
    }

    if (args.unburst) {
        unburstStream(raw_imus, 0.0025, 0.0060, "IMU");
        unburstStream(raw_pts,  0.0030, 0.0070, "PT");
        for (auto& bi : raw_imus) bi.sample.mono_s = bi.cap_s;
    }

    namespace fs = std::filesystem;
    fs::create_directories(args.out_dir);

    std::ofstream traj_csv(args.out_dir + "/trajectory.csv");
    traj_csv << "frame,rel_s,mono_s,odo_x,odo_y,odo_z,odo_yaw_deg,imu_roll_deg,imu_pitch_deg,"
             << "odm_x,odm_y,v_odm,gt_x,gt_y,gt_heading_deg,gt_hacc_mm,gt_pitch_deg,gt_roll_deg,"
             << "pos_err_m,odm_pos_err_m,heading_err_deg,path_len_m,inlier_ratio,rmse_m,"
             << "degen_trans,degen_rot,min_eig_t,min_eig_r,solve_ms,"
             << "min_corridor_cor_m,min_corridor_clear_m,trav_cells,hazard_cells,obs_cells,spikes_filtered,boundaries,"
             << "gt_is_rtk,v_lidar,wheel_lidar_mismatch\n";

    L2ImuTracker imu_tracker(use_f9r ? Mat3d::identity() : calib.T_BL.R);
    if (use_f9r) {
        if (f9r_timeline.has_init_calib) {
            imu_tracker.setInitialBiasL(f9r_timeline.init_gyro_bias_rad_s, true);
            imu_tracker.enableAccelLeveling(true, f9r_timeline.init_pitch_rad, f9r_timeline.init_roll_rad);
        } else {
            imu_tracker.enableAccelLeveling(true, 0.0, 0.0);
        }
    } else if (init_bias_cnt >= 200) {
        Vec3d b = init_bias_sum / static_cast<double>(init_bias_cnt);
        imu_tracker.setInitialBiasL(b, true);
        std::cout << "[REPLAY] Stationary initial gyro bias locked from raw[3..18s]: ["
                  << b.x << ", " << b.y << ", " << b.z << "]\n";
    }

    SurfaceAnalyzer surface;
    PointToPlaneIcp icp;
    AnchorBlockStore anchor_store(args.out_dir + "/anchors", 6.0f, 32);

    SE3d T_odm_dr = SE3d::identity();
    bool have_prev_dr = false;
    double prev_dr_s = 0.0;

    bool have_gt_anchor = false;
    double gt_x0 = 0.0, gt_y0 = 0.0, yaw0_enu_rad = 0.0;
    bool aligned_to_initial_motion = false;
    double fine_yaw_offset_rad = 0.0;

    std::vector<L2Slice> sweep_slices;
    double sweep_start_s = -1.0;
    double t_prev_ref_s = -1.0;
    double fallback_v_m_s = 0.0;

    int frame_idx = 0;
    int total_spikes = 0;
    int degen_trans_cnt = 0;
    int degen_rot_cnt = 0;
    int mismatch_cnt = 0;
    bool zupt_broken_by_motion = false;
    int stat_probe_counter = 0;
    int stat_still_streak = 0;
    double total_path_len_m = 0.0;
    SE3d prev_odo_pose = SE3d::identity();

    std::vector<double> solve_times;
    std::vector<double> pos_errors;
    std::vector<double> odm_errors;
    std::vector<double> heading_errors;
    std::vector<double> err_at_50m;
    std::vector<double> err_at_100m;
    std::vector<double> attitude_err_deg;
    struct RtkErrRec {
        double mono_s = 0.0;
        double pos_err_m = 0.0;
        double odm_err_m = 0.0;
        double heading_err_deg = 0.0;
    };
    std::vector<RtkErrRec> rtk_timeline;

    struct AnchorRec {
        uint64_t id = 0;
        SE3d pose_W_B{};
        double path_len_m = 0.0;
        double mono_s = 0.0;
    };
    std::vector<AnchorRec> saved_anchors;
    double next_anchor_dist_m = 0.0;
    int anchor_match_ok = 0, anchor_match_total = 0;
    double anchor_max_err_m = 0.0;
    int loop_ok = 0, loop_total = 0;
    double loop_min_rtk_err_m = 999.0;
    double last_loop_check_s = -1e9;

    // Replay interleaved IMU (L2 or F9R) and Point streams in chronological cap_s order.
    const auto& active_imus = use_f9r ? f9r_imus : raw_imus;
    std::size_t imu_i = 0, pt_i = 0;
    while (imu_i < active_imus.size() || pt_i < raw_pts.size()) {
        bool take_imu = (pt_i >= raw_pts.size()) ||
                        (imu_i < active_imus.size() && active_imus[imu_i].cap_s <= raw_pts[pt_i].cap_s);
        if (take_imu) {
            const auto& bi = active_imus[imu_i++];
            double v_odm = 0.0;
            bool odm_stat = false;
            bool got_odm = have_logger && log_timeline.interpolateOdm(bi.cap_s, v_odm, odm_stat);
            imu_tracker.pushImu(bi.sample, got_odm && odm_stat);
            continue;
        }

        const auto& bp = raw_pts[pt_i++];
        if (bp.cap_s < win_start_mono_s || bp.cap_s > win_end_mono_s) continue;

        L2Slice slice{};
        uint64_t eff_ns = static_cast<uint64_t>(std::llround(bp.cap_s * 1e9));
        decodeSlice(bp.pkt, eff_ns, slice);

        LeveledSlice leveled{};
        MotionDeskewer::levelSlice(slice, calib, imu_tracker, leveled);
        total_spikes += surface.ingestSlice(leveled, true);

        if (sweep_start_s < 0.0) sweep_start_s = slice.t_start_s;
        sweep_slices.push_back(slice);

        if ((slice.t_end_s - sweep_start_s) >= args.window_s) {
            const double t_ref = slice.t_end_s;

            double v_odm_now = 0.0;
            bool stat_now = false;
            bool have_odm_now = have_logger && log_timeline.interpolateOdm(t_ref, v_odm_now, stat_now);

            // Cross-checked ZUPT (VS-Q2): never freeze blindly on wheels alone when IMU or LIDAR detects motion.
            const bool odm_stat = (args.use_odm && have_odm_now && stat_now);
            if (!odm_stat) {
                zupt_broken_by_motion = false;
                stat_probe_counter = 0;
                stat_still_streak = 0;
            }
            bool zup_freeze = false;
            const double omega_norm = imu_tracker.omegaAt(t_ref).norm();
            if (odm_stat) {
                if (omega_norm >= 0.025) {
                    zup_freeze = false;
                    stat_still_streak = 0;
                } else if (zupt_broken_by_motion) {
                    zup_freeze = false;
                } else {
                    ++stat_probe_counter;
                    zup_freeze = ((stat_probe_counter % 5) != 0);
                }
            }

            std::vector<DeskewedPoint> deskewed;
            SE3d T_pred;
            MotionDeskewer::deskewWindow(
                sweep_slices, t_prev_ref_s, t_ref, calib, imu_tracker,
                have_logger ? &log_timeline : nullptr, args.use_odm && !zupt_broken_by_motion,
                fallback_v_m_s, deskewed, T_pred);

            OdoStepResult odo = icp.processScan(deskewed, T_pred, true, zup_freeze);
            if (odm_stat && !zup_freeze) {
                const double d_trans = odo.delta_B.t.norm();
                if (d_trans > 0.03) {
                    zupt_broken_by_motion = true;
                    stat_still_streak = 0;
                } else if (d_trans < 0.012 && omega_norm < 0.02) {
                    if (++stat_still_streak >= 5) {
                        zupt_broken_by_motion = false;
                    }
                } else {
                    stat_still_streak = 0;
                }
            }
            solve_times.push_back(odo.solve_ms);
            if (odo.degenerate_trans) ++degen_trans_cnt;
            if (odo.degenerate_rot) ++degen_rot_cnt;

            double dt_step = (t_prev_ref_s > 0.0) ? (t_ref - t_prev_ref_s) : 0.0;
            double v_lidar = 0.0;
            if (dt_step > 0.01 && dt_step < 0.5) {
                v_lidar = odo.delta_B.t.x / dt_step;
                fallback_v_m_s = std::clamp(v_lidar, -2.5, 3.0);
            }
            bool wheel_lidar_mismatch = (!odo.degenerate_trans && have_odm_now &&
                                         std::fabs(v_lidar - v_odm_now) > 0.25);
            if (wheel_lidar_mismatch) ++mismatch_cnt;

            const bool dr_freeze = (odm_stat && omega_norm < 0.025);
            if (!have_prev_dr) {
                have_prev_dr = true;
                prev_dr_s = t_ref;
            } else if (!dr_freeze) {
                double v_use = have_odm_now ? v_odm_now : 0.0;
                SE3d d_dr = imu_tracker.integrateMotion(prev_dr_s, t_ref, v_use);
                T_odm_dr = T_odm_dr * d_dr;
                prev_dr_s = t_ref;
            } else {
                prev_dr_s = t_ref;
            }

            if (frame_idx > 0 && !zup_freeze) {
                surface.warpByMotion(odo.delta_B);
            }
            SurfaceFrameResult surf_res = surface.finalizeFrame(calib, total_spikes);
            total_spikes = 0;

            if (frame_idx > 0) {
                total_path_len_m += (odo.pose_W_B.t - prev_odo_pose.t).norm();
            }
            prev_odo_pose = odo.pose_W_B;

            FusionGtSample gt{};
            bool have_gt = have_logger && log_timeline.interpolateFusion(t_ref, gt) && gt.hAcc_mm < 200.0;
            if (have_gt && !have_gt_anchor) {
                have_gt_anchor = true;
                gt_x0 = gt.enu_x_m;
                gt_y0 = gt.enu_y_m;
                yaw0_enu_rad = std::atan2(std::cos(gt.heading_deg * kDegToRad),
                                          std::sin(gt.heading_deg * kDegToRad));
            }

            double gt_local_x = 0.0, gt_local_y = 0.0;
            double odo_enu_x = 0.0, odo_enu_y = 0.0;
            double odm_enu_x = 0.0, odm_enu_y = 0.0;
            double pos_err = -1.0, odm_err = -1.0, head_err = 0.0;

            double odo_r, odo_p, odo_yaw;
            mat3ToRPY(odo.pose_W_B.R, odo_r, odo_p, odo_yaw);

            if (have_gt_anchor && have_gt) {
                gt_local_x = gt.enu_x_m - gt_x0;
                gt_local_y = gt.enu_y_m - gt_y0;

                if (!aligned_to_initial_motion && std::hypot(gt_local_x, gt_local_y) > 4.0 &&
                    odo.pose_W_B.t.norm() > 4.0) {
                    double gt_bearing = std::atan2(gt_local_y, gt_local_x);
                    double odo_bearing = yaw0_enu_rad + std::atan2(odo.pose_W_B.t.y, odo.pose_W_B.t.x);
                    fine_yaw_offset_rad = std::fmod(gt_bearing - odo_bearing + 3.0 * kPi, 2.0 * kPi) - kPi;
                    aligned_to_initial_motion = true;
                }

                double eff_yaw0 = yaw0_enu_rad + fine_yaw_offset_rad;
                double c0 = std::cos(eff_yaw0), s0 = std::sin(eff_yaw0);
                odo_enu_x = c0 * odo.pose_W_B.t.x - s0 * odo.pose_W_B.t.y;
                odo_enu_y = s0 * odo.pose_W_B.t.x + c0 * odo.pose_W_B.t.y;
                odm_enu_x = c0 * T_odm_dr.t.x - s0 * T_odm_dr.t.y;
                odm_enu_y = s0 * T_odm_dr.t.x + c0 * T_odm_dr.t.y;

                if (gt.is_rtk && gt.hAcc_mm < 50.0) {
                    pos_err = std::hypot(odo_enu_x - gt_local_x, odo_enu_y - gt_local_y);
                    odm_err = std::hypot(odm_enu_x - gt_local_x, odm_enu_y - gt_local_y);
                    pos_errors.push_back(pos_err);
                    odm_errors.push_back(odm_err);
                    if (total_path_len_m >= 48.0 && total_path_len_m <= 52.0) err_at_50m.push_back(pos_err);
                    if (total_path_len_m >= 98.0 && total_path_len_m <= 102.0) err_at_100m.push_back(pos_err);
                }

                double odo_heading_deg = std::fmod(90.0 - (eff_yaw0 + odo_yaw) * kRadToDeg + 720.0, 360.0);
                head_err = headingDiffDeg(odo_heading_deg, gt.heading_deg);
                if (gt.is_rtk && gt.hAcc_mm < 50.0) {
                    heading_errors.push_back(std::fabs(head_err));
                    rtk_timeline.push_back({t_ref, pos_err, odm_err, std::fabs(head_err)});
                }
                attitude_err_deg.push_back(std::fabs(-imu_tracker.currentPitchDeg() - gt.pitch_deg));
            }

            if (args.test_anchors) {
                std::vector<Vec3d> block_pts;
                block_pts.reserve(deskewed.size());
                for (const auto& dp : deskewed) block_pts.push_back(dp.p_B);

                if (total_path_len_m >= next_anchor_dist_m) {
                    uint64_t aid = static_cast<uint64_t>(saved_anchors.size());
                    anchor_store.saveAnchor(0, aid, block_pts);
                    saved_anchors.push_back({aid, odo.pose_W_B, total_path_len_m, t_ref});
                    next_anchor_dist_m = total_path_len_m + 3.0;

                    if (saved_anchors.size() >= 2) {
                        const auto& prev_a = saved_anchors[saved_anchors.size() - 2];
                        SE3d T_true_rel = prev_a.pose_W_B.inverse() * odo.pose_W_B;
                        SE3d T_perturbed = T_true_rel;
                        T_perturbed.t.x += 0.25;
                        T_perturbed.t.y -= 0.20;
                        T_perturbed.R = T_perturbed.R * expSO3({0.0, 0.0, 6.0 * kDegToRad});
                        auto mr = anchor_store.matchAnchor(0, prev_a.id, T_perturbed, block_pts);
                        ++anchor_match_total;
                        double me = (mr.T_refined.t - T_true_rel.t).norm();
                        if (mr.success) {
                            ++anchor_match_ok;
                            anchor_max_err_m = std::max(anchor_max_err_m, me);
                        }
                    }
                }

                // Detect real revisit / loop crossing (> 30 s elapsed and within 4.5 m in ODO space).
                if ((t_ref - last_loop_check_s) > 1.5) {
                    int best_idx = -1;
                    double best_d = 4.5;
                    for (std::size_t ai = 0; ai < saved_anchors.size(); ++ai) {
                        if ((t_ref - saved_anchors[ai].mono_s) < 30.0) continue;
                        double d = (odo.pose_W_B.t - saved_anchors[ai].pose_W_B.t).norm();
                        if (d < best_d) {
                            best_d = d;
                            best_idx = static_cast<int>(ai);
                        }
                    }
                    if (best_idx >= 0) {
                        last_loop_check_s = t_ref;
                        const auto& cand = saved_anchors[static_cast<std::size_t>(best_idx)];
                        SE3d T_init_rel = cand.pose_W_B.inverse() * odo.pose_W_B;
                        auto mr = anchor_store.matchAnchor(0, cand.id, T_init_rel, block_pts);
                        ++loop_total;
                        if (mr.success) {
                            ++loop_ok;
                            if (have_gt) {
                                // Residual difference after loop correction
                                SE3d T_corr = cand.pose_W_B * mr.T_refined;
                                double lc_step = (T_corr.t - odo.pose_W_B.t).norm();
                                loop_min_rtk_err_m = std::min(loop_min_rtk_err_m, lc_step);
                            }
                        }
                    }
                }
            }

            traj_csv << frame_idx << "," << std::fixed << std::setprecision(4) << (t_ref - win_start_mono_s)
                     << "," << t_ref << "," << odo.pose_W_B.t.x << "," << odo.pose_W_B.t.y << ","
                     << odo.pose_W_B.t.z << "," << (odo_yaw * kRadToDeg) << ","
                     << imu_tracker.currentRollDeg() << "," << imu_tracker.currentPitchDeg() << ","
                     << T_odm_dr.t.x << "," << T_odm_dr.t.y << "," << (have_odm_now ? v_odm_now : 0.0) << ","
                     << gt_local_x << "," << gt_local_y << "," << gt.heading_deg << "," << gt.hAcc_mm << ","
                     << gt.pitch_deg << "," << gt.roll_deg << ","
                     << pos_err << "," << odm_err << "," << head_err << "," << total_path_len_m << ","
                     << odo.inlier_ratio << "," << odo.rmse_m << ","
                     << (odo.degenerate_trans ? 1 : 0) << "," << (odo.degenerate_rot ? 1 : 0) << ","
                     << odo.min_eig_trans << "," << odo.min_eig_rot << "," << odo.solve_ms << ","
                     << surf_res.min_corridor_dist_cor_m << "," << surf_res.min_corridor_clearance_m << ","
                     << surf_res.traversable_cells << "," << surf_res.hazard_cells << ","
                     << surf_res.obstacle_cells << "," << surf_res.slice_spikes_filtered << ","
                     << surf_res.boundary_points.size() << ","
                     << (gt.is_rtk ? 1 : 0) << "," << v_lidar << "," << (wheel_lidar_mismatch ? 1 : 0) << "\n";

            if (args.dump_patch_every > 0 && (frame_idx % args.dump_patch_every == 0)) {
                std::ostringstream fn;
                fn << args.out_dir << "/patch_" << std::setw(4) << std::setfill('0') << frame_idx << ".csv";
                std::ofstream pcsv(fn.str());
                pcsv << "x,y,cls,z_mean,roughness_m,obs_hits,free_hits\n";
                for (int ix = 0; ix < SurfaceAnalyzer::kGridN; ++ix) {
                    for (int iy = 0; iy < SurfaceAnalyzer::kGridN; ++iy) {
                        const auto& c = surface.cell(ix, iy);
                        if (c.cls == CellClass::UNKNOWN) continue;
                        pcsv << surface.cellCenterX(ix) << "," << surface.cellCenterY(iy) << ","
                             << static_cast<int>(c.cls) << "," << c.ground_mean_z << ","
                             << c.roughnessM() << "," << c.obs_hits << "," << c.free_hits << "\n";
                    }
                }
            }

            ++frame_idx;
            t_prev_ref_s = t_ref;
            sweep_slices.clear();
            sweep_start_s = -1.0;
        }
    }

    auto pct = [](std::vector<double> v, double q) -> double {
        if (v.empty()) return -1.0;
        std::sort(v.begin(), v.end());
        return v[std::min(v.size() - 1, static_cast<std::size_t>(q * (v.size() - 1)))];
    };
    auto mean_of = [](const std::vector<double>& v) -> double {
        if (v.empty()) return -1.0;
        double s = 0.0;
        for (double x : v) s += x;
        return s / static_cast<double>(v.size());
    };

    double med_solve = pct(solve_times, 0.50);
    double p95_solve = pct(solve_times, 0.95);
    double med_err = pct(pos_errors, 0.50);
    double max_err = pct(pos_errors, 1.00);
    double final_err = pos_errors.empty() ? -1.0 : pos_errors.back();
    double odm_final_err = odm_errors.empty() ? -1.0 : odm_errors.back();
    double e50 = mean_of(err_at_50m);
    double e100 = mean_of(err_at_100m);
    double pitch_mae = mean_of(attitude_err_deg);
    double head_med_deg = pct(heading_errors, 0.50);

    // Measure old fusion DR jump across GPS dropouts + post-dropout RTK residual error.
    double fusion_dr_jump_m = 0.0;
    double last_dropout_recovery_s = -1.0;
    if (have_logger && log_timeline.fusion.size() >= 2) {
        for (std::size_t i = 1; i < log_timeline.fusion.size(); ++i) {
            const auto& prev = log_timeline.fusion[i - 1];
            const auto& cur = log_timeline.fusion[i];
            if (cur.mono_s < win_start_mono_s || cur.mono_s > win_end_mono_s) continue;
            if ((prev.is_dr || prev.hAcc_mm > 100.0) && cur.is_rtk) {
                double step = std::hypot(cur.enu_x_m - prev.enu_x_m, cur.enu_y_m - prev.enu_y_m);
                fusion_dr_jump_m = std::max(fusion_dr_jump_m, step);
                last_dropout_recovery_s = cur.mono_s;
            }
        }
    }
    std::vector<double> post_odo_errs, post_odm_errs;
    const double post_since_s = (last_dropout_recovery_s > 0.0)
                                    ? last_dropout_recovery_s
                                    : (win_end_mono_s - 15.0);
    for (const auto& rec : rtk_timeline) {
        if (rec.mono_s >= post_since_s) {
            post_odo_errs.push_back(rec.pos_err_m);
            post_odm_errs.push_back(rec.odm_err_m);
        }
    }
    double post_odo_med_m = pct(post_odo_errs, 0.50);
    double post_odm_med_m = pct(post_odm_errs, 0.50);

    std::cout << "=== REPLAY SUMMARY (" << args.out_dir << ") ===\n"
              << "  imu_source=" << (use_f9r ? "f9r" : "l2")
              << ", frames=" << frame_idx << ", use_odm=" << (args.use_odm ? 1 : 0)
              << ", unburst=" << (args.unburst ? 1 : 0)
              << ", path_len=" << std::fixed << std::setprecision(2) << total_path_len_m << " m\n"
              << "  solve_ms: median=" << med_solve << " ms, p95=" << p95_solve << " ms\n"
              << "  degeneracy: trans=" << degen_trans_cnt << "/" << frame_idx
              << ", rot=" << degen_rot_cnt << "/" << frame_idx
              << ", wheel_lidar_mismatch=" << mismatch_cnt << "/" << frame_idx << "\n"
              << "  RTK pos error: median=" << med_err << " m, max=" << max_err
              << " m, final=" << final_err << " m (ODM DR final=" << odm_final_err << " m)\n"
              << "  post_dropout_med: lidar_odo=" << post_odo_med_m << " m, odm_dr=" << post_odm_med_m
              << " m, old_fusion_dr_jump=" << fusion_dr_jump_m << " m\n"
              << "  err@50m=" << e50 << " m, err@100m=" << e100
              << " m, head_med=" << head_med_deg << " deg, pitch_MAE=" << pitch_mae << " deg\n";
    if (args.test_anchors) {
        std::cout << "  anchors saved=" << saved_anchors.size()
                  << ", perturbed re-match=" << anchor_match_ok << "/" << anchor_match_total
                  << ", max_err=" << anchor_max_err_m << " m"
                  << ", loop_revisits=" << loop_ok << "/" << loop_total << "\n";
    }

    std::ofstream sum_json(args.out_dir + "/summary.json");
    sum_json << "{\n"
             << "  \"imu_source\": \"" << (use_f9r ? "f9r" : "l2") << "\",\n"
             << "  \"f9r_fs_hz\": " << f9r_fs_hz << ",\n"
             << "  \"f9r_corr\": " << f9r_corr << ",\n"
             << "  \"f9r_max_resid_ms\": " << f9r_resid_ms << ",\n"
             << "  \"frames\": " << frame_idx << ",\n"
             << "  \"use_odm\": " << (args.use_odm ? "true" : "false") << ",\n"
             << "  \"unburst\": " << (args.unburst ? "true" : "false") << ",\n"
             << "  \"path_len_m\": " << total_path_len_m << ",\n"
             << "  \"solve_ms_median\": " << med_solve << ",\n"
             << "  \"solve_ms_p95\": " << p95_solve << ",\n"
             << "  \"degen_trans_count\": " << degen_trans_cnt << ",\n"
             << "  \"degen_rot_count\": " << degen_rot_cnt << ",\n"
             << "  \"mismatch_count\": " << mismatch_cnt << ",\n"
             << "  \"rtk_err_median_m\": " << med_err << ",\n"
             << "  \"rtk_err_max_m\": " << max_err << ",\n"
             << "  \"rtk_err_final_m\": " << final_err << ",\n"
             << "  \"odm_dr_err_final_m\": " << odm_final_err << ",\n"
             << "  \"post_dropout_rtk_err_median_m\": " << post_odo_med_m << ",\n"
             << "  \"post_dropout_odm_err_median_m\": " << post_odm_med_m << ",\n"
             << "  \"fusion_dr_jump_m\": " << fusion_dr_jump_m << ",\n"
             << "  \"err_at_50m\": " << e50 << ",\n"
             << "  \"err_at_100m\": " << e100 << ",\n"
             << "  \"heading_err_median_deg\": " << head_med_deg << ",\n"
             << "  \"pitch_mae_deg\": " << pitch_mae << ",\n"
             << "  \"anchors_saved\": " << saved_anchors.size() << ",\n"
             << "  \"anchor_match_ok\": " << anchor_match_ok << ",\n"
             << "  \"anchor_match_total\": " << anchor_match_total << ",\n"
             << "  \"anchor_max_err_m\": " << anchor_max_err_m << ",\n"
             << "  \"loop_ok\": " << loop_ok << ",\n"
             << "  \"loop_total\": " << loop_total << "\n"
             << "}\n";
    return 0;
}
