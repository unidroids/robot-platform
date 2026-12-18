#include <cassert>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <vector>

#include "anchor_block_store.hpp"
#include "calibration.hpp"
#include "f9r_ubx_reader.hpp"
#include "imu_deskewer.hpp"
#include "l2_raw_reader.hpp"
#include "lidar_odo_icp.hpp"
#include "lidar_proc_engine.hpp"
#include "math3d.hpp"
#include "odm_log_reader.hpp"
#include "shm_ring.hpp"
#include "surface_analyzer.hpp"

using namespace lidar_core;

namespace {

int g_failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " -> " << #cond << "\n"; \
        ++g_failures; \
    } \
} while (0)

void testMath3d() {
    std::cout << "[TEST] math3d...\n";
    Vec6d xi{0.4, -0.15, 0.08, 0.05, -0.07, 0.35};
    SE3d T = expSE3(xi);
    Vec6d xi_rec = logSE3(T);
    for (int i = 0; i < 6; ++i) {
        CHECK(std::fabs(xi[i] - xi_rec[i]) < 1e-6);
    }

    SE3d Tinv = T.inverse();
    SE3d I = T * Tinv;
    CHECK(I.t.norm() < 1e-9);
    CHECK((I.R.transpose() * I.R - Mat3d::identity()).trace() < 1e-9);

    Mat6d A = Mat6d::zeros();
    Vec6d x_true{1.0, -2.0, 0.5, 0.1, -0.2, 0.3};
    for (int i = 0; i < 6; ++i) A(i, i) = 2.0 + i;
    A(0, 3) = A(3, 0) = 0.5;
    A(1, 4) = A(4, 1) = -0.3;
    Vec6d rhs{};
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c)
            rhs[r] += A(r, c) * x_true[c];
    Vec6d x_sol{};
    CHECK(solveLinear6x6(A, rhs, x_sol));
    for (int i = 0; i < 6; ++i) CHECK(std::fabs(x_sol[i] - x_true[i]) < 1e-9);

    // Jacobi eigenvalues check on a plane covariance (flat XY plane).
    std::array<double, 9> C = {4.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.01};
    std::array<double, 3> evals{};
    std::array<double, 9> evecs{};
    symmetricJacobiEigen<3>(C, evals, evecs);
    CHECK(std::fabs(evals[0] - 0.01) < 1e-9);
    CHECK(std::fabs(evals[1] - 2.0) < 1e-9);
    CHECK(std::fabs(evals[2] - 4.0) < 1e-9);
    Vec3d n{evecs[0], evecs[3], evecs[6]};
    CHECK(std::fabs(std::fabs(n.z) - 1.0) < 1e-9);
}

void testCalibration() {
    std::cout << "[TEST] calibration...\n";
    namespace fs = std::filesystem;
    fs::path tmp = fs::temp_directory_path() / "test_calib_v1.dat";
    {
        std::ofstream ofs(tmp);
        ofs << "CALIBRATION_V1\n";
        ofs << "T 1 0 0 0\n";
        ofs << "T 0 1 0 0\n";
        ofs << "T 0 0 1 0.96\n";
        ofs << "T 0 0 0 1\n";
        ofs << "MASK_FRONT_X 0.18\n";
        ofs << "MASK_X_MIN -0.57\n";
        ofs << "MASK_Y_MIN -0.35\n";
        ofs << "MASK_Y_MAX 0.35\n";
    }
    RobotLidarCalibration calib;
    CHECK(loadRobotCalibration(tmp.string(), calib, 0.37));
    CHECK(std::fabs(calib.T_BL.t.x - 0.37) < 1e-6);
    CHECK(std::fabs(calib.T_BL.t.z - 0.96) < 1e-6);
    CHECK(std::fabs(calib.mask_x_max_m - 0.55) < 1e-6);
    CHECK(std::fabs(calib.mask_x_min_m - (-0.20)) < 1e-6);

    // Point on robot chassis should be masked; ceiling above 1.40 m must NOT be masked.
    CHECK(calib.isInSelfMask({0.10, 0.0, 0.80}));
    CHECK(!calib.isInSelfMask({0.10, 0.0, 2.00}));
    CHECK(!calib.isInSelfMask({1.20, 0.0, 0.50}));

    // Protective front roll-bar above 1.05 m (x in [0.60, 0.88]) must be masked,
    // while real obstacles below it or ceiling above 1.42 m must NOT be masked.
    CHECK(calib.isInSelfMask({0.72, 0.04, 1.22}));
    CHECK(!calib.isInSelfMask({0.72, 0.04, 0.60}));
    CHECK(!calib.isInSelfMask({0.72, 0.04, 1.60}));
    fs::remove(tmp);
}

std::vector<Vec3d> sampleCorridorScene(const SE3d& pose_W_B) {
    // 60 m long corridor with pillars + turn corner at x = 50 m + ramp slope + overhead bridge beam.
    std::vector<Vec3d> world;
    // Left and right walls along corridor X in [-5, 55], y = +/- 3.0 m
    for (double x = -5.0; x <= 55.0; x += 0.25) {
        for (double z = 0.0; z <= 2.2; z += 0.25) {
            world.push_back({x, -3.0, z});
            world.push_back({x, +3.0, z});
        }
        // Floor
        for (double y = -2.8; y <= 2.8; y += 0.35) {
            double gz = (x > 30.0 && x <= 40.0) ? 0.15 * (x - 30.0) : ((x > 40.0) ? 1.5 : 0.0);
            world.push_back({x, y, gz});
        }
        // Doorway wing walls (X-facing planes) every 5 m so longitudinal X is well constrained!
        if (std::fmod(x + 100.0, 5.0) < 0.10) {
            for (double z = 0.0; z <= 2.2; z += 0.25) {
                for (double py = -3.0; py <= -1.8; py += 0.20) world.push_back({x, py, z});
                for (double py =  1.8; py <=  3.0; py += 0.20) world.push_back({x, py, z});
            }
        }
    }
    // End wall at x = 55 m
    for (double y = -3.0; y <= 3.0; y += 0.25) {
        for (double z = 0.0; z <= 2.2; z += 0.25) {
            world.push_back({55.0, y, z});
        }
    }

    SE3d inv = pose_W_B.inverse();
    std::vector<Vec3d> scan_B;
    scan_B.reserve(world.size());
    for (const auto& pw : world) {
        Vec3d pb = inv.transformPoint(pw);
        double r = pb.norm();
        if (r >= 0.7 && r <= 20.0) scan_B.push_back(pb);
    }
    return scan_B;
}

void testSyntheticIcpAndDegeneracy() {
    std::cout << "[TEST] synthetic LIDAR-ODO (50 m corridor + ramp + degeneracy)...\n";
    PointToPlaneIcp icp;
    SE3d gt = SE3d::identity();

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 0.008);

    double total_dist = 0.0;
    for (int step = 0; step < 250; ++step) {
        // 0.20 m forward per step => 50 m total, climbing ramp smoothly on x in [30..40].
        SE3d step_gt = SE3d::identity();
        if (step > 0) {
            double x = gt.t.x;
            double dz = (x >= 30.0 && x < 40.0) ? 0.030 : 0.0;
            step_gt.t = {0.20, 0.0, dz};
            step_gt.R = expSO3({0.0, 0.0, 0.001});
            gt = gt * step_gt;
            total_dist += step_gt.t.norm();
        }
        auto scan = sampleCorridorScene(gt);
        for (auto& p : scan) {
            p.x += noise(rng);
            p.y += noise(rng);
            p.z += noise(rng);
        }
        // Slight noisy prediction (simulate 5% ODM error).
        SE3d pred = step_gt;
        pred.t.x *= 0.95;
        OdoStepResult res = icp.processScanVec3(scan, pred, true);
        if (step == 0) CHECK(res.inlier_ratio > 0.9);
    }

    double err_m = (icp.currentPose().t - gt.t).norm();
    Vec3d rot_err = logSO3(gt.R.transpose() * icp.currentPose().R);
    std::cout << "  Synthetic 50 m (dist=" << total_dist << " m) pos_err=" << err_m
              << " m, rot_err=" << rot_err.norm() * kRadToDeg << " deg\n";
    CHECK(err_m < 0.20);
    CHECK(rot_err.norm() * kRadToDeg < 1.0);

    // Degeneracy test on featureless infinite flat ground plane.
    PointToPlaneIcp icp_flat;
    std::vector<Vec3d> flat;
    for (double x = -12.0; x <= 12.0; x += 0.35) {
        for (double y = -12.0; y <= 12.0; y += 0.35) {
            if (std::hypot(x, y) > 0.8) flat.push_back({x, y, 0.0});
        }
    }
    icp_flat.processScanVec3(flat, SE3d::identity(), true);
    OdoStepResult deg_res = icp_flat.processScanVec3(flat, SE3d::identity(), false);
    std::cout << "  Flat-plane degeneracy: min_eig_trans=" << deg_res.min_eig_trans
              << ", degenerate_trans=" << deg_res.degenerate_trans << "\n";
    CHECK(deg_res.degenerate_trans);
}

void testSurfaceAnalyzer() {
    std::cout << "[TEST] SurfaceAnalyzer (grass spike, 4.5cm step, 15/22 deg ramp, ceiling, hit/miss)...\n";
    RobotLidarCalibration calib;
    calib.rebuildT_BL();
    SurfaceAnalyzer sa;

    auto makeGroundSlice = [&](double yaw_rad, double slope_tan, bool add_spike,
                               double step_at_x, double step_h,
                               double obs_at_x, double obs_z_top,
                               double ceiling_z) {
        LeveledSlice sl;
        sl.point_num = 40;
        double cy = std::cos(yaw_rad), sy = std::sin(yaw_rad);
        for (uint32_t j = 0; j < sl.point_num; ++j) {
            double r = 0.8 + static_cast<double>(j) * 0.12;
            double z = r * slope_tan;
            if (step_at_x > 0.0 && r >= step_at_x) z += step_h;
            if (add_spike && j == 15) z += 0.11;  // single-point grass spike!
            if (obs_at_x > 0.0 && j >= 10 && j <= 14) {
                r = obs_at_x + (j - 10) * 0.008;
                z = 0.10 + (j - 10) * ((obs_z_top - 0.10) / 4.0);
            } else if (obs_at_x > 0.0 && j > 14 && j < 22) {
                continue;  // occluded behind obstacle
            }
            if (ceiling_z > 0.0 && j >= 30) {
                z = ceiling_z;
            }
            sl.slots[j].valid = true;
            sl.slots[j].p_B_leveled = {r * cy, r * sy, z};
        }
        return sl;
    };

    // 1. Flat ground with isolated 1-point grass spikes + 2.0 m ceiling => should stay traversable!
    sa.reset();
    for (int sweep = 0; sweep < 4; ++sweep) {
        for (int a = -4; a <= 4; ++a) {
            auto sl = makeGroundSlice(a * 0.08, 0.0, (a == 0), -1.0, 0.0, -1.0, 0.0, 2.0);
            sa.ingestSlice(sl, false);
        }
    }
    auto res1 = sa.finalizeFrame(calib);
    CHECK(res1.traversable_cells > 10);
    CHECK(res1.min_corridor_dist_cor_m > 5.0);

    // 2. 15 deg ramp (tan(15)=0.268 <= tan(18)=0.325) => traversable!
    sa.reset();
    for (int sweep = 0; sweep < 4; ++sweep) {
        auto sl = makeGroundSlice(0.0, std::tan(15.0 * kDegToRad), false, -1.0, 0.0, -1.0, 0.0, -1.0);
        sa.ingestSlice(sl, true);
    }
    auto res2 = sa.finalizeFrame(calib);
    CHECK(res2.min_corridor_dist_cor_m > 5.0);

    // 3. 23 deg steep slope (> 18 deg) => hazard!
    sa.reset();
    for (int sweep = 0; sweep < 6; ++sweep) {
        auto sl = makeGroundSlice(0.0, std::tan(23.0 * kDegToRad), false, -1.0, 0.0, -1.0, 0.0, -1.0);
        sa.ingestSlice(sl, true);
    }
    auto res3 = sa.finalizeFrame(calib);
    CHECK(res3.hazard_cells > 0);

    // 4. Solid 60 cm tall obstacle at x = 2.0 m, then cleared dynamically by open ground rays.
    sa.reset();
    for (int sweep = 0; sweep < 4; ++sweep) {
        auto sl = makeGroundSlice(0.0, 0.0, false, -1.0, 0.0, 2.0, 0.80, -1.0);
        sa.ingestSlice(sl, true);
    }
    auto res4 = sa.finalizeFrame(calib);
    CHECK(res4.min_corridor_dist_cor_m < 2.2);
    CHECK(!res4.boundary_points.empty());

    // Now dynamic walker leaves; 10 open ground sweeps clear obs_hits!
    for (int sweep = 0; sweep < 10; ++sweep) {
        auto sl = makeGroundSlice(0.0, 0.0, false, -1.0, 0.0, -1.0, 0.0, -1.0);
        sa.ingestSlice(sl, true);
    }
    auto res5 = sa.finalizeFrame(calib);
    CHECK(res5.min_corridor_dist_cor_m > 5.0);

    // 5. Flat indoor floor with large self-mask / shadow gap (slot_gap = 6, ds > 0.70, dz = 0.0):
    //    must NOT trigger phantom NEGATIVE_DROP hazard!
    sa.reset();
    for (int sweep = 0; sweep < 5; ++sweep) {
        LeveledSlice sl;
        sl.point_num = 26;
        for (uint32_t j = 0; j <= 4; ++j) {
            sl.slots[j].valid = true;
            sl.slots[j].p_B_leveled = {0.70 + j * 0.10, 0.0, 0.0};
        }
        for (uint32_t j = 11; j < sl.point_num; ++j) {
            sl.slots[j].valid = true;
            sl.slots[j].p_B_leveled = {1.90 + (j - 11) * 0.12, 0.0, 0.0};
        }
        sa.ingestSlice(sl, false);
    }
    auto res6 = sa.finalizeFrame(calib);
    CHECK(res6.hazard_cells == 0);
    CHECK(res6.min_corridor_clearance_m > 4.0);

    // 6. Genuine radial negative drop (dz = -0.25 m beyond r0 > 0.85 m) -> MUST detect hazard!
    sa.reset();
    for (int sweep = 0; sweep < 5; ++sweep) {
        LeveledSlice sl;
        sl.point_num = 20;
        for (uint32_t j = 0; j <= 5; ++j) {
            sl.slots[j].valid = true;
            sl.slots[j].p_B_leveled = {0.90 + j * 0.10, 0.0, 0.0};
        }
        for (uint32_t j = 10; j < sl.point_num; ++j) {
            sl.slots[j].valid = true;
            sl.slots[j].p_B_leveled = {2.00 + (j - 10) * 0.12, 0.0, -0.25};
        }
        sa.ingestSlice(sl, false);
    }
    auto res7 = sa.finalizeFrame(calib);
    CHECK(res7.hazard_cells > 0);
    CHECK(res7.min_corridor_clearance_m < 1.5);

    // 7. Horizontal sweep along a vertical wall/bed (z = 0.80 m, dz = 0) over flat concrete floor:
    //    must classify the wall as OBSTACLE/OVERHANG and keep floor SMOOTH, NOT ROUGH/STEP_HAZARD!
    sa.reset();
    for (int sweep = 0; sweep < 4; ++sweep) {
        auto sl = makeGroundSlice(0.0, 0.0, false, -1.0, 0.0, -1.0, 0.0, -1.0);
        sa.ingestSlice(sl, false);
        LeveledSlice wall_sl;
        wall_sl.point_num = 25;
        for (uint32_t j = 0; j < wall_sl.point_num; ++j) {
            wall_sl.slots[j].valid = true;
            wall_sl.slots[j].p_B_leveled = {2.0, -1.0 + static_cast<double>(j) * 0.08, 0.80};
        }
        sa.ingestSlice(wall_sl, false);
    }
    auto res8 = sa.finalizeFrame(calib);
    CHECK(res8.obstacle_cells > 5);
    CHECK(res8.hazard_cells == 0);

    // 8. Roughness range gating (Proposal A): noisy ground points (+/-4.5 cm across sweeps)
    //    within 2.0 m stay ROUGH/STEP_HAZARD, while beyond 2.0 m effectiveRoughnessM() is capped
    //    to 0 and classified as SMOOTH.
    sa.reset();
    for (int sweep = 0; sweep < 4; ++sweep) {
        const double z_val = (sweep % 2 == 0) ? 0.045 : -0.045;
        LeveledSlice sl;
        sl.point_num = 14;
        for (uint32_t j = 0; j < sl.point_num; ++j) {
            sl.slots[j].valid = true;
            sl.slots[j].p_B_leveled = {1.05 + static_cast<double>(j) * 0.20, 0.05, z_val};
        }
        sa.ingestSlice(sl, false);
    }
    auto res9 = sa.finalizeFrame(calib);
    (void)res9;
    const int ix_near = sa.coordToIdx(1.45);
    const int ix_far = sa.coordToIdx(3.25);
    const int iy_mid = sa.coordToIdx(0.05);
    CHECK(sa.cell(ix_near, iy_mid).cls == CellClass::ROUGH ||
          sa.cell(ix_near, iy_mid).cls == CellClass::STEP_HAZARD);
    CHECK(sa.effectiveRoughnessM(ix_near, iy_mid) > 0.035f);
    CHECK(sa.cell(ix_far, iy_mid).cls == CellClass::SMOOTH);
    CHECK(sa.effectiveRoughnessM(ix_far, iy_mid) == 0.0f);

    // 9. Thin wall sharpness across repeated rotations:
    //    8 rotations (+3.5 deg x 4, then -3.5 deg x 4 back to yaw=0) with warpByMotion
    //    must keep a planar wall at x = 2.0 m sharp (<= 30 cm along x at y = 0.05 m).
    sa.reset();
    double cur_yaw = 0.0;
    const double step_d_yaw[9] = {0.0, 3.5, 3.5, 3.5, 3.5, -3.5, -3.5, -3.5, -3.5};
    for (int step = 0; step < 9; ++step) {
        const double dy = step_d_yaw[step] * kDegToRad;
        if (step > 0) {
            cur_yaw += dy;
            SE3d dT = SE3d::identity();
            dT.R = expSO3({0.0, 0.0, dy});
            sa.warpByMotion(dT);
        }
        const double cy = std::cos(cur_yaw), sy = std::sin(cur_yaw);
        for (int rep = 0; rep < 2; ++rep) {
            LeveledSlice wall_rot;
            wall_rot.point_num = 30;
            for (uint32_t j = 0; j < wall_rot.point_num; ++j) {
                const double wx = 2.0;
                const double wy = -0.60 + static_cast<double>(j) * 0.04;
                wall_rot.slots[j].valid = true;
                // Transform world point (wx, wy, 0.80) into current body frame (yaw = cur_yaw)
                wall_rot.slots[j].p_B_leveled = {cy * wx + sy * wy, -sy * wx + cy * wy, 0.80};
            }
            sa.ingestSlice(wall_rot, true);
        }
    }
    sa.finalizeFrame(calib);
    int sharp_obs_x = 0;
    const int iy_wall = sa.coordToIdx(0.05);
    for (int ix = sa.coordToIdx(1.55); ix <= sa.coordToIdx(2.45); ++ix) {
        if (sa.cell(ix, iy_wall).cls == CellClass::OBSTACLE ||
            sa.cell(ix, iy_wall).cls == CellClass::OVERHANG) {
            ++sharp_obs_x;
        }
    }
    CHECK(sharp_obs_x >= 1 && sharp_obs_x <= 3);
}

void testAnchorBlockStore() {
    std::cout << "[TEST] AnchorBlockStore save/load/match...\n";
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / "test_anchor_blocks";
    fs::remove_all(dir);

    auto ref_pts = sampleCorridorScene(SE3d::identity());
    AnchorBlockStore store(dir.string(), 6.0f, 8);
    CHECK(store.saveAnchor(0, 7, ref_pts));

    std::vector<Vec3d> loaded;
    CHECK(store.loadAnchor(0, 7, loaded));
    CHECK(!loaded.empty());

    // Perturb query scan by (0.35 m, -0.25 m, 0.10 m, yaw 8 deg).
    SE3d T_true;
    T_true.t = {0.35, -0.25, 0.10};
    T_true.R = expSO3({0.0, 0.0, 8.0 * kDegToRad});
    SE3d T_true_inv = T_true.inverse();
    std::vector<Vec3d> query_pts;
    for (const auto& p : ref_pts) query_pts.push_back(T_true_inv.transformPoint(p));

    SE3d T_init = SE3d::identity();
    AnchorMatchResult mr = store.matchAnchor(0, 7, T_init, query_pts);
    double err_m = (mr.T_refined.t - T_true.t).norm();
    double rot_deg = logSO3(T_true.R.transpose() * mr.T_refined.R).norm() * kRadToDeg;
    std::cout << "  AnchorMatch: ok=" << mr.success << " pos_err=" << err_m
              << " m, rot_err=" << rot_deg << " deg, rmse=" << mr.rmse_m << " m\n";
    CHECK(mr.success);
    CHECK(err_m < 0.05);
    CHECK(rot_deg < 0.6);

    fs::remove_all(dir);
}

void testF9rUbxReader() {
    std::cout << "[TEST] F9rUbxTimeline UBX-ESF-RAW decode, sTtag wrap & logger alignment...\n";
    namespace fs = std::filesystem;
    fs::path bin_path = fs::temp_directory_path() / "test_f9r_esf_raw.bin";

    constexpr double kTrueFs = 111.3888;
    constexpr double kTrueT0 = 227.95;
    constexpr int kN = 1800; // ~16.16 s (2.2s stationary + 14s varied turning)
    uint32_t sttag = 0xFFFFFF00u; // Force 32-bit wrap-around very early!

    auto appendU16 = [](std::vector<uint8_t>& b, uint16_t v) {
        b.push_back(static_cast<uint8_t>(v & 0xFF));
        b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    };
    auto appendU32 = [](std::vector<uint8_t>& b, uint32_t v) {
        b.push_back(static_cast<uint8_t>(v & 0xFF));
        b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
        b.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
        b.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    };
    auto trueGzDeg = [](double t_rel) -> double {
        if (t_rel < 2.5) return 0.0;
        return 25.0 * std::sin(1.7 * (t_rel - 2.5)) + 12.0 * std::cos(3.1 * (t_rel - 2.5));
    };

    std::vector<uint8_t> raw;
    raw.reserve(kN * 70);
    for (int k = 0; k < kN; ++k) {
        double t_rel = static_cast<double>(k) / kTrueFs;
        double gz_deg = trueGzDeg(t_rel) - 0.14; // include negative/stationary gyro bias
        double gx_deg = -0.60;
        double gy_deg = 0.25;
        double ax = 0.20, ay = -0.15, az = 9.81;

        std::vector<uint8_t> pl(4, 0);
        auto addField = [&](uint8_t dtype, int32_t df) {
            uint32_t word = (static_cast<uint32_t>(dtype) << 24) | (static_cast<uint32_t>(df) & 0x00FFFFFFu);
            appendU32(pl, word);
            appendU32(pl, sttag);
        };
        addField(14, static_cast<int32_t>(std::llround(gx_deg * 4096.0)));
        addField(13, static_cast<int32_t>(std::llround(gy_deg * 4096.0)));
        addField(5,  static_cast<int32_t>(std::llround(gz_deg * 4096.0)));
        addField(16, static_cast<int32_t>(std::llround(ax * 1024.0)));
        addField(17, static_cast<int32_t>(std::llround(ay * 1024.0)));
        addField(18, static_cast<int32_t>(std::llround(az * 1024.0)));

        std::vector<uint8_t> frame;
        frame.push_back(0xB5);
        frame.push_back(0x62);
        frame.push_back(0x10);
        frame.push_back(0x03);
        appendU16(frame, static_cast<uint16_t>(pl.size()));
        frame.insert(frame.end(), pl.begin(), pl.end());
        uint8_t cka = 0, ckb = 0;
        for (std::size_t j = 2; j < frame.size(); ++j) {
            cka = static_cast<uint8_t>(cka + frame[j]);
            ckb = static_cast<uint8_t>(ckb + cka);
        }
        frame.push_back(cka);
        frame.push_back(ckb);
        raw.insert(raw.end(), frame.begin(), frame.end());

        sttag += 384u; // overflows 32-bit cleanly
    }

    {
        std::ofstream ofs(bin_path, std::ios::binary);
        ofs.write(reinterpret_cast<const char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
    }

    F9rUbxTimeline tl;
    CHECK(tl.loadUbxFile(bin_path.string()));
    CHECK(tl.samples.size() == static_cast<std::size_t>(kN));
    CHECK(tl.has_init_calib);
    CHECK(std::fabs(tl.init_gyro_bias_rad_s.z * kRadToDeg - (-0.14)) < 0.02);
    CHECK(tl.samples.back().sttag_unwrapped > (uint64_t(1) << 32));

    // Synthesize 20 Hz logger GYRO with opposite sign (-gz_deg) starting at t = 228.5 s
    std::vector<LoggerGyroSample> lg;
    for (int j = 0; j < 280; ++j) {
        double ts = 228.5 + j * 0.05;
        double t_rel = ts - kTrueT0;
        LoggerGyroSample gs{};
        gs.mono_s = ts;
        gs.ts_s = ts;
        gs.wz_deg_s = -(trueGzDeg(t_rel)); // light_fusion orientation_sign = -1
        lg.push_back(gs);
    }

    double fs_fit = 0.0, corr_fit = 0.0, max_resid = 999.0;
    CHECK(tl.alignToLoggerGyro(lg, fs_fit, corr_fit, max_resid));
    std::cout << "  F9r align: fs=" << fs_fit << " Hz, corr=" << corr_fit
              << ", max_resid=" << max_resid << " ms\n";
    CHECK(std::fabs(fs_fit - kTrueFs) < 0.15);
    CHECK(corr_fit > 0.99);
    CHECK(max_resid < 2.5);
    // Check aligned sample time near k = 1000
    double expected_t1000 = kTrueT0 + 1000.0 / kTrueFs;
    CHECK(std::fabs(tl.samples[1000].mono_s - expected_t1000) < 0.015);

    fs::remove(bin_path);
}

void testShmRingsAndProcEngine() {
    std::cout << "[TEST] ShmRingAccessor (raw + deskewed seqlock) & LidarProcEngine end-to-end...\n";
    auto raw_ring = std::make_unique<RawLidarRingShm>();
    auto desk_ring = std::make_unique<DeskewedLidarRingShm>();

    ShmRingAccessor<RawLidarRingShm> raw_writer, raw_reader;
    CHECK(raw_writer.attachMemory(raw_ring.get(), true, kRawShmMagic));
    CHECK(raw_reader.attachMemory(raw_ring.get(), false, kRawShmMagic));

    ShmRingAccessor<DeskewedLidarRingShm> desk_writer, desk_reader;
    CHECK(desk_writer.attachMemory(desk_ring.get(), true, kDeskewShmMagic));
    CHECK(desk_reader.attachMemory(desk_ring.get(), false, kDeskewShmMagic));

    // Verify ring overwrite semantics over 40 writes (capacity = 32)
    auto read_slot = std::make_unique<DeskewedScanSlot>();
    for (uint64_t i = 1; i <= 40; ++i) {
        desk_writer.writeSlot([&](DeskewedScanSlot& s, uint64_t) {
            s.t_ref_ns = i * 100000000ULL;
            s.point_num = 1;
            s.points[0] = {1.0f, 2.0f, 3.0f, 42.0f, -15000000};
            s.surface.traversable_cells = static_cast<uint32_t>(i);
        });
    }
    CHECK(!desk_reader.readSlot(1, *read_slot)); // Must report overwritten
    CHECK(desk_reader.readSlot(40, *read_slot));
    CHECK(read_slot->t_ref_ns == 4000000000ULL);
    CHECK(read_slot->points[0].t_offset_ns == -15000000);
    CHECK(read_slot->points[0].intensity == 42.0f);
    CHECK(read_slot->surface.traversable_cells == 40u);

    // Re-init fresh rings for end-to-end LidarProcEngine pass
    CHECK(raw_writer.attachMemory(raw_ring.get(), true, kRawShmMagic));
    CHECK(desk_writer.attachMemory(desk_ring.get(), true, kDeskewShmMagic));

    RobotLidarCalibration calib{};
    calib.T_CL = SE3d::identity();
    calib.T_CL.t = {0.0, 0.0, 0.80};
    calib.rebuildT_BL();

    LidarProcEngine engine(0.080); // 80 ms sweep for unit test
    engine.init(calib);

    // Feed 20 Hz F9R batch + ODM at t = 100.0 .. 100.25 s
    CHECK(engine.pushOdmJson("{\"left_speed\":1050.0,\"right_speed\":1050.0,\"left_steps\":10,\"right_steps\":10,\"host_mono_ns\":100000000000}", 100.0));
    CHECK(engine.pushOdmJson("{\"left_speed\":1050.0,\"right_speed\":1050.0,\"left_steps\":20,\"right_steps\":20,\"host_mono_ns\":100100000000}", 100.1));
    CHECK(engine.pushF9rGyroJson(
        "{\"ts\":100.09,\"wz\":0.0,\"bias_deg_s\":[0.0,0.0,0.0],\"pitch_bias\":0.0,\"roll_bias\":0.0,"
        "\"batch\":[[100.00,0.0,0.0,0.0,0.0,0.0,9.81],[100.04,0.0,0.0,0.0,0.0,0.0,9.81],[100.09,0.0,0.0,0.0,0.0,0.0,9.81],[100.18,0.0,0.0,0.0,0.0,0.0,9.81]]}",
        100.18));

    // Write 25 synthetic point slices (spanning 125 ms -> 25 * 5 ms) through RawLidarRingShm -> LidarProcEngine
    int emitted_scans = 0;
    ProcStepOutput last_out;
    auto raw_buf = std::make_unique<RawLidarSlot>();
    for (int s = 0; s < 25; ++s) {
        L2PointPacket pkt{};
        std::memset(&pkt, 0, sizeof(pkt));
        pkt.data.info.seq = static_cast<uint32_t>(s);
        pkt.data.param.range_scale = 0.001f;
        pkt.data.param.range_bias = 0.0f;
        pkt.data.param.beta_angle = 0.0f;
        pkt.data.param.xi_angle = 0.0f;
        pkt.data.param.a_axis_dist = 0.0f;
        pkt.data.param.b_axis_dist = 0.0f;
        pkt.data.scan_period = 0.005f;
        pkt.data.range_min = 0.3f;
        pkt.data.range_max = 30.0f;
        pkt.data.angle_min = -0.35f;
        pkt.data.angle_increment = 0.008f;
        pkt.data.time_increment = 0.005f / 120.0f;
        pkt.data.com_horizontal_angle_start = -1.2f + static_cast<float>(s) * 0.10f;
        pkt.data.com_horizontal_angle_step = 0.02f;
        pkt.data.point_num = 120u;
        for (uint32_t j = 0; j < 120u; ++j) {
            pkt.data.ranges[j] = static_cast<uint16_t>(2200 + (j % 40) * 80); // 2.2 .. 5.4 m
            pkt.data.intensities[j] = 77u;
        }
        uint64_t ts_ns = 100005000000ULL + static_cast<uint64_t>(s) * 5000000ULL;
        uint64_t rseq = raw_writer.writeSlot([&](RawLidarSlot& dst, uint64_t) {
            dst.mono_ts_ns = ts_ns;
            dst.record_type = 1u;
            dst.payload_size = sizeof(L2PointPacket);
            std::memcpy(dst.payload, &pkt, sizeof(pkt));
        });
        CHECK(raw_reader.readSlot(rseq, *raw_buf));
        ProcStepOutput step_out;
        if (engine.processRawSlot(*raw_buf, &desk_writer, step_out)) {
            ++emitted_scans;
            last_out = step_out;
        }
    }

    CHECK(emitted_scans >= 1);
    CHECK(last_out.used_f9r_imu);
    CHECK(last_out.odo_json.find("\"used_f9r_imu\":true") != std::string::npos);
    CHECK(last_out.surface_json.find("\"shm_seq\":") != std::string::npos);
    uint64_t latest_seq = 0;
    CHECK(desk_reader.readLatest(latest_seq, *read_slot));
    CHECK(latest_seq == last_out.deskew_seq);
    CHECK(read_slot->point_num > 100u);
    CHECK((read_slot->flags & kFlagUsedF9rImu) != 0u);
    CHECK(read_slot->points[0].t_offset_ns < 0);
    CHECK(read_slot->points[0].intensity == 77.0f);
    std::cout << "  End-to-end ProcEngine: emitted=" << emitted_scans
              << ", points=" << read_slot->point_num
              << ", t_offset_ns[0]=" << read_slot->points[0].t_offset_ns << "\n";

    // Gap-reset regression: after a >1.5 s timestamp gap (stale UDP leftover -> L2 spin-up),
    // LidarProcEngine must flush stale sweep/surface state and NOT emit on the first post-gap slice.
    L2PointPacket gap_pkt{};
    std::memset(&gap_pkt, 0, sizeof(gap_pkt));
    gap_pkt.data.info.seq = 900u;
    gap_pkt.data.param.range_scale = 0.001f;
    gap_pkt.data.scan_period = 0.005f;
    gap_pkt.data.range_min = 0.3f;
    gap_pkt.data.range_max = 30.0f;
    gap_pkt.data.angle_min = -0.35f;
    gap_pkt.data.angle_increment = 0.008f;
    gap_pkt.data.time_increment = 0.005f / 120.0f;
    gap_pkt.data.com_horizontal_angle_start = 0.0f;
    gap_pkt.data.com_horizontal_angle_step = 0.02f;
    gap_pkt.data.point_num = 120u;
    for (uint32_t j = 0; j < 120u; ++j) {
        gap_pkt.data.ranges[j] = 2500u;
        gap_pkt.data.intensities[j] = 50u;
    }
    uint64_t rseq_stale = raw_writer.writeSlot([&](RawLidarSlot& dst, uint64_t) {
        dst.mono_ts_ns = 100130000000ULL;
        dst.record_type = 1u;
        dst.payload_size = sizeof(L2PointPacket);
        std::memcpy(dst.payload, &gap_pkt, sizeof(gap_pkt));
    });
    CHECK(raw_reader.readSlot(rseq_stale, *raw_buf));
    ProcStepOutput gap_out;
    CHECK(!engine.processRawSlot(*raw_buf, &desk_writer, gap_out));

    // Jump +24 s ahead -> first post-gap slice resets state cleanly and must NOT emit!
    int post_gap_emitted = 0;
    for (int s = 0; s < 20; ++s) {
        gap_pkt.data.info.seq = static_cast<uint32_t>(1000 + s);
        uint64_t rseq_fresh = raw_writer.writeSlot([&](RawLidarSlot& dst, uint64_t) {
            dst.mono_ts_ns = 124505000000ULL + static_cast<uint64_t>(s) * 5000000ULL;
            dst.record_type = 1u;
            dst.payload_size = sizeof(L2PointPacket);
            std::memcpy(dst.payload, &gap_pkt, sizeof(gap_pkt));
        });
        CHECK(raw_reader.readSlot(rseq_fresh, *raw_buf));
        bool did_emit = engine.processRawSlot(*raw_buf, &desk_writer, gap_out);
        if (s == 0) CHECK(!did_emit);
        if (did_emit) ++post_gap_emitted;
    }
    CHECK(post_gap_emitted >= 1);
}

} // namespace

int main() {
    testMath3d();
    testCalibration();
    testSyntheticIcpAndDegeneracy();
    testSurfaceAnalyzer();
    testAnchorBlockStore();
    testF9rUbxReader();
    testShmRingsAndProcEngine();
    if (g_failures == 0) {
        std::cout << "ALL UNIT TESTS PASSED\n";
        return 0;
    }
    std::cerr << g_failures << " TEST(S) FAILED\n";
    return 1;
}
