#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <vector>

#include "anchor_block_store.hpp"
#include "calibration.hpp"
#include "imu_deskewer.hpp"
#include "l2_raw_reader.hpp"
#include "lidar_odo_icp.hpp"
#include "math3d.hpp"
#include "odm_log_reader.hpp"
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
        ofs << "MASK_FRONT_X 0.23\n";
        ofs << "MASK_X_MIN -0.70\n";
        ofs << "MASK_Y_MIN -0.35\n";
        ofs << "MASK_Y_MAX 0.35\n";
    }
    RobotLidarCalibration calib;
    CHECK(loadRobotCalibration(tmp.string(), calib, 0.37));
    CHECK(std::fabs(calib.T_BL.t.x - 0.37) < 1e-6);
    CHECK(std::fabs(calib.T_BL.t.z - 0.96) < 1e-6);
    CHECK(std::fabs(calib.mask_x_max_m - 0.60) < 1e-6);
    CHECK(std::fabs(calib.mask_x_min_m - (-0.33)) < 1e-6);

    // Point on robot chassis should be masked; ceiling above 1.40 m must NOT be masked.
    CHECK(calib.isInSelfMask({0.10, 0.0, 0.80}));
    CHECK(!calib.isInSelfMask({0.10, 0.0, 2.00}));
    CHECK(!calib.isInSelfMask({1.20, 0.0, 0.50}));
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

} // namespace

int main() {
    testMath3d();
    testCalibration();
    testSyntheticIcpAndDegeneracy();
    testSurfaceAnalyzer();
    testAnchorBlockStore();
    if (g_failures == 0) {
        std::cout << "ALL UNIT TESTS PASSED\n";
        return 0;
    }
    std::cerr << g_failures << " TEST(S) FAILED\n";
    return 1;
}
