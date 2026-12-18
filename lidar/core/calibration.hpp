#pragma once

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "math3d.hpp"

namespace lidar_core {

/// Calibration parameters defining L2 -> Robot CoR (frame B) transform and self-mask.
/// Frame B origin is on the ground plane at the center of the driven wheel axle (CoR):
/// +X forward, +Y left, +Z up.
struct RobotLidarCalibration {
    SE3d T_CL;  // From optical LiDAR frame L to calibrated horizontal frame C (above CoR before offset).
    SE3d T_BL;  // From optical LiDAR frame L to Robot CoR frame B (ground center of axle).

    // Physical longitudinal offset of Unitree L2 optical center ahead of driven wheel axle.
    double lidar_offset_x_m = 0.37;
    double lidar_offset_y_m = 0.0;

    // Robot chassis self-mask in frame B (CoR) [m].
    // Default shifted from CALIBRATION_V1 (front +0.18, x_min -0.57) by +0.37 m -> 70 x 75 cm footprint.
    // Note: points with z > mask_z_max_m (ceilings, bridges) are NOT masked as chassis so ICP can use them.
    double mask_x_min_m = -0.20;
    double mask_x_max_m =  0.55;
    double mask_y_min_m = -0.35;
    double mask_y_max_m =  0.35;
    double mask_z_min_m = -0.20;
    double mask_z_max_m =  1.40;

    // Upper protective roll-bar arching in front of/above the LiDAR (frame B [m]).
    // Keeps lower obstacle detection (z < 1.05 m) intact right up to mask_x_max_m (0.55 m).
    bool   upper_mask_enabled = true;
    double upper_mask_x_max_m =  0.88;  // +0.51 m ahead of L2 in frame C (measured bar <= 0.84 m)
    double upper_mask_y_min_m = -0.22;
    double upper_mask_y_max_m =  0.22;
    double upper_mask_z_min_m =  1.05;
    double upper_mask_z_max_m =  1.42;

    bool has_imu_q_ref = false;
    Quatd imu_q_ref{};

    void rebuildT_BL() {
        SE3d T_BC;
        T_BC.R = Mat3d::identity();
        T_BC.t = {lidar_offset_x_m, lidar_offset_y_m, 0.0};
        T_BL = T_BC * T_CL;
    }

    bool isInSelfMask(const Vec3d& p_B) const {
        const bool in_chassis = p_B.x >= mask_x_min_m && p_B.x <= mask_x_max_m &&
                                p_B.y >= mask_y_min_m && p_B.y <= mask_y_max_m &&
                                p_B.z >= mask_z_min_m && p_B.z <= mask_z_max_m;
        if (in_chassis) return true;
        if (upper_mask_enabled) {
            return p_B.x >= mask_x_min_m && p_B.x <= upper_mask_x_max_m &&
                   p_B.y >= upper_mask_y_min_m && p_B.y <= upper_mask_y_max_m &&
                   p_B.z >= upper_mask_z_min_m && p_B.z <= upper_mask_z_max_m;
        }
        return false;
    }
};

/// Load CALIBRATION_V1 (or CALIBRATION_V2) file and convert into CoR frame B.
inline bool loadRobotCalibration(const std::string& path,
                                 RobotLidarCalibration& out,
                                 double lidar_offset_x_override_m = 0.37) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;

    std::string header;
    if (!std::getline(ifs, header)) return false;
    bool is_v1 = (header.find("CALIBRATION_V1") != std::string::npos);
    bool is_v2 = (header.find("CALIBRATION_V2") != std::string::npos);
    if (!is_v1 && !is_v2) return false;

    out = RobotLidarCalibration{};
    out.lidar_offset_x_m = lidar_offset_x_override_m;

    double rows[4][4]{};
    int row_idx = 0;
    bool have_c_mask_front = false, have_c_mask_xmin = false;
    double c_mask_front = 0.18, c_mask_xmin = -0.57;
    double c_mask_ymin = -0.35, c_mask_ymax = 0.35;
    bool have_upper_front = false;
    double c_upper_front = 0.51;

    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream iss(line);
        std::string key;
        if (!(iss >> key)) continue;
        if (key == "T") {
            if (row_idx >= 4) return false;
            if (!(iss >> rows[row_idx][0] >> rows[row_idx][1] >> rows[row_idx][2] >> rows[row_idx][3])) {
                return false;
            }
            ++row_idx;
        } else if (key == "LIDAR_OFFSET_X") {
            iss >> out.lidar_offset_x_m;
        } else if (key == "LIDAR_OFFSET_Y") {
            iss >> out.lidar_offset_y_m;
        } else if (key == "MASK_FRONT_X") {
            if (iss >> c_mask_front) have_c_mask_front = true;
        } else if (key == "MASK_X_MIN") {
            if (iss >> c_mask_xmin) have_c_mask_xmin = true;
        } else if (key == "MASK_Y_MIN") {
            iss >> c_mask_ymin;
        } else if (key == "MASK_Y_MAX") {
            iss >> c_mask_ymax;
        } else if (key == "UPPER_MASK_FRONT_X") {
            if (iss >> c_upper_front) have_upper_front = true;
        } else if (key == "UPPER_MASK_Y_MIN") {
            iss >> out.upper_mask_y_min_m;
        } else if (key == "UPPER_MASK_Y_MAX") {
            iss >> out.upper_mask_y_max_m;
        } else if (key == "UPPER_MASK_Z_MIN") {
            iss >> out.upper_mask_z_min_m;
        } else if (key == "UPPER_MASK_Z_MAX") {
            iss >> out.upper_mask_z_max_m;
        } else if (key == "IMU_Q_REF") {
            double qw, qx, qy, qz;
            if (iss >> qw >> qx >> qy >> qz) {
                out.imu_q_ref = Quatd{qw, qx, qy, qz}.normalized();
                out.has_imu_q_ref = true;
            }
        }
    }

    if (row_idx != 4) return false;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out.T_CL.R(r, c) = rows[r][c];
        }
    }
    out.T_CL.t = {rows[0][3], rows[1][3], rows[2][3]};

    if (is_v1) {
        if (have_c_mask_front) out.mask_x_max_m = c_mask_front + out.lidar_offset_x_m;
        if (have_c_mask_xmin)  out.mask_x_min_m = c_mask_xmin  + out.lidar_offset_x_m;
        if (have_upper_front)  out.upper_mask_x_max_m = c_upper_front + out.lidar_offset_x_m;
    } else {
        if (have_c_mask_front) out.mask_x_max_m = c_mask_front;
        if (have_c_mask_xmin)  out.mask_x_min_m = c_mask_xmin;
        if (have_upper_front)  out.upper_mask_x_max_m = c_upper_front;
    }
    out.mask_y_min_m = c_mask_ymin;
    out.mask_y_max_m = c_mask_ymax;

    out.rebuildT_BL();
    return std::isfinite(out.T_BL.t.z);
}

} // namespace lidar_core
