#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "imu_deskewer.hpp"
#include "math3d.hpp"

namespace lidar_core {

struct IcpConfig {
    double map_voxel_size_m    = 0.30;   // Local voxel map cell edge
    double scan_voxel_size_m   = 0.20;   // Downsample resolution of incoming scan
    int    max_scan_pts        = 1200;   // Strided cap on scan points for fast < 8 ms solve
    int    max_pts_per_voxel   = 16;
    double min_pt_spacing_m    = 0.07;   // Minimum point spacing inside one voxel
    double local_map_radius_m  = 28.0;
    double max_range_m         = 25.0;
    double min_range_m         = 0.55;
    int    max_iterations      = 12;
    double init_corr_dist_m    = 0.90;
    double min_corr_dist_m     = 0.30;
    double max_corr_dist_m     = 1.50;
    double planarity_ratio_max = 0.16;   // lambda_min / lambda_mid threshold for plane
    double p2pt_weight         = 0.25;   // fallback weight when neighborhood isn't planar
    double prior_trans_weight  = 0.5;    // mild prior toward T_pred in degenerate directions
    double prior_rot_weight    = 2.0;    // mild rotational prior so gyro bias doesn't pull valid ICP
    double degen_trans_eig_min = 25.0;
    double degen_rot_eig_min   = 2.5;
};

struct OdoStepResult {
    SE3d pose_W_B = SE3d::identity();
    SE3d delta_B = SE3d::identity();
    double inlier_ratio = 0.0;
    double rmse_m = 0.0;
    int num_corr = 0;
    int num_plane_corr = 0;
    bool degenerate_trans = false;
    bool degenerate_rot = false;
    double min_eig_trans = 0.0;
    double min_eig_rot = 0.0;
    std::array<double, 6> cov_diag{{0.01, 0.01, 0.01, 0.005, 0.005, 0.005}};
    double solve_ms = 0.0;
};

namespace voxel_detail {

inline uint64_t packVoxelKey(int32_t ix, int32_t iy, int32_t iz) {
    constexpr int64_t kBias = 1 << 20;
    uint64_t ux = static_cast<uint64_t>(static_cast<int64_t>(ix) + kBias) & 0x1FFFFFULL;
    uint64_t uy = static_cast<uint64_t>(static_cast<int64_t>(iy) + kBias) & 0x1FFFFFULL;
    uint64_t uz = static_cast<uint64_t>(static_cast<int64_t>(iz) + kBias) & 0x1FFFFFULL;
    return (ux << 42) | (uy << 21) | uz;
}

inline void pointToVoxelIdx(const Vec3d& p, double voxel_size, int32_t& ix, int32_t& iy, int32_t& iz) {
    double inv = 1.0 / voxel_size;
    ix = static_cast<int32_t>(std::floor(p.x * inv));
    iy = static_cast<int32_t>(std::floor(p.y * inv));
    iz = static_cast<int32_t>(std::floor(p.z * inv));
}

inline std::vector<Vec3d> downsampleVoxel(const std::vector<Vec3d>& pts, double voxel_size) {
    struct Accum {
        Vec3d sum{};
        int count = 0;
    };
    std::unordered_map<uint64_t, Accum> grid;
    grid.reserve(pts.size());
    for (const auto& p : pts) {
        int32_t ix, iy, iz;
        pointToVoxelIdx(p, voxel_size, ix, iy, iz);
        uint64_t key = packVoxelKey(ix, iy, iz);
        auto& acc = grid[key];
        acc.sum += p;
        acc.count += 1;
    }
    std::vector<Vec3d> out;
    out.reserve(grid.size());
    for (const auto& kv : grid) {
        out.push_back(kv.second.sum / static_cast<double>(kv.second.count));
    }
    return out;
}

} // namespace voxel_detail

/// Voxelized Point-to-Plane ICP (KISS-ICP style with Geman-McClure robust kernel),
/// lazy per-voxel plane caching for fast < 8 ms execution, ZUPT stationary freeze,
/// and 6x6 Hessian eigenvalue degeneracy detection.
class PointToPlaneIcp {
public:
    struct VoxelCell {
        std::vector<Vec3d> pts;
        Vec3d centroid{};
        Vec3d normal{};
        bool has_plane = false;
        bool dirty = true;
    };

    explicit PointToPlaneIcp(const IcpConfig& cfg = IcpConfig{}) : cfg_(cfg) {}

    void reset() {
        voxels_.clear();
        pose_W_B_ = SE3d::identity();
        initialized_ = false;
        adaptive_sigma_ = cfg_.init_corr_dist_m / 3.0;
    }

    bool isInitialized() const { return initialized_; }
    SE3d currentPose() const { return pose_W_B_; }
    std::size_t mapVoxelCount() const { return voxels_.size(); }

    void insertWorldPoints(const std::vector<Vec3d>& world_pts, const Vec3d& center) {
        const double min_sp2 = cfg_.min_pt_spacing_m * cfg_.min_pt_spacing_m;
        const double max_r2 = cfg_.local_map_radius_m * cfg_.local_map_radius_m;
        for (const auto& p : world_pts) {
            if ((p - center).norm2() > max_r2) continue;
            int32_t ix, iy, iz;
            voxel_detail::pointToVoxelIdx(p, cfg_.map_voxel_size_m, ix, iy, iz);
            uint64_t key = voxel_detail::packVoxelKey(ix, iy, iz);
            auto& cell = voxels_[key];
            if (static_cast<int>(cell.pts.size()) >= cfg_.max_pts_per_voxel) continue;
            bool too_close = false;
            for (const auto& existing : cell.pts) {
                if ((existing - p).norm2() < min_sp2) {
                    too_close = true;
                    break;
                }
            }
            if (!too_close) {
                cell.pts.push_back(p);
                cell.dirty = true;
                // Mark 3x3x3 neighbor voxels dirty so cross-voxel planes stay fresh.
                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dz = -1; dz <= 1; ++dz) {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            auto it = voxels_.find(voxel_detail::packVoxelKey(ix + dx, iy + dy, iz + dz));
                            if (it != voxels_.end()) it->second.dirty = true;
                        }
                    }
                }
            }
        }

        if (voxels_.size() > 14000) {
            pruneOutsideRadius(center, cfg_.local_map_radius_m);
        }
    }

    /// Build map directly from a reference cloud at identity pose (for AnchorBlock matching).
    void setReferenceCloud(const std::vector<Vec3d>& ref_pts, const Vec3d& center = {0, 0, 0}) {
        reset();
        insertWorldPoints(ref_pts, center);
        initialized_ = !voxels_.empty();
    }

    /// Register raw scan points (in CoR frame B) against the current local voxel map.
    OdoStepResult processScan(const std::vector<DeskewedPoint>& deskewed_scan,
                              const SE3d& T_pred_delta,
                              bool update_map = true,
                              bool is_stationary = false) {
        std::vector<Vec3d> raw_pts;
        raw_pts.reserve(deskewed_scan.size());
        const double rmin2 = cfg_.min_range_m * cfg_.min_range_m;
        const double rmax2 = cfg_.max_range_m * cfg_.max_range_m;
        for (const auto& dp : deskewed_scan) {
            double r2 = dp.p_B.norm2();
            if (r2 >= rmin2 && r2 <= rmax2) raw_pts.push_back(dp.p_B);
        }
        return processScanVec3(raw_pts, T_pred_delta, update_map, is_stationary);
    }

    OdoStepResult processScanVec3(const std::vector<Vec3d>& scan_pts_B,
                                  const SE3d& T_pred_delta,
                                  bool update_map = true,
                                  bool is_stationary = false) {
        auto t0 = std::chrono::steady_clock::now();
        OdoStepResult res;

        if (initialized_ && is_stationary) {
            res.pose_W_B = pose_W_B_;
            res.delta_B = SE3d::identity();
            res.inlier_ratio = 1.0;
            auto t1 = std::chrono::steady_clock::now();
            res.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            return res;
        }

        std::vector<Vec3d> ds_full = voxel_detail::downsampleVoxel(scan_pts_B, cfg_.scan_voxel_size_m);
        std::vector<Vec3d> ds;
        if (static_cast<int>(ds_full.size()) > cfg_.max_scan_pts && cfg_.max_scan_pts > 0) {
            ds.reserve(static_cast<std::size_t>(cfg_.max_scan_pts));
            double stride = static_cast<double>(ds_full.size()) / static_cast<double>(cfg_.max_scan_pts);
            for (int i = 0; i < cfg_.max_scan_pts; ++i) {
                std::size_t idx = std::min(ds_full.size() - 1, static_cast<std::size_t>(i * stride));
                ds.push_back(ds_full[idx]);
            }
        } else {
            ds = ds_full;
        }

        if (!initialized_) {
            pose_W_B_ = SE3d::identity();
            insertWorldPoints(ds_full, pose_W_B_.t);
            initialized_ = true;
            res.pose_W_B = pose_W_B_;
            res.delta_B = SE3d::identity();
            res.inlier_ratio = 1.0;
            auto t1 = std::chrono::steady_clock::now();
            res.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            return res;
        }

        const SE3d T_prev = pose_W_B_;
        const SE3d T_pred_world = T_prev * T_pred_delta;
        SE3d T_est = T_pred_world;

        if (ds.size() < 20) {
            pose_W_B_ = T_pred_world;
            res.pose_W_B = pose_W_B_;
            res.delta_B = T_pred_delta;
            res.degenerate_trans = true;
            res.degenerate_rot = true;
            return res;
        }

        double max_corr_dist = std::clamp(3.0 * adaptive_sigma_, cfg_.min_corr_dist_m, cfg_.max_corr_dist_m);
        std::vector<double> residual_mags;
        residual_mags.reserve(ds.size());

        Mat6d last_H_icp = Mat6d::zeros();
        std::array<double, 9> last_H_plane_t{};

        for (int iter = 0; iter < cfg_.max_iterations; ++iter) {
            Mat6d H_icp = Mat6d::zeros();
            Vec6d b_icp{};
            b_icp.fill(0.0);
            last_H_plane_t.fill(0.0);

            residual_mags.clear();
            int n_corr = 0;
            int n_plane = 0;
            double sum_r2 = 0.0;

            const double max_corr2 = max_corr_dist * max_corr_dist;
            const double kern_scale = std::max(0.12, 0.5 * max_corr_dist);
            const double kern2 = kern_scale * kern_scale;

            for (const auto& p_B : ds) {
                Vec3d q = T_est.transformPoint(p_B);
                int32_t cx, cy, cz;
                voxel_detail::pointToVoxelIdx(q, cfg_.map_voxel_size_m, cx, cy, cz);

                // Fast check: center voxel first, then 3x3x3 neighborhood if needed.
                VoxelCell* best_cell = nullptr;
                Vec3d closest_pt{};
                double best_d2 = max_corr2;
                bool found_any = false;

                auto center_it = voxels_.find(voxel_detail::packVoxelKey(cx, cy, cz));
                if (center_it != voxels_.end() && !center_it->second.pts.empty()) {
                    VoxelCell& vc = center_it->second;
                    if (vc.dirty) computeCellPlane(cx, cy, cz, vc);
                    if (vc.has_plane) {
                        double r_chk = std::fabs(vc.normal.dot(q - vc.centroid));
                        if (r_chk <= max_corr_dist) {
                            best_cell = &vc;
                            found_any = true;
                        }
                    }
                }

                if (best_cell == nullptr) {
                    for (int32_t dx = -1; dx <= 1; ++dx) {
                        for (int32_t dy = -1; dy <= 1; ++dy) {
                            for (int32_t dz = -1; dz <= 1; ++dz) {
                                auto it = voxels_.find(voxel_detail::packVoxelKey(cx + dx, cy + dy, cz + dz));
                                if (it == voxels_.end() || it->second.pts.empty()) continue;
                                VoxelCell& vc = it->second;
                                if (vc.dirty) computeCellPlane(cx + dx, cy + dy, cz + dz, vc);
                                if (vc.has_plane) {
                                    double r_chk = std::fabs(vc.normal.dot(q - vc.centroid));
                                    if (r_chk < max_corr_dist && (vc.centroid - q).norm2() < best_d2) {
                                        best_d2 = (vc.centroid - q).norm2();
                                        best_cell = &vc;
                                        found_any = true;
                                    }
                                } else {
                                    for (const auto& mpt : vc.pts) {
                                        double d2 = (mpt - q).norm2();
                                        if (d2 < best_d2) {
                                            best_d2 = d2;
                                            closest_pt = mpt;
                                            best_cell = &vc;
                                            found_any = true;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if (!found_any || best_cell == nullptr) continue;

                if (best_cell->has_plane) {
                    double r = best_cell->normal.dot(q - best_cell->centroid);
                    if (std::fabs(r) > max_corr_dist) continue;
                    double denom = kern2 + r * r;
                    double w = (kern2 * kern2) / (denom * denom);
                    Vec3d c_xn = q.cross(best_cell->normal);
                    Vec6d J{best_cell->normal.x, best_cell->normal.y, best_cell->normal.z,
                            c_xn.x, c_xn.y, c_xn.z};
                    for (int i = 0; i < 6; ++i) {
                        b_icp[i] += w * J[i] * r;
                        for (int j = i; j < 6; ++j) {
                            H_icp(i, j) += w * J[i] * J[j];
                        }
                    }
                    for (int i = 0; i < 3; ++i) {
                        for (int j = 0; j < 3; ++j) {
                            last_H_plane_t[i * 3 + j] += w * J[i] * J[j];
                        }
                    }
                    residual_mags.push_back(std::fabs(r));
                    sum_r2 += r * r;
                    ++n_corr;
                    ++n_plane;
                } else {
                    Vec3d e = q - closest_pt;
                    double d2 = e.norm2();
                    double denom = kern2 + d2;
                    double w = cfg_.p2pt_weight * (kern2 * kern2) / (denom * denom);
                    Vec3d px_e = q.cross(e);
                    H_icp(0, 0) += w; H_icp(1, 1) += w; H_icp(2, 2) += w;
                    Mat3d nq = Mat3d::skew(q) * (-w);
                    for (int r = 0; r < 3; ++r) {
                        for (int c = 0; c < 3; ++c) {
                            H_icp(r, 3 + c) += nq(r, c);
                        }
                    }
                    double q2 = q.norm2();
                    Mat3d qqt = Mat3d::outer(q, q);
                    for (int r = 0; r < 3; ++r) {
                        for (int c = r; c < 3; ++c) {
                            double val = ((r == c ? q2 : 0.0) - qqt(r, c)) * w;
                            H_icp(3 + r, 3 + c) += val;
                        }
                    }
                    b_icp[0] += w * e.x;
                    b_icp[1] += w * e.y;
                    b_icp[2] += w * e.z;
                    b_icp[3] += w * px_e.x;
                    b_icp[4] += w * px_e.y;
                    b_icp[5] += w * px_e.z;
                    double d = std::sqrt(d2);
                    residual_mags.push_back(d);
                    sum_r2 += d2;
                    ++n_corr;
                }
            }

            for (int i = 0; i < 6; ++i) {
                for (int j = 0; j < i; ++j) {
                    H_icp(i, j) = H_icp(j, i);
                }
            }
            last_H_icp = H_icp;
            res.num_corr = n_corr;
            res.num_plane_corr = n_plane;
            res.inlier_ratio = static_cast<double>(n_corr) / static_cast<double>(ds.size());
            res.rmse_m = (n_corr > 0) ? std::sqrt(sum_r2 / static_cast<double>(n_corr)) : 0.0;

            if (n_corr < 12) break;

            Vec6d xi_prior = logSE3(T_est * T_pred_world.inverse());
            Mat6d H_total = H_icp;
            Vec6d rhs{};
            for (int i = 0; i < 6; ++i) rhs[i] = -b_icp[i];

            for (int i = 0; i < 3; ++i) {
                H_total(i, i) += cfg_.prior_trans_weight;
                rhs[i] -= cfg_.prior_trans_weight * xi_prior[i];
            }
            for (int i = 3; i < 6; ++i) {
                H_total(i, i) += cfg_.prior_rot_weight;
                rhs[i] -= cfg_.prior_rot_weight * xi_prior[i];
            }

            Vec6d dx{};
            if (!solveLinear6x6(H_total, rhs, dx)) break;

            double d_trans = std::sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
            double d_rot = std::sqrt(dx[3] * dx[3] + dx[4] * dx[4] + dx[5] * dx[5]);
            if (d_trans > 0.5 || d_rot > 0.3) {
                double s = std::min(0.5 / std::max(d_trans, 1e-9), 0.3 / std::max(d_rot, 1e-9));
                for (double& v : dx) v *= s;
            }

            T_est = expSE3(dx) * T_est;

            if (d_trans < 2e-4 && d_rot < 2e-4) break;
        }

        if (!residual_mags.empty()) {
            std::nth_element(residual_mags.begin(),
                             residual_mags.begin() + residual_mags.size() / 2,
                             residual_mags.end());
            double med = residual_mags[residual_mags.size() / 2];
            adaptive_sigma_ = 0.7 * adaptive_sigma_ + 0.3 * std::max(0.05, 1.4826 * med);
        }

        std::array<double, 9> Ht{}, Hr{}, vec_t{}, vec_r{};
        std::array<double, 3> ev_t{}, ev_r{};
        const bool use_plane_degen = (res.num_plane_corr >= 20 && res.num_plane_corr * 2 >= res.num_corr);
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                Ht[r * 3 + c] = use_plane_degen ? last_H_plane_t[r * 3 + c] : last_H_icp(r, c);
                Hr[r * 3 + c] = last_H_icp(3 + r, 3 + c);
            }
        }
        symmetricJacobiEigen<3>(Ht, ev_t, vec_t, 25);
        symmetricJacobiEigen<3>(Hr, ev_r, vec_r, 25);
        res.min_eig_trans = ev_t[0];
        res.min_eig_rot = ev_r[0];
        res.degenerate_trans = (ev_t[0] < cfg_.degen_trans_eig_min);
        res.degenerate_rot = (ev_r[0] < cfg_.degen_rot_eig_min);

        double info_scale = std::max(0.0025, res.rmse_m * res.rmse_m);
        for (int i = 0; i < 6; ++i) {
            res.cov_diag[i] = info_scale / std::max(1.0, last_H_icp(i, i));
        }

        pose_W_B_ = T_est;
        res.pose_W_B = pose_W_B_;
        res.delta_B = T_prev.inverse() * pose_W_B_;

        if (update_map && res.num_corr >= 15) {
            std::vector<Vec3d> world_pts;
            world_pts.reserve(ds_full.size());
            for (const auto& p : ds_full) world_pts.push_back(pose_W_B_.transformPoint(p));
            insertWorldPoints(world_pts, pose_W_B_.t);
        }

        auto t1 = std::chrono::steady_clock::now();
        res.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return res;
    }

private:
    /// Compute cached centroid and PCA plane normal once when cell is marked dirty.
    void computeCellPlane(int32_t cx, int32_t cy, int32_t cz, VoxelCell& cell) const {
        cell.dirty = false;
        cell.has_plane = false;

        std::vector<Vec3d> gather;
        gather.reserve(32);
        for (const auto& p : cell.pts) gather.push_back(p);

        if (gather.size() < 8) {
            for (int dx = -1; dx <= 1 && gather.size() < 24; ++dx) {
                for (int dy = -1; dy <= 1 && gather.size() < 24; ++dy) {
                    for (int dz = -1; dz <= 1 && gather.size() < 24; ++dz) {
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        auto it = voxels_.find(voxel_detail::packVoxelKey(cx + dx, cy + dy, cz + dz));
                        if (it == voxels_.end()) continue;
                        for (const auto& p : it->second.pts) {
                            gather.push_back(p);
                            if (gather.size() >= 24) break;
                        }
                    }
                }
            }
        }
        if (gather.size() < 5) return;

        Vec3d mu{0.0, 0.0, 0.0};
        for (const auto& p : gather) mu += p;
        mu = mu / static_cast<double>(gather.size());

        std::array<double, 9> C{};
        for (const auto& p : gather) {
            Vec3d d = p - mu;
            C[0] += d.x * d.x; C[1] += d.x * d.y; C[2] += d.x * d.z;
            C[3] += d.y * d.x; C[4] += d.y * d.y; C[5] += d.y * d.z;
            C[6] += d.z * d.x; C[7] += d.z * d.y; C[8] += d.z * d.z;
        }
        std::array<double, 3> evals{};
        std::array<double, 9> evecs{};
        symmetricJacobiEigen<3>(C, evals, evecs, 25);
        if (evals[1] > 1e-5 && (evals[0] / evals[1]) < cfg_.planarity_ratio_max) {
            cell.centroid = mu;
            cell.normal = Vec3d{evecs[0], evecs[3], evecs[6]}.normalized();
            cell.has_plane = true;
        }
    }

    void pruneOutsideRadius(const Vec3d& center, double radius) {
        double r2 = radius * radius;
        for (auto it = voxels_.begin(); it != voxels_.end();) {
            if (it->second.pts.empty() || (it->second.pts.front() - center).norm2() > r2) {
                it = voxels_.erase(it);
            } else {
                ++it;
            }
        }
    }

    IcpConfig cfg_;
    std::unordered_map<uint64_t, VoxelCell> voxels_;
    SE3d pose_W_B_ = SE3d::identity();
    bool initialized_ = false;
    double adaptive_sigma_ = 0.30;
};

} // namespace lidar_core
