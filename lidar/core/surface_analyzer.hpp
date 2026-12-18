#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "calibration.hpp"
#include "imu_deskewer.hpp"
#include "math3d.hpp"

namespace lidar_core {

enum class CellClass : uint8_t {
    UNKNOWN       = 0,
    SMOOTH        = 1,  // roughness < 1.5 cm
    MEDIUM        = 2,  // 1.5 <= roughness < 3.5 cm
    ROUGH         = 3,  // 3.5 <= roughness <= 7.0 cm
    STEP_HAZARD   = 4,  // sharp step > 4.0 cm or roughness > 7.0 cm
    SLOPE_HAZARD  = 5,  // sustained slope > 18 deg
    OBSTACLE      = 6,  // confirmed solid obstacle below 1.40 m clearance
    OVERHANG      = 7,  // hanging obstacle between local floor and 1.40 m
    NEGATIVE_DROP = 8   // ditch / negative edge drop
};

struct SurfaceConfig {
    float step_hazard_m      = 0.04f;
    float max_slope_deg      = 18.0f;
    float max_roughness_m    = 0.07f;
    float clearance_height_m = 1.40f;
    float patch_size_m       = 12.0f;
    float cell_size_m        = 0.10f;  // 120 x 120 cells = 14 400 cells
    float obs_confirm_hits   = 2.0f;   // >= 2 scans/hits to mark static obstacle
    float corridor_half_y_m  = 0.35f;  // forward safety check half-width (chassis ±30 cm + 5 cm margin)
    float max_roughness_range_m = 2.0f;  // beyond 2.0 m grazing-angle noise invalidates roughnessM()
};

struct SurfaceCell {
    float ground_count = 0.0f;
    float ground_mean_z = 0.0f;
    float ground_m2 = 0.0f;      // variance accumulator
    float obs_hits = 0.0f;
    float free_hits = 0.0f;
    float hazard_hits = 0.0f;
    float slope_hits = 0.0f;
    float neg_hits = 0.0f;
    float overhang_hits = 0.0f;
    float obs_max_z = -10.0f;
    float obs_min_z = 10.0f;
    CellClass cls = CellClass::UNKNOWN;

    float roughnessM() const {
        if (ground_count < 2.0f) return 0.0f;
        return std::sqrt(std::max(0.0f, ground_m2) / (ground_count - 1.0f));
    }

    bool isTraversable() const {
        return cls == CellClass::SMOOTH || cls == CellClass::MEDIUM || cls == CellClass::ROUGH;
    }

    bool isHazard() const {
        return static_cast<uint8_t>(cls) >= static_cast<uint8_t>(CellClass::STEP_HAZARD);
    }
};

struct BoundaryPoint {
    Vec3d p_B{};
    CellClass hazard_kind = CellClass::OBSTACLE;
};

struct SurfaceFrameResult {
    double min_corridor_dist_cor_m = 20.0;
    double min_corridor_clearance_m = 20.0;
    int traversable_cells = 0;
    int hazard_cells = 0;
    int obstacle_cells = 0;
    int slice_spikes_filtered = 0;
    std::vector<BoundaryPoint> boundary_points;
};

/// Unified traversability + collision analyzer using intra-slice derivatives (2.34 ms slices)
/// and an ego-motion-warped 12x12 m @ 10 cm 2.5D SurfacePatch with hit/miss temporal filtering.
class SurfaceAnalyzer {
public:
    static constexpr int kGridN = 120;
    static constexpr std::size_t kGridCells = static_cast<std::size_t>(kGridN * kGridN);

    explicit SurfaceAnalyzer(const SurfaceConfig& cfg = SurfaceConfig{})
        : cfg_(cfg),
          slope_tan_max_(std::tan(cfg.max_slope_deg * static_cast<float>(kDegToRad))),
          grid_(kGridCells),
          next_grid_(kGridCells) {
        reset();
    }

    void reset() {
        std::fill(grid_.begin(), grid_.end(), SurfaceCell{});
        // Initialize footprint directly under robot wheels as smooth flat ground (z = 0)
        // because operator starts the robot in a traversable spot.
        for (int ix = 0; ix < kGridN; ++ix) {
            double x = cellCenterX(ix);
            if (x < -0.70 || x > 0.70) continue;
            for (int iy = 0; iy < kGridN; ++iy) {
                double y = cellCenterY(iy);
                if (std::fabs(y) > 0.50) continue;
                SurfaceCell& c = at(ix, iy);
                c.ground_count = 3.0f;
                c.ground_mean_z = 0.0f;
                c.ground_m2 = 0.0f;
                c.free_hits = 2.0f;
                c.cls = CellClass::SMOOTH;
            }
        }
    }

    /// Shift/warp local 12x12 m grid by relative robot motion delta_T (from previous CoR to current CoR)
    /// and apply gentle temporal memory aging.
    void warpByMotion(const SE3d& delta_T) {
        std::fill(next_grid_.begin(), next_grid_.end(), SurfaceCell{});
        const SE3d inv_T = delta_T.inverse();
        constexpr float kDecay = 0.72f;

        for (int ix = 0; ix < kGridN; ++ix) {
            double ox = cellCenterX(ix);
            for (int iy = 0; iy < kGridN; ++iy) {
                const SurfaceCell& src = at(ix, iy);
                if (src.cls == CellClass::UNKNOWN && src.obs_hits < 0.1f && src.ground_count < 0.1f) {
                    continue;
                }
                double oy = cellCenterY(iy);
                Vec3d p_old{ox, oy, static_cast<double>(src.ground_mean_z)};
                Vec3d p_new = inv_T.transformPoint(p_old);
                int nx = coordToIdx(p_new.x);
                int ny = coordToIdx(p_new.y);
                if (nx < 0 || nx >= kGridN || ny < 0 || ny >= kGridN) continue;

                SurfaceCell& dst = next_grid_[static_cast<std::size_t>(nx * kGridN + ny)];
                float g_w = src.ground_count * kDecay;
                if (g_w > dst.ground_count) {
                    dst.ground_count = g_w;
                    dst.ground_mean_z = static_cast<float>(p_new.z);
                    dst.ground_m2 = src.ground_m2 * kDecay;
                }
                dst.obs_hits = std::max(dst.obs_hits, src.obs_hits * kDecay);
                dst.free_hits = std::max(dst.free_hits, src.free_hits * kDecay);
                dst.hazard_hits = std::max(dst.hazard_hits, src.hazard_hits * kDecay);
                dst.slope_hits = std::max(dst.slope_hits, src.slope_hits * kDecay);
                dst.neg_hits = std::max(dst.neg_hits, src.neg_hits * kDecay);
                dst.overhang_hits = std::max(dst.overhang_hits, src.overhang_hits * kDecay);
                dst.obs_max_z = std::max(dst.obs_max_z, src.obs_max_z);
                dst.obs_min_z = std::min(dst.obs_min_z, src.obs_min_z);
            }
        }
        grid_.swap(next_grid_);
    }

    /// Analyze a single leveled 2.34 ms slice: compute intra-slice derivatives, step jumps,
    /// negative drops, filter single-point grass spikes, and update SurfacePatch cells.
    int ingestSlice(const LeveledSlice& slice, bool robot_is_moving = true) {
        (void)robot_is_moving;
        // Collect valid points in range within 6.0 m box.
        struct PtEntry {
            int slot_idx = 0;
            Vec3d p{};
            int ix = -1;
            int iy = -1;
        };
        std::vector<PtEntry> pts;
        pts.reserve(slice.point_num);

        for (uint32_t j = 0; j < slice.point_num && j < 300u; ++j) {
            const auto& sl = slice.slots[j];
            if (!sl.valid) continue;
            if (std::fabs(sl.p_B_leveled.x) >= 6.0 || std::fabs(sl.p_B_leveled.y) >= 6.0) continue;
            int ix = coordToIdx(sl.p_B_leveled.x);
            int iy = coordToIdx(sl.p_B_leveled.y);
            if (ix < 0 || ix >= kGridN || iy < 0 || iy >= kGridN) continue;
            pts.push_back({static_cast<int>(j), sl.p_B_leveled, ix, iy});
        }

        if (pts.empty()) return 0;

        int spikes_filtered = 0;
        // Classify each valid point in this slice.
        const std::size_t M = pts.size();
        std::vector<uint8_t> pt_is_spike(M, 0);
        std::vector<uint8_t> pt_is_elevated(M, 0);
        std::vector<uint8_t> pt_is_slope(M, 0);

        // Pass 1: Detect isolated 1-point grass spikes where neighbors agree on flat ground.
        for (std::size_t k = 1; k + 1 < M; ++k) {
            const Vec3d& a = pts[k - 1].p;
            const Vec3d& b = pts[k].p;
            const Vec3d& c = pts[k + 1].p;
            double d_ac = std::hypot(c.x - a.x, c.y - a.y);
            if (d_ac < 0.45 && std::fabs(c.z - a.z) < 0.04) {
                double mid_z = 0.5 * (a.z + c.z);
                if (b.z > mid_z + cfg_.step_hazard_m && b.z < mid_z + 0.35) {
                    pt_is_spike[k] = 1;
                    ++spikes_filtered;
                }
            }
        }

        // Pass 2: Segment consecutive non-spike points along the slice using a running ground elevation.
        float slice_ground_z = estimateLocalGroundZ(pts.front().ix, pts.front().iy);
        bool have_slice_ground = false;

        for (std::size_t k = 0; k < M; ++k) {
            if (pt_is_spike[k]) continue;

            const Vec3d& p = pts[k].p;
            SurfaceCell& cell = at(pts[k].ix, pts[k].iy);
            if (!have_slice_ground) {
                float cell_g = estimateLocalGroundZ(pts[k].ix, pts[k].iy);
                slice_ground_z = (std::fabs(static_cast<float>(p.z) - cell_g) < 0.25f)
                                     ? static_cast<float>(p.z)
                                     : cell_g;
                have_slice_ground = true;
            }

            // Look at previous non-spike point in the same slice for intra-slice derivative.
            std::size_t prev_k = k;
            bool have_prev = false;
            for (std::size_t back = 1; back <= 2 && k >= back; ++back) {
                if (!pt_is_spike[k - back]) {
                    prev_k = k - back;
                    have_prev = true;
                    break;
                }
            }

            double slope = 0.0;
            double ds = 0.0;
            double dz = 0.0;
            int slot_gap = 1;
            if (have_prev) {
                const Vec3d& p0 = pts[prev_k].p;
                ds = std::hypot(p.x - p0.x, p.y - p0.y);
                dz = p.z - p0.z;
                slot_gap = pts[k].slot_idx - pts[prev_k].slot_idx;

                // Negative drop / shadow hole detection: require genuine downward drop along the same ray outside self-mask.
                double r0 = std::hypot(p0.x, p0.y);
                double r1 = std::hypot(p.x, p.y);
                double az_diff = std::fabs(std::atan2(p.y * p0.x - p.x * p0.y, p.x * p0.x + p.y * p0.y));
                if (slot_gap > 2 && r0 > 0.85 && r1 > r0 + 0.30 && r1 < 5.2 &&
                    az_diff < 0.12 && dz < -0.16) {
                    if (std::fabs(static_cast<float>(p0.z) - slice_ground_z) < 0.15f) {
                        int nx = coordToIdx(p0.x + 0.15 * (p.x - p0.x) / std::max(0.1, ds));
                        int ny = coordToIdx(p0.y + 0.15 * (p.y - p0.y) / std::max(0.1, ds));
                        if (nx >= 0 && nx < kGridN && ny >= 0 && ny < kGridN) {
                            at(nx, ny).neg_hits = std::min(4.0f, at(nx, ny).neg_hits + 0.7f);
                        }
                    }
                }

                // Reset running ground across large spatial / angular discontinuities so walls or furniture aren't treated as ground.
                if (ds > 0.45 || slot_gap > 3) {
                    float cell_g = estimateLocalGroundZ(pts[k].ix, pts[k].iy);
                    slice_ground_z = (std::fabs(static_cast<float>(p.z) - cell_g) < 0.20f)
                                         ? static_cast<float>(p.z)
                                         : cell_g;
                }

                if (ds >= 0.005 && ds <= 0.45 && slot_gap <= 3) {
                    slope = std::fabs(dz) / ds;
                    if (std::fabs(dz) > cfg_.step_hazard_m && ds < 0.18 && slope > 0.65) {
                        pt_is_elevated[k] = 1;
                    } else if (slope > slope_tan_max_ && ds > 0.03) {
                        pt_is_slope[k] = 1;
                    }
                }
            }

            float ref_ground_z = (cell.ground_count >= 1.5f)
                                     ? std::min(slice_ground_z, cell.ground_mean_z)
                                     : slice_ground_z;
            float rel_z = static_cast<float>(p.z) - ref_ground_z;
            // Ignore high overhangs/ceilings above robot clearance height (used by LIDAR-ODO, not obstacle).
            if (rel_z > cfg_.clearance_height_m) {
                continue;
            }

            // Sharp vertical obstacle / wall: steep rise (> 45 deg) or any point > 18 cm above slice/known ground.
            bool sharp_vertical_jump = (have_prev && ds < 0.35 && slope > 1.0 && rel_z > 0.10f);
            bool tall_above_slice = (rel_z > 0.18f && !pt_is_slope[k]);
            if ((sharp_vertical_jump || tall_above_slice) && rel_z <= cfg_.clearance_height_m) {
                bool multi_pt = (k > 0 && std::fabs(pts[k - 1].p.z - p.z) < 0.18) ||
                                (k + 1 < M && std::fabs(pts[k + 1].p.z - p.z) < 0.18);
                if (multi_pt) {
                    cell.obs_hits = std::min(3.0f, cell.obs_hits + 0.65f);
                    cell.obs_max_z = std::max(cell.obs_max_z, static_cast<float>(p.z));
                    cell.obs_min_z = std::min(cell.obs_min_z, static_cast<float>(p.z));
                    if (rel_z > 0.40f && cell.ground_count > 1.0f) {
                        cell.overhang_hits = std::min(4.0f, cell.overhang_hits + 0.4f);
                    }
                } else {
                    cell.obs_hits = std::min(3.0f, cell.obs_hits + 0.35f);
                }
                continue;
            }

            // Advance running slice ground elevation ONLY along continuous ground (never across jumps).
            if (!pt_is_elevated[k] && !pt_is_slope[k] &&
                (!have_prev || (ds <= 0.45 && slot_gap <= 3)) &&
                std::fabs(static_cast<float>(p.z) - slice_ground_z) < 0.15f) {
                slice_ground_z = static_cast<float>(p.z);
            }

            if (pt_is_elevated[k]) {
                cell.hazard_hits = std::min(4.0f, cell.hazard_hits + 0.65f);
            } else if (pt_is_slope[k]) {
                cell.slope_hits = std::min(4.0f, cell.slope_hits + 0.65f);
                cell.ground_mean_z = static_cast<float>(p.z);
            } else if (rel_z > 0.12f) {
                cell.hazard_hits = std::min(4.0f, cell.hazard_hits + 0.55f);
            } else {
                // Valid ground / surface sample: update Welford running mean & variance,
                // skipping stray Z-outliers relative to already confirmed ground.
                if (cell.ground_count < 0.5f ||
                    std::fabs(static_cast<float>(p.z) - cell.ground_mean_z) <= 0.12f) {
                    if (cell.ground_count > 25.0f) {
                        const float f = 24.0f / cell.ground_count;
                        cell.ground_count *= f;
                        cell.ground_m2 *= f;
                    }
                    cell.ground_count += 1.0f;
                    float delta = static_cast<float>(p.z) - cell.ground_mean_z;
                    cell.ground_mean_z += delta / cell.ground_count;
                    float delta2 = static_cast<float>(p.z) - cell.ground_mean_z;
                    cell.ground_m2 += delta * delta2;
                }
                cell.free_hits = std::min(6.0f, cell.free_hits + 0.45f);
                cell.obs_hits = std::max(0.0f, cell.obs_hits - 0.30f);
                cell.neg_hits = std::max(0.0f, cell.neg_hits - 0.40f);
                cell.slope_hits = std::max(0.0f, cell.slope_hits - 0.30f);
                cell.hazard_hits = std::max(0.0f, cell.hazard_hits - 0.35f);

                // Clear dynamic hits in intermediate cells spanned by a continuous unobstructed ground segment.
                if (have_prev && slot_gap <= 3 && std::fabs(dz) < 0.15 &&
                    ds > 0.09 && ds < 0.65 && !pt_is_elevated[prev_k] && !pt_is_slope[prev_k]) {
                    const Vec3d& p0 = pts[prev_k].p;
                    int steps = std::max(2, static_cast<int>(std::ceil(ds / (0.5 * cfg_.cell_size_m))));
                    for (int st = 1; st < steps; ++st) {
                        double alpha = static_cast<double>(st) / static_cast<double>(steps);
                        double mx = p0.x + alpha * (p.x - p0.x);
                        double my = p0.y + alpha * (p.y - p0.y);
                        int mix = coordToIdx(mx);
                        int miy = coordToIdx(my);
                        if (mix >= 0 && mix < kGridN && miy >= 0 && miy < kGridN &&
                            (mix != pts[k].ix || miy != pts[k].iy)) {
                            SurfaceCell& mid = at(mix, miy);
                            mid.free_hits = std::min(6.0f, mid.free_hits + 0.35f);
                            mid.obs_hits = std::max(0.0f, mid.obs_hits - 0.45f);
                            mid.neg_hits = std::max(0.0f, mid.neg_hits - 0.35f);
                            mid.hazard_hits = std::max(0.0f, mid.hazard_hits - 0.25f);
                        }
                    }
                }
            }
        }

        return spikes_filtered;
    }

    /// Reclassify all cells in SurfacePatch, extract boundary points and forward clearance distance.
    SurfaceFrameResult finalizeFrame(const RobotLidarCalibration& calib, int spikes_filtered = 0) {
        SurfaceFrameResult res;
        res.slice_spikes_filtered = spikes_filtered;
        res.min_corridor_dist_cor_m = 20.0;
        res.min_corridor_clearance_m = 20.0;

        for (int ix = 0; ix < kGridN; ++ix) {
            for (int iy = 0; iy < kGridN; ++iy) {
                SurfaceCell& c = at(ix, iy);
                // Priority order: static obstacle > negative drop > step/slope hazard > traversable roughness.
                if (c.obs_hits >= cfg_.obs_confirm_hits && c.obs_hits > c.free_hits * 0.4f) {
                    if (c.overhang_hits >= 1.5f && (c.obs_min_z - c.ground_mean_z) > 0.35f) {
                        c.cls = CellClass::OVERHANG;
                    } else {
                        c.cls = CellClass::OBSTACLE;
                    }
                    ++res.obstacle_cells;
                } else if (c.neg_hits >= 2.0f && c.neg_hits > c.free_hits) {
                    c.cls = CellClass::NEGATIVE_DROP;
                    ++res.hazard_cells;
                } else if (c.slope_hits >= 1.8f && c.slope_hits > c.free_hits * 0.6f) {
                    c.cls = CellClass::SLOPE_HAZARD;
                    ++res.hazard_cells;
                } else if (c.hazard_hits >= 1.8f && c.hazard_hits > c.free_hits * 0.6f) {
                    c.cls = CellClass::STEP_HAZARD;
                    ++res.hazard_cells;
                } else if (c.ground_count >= 1.5f) {
                    float r = effectiveRoughnessM(ix, iy);
                    if (r > cfg_.max_roughness_m) {
                        c.cls = CellClass::STEP_HAZARD;
                        ++res.hazard_cells;
                    } else if (r >= 0.035f) {
                        c.cls = CellClass::ROUGH;
                        ++res.traversable_cells;
                    } else if (r >= 0.015f) {
                        c.cls = CellClass::MEDIUM;
                        ++res.traversable_cells;
                    } else {
                        c.cls = CellClass::SMOOTH;
                        ++res.traversable_cells;
                    }
                } else {
                    c.cls = CellClass::UNKNOWN;
                }

                if (c.isHazard()) {
                    double x = cellCenterX(ix);
                    double y = cellCenterY(iy);
                    if (x > calib.mask_x_max_m && std::fabs(y) <= cfg_.corridor_half_y_m) {
                        double d_cor = std::hypot(x, y);
                        double clr = std::max(0.0, x - calib.mask_x_max_m);
                        res.min_corridor_dist_cor_m = std::min(res.min_corridor_dist_cor_m, d_cor);
                        res.min_corridor_clearance_m = std::min(res.min_corridor_clearance_m, clr);
                    }
                }
            }
        }

        // Extract 3D boundary points at transitions from traversable -> non-traversable.
        static constexpr int kDx[4] = {1, -1, 0, 0};
        static constexpr int kDy[4] = {0, 0, 1, -1};
        for (int ix = 1; ix + 1 < kGridN; ++ix) {
            for (int iy = 1; iy + 1 < kGridN; ++iy) {
                const SurfaceCell& c = at(ix, iy);
                if (!c.isTraversable()) continue;
                for (int dir = 0; dir < 4; ++dir) {
                    const SurfaceCell& nb = at(ix + kDx[dir], iy + kDy[dir]);
                    if (nb.isHazard()) {
                        double bx = 0.5 * (cellCenterX(ix) + cellCenterX(ix + kDx[dir]));
                        double by = 0.5 * (cellCenterY(iy) + cellCenterY(iy + kDy[dir]));
                        res.boundary_points.push_back({{bx, by, static_cast<double>(c.ground_mean_z)}, nb.cls});
                        break;
                    }
                }
            }
        }

        return res;
    }

    const SurfaceCell& cell(int ix, int iy) const { return grid_[static_cast<std::size_t>(ix * kGridN + iy)]; }
    float effectiveRoughnessM(int ix, int iy) const {
        const double r_cell = std::hypot(cellCenterX(ix), cellCenterY(iy));
        if (r_cell > static_cast<double>(cfg_.max_roughness_range_m)) {
            return 0.0f;
        }
        return cell(ix, iy).roughnessM();
    }
    double cellCenterX(int ix) const { return -0.5 * cfg_.patch_size_m + (static_cast<double>(ix) + 0.5) * cfg_.cell_size_m; }
    double cellCenterY(int iy) const { return -0.5 * cfg_.patch_size_m + (static_cast<double>(iy) + 0.5) * cfg_.cell_size_m; }
    int coordToIdx(double v) const {
        return static_cast<int>(std::floor((v + 0.5 * cfg_.patch_size_m) / cfg_.cell_size_m));
    }
    const SurfaceConfig& config() const { return cfg_; }

private:
    SurfaceCell& at(int ix, int iy) { return grid_[static_cast<std::size_t>(ix * kGridN + iy)]; }

    float estimateLocalGroundZ(int ix, int iy) const {
        const SurfaceCell& center = cell(ix, iy);
        if (center.ground_count >= 1.5f) return center.ground_mean_z;
        float sum = 0.0f;
        float wsum = 0.0f;
        for (int dx = -2; dx <= 2; ++dx) {
            int nx = ix + dx;
            if (nx < 0 || nx >= kGridN) continue;
            for (int dy = -2; dy <= 2; ++dy) {
                int ny = iy + dy;
                if (ny < 0 || ny >= kGridN) continue;
                const SurfaceCell& nb = cell(nx, ny);
                if (nb.ground_count >= 1.0f) {
                    sum += nb.ground_mean_z * nb.ground_count;
                    wsum += nb.ground_count;
                }
            }
        }
        return (wsum > 0.0f) ? (sum / wsum) : 0.0f;
    }

    SurfaceConfig cfg_;
    float slope_tan_max_;
    std::vector<SurfaceCell> grid_;
    std::vector<SurfaceCell> next_grid_;
};

} // namespace lidar_core
