#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <list>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "lidar_odo_icp.hpp"
#include "math3d.hpp"

namespace lidar_core {

#pragma pack(push, 1)
struct AnchorBlockHeader {
    char     magic[6];      // "BLK01\0"
    float    half_extent_m; // e.g. 1.5 m -> 3x3x3 m cube (or 4.0 m for wider anchor overlap)
    uint32_t point_count;
};
#pragma pack(pop)

static_assert(sizeof(AnchorBlockHeader) == 14, "AnchorBlockHeader must be 14 bytes");

struct AnchorMatchResult {
    bool success = false;
    SE3d T_refined = SE3d::identity();
    double inlier_ratio = 0.0;
    double rmse_m = 0.0;
    int num_corr = 0;
    bool degenerate = true;
    std::array<double, 6> cov_diag{{1, 1, 1, 1, 1, 1}};
};

/// Manages quantized 3x3x3 m (configurable half-extent) 3D point blocks anchored to pose graph nodes,
/// with LRU RAM cache, binary .blk disk persistence, and ICP loop-closure matching.
class AnchorBlockStore {
public:
    explicit AnchorBlockStore(std::string root_dir = "/data/robot/lidar/blocks",
                              float half_extent_m = 4.0f,
                              std::size_t max_ram_blocks = 64)
        : root_dir_(std::move(root_dir)),
          half_extent_m_(half_extent_m),
          max_ram_blocks_(max_ram_blocks) {}

    /// Save quantized points (in anchor frame B) clipped to [-half_extent_m, +half_extent_m]^3.
    bool saveAnchor(int zone_id, uint64_t anchor_id, const std::vector<Vec3d>& pts_anchor_frame) {
        // Voxel-downsample lightly to ~12 cm before quantizing to 1 mm int16_t.
        std::vector<Vec3d> clipped;
        clipped.reserve(pts_anchor_frame.size());
        const double he = static_cast<double>(half_extent_m_);
        for (const auto& p : pts_anchor_frame) {
            if (std::fabs(p.x) <= he && std::fabs(p.y) <= he && std::fabs(p.z) <= he && p.norm() > 0.4) {
                clipped.push_back(p);
            }
        }
        std::vector<Vec3d> ds = voxel_detail::downsampleVoxel(clipped, 0.12);
        putCache(makeKey(zone_id, anchor_id), ds);

        namespace fs = std::filesystem;
        std::string dir = root_dir_ + "/zone_" + std::to_string(zone_id);
        std::error_code ec;
        fs::create_directories(dir, ec);
        std::string path = dir + "/anchor_" + std::to_string(anchor_id) + ".blk";

        std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
        if (!ofs.is_open()) return false;

        AnchorBlockHeader hdr{};
        std::memcpy(hdr.magic, "BLK01\0", 6);
        hdr.half_extent_m = half_extent_m_;
        hdr.point_count = static_cast<uint32_t>(ds.size());
        ofs.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));

        for (const auto& p : ds) {
            int16_t q[3] = {
                clampMm(p.x * 1000.0),
                clampMm(p.y * 1000.0),
                clampMm(p.z * 1000.0)
            };
            ofs.write(reinterpret_cast<const char*>(q), sizeof(q));
        }
        return ofs.good();
    }

    bool loadAnchor(int zone_id, uint64_t anchor_id, std::vector<Vec3d>& out_pts) {
        const std::string key = makeKey(zone_id, anchor_id);
        if (getCache(key, out_pts)) return true;

        std::string path = root_dir_ + "/zone_" + std::to_string(zone_id) +
                           "/anchor_" + std::to_string(anchor_id) + ".blk";
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs.is_open()) return false;

        AnchorBlockHeader hdr{};
        if (!ifs.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) return false;
        if (std::memcmp(hdr.magic, "BLK01\0", 6) != 0) return false;

        out_pts.resize(hdr.point_count);
        for (uint32_t i = 0; i < hdr.point_count; ++i) {
            int16_t q[3]{};
            if (!ifs.read(reinterpret_cast<char*>(q), sizeof(q))) return false;
            out_pts[i] = {
                static_cast<double>(q[0]) * 0.001,
                static_cast<double>(q[1]) * 0.001,
                static_cast<double>(q[2]) * 0.001
            };
        }
        putCache(key, out_pts);
        return true;
    }

    /// Register query_pts_B against stored anchor block using initial transform estimate T_init
    /// (maps query frame B -> anchor frame). Returns refined T_refined.
    AnchorMatchResult matchAnchor(int zone_id,
                                  uint64_t anchor_id,
                                  const SE3d& T_init,
                                  const std::vector<Vec3d>& query_pts_B) {
        AnchorMatchResult res;
        std::vector<Vec3d> ref_pts;
        if (!loadAnchor(zone_id, anchor_id, ref_pts) || ref_pts.size() < 20 || query_pts_B.size() < 20) {
            return res;
        }

        IcpConfig cfg;
        cfg.map_voxel_size_m = 0.25;
        cfg.scan_voxel_size_m = 0.14;
        cfg.init_corr_dist_m = 1.20;
        cfg.max_corr_dist_m = 1.60;
        cfg.max_iterations = 20;
        cfg.prior_trans_weight = 0.25;
        cfg.prior_rot_weight = 5.0;

        PointToPlaneIcp icp(cfg);
        icp.setReferenceCloud(ref_pts);
        OdoStepResult odo = icp.processScanVec3(query_pts_B, T_init, false);

        res.T_refined = odo.pose_W_B;
        res.inlier_ratio = odo.inlier_ratio;
        res.rmse_m = odo.rmse_m;
        res.num_corr = odo.num_corr;
        res.degenerate = odo.degenerate_trans || odo.degenerate_rot;
        res.cov_diag = odo.cov_diag;
        res.success = (odo.num_corr >= 25 && odo.inlier_ratio >= 0.35 && odo.rmse_m < 0.15);
        return res;
    }

private:
    static int16_t clampMm(double mm) {
        if (mm > 32767.0) return 32767;
        if (mm < -32768.0) return -32768;
        return static_cast<int16_t>(std::llround(mm));
    }

    static std::string makeKey(int zone_id, uint64_t anchor_id) {
        return std::to_string(zone_id) + ":" + std::to_string(anchor_id);
    }

    bool getCache(const std::string& key, std::vector<Vec3d>& out_pts) {
        auto it = cache_map_.find(key);
        if (it == cache_map_.end()) return false;
        lru_order_.splice(lru_order_.begin(), lru_order_, it->second.lru_it);
        out_pts = it->second.pts;
        return true;
    }

    void putCache(const std::string& key, const std::vector<Vec3d>& pts) {
        auto it = cache_map_.find(key);
        if (it != cache_map_.end()) {
            it->second.pts = pts;
            lru_order_.splice(lru_order_.begin(), lru_order_, it->second.lru_it);
            return;
        }
        lru_order_.push_front(key);
        cache_map_.emplace(key, CacheItem{pts, lru_order_.begin()});
        while (cache_map_.size() > max_ram_blocks_) {
            const std::string& oldest = lru_order_.back();
            cache_map_.erase(oldest);
            lru_order_.pop_back();
        }
    }

    struct CacheItem {
        std::vector<Vec3d> pts;
        std::list<std::string>::iterator lru_it;
    };

    std::string root_dir_;
    float half_extent_m_;
    std::size_t max_ram_blocks_;
    std::list<std::string> lru_order_;
    std::unordered_map<std::string, CacheItem> cache_map_;
};

} // namespace lidar_core
