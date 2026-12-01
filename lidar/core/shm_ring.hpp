#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>

#ifdef __linux__
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace lidar_core {

constexpr uint32_t kRawShmMagic = 0x4C325257u;      // "L2RW"
constexpr uint32_t kDeskewShmMagic = 0x4C324453u;   // "L2DS"
constexpr uint32_t kShmRingVersion = 1u;

constexpr const char* kRawLidarShmName = "/robot_lidar_raw";
constexpr const char* kDeskewedLidarShmName = "/robot_lidar_deskewed";

enum DeskewFlags : uint32_t {
    kFlagDegenTrans         = 1u << 0,
    kFlagDegenRot           = 1u << 1,
    kFlagWheelLidarMismatch = 1u << 2,
    kFlagSlipSuspected      = 1u << 3,
    kFlagUsedF9rImu         = 1u << 4,
    kFlagUsedOdm            = 1u << 5,
    kFlagStationary         = 1u << 6
};

struct RawLidarSlot {
    std::atomic<uint64_t> seq_guard{0};
    uint64_t mono_ts_ns = 0;
    uint8_t record_type = 0;   // 1 = Point (1044 B), 2 = Imu (80 B)
    uint8_t reserved[3]{};
    uint32_t payload_size = 0;
    uint8_t payload[1044]{};

    void copyDataFrom(const RawLidarSlot& src) noexcept {
        mono_ts_ns = src.mono_ts_ns;
        record_type = src.record_type;
        std::memcpy(reserved, src.reserved, sizeof(reserved));
        payload_size = src.payload_size;
        const uint32_t n = (src.payload_size <= sizeof(payload))
                               ? src.payload_size
                               : static_cast<uint32_t>(sizeof(payload));
        if (n > 0) {
            std::memcpy(payload, src.payload, n);
        }
    }
};

struct RawLidarRingShm {
    static constexpr std::size_t kCapacity = 1024;
    using SlotType = RawLidarSlot;

    uint32_t magic = kRawShmMagic;
    uint32_t version = kShmRingVersion;
    uint64_t reserved_hdr = 0;
    std::atomic<uint64_t> write_seq{0};
    RawLidarSlot slots[kCapacity]{};
};

struct DeskewedPointPod {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float intensity = 0.0f;
    int32_t t_offset_ns = 0;   // Offset (t_point - t_ref) in ns for B6-Q3 camera Age fusion
};

static_assert(sizeof(DeskewedPointPod) == 20, "DeskewedPointPod must remain 20 bytes");

struct SurfacePatchPod {
    static constexpr int kGridN = 120;
    static constexpr int kCells = kGridN * kGridN;
    static constexpr int kMaxBoundaryPts = 512;

    float resolution_m = 0.10f;
    float min_corridor_cor_m = 20.0f;
    float min_corridor_clear_m = 20.0f;
    uint32_t traversable_cells = 0;
    uint32_t hazard_cells = 0;
    uint32_t obstacle_cells = 0;
    uint32_t boundary_count = 0;
    uint32_t reserved = 0;
    uint8_t cls[kCells]{};
    int16_t z_mm[kCells]{};
    uint8_t roughness_mm[kCells]{};
    float boundary_xyz[kMaxBoundaryPts][3]{};
};

struct DeskewedScanSlot {
    static constexpr uint32_t kMaxPoints = 8192;

    std::atomic<uint64_t> seq_guard{0};
    uint64_t t_ref_ns = 0;
    uint64_t t_start_ns = 0;
    uint32_t point_num = 0;
    uint32_t flags = 0;
    double delta_t[3]{};       // dSE(3) translation [m]
    double delta_q[4]{1, 0, 0, 0}; // dSE(3) quaternion [w, x, y, z]
    double pose_t[3]{};        // Accumulated LIDAR-ODO pose t [m]
    double pose_q[4]{1, 0, 0, 0};  // Accumulated LIDAR-ODO pose q [w, x, y, z]
    double cov_diag[6]{};
    float inlier_ratio = 0.0f;
    float rmse_m = 0.0f;
    float solve_ms = 0.0f;
    float v_lidar_m_s = 0.0f;
    DeskewedPointPod points[kMaxPoints]{};
    SurfacePatchPod surface{};

    void copyDataFrom(const DeskewedScanSlot& src) noexcept {
        t_ref_ns = src.t_ref_ns;
        t_start_ns = src.t_start_ns;
        point_num = src.point_num;
        flags = src.flags;
        std::memcpy(delta_t, src.delta_t, sizeof(delta_t));
        std::memcpy(delta_q, src.delta_q, sizeof(delta_q));
        std::memcpy(pose_t, src.pose_t, sizeof(pose_t));
        std::memcpy(pose_q, src.pose_q, sizeof(pose_q));
        std::memcpy(cov_diag, src.cov_diag, sizeof(cov_diag));
        inlier_ratio = src.inlier_ratio;
        rmse_m = src.rmse_m;
        solve_ms = src.solve_ms;
        v_lidar_m_s = src.v_lidar_m_s;
        const uint32_t n = (src.point_num <= kMaxPoints) ? src.point_num : kMaxPoints;
        if (n > 0) {
            std::memcpy(points, src.points, static_cast<std::size_t>(n) * sizeof(DeskewedPointPod));
        }
        std::memcpy(&surface, &src.surface, sizeof(SurfacePatchPod));
    }
};

struct DeskewedLidarRingShm {
    static constexpr std::size_t kCapacity = 32;
    using SlotType = DeskewedScanSlot;

    uint32_t magic = kDeskewShmMagic;
    uint32_t version = kShmRingVersion;
    uint64_t reserved_hdr = 0;
    std::atomic<uint64_t> write_seq{0};
    DeskewedScanSlot slots[kCapacity]{};
};

static_assert(std::atomic<uint64_t>::is_always_lock_free,
              "64-bit atomics must be lock-free for cross-process SHM");

/// Single-writer / multi-reader lock-free ring buffer accessor (POSIX SHM on Linux + attached RAM in tests).
template <typename RingT>
class ShmRingAccessor {
public:
    using SlotT = typename RingT::SlotType;

    ShmRingAccessor() = default;
    ~ShmRingAccessor() { close(); }

    ShmRingAccessor(const ShmRingAccessor&) = delete;
    ShmRingAccessor& operator=(const ShmRingAccessor&) = delete;

    /// Attach to pre-allocated memory (e.g., heap-allocated buffer for portable unit tests).
    bool attachMemory(RingT* ptr, bool init_header, uint32_t expected_magic) {
        close();
        if (ptr == nullptr) return false;
        ring_ = ptr;
        is_writer_ = init_header;
        if (init_header) {
            initRingHeader(expected_magic);
        } else if (ring_->magic != expected_magic || ring_->version != kShmRingVersion) {
            ring_ = nullptr;
            return false;
        }
        return true;
    }

#ifdef __linux__
    bool openPosix(const std::string& shm_name, bool create_writer, uint32_t expected_magic) {
        close();
        int oflag = create_writer ? (O_CREAT | O_RDWR) : O_RDONLY;
        int fd = ::shm_open(shm_name.c_str(), oflag, 0666);
        if (fd < 0) return false;

        if (create_writer) {
            if (::ftruncate(fd, static_cast<off_t>(sizeof(RingT))) != 0) {
                ::close(fd);
                return false;
            }
            ::fchmod(fd, 0666);
        } else {
            struct stat st{};
            if (::fstat(fd, &st) != 0 || static_cast<std::size_t>(st.st_size) < sizeof(RingT)) {
                ::close(fd);
                return false;
            }
        }

        int prot = create_writer ? (PROT_READ | PROT_WRITE) : PROT_READ;
        void* addr = ::mmap(nullptr, sizeof(RingT), prot, MAP_SHARED, fd, 0);
        ::close(fd);
        if (addr == MAP_FAILED) return false;

        ring_ = reinterpret_cast<RingT*>(addr);
        mapped_posix_ = true;
        shm_name_ = shm_name;
        is_writer_ = create_writer;

        if (create_writer) {
            if (ring_->magic != expected_magic || ring_->version != kShmRingVersion) {
                initRingHeader(expected_magic);
            }
        } else if (ring_->magic != expected_magic || ring_->version != kShmRingVersion) {
            close();
            return false;
        }
        return true;
    }
#endif

    void close() {
#ifdef __linux__
        if (mapped_posix_ && ring_ != nullptr) {
            ::munmap(ring_, sizeof(RingT));
        }
#endif
        ring_ = nullptr;
        mapped_posix_ = false;
        is_writer_ = false;
        shm_name_.clear();
    }

    bool isOpen() const noexcept { return ring_ != nullptr; }
    RingT* rawPtr() const noexcept { return ring_; }

    uint64_t latestSeq() const noexcept {
        if (ring_ == nullptr) return 0;
        return ring_->write_seq.load(std::memory_order_acquire);
    }

    template <typename FillFn>
    uint64_t writeSlot(FillFn&& fn) {
        if (ring_ == nullptr) return 0;
        const uint64_t next_seq = ring_->write_seq.load(std::memory_order_relaxed) + 1u;
        const std::size_t idx = static_cast<std::size_t>(next_seq % RingT::kCapacity);
        SlotT& slot = ring_->slots[idx];

        slot.seq_guard.store(next_seq * 2u - 1u, std::memory_order_release);
        std::atomic_thread_fence(std::memory_order_acq_rel);
        fn(slot, next_seq);
        std::atomic_thread_fence(std::memory_order_release);
        slot.seq_guard.store(next_seq * 2u, std::memory_order_release);
        ring_->write_seq.store(next_seq, std::memory_order_release);
        return next_seq;
    }

    bool readSlot(uint64_t seq, SlotT& out) const noexcept {
        if (ring_ == nullptr || seq == 0) return false;
        const uint64_t cur_latest = ring_->write_seq.load(std::memory_order_acquire);
        if (seq > cur_latest) return false;
        if (cur_latest >= RingT::kCapacity && seq <= cur_latest - RingT::kCapacity) {
            return false; // Overwritten
        }

        const std::size_t idx = static_cast<std::size_t>(seq % RingT::kCapacity);
        const SlotT& slot = ring_->slots[idx];

        const uint64_t g1 = slot.seq_guard.load(std::memory_order_acquire);
        if ((g1 & 1u) != 0u || g1 != seq * 2u) return false;

        out.copyDataFrom(slot);
        std::atomic_thread_fence(std::memory_order_acquire);

        const uint64_t g2 = slot.seq_guard.load(std::memory_order_acquire);
        return (g1 == g2) && (g2 == seq * 2u);
    }

    bool readLatest(uint64_t& out_seq, SlotT& out) const noexcept {
        if (ring_ == nullptr) return false;
        for (int attempt = 0; attempt < 3; ++attempt) {
            uint64_t seq = ring_->write_seq.load(std::memory_order_acquire);
            if (seq == 0) return false;
            if (readSlot(seq, out)) {
                out_seq = seq;
                return true;
            }
        }
        return false;
    }

private:
    void initRingHeader(uint32_t magic) noexcept {
        ring_->magic = magic;
        ring_->version = kShmRingVersion;
        ring_->reserved_hdr = 0;
        ring_->write_seq.store(0, std::memory_order_relaxed);
        for (std::size_t i = 0; i < RingT::kCapacity; ++i) {
            ring_->slots[i].seq_guard.store(0, std::memory_order_relaxed);
        }
        std::atomic_thread_fence(std::memory_order_release);
    }

    RingT* ring_ = nullptr;
    bool mapped_posix_ = false;
    bool is_writer_ = false;
    std::string shm_name_;
};

} // namespace lidar_core
