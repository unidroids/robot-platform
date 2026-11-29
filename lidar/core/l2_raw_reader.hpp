#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "math3d.hpp"

namespace lidar_core {

enum class RawRecordType : uint8_t {
    Point   = 1,
    Imu     = 2,
    Version = 3,
};

#pragma pack(push, 1)
struct LogRecordHeader {
    uint8_t  type;
    uint8_t  reserved[3];
    uint64_t mono_ts_ns;
    uint32_t payload_size;
};

struct L2FrameHeader {
    uint8_t  header[4];
    uint32_t packet_type;
    uint32_t packet_size;
};

struct L2FrameTail {
    uint32_t crc32;
    uint32_t msg_type_check;
    uint8_t  reserve[2];
    uint8_t  tail[2];
};

struct L2TimeStamp {
    uint32_t sec;
    uint32_t nsec;
};

struct L2DataInfo {
    uint32_t seq;
    uint32_t payload_size;
    L2TimeStamp stamp;
};

struct L2CalibParam {
    float a_axis_dist;
    float b_axis_dist;
    float theta_angle_bias;
    float alpha_angle_bias;
    float beta_angle;
    float xi_angle;
    float range_bias;
    float range_scale;
};

struct L2InsideState {
    uint32_t sys_rotation_period;
    uint32_t com_rotation_period;
    float dirty_index;
    float packet_lost_up;
    float packet_lost_down;
    float apd_temperature;
    float apd_voltage;
    float laser_voltage;
    float imu_temperature;
};

struct L2PointData {
    L2DataInfo info;
    L2InsideState state;
    L2CalibParam param;
    float com_horizontal_angle_start;
    float com_horizontal_angle_step;
    float scan_period;
    float range_min;
    float range_max;
    float angle_min;
    float angle_increment;
    float time_increment;
    uint32_t point_num;
    uint16_t ranges[300];
    uint8_t intensities[300];
};

struct L2PointPacket {
    L2FrameHeader header;
    L2PointData data;
    L2FrameTail tail;
};

struct L2ImuPacket {
    L2FrameHeader header;
    L2DataInfo info;
    float quaternion[4];
    float angular_velocity[3];
    float linear_acceleration[3];
    L2FrameTail tail;
};
#pragma pack(pop)

static_assert(sizeof(LogRecordHeader) == 16, "LogRecordHeader must be 16 bytes");
static_assert(sizeof(L2PointPacket) == 1044, "L2PointPacket must be 1044 bytes");
static_assert(sizeof(L2ImuPacket) == 80, "L2ImuPacket must be 80 bytes");

struct L2SliceSlot {
    bool valid = false;
    Vec3d p_L{};
    float range_m = 0.0f;
    uint8_t intensity = 0;
    double t_rel_s = 0.0;
    double t_abs_s = 0.0;
};

struct L2Slice {
    uint32_t seq = 0;
    double t_start_s = 0.0;
    double t_end_s = 0.0;
    double h_start_rad = 0.0;
    double h_step_rad = 0.0;
    uint32_t point_num = 0;
    std::array<L2SliceSlot, 300> slots{};
};

struct L2ImuSample {
    double mono_s = 0.0;
    Quatd q{};
    Vec3d gyro_L{};
    Vec3d accel_L{};
};

/// Decode one L2PointPacket exactly as Unitree SDK2 parseFromPacketToPointCloud(),
/// preserving all 300 slots (including invalid/gap returns for intra-slice drop analysis).
inline void decodeSlice(const L2PointPacket& pkt, uint64_t mono_ts_ns, L2Slice& out) {
    const auto& d = pkt.data;
    const uint32_t n = std::min<uint32_t>(d.point_num, 300u);
    const double mono_s = static_cast<double>(mono_ts_ns) * 1e-9;
    const double scan_period = static_cast<double>(d.scan_period);
    out.seq = d.info.seq;
    out.t_start_s = mono_s - scan_period;
    out.t_end_s = mono_s;
    out.h_start_rad = static_cast<double>(d.com_horizontal_angle_start);
    out.h_step_rad = static_cast<double>(d.com_horizontal_angle_step);
    out.point_num = n;

    const double sin_beta = std::sin(static_cast<double>(d.param.beta_angle));
    const double cos_beta = std::cos(static_cast<double>(d.param.beta_angle));
    const double sin_xi = std::sin(static_cast<double>(d.param.xi_angle));
    const double cos_xi = std::cos(static_cast<double>(d.param.xi_angle));
    const double cos_beta_sin_xi = cos_beta * sin_xi;
    const double sin_beta_cos_xi = sin_beta * cos_xi;
    const double sin_beta_sin_xi = sin_beta * sin_xi;
    const double cos_beta_cos_xi = cos_beta * cos_xi;

    double alpha_cur = static_cast<double>(d.angle_min) + static_cast<double>(d.param.alpha_angle_bias);
    const double alpha_step = static_cast<double>(d.angle_increment);
    double theta_cur = static_cast<double>(d.com_horizontal_angle_start) + static_cast<double>(d.param.theta_angle_bias);
    const double theta_step = static_cast<double>(d.com_horizontal_angle_step);
    double t_rel = 0.0;
    const double t_step = static_cast<double>(d.time_increment);

    for (uint32_t j = 0; j < n; ++j, alpha_cur += alpha_step, theta_cur += theta_step, t_rel += t_step) {
        L2SliceSlot& slot = out.slots[j];
        slot.valid = false;
        slot.t_rel_s = t_rel;
        slot.t_abs_s = out.t_start_s + t_rel;
        slot.intensity = d.intensities[j];

        const uint16_t raw_r = d.ranges[j];
        if (raw_r < 1) {
            slot.range_m = 0.0f;
            continue;
        }
        const double range_m = static_cast<double>(d.param.range_scale) *
            (static_cast<double>(raw_r) + static_cast<double>(d.param.range_bias));
        if (!std::isfinite(range_m) || range_m < static_cast<double>(d.range_min) ||
            range_m > static_cast<double>(d.range_max)) {
            slot.range_m = 0.0f;
            continue;
        }

        const double sa = std::sin(alpha_cur), ca = std::cos(alpha_cur);
        const double st = std::sin(theta_cur), ct = std::cos(theta_cur);

        const double A = (-cos_beta_sin_xi + sin_beta_cos_xi * sa) * range_m +
                         static_cast<double>(d.param.b_axis_dist);
        const double B = ca * cos_xi * range_m;
        const double C = (sin_beta_sin_xi + cos_beta_cos_xi * sa) * range_m;

        slot.p_L = {
            ct * A - st * B,
            st * A + ct * B,
            C + static_cast<double>(d.param.a_axis_dist)
        };
        slot.range_m = static_cast<float>(range_m);
        slot.valid = true;
    }
    for (uint32_t j = n; j < 300u; ++j) {
        out.slots[j].valid = false;
    }
}

/// Streaming reader for L2RAW01 binary recordings (supports multi-GB files without full buffering).
class L2RawReader {
public:
    bool open(const std::string& path) {
        ifs_.close();
        ifs_.open(path, std::ios::binary);
        if (!ifs_.is_open()) return false;
        char magic[8]{};
        if (!ifs_.read(magic, 8)) return false;
        if (std::memcmp(magic, "L2RAW01\0", 8) != 0) return false;
        first_mono_s_ = -1.0;
        return true;
    }

    bool readNextHeader(LogRecordHeader& hdr) {
        if (!ifs_.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) return false;
        if (first_mono_s_ < 0.0) {
            first_mono_s_ = static_cast<double>(hdr.mono_ts_ns) * 1e-9;
        }
        return true;
    }

    bool readPayload(uint32_t payload_size, std::vector<uint8_t>& buf) {
        buf.resize(payload_size);
        return static_cast<bool>(ifs_.read(reinterpret_cast<char*>(buf.data()), payload_size));
    }

    bool skipPayload(uint32_t payload_size) {
        return static_cast<bool>(ifs_.seekg(static_cast<std::streamoff>(payload_size), std::ios::cur));
    }

    double firstMonoS() const { return first_mono_s_; }

private:
    std::ifstream ifs_;
    double first_mono_s_ = -1.0;
};

} // namespace lidar_core
