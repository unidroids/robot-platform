#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>
#include <cmath>
#include <string>
#include <utility>
#include <algorithm>
#include <Eigen/Dense>

#include "unitree_lidar_utilities.h"  // PointCloudUnitree

// Ring buffer transformovaných LiDAR bodů (po aplikaci T_CL a ignore-boxu).
// Drží data v centimetrech (stejně jako původní LidarPointProcessing).
class LidarPointBuffer {
public:
    struct Sample {
        float x;
        float y;
        float z;
        float intensity;
        double ftime;
        double rtime;
        std::uint32_t ring;
    };

    // Pevný geometrický obrys šasi robota v kalibrovaném rámci LiDARu C [v metrech]:
    // LiDAR je 22 cm před CoR, čumák 40 cm před CoR (+18 cm + 5 cm rezerva = +0.23 m),
    // zadní hrana -0.70 m, šířka šasi 60 cm (±30 cm + 5 cm rezerva = ±0.35 m).
    struct Mask {
        float front_x =  0.23f;
        float x_min   = -0.70f;
        float y_min   = -0.35f;
        float y_max   =  0.35f;
        bool  enabled = true;

        // Horní ochranný půlkruh před/nad LiDARem v kalibrovaném rámci C [v metrech]:
        bool  upper_enabled = true;
        float upper_front_x =  0.51f; // CoR 0.88 m - 0.37 m
        float upper_y_min   = -0.22f;
        float upper_y_max   =  0.22f;
        float upper_z_min   =  1.05f;
        float upper_z_max   =  1.42f;
    };

    struct IncrementalResult {
        std::size_t count = 0;
        bool overflow = false;
        double min_time = 0.0;
        double max_time = 0.0;
    };

    static constexpr std::size_t kCapacity = 1u << 16; // 65536 bodů

    explicit LidarPointBuffer(std::string base_dir = "/data/robot/lidar") {
        (void)base_dir;
    }

    void setCalibrationAvailable(bool enabled) { has_calibration_ = enabled; }
    void setMask(const Mask &mask) { mask_ = mask; mask_.enabled = true; }
    void clear() { head_ = 0; size_ = 0; total_written_.store(0, std::memory_order_relaxed); }

    std::size_t size() const noexcept { return size_; }
    uint64_t totalWritten() const noexcept { return total_written_.load(std::memory_order_acquire); }

    // Inkrementální vyčtení nových vzorků od last_seq (pokud je méně než min_count, kurzor last_seq neposouvá a body nezahazuje)
    IncrementalResult getNewSamples(uint64_t &last_seq, std::vector<Sample> &out, std::size_t min_count = 1) const
    {
        IncrementalResult res{};
        uint64_t current_seq = total_written_.load(std::memory_order_acquire);
        if (current_seq <= last_seq) {
            out.clear();
            return res;
        }

        uint64_t available = current_seq - last_seq;
        if (available < min_count && available <= kCapacity) {
            out.clear();
            res.count = available;
            return res;
        }
        if (available > kCapacity) {
            res.overflow = true;
            last_seq = current_seq - kCapacity;
            available = kCapacity;
        }

        out.resize(available);
        for (uint64_t i = 0; i < available; ++i) {
            uint64_t idx = (last_seq + i) % kCapacity;
            out[i] = buffer_[idx];
            double t = out[i].ftime + out[i].rtime;
            if (i == 0 || t < res.min_time) res.min_time = t;
            if (i == 0 || t > res.max_time) res.max_time = t;
        }

        last_seq = current_seq;
        res.count = available;
        return res;
    }

    // Transformuje cloud do rámce C, přeškáluje na cm, aplikuje masku a ukládá do ring bufferu.
    // T_CL musí být 4x4 homogenní matice v metrech.
    void pushCloud(const unilidar_sdk2::PointCloudUnitree &cloud_L,
                   const Eigen::Matrix4f &T_CL)
    {
        const Eigen::Matrix4f T_proc = processingTransform(T_CL);

        const double base_stamp = cloud_L.stamp;  // absolutní čas začátku scanu
        Eigen::Vector4f p(0.0f, 0.0f, 0.0f, 1.0f);

        for (const auto &pt : cloud_L.points) {
            p << pt.x, pt.y, pt.z, 1.0f;
            const Eigen::Vector4f q4 = T_proc * p;
            const Eigen::Vector3f q  = q4.head<3>();

            if (ignoreBox(q.x(), q.y(), q.z())) {
                continue;
            }

            Sample s{};
            s.x = q.x();
            s.y = q.y();
            s.z = q.z();
            s.intensity = pt.intensity;
            s.ftime = base_stamp;
            s.rtime = static_cast<double>(pt.time);
            s.ring  = pt.ring;

            pushSample(s);
        }
    }

    std::vector<Sample> snapshot() const
    {
        std::vector<Sample> out;
        const std::size_t N = (size_ < kCapacity) ? size_ : kCapacity;
        out.reserve(N);
        for (std::size_t i = 0; i < N; ++i) {
            out.push_back(buffer_[i]);
        }
        return out;
    }

private:
    // Výchozí transformace, pokud není kalibrace k dispozici.
    static const Eigen::Matrix4f &defaultTransformMatrix()
    {
        static const Eigen::Matrix4f M = [] {
            const float deg  = static_cast<float>(M_PI) / 180.0f;
            const float th_z = -25.5f * deg;
            const float th_y = -47.5f * deg;

            Eigen::Matrix4f Rz;
            Rz <<  std::cos(th_z),  std::sin(th_z), 0, 0,
                  -std::sin(th_z),  std::cos(th_z), 0, 0,
                                 0,             0, 1, 0,
                                 0,             0, 0, 1;

            Eigen::Matrix4f Ry;
            Ry <<  std::cos(th_y), 0, -std::sin(th_y), 0,
                                 0, 1,              0, 0,
                   std::sin(th_y), 0,  std::cos(th_y), 0,
                                 0, 0,              0, 1;

            // Rotace o 180° kolem osy X (shodně s kalibrací R_CL)
            Eigen::Matrix4f Rx_pi = Eigen::Matrix4f::Identity();
            Rx_pi(1,1) = -1.0f;
            Rx_pi(2,2) = -1.0f;

            Eigen::Matrix4f Ms = Eigen::Matrix4f::Identity();
            Ms(0,0) = Ms(1,1) = Ms(2,2) = 100.0f;   // m → cm

            Eigen::Matrix4f Tx = Ms * Rx_pi * Ry * Rz;
            return Tx;
        }();
        return M;
    }

    // Vrátí transformaci pro zpracování (Ms*T_CL pokud kalibrace, jinak default).
    Eigen::Matrix4f processingTransform(const Eigen::Matrix4f &T_CL) const
    {
        if (has_calibration_) {
            Eigen::Matrix4f Ms = Eigen::Matrix4f::Identity();
            Ms(0,0) = Ms(1,1) = Ms(2,2) = 100.0f;   // m → cm
            return Ms * T_CL;
        }
        return defaultTransformMatrix();
    }

    bool ignoreBox(float x_cm, float y_cm, float z_cm) const
    {
        if (!mask_.enabled) {
            return (y_cm >= -35.0f && y_cm <=  35.0f &&
                    x_cm <=  23.0f && x_cm >= -70.0f);
        }

        const float x = x_cm / 100.0f;  // zpět do metrů
        const float y = y_cm / 100.0f;
        const float z = z_cm / 100.0f;

        if (x >= mask_.x_min && x <= mask_.front_x &&
            y >= mask_.y_min && y <= mask_.y_max) {
            return true;
        }
        if (mask_.upper_enabled &&
            x >= mask_.x_min && x <= mask_.upper_front_x &&
            y >= mask_.upper_y_min && y <= mask_.upper_y_max &&
            z >= mask_.upper_z_min && z <= mask_.upper_z_max) {
            return true;
        }
        return false;
    }

    void pushSample(const Sample &s)
    {
        buffer_[static_cast<std::size_t>(head_)] = s;

        ++head_;

        if (size_ < kCapacity) {
            ++size_;
        }
        total_written_.fetch_add(1, std::memory_order_release);
    }

    Mask mask_{};
    bool has_calibration_{false};

    std::array<Sample, kCapacity> buffer_{};
    std::uint16_t head_{0};
    std::size_t   size_{0};
    std::atomic<uint64_t> total_written_{0};
};
