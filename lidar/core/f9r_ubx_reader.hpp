#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "l2_raw_reader.hpp"
#include "math3d.hpp"
#include "odm_log_reader.hpp"

namespace lidar_core {

struct F9rRawSample {
    double mono_s = 0.0;
    uint64_t sttag_unwrapped = 0;
    Vec3d gyro_rad_s{};   // Right-hand CoR frame B angular rate [rad/s] (+Z = CCW)
    Vec3d accel_m_s2{};   // Right-hand CoR frame B acceleration [m/s^2] (+Z = up)
    float temp_c = 0.0f;
};

/// Reader & time-aligner for raw u-blox ZED-F9R UBX-ESF-RAW binary logs (*-rx.bin).
class F9rUbxTimeline {
public:
    std::vector<F9rRawSample> samples;
    Vec3d init_gyro_bias_rad_s{};
    double init_pitch_rad = 0.0;
    double init_roll_rad = 0.0;
    bool has_init_calib = false;

    bool loadUbxFile(const std::string& path) {
        samples.clear();
        has_init_calib = false;
        init_gyro_bias_rad_s = {0.0, 0.0, 0.0};
        init_pitch_rad = 0.0;
        init_roll_rad = 0.0;

        std::ifstream ifs(path, std::ios::binary | std::ios::ate);
        if (!ifs.is_open()) return false;
        const std::streamsize fsize = ifs.tellg();
        if (fsize <= 12) return false;
        ifs.seekg(0, std::ios::beg);

        std::vector<uint8_t> buf(static_cast<std::size_t>(fsize));
        if (!ifs.read(reinterpret_cast<char*>(buf.data()), fsize)) return false;

        samples.reserve(static_cast<std::size_t>(fsize / 64));

        bool have_prev_st = false;
        uint32_t prev_st32 = 0;
        uint64_t st_wrap = 0;

        const std::size_t n = buf.size();
        std::size_t i = 0;
        while (i + 8 <= n) {
            if (buf[i] != 0xB5 || buf[i + 1] != 0x62) {
                ++i;
                continue;
            }
            const uint8_t msg_class = buf[i + 2];
            const uint8_t msg_id = buf[i + 3];
            const uint16_t plen = static_cast<uint16_t>(buf[i + 4]) |
                                  (static_cast<uint16_t>(buf[i + 5]) << 8);
            if (plen > 512 || i + 8 + plen > n) {
                i += 2;
                continue;
            }

            uint8_t cka = 0, ckb = 0;
            for (std::size_t k = i + 2; k < i + 6 + plen; ++k) {
                cka = static_cast<uint8_t>(cka + buf[k]);
                ckb = static_cast<uint8_t>(ckb + cka);
            }
            if (cka != buf[i + 6 + plen] || ckb != buf[i + 7 + plen]) {
                i += 2;
                continue;
            }

            if (msg_class == 0x10 && msg_id == 0x03 && plen >= 12) {
                const std::size_t pl_off = i + 6;
                const std::size_t n_items = (plen - 4) / 8;
                double gx = 0.0, gy = 0.0, gz = 0.0;
                double ax = 0.0, ay = 0.0, az = 0.0;
                float temp_c = 0.0f;
                uint32_t last_st = 0;

                for (std::size_t k = 0; k < n_items; ++k) {
                    const std::size_t o = pl_off + 4 + k * 8;
                    const uint32_t d = static_cast<uint32_t>(buf[o]) |
                                       (static_cast<uint32_t>(buf[o + 1]) << 8) |
                                       (static_cast<uint32_t>(buf[o + 2]) << 16) |
                                       (static_cast<uint32_t>(buf[o + 3]) << 24);
                    last_st = static_cast<uint32_t>(buf[o + 4]) |
                              (static_cast<uint32_t>(buf[o + 5]) << 8) |
                              (static_cast<uint32_t>(buf[o + 6]) << 16) |
                              (static_cast<uint32_t>(buf[o + 7]) << 24);
                    int32_t df = static_cast<int32_t>(d & 0x00FFFFFFu);
                    if (df & 0x00800000) df -= (1 << 24);
                    const uint8_t dtype = static_cast<uint8_t>((d >> 24) & 0xFFu);

                    switch (dtype) {
                        case 14: gx = (static_cast<double>(df) / 4096.0) * kDegToRad; break;
                        case 13: gy = (static_cast<double>(df) / 4096.0) * kDegToRad; break;
                        case 5:  gz = (static_cast<double>(df) / 4096.0) * kDegToRad; break;
                        case 16: ax = static_cast<double>(df) / 1024.0; break;
                        case 17: ay = static_cast<double>(df) / 1024.0; break;
                        case 18: az = static_cast<double>(df) / 1024.0; break;
                        case 12: temp_c = static_cast<float>(df) / 100.0f; break;
                        default: break;
                    }
                }

                if (have_prev_st && last_st < prev_st32) {
                    st_wrap += (uint64_t(1) << 32);
                }
                prev_st32 = last_st;
                have_prev_st = true;

                F9rRawSample s{};
                s.sttag_unwrapped = st_wrap + static_cast<uint64_t>(last_st);
                s.gyro_rad_s = {gx, gy, gz};
                s.accel_m_s2 = {ax, ay, az};
                s.temp_c = temp_c;
                s.mono_s = static_cast<double>(samples.size()) * 0.00897756; // Provisional until aligned
                samples.push_back(s);
            }

            i += 8 + plen;
        }

        if (samples.empty()) return false;

        // First ~2.0 s of a service START recording is stationary gyro/mount bias calibration.
        const std::size_t n_cal = std::min<std::size_t>(200, samples.size());
        if (n_cal >= 30) {
            Vec3d g_sum{0.0, 0.0, 0.0};
            Vec3d a_sum{0.0, 0.0, 0.0};
            for (std::size_t k = 0; k < n_cal; ++k) {
                g_sum += samples[k].gyro_rad_s;
                a_sum += samples[k].accel_m_s2;
            }
            Vec3d g_mean = g_sum / static_cast<double>(n_cal);
            double var_gz = 0.0;
            for (std::size_t k = 0; k < n_cal; ++k) {
                double dz = samples[k].gyro_rad_s.z - g_mean.z;
                var_gz += dz * dz;
            }
            double std_gz = std::sqrt(var_gz / static_cast<double>(n_cal));
            if (std_gz < 0.03) {  // < 1.7 deg/s stationary during calibration
                Vec3d a_mean = a_sum / static_cast<double>(n_cal);
                init_gyro_bias_rad_s = g_mean;
                init_roll_rad = std::atan2(a_mean.y, a_mean.z);
                init_pitch_rad = -std::atan2(a_mean.x, std::hypot(a_mean.y, a_mean.z));
                has_init_calib = true;
            }
        }
        return true;
    }

    /// Affine-align UBX-ESF-RAW sample index / sTtag timeline to logger-*.dat GYRO (ts_s)
    /// across multiple motion windows, compensating for ZED-F9R's ~111.39 Hz true ODR and clock skew.
    bool alignToLoggerGyro(const std::vector<LoggerGyroSample>& lg_gyro,
                           double& out_fs_hz,
                           double& out_corr,
                           double& out_max_resid_ms) {
        out_fs_hz = 0.0;
        out_corr = 0.0;
        out_max_resid_ms = 0.0;
        if (samples.size() < 40 || lg_gyro.size() < 20) return false;

        const double t_lg0 = lg_gyro.front().ts_s;
        const double t_lg1 = lg_gyro.back().ts_s;
        const double span_s = t_lg1 - t_lg0;
        if (span_s < 2.0) return false;

        // Helper: linear interpolation of -f9r.gyroZ [deg/s] at fractional sample index x.
        auto interpF9rNegGzDeg = [&](double x) -> double {
            if (x <= 0.0) return -samples.front().gyro_rad_s.z * kRadToDeg;
            const double max_x = static_cast<double>(samples.size() - 1);
            if (x >= max_x) return -samples.back().gyro_rad_s.z * kRadToDeg;
            const std::size_t i0 = static_cast<std::size_t>(x);
            const double a = x - static_cast<double>(i0);
            const double v0 = -samples[i0].gyro_rad_s.z * kRadToDeg;
            const double v1 = -samples[i0 + 1].gyro_rad_s.z * kRadToDeg;
            return v0 + a * (v1 - v0);
        };

        auto evalWindowCorr = [&](const std::vector<double>& rel_t,
                                  const std::vector<double>& wz_zero,
                                  double wz_norm,
                                  double k0,
                                  double fs) -> double {
            const std::size_t m = rel_t.size();
            double sum_s = 0.0;
            // Quick bounds check on endpoints
            if (k0 < 0.0 || (k0 + rel_t.back() * fs) >= static_cast<double>(samples.size() - 1)) {
                return -1.0;
            }
            std::vector<double> vals(m);
            for (std::size_t j = 0; j < m; ++j) {
                double v = interpF9rNegGzDeg(k0 + rel_t[j] * fs);
                vals[j] = v;
                sum_s += v;
            }
            const double mean_s = sum_s / static_cast<double>(m);
            double dot = 0.0, ss = 0.0;
            for (std::size_t j = 0; j < m; ++j) {
                double sv = vals[j] - mean_s;
                dot += sv * wz_zero[j];
                ss += sv * sv;
            }
            if (ss < 1e-9 || wz_norm < 1e-9) return -1.0;
            return dot / (std::sqrt(ss) * wz_norm);
        };

        // Build candidate active windows across the log.
        struct WinData {
            double t0 = 0.0;
            double std_wz = 0.0;
            std::vector<double> rel_t;
            std::vector<double> wz_zero;
            double wz_norm = 0.0;
        };
        std::vector<WinData> active_wins;
        const int max_wins = 8;
        const double win_dur = std::min(40.0, 0.45 * span_s);
        for (int w = 0; w < max_wins; ++w) {
            double frac = (max_wins == 1) ? 0.5 : (0.1 + 0.8 * static_cast<double>(w) / static_cast<double>(max_wins - 1));
            double tc = t_lg0 + frac * span_s;
            double ta = std::max(t_lg0, tc - 0.5 * win_dur);
            double tb = std::min(t_lg1, ta + win_dur);

            std::vector<double> ts_w, wz_w;
            for (const auto& g : lg_gyro) {
                if (g.ts_s >= ta && g.ts_s <= tb) {
                    ts_w.push_back(g.ts_s);
                    wz_w.push_back(g.wz_deg_s);
                }
            }
            if (ts_w.size() < 20) continue;
            double mean_w = 0.0;
            for (double v : wz_w) mean_w += v;
            mean_w /= static_cast<double>(wz_w.size());
            double var_w = 0.0;
            for (double v : wz_w) var_w += (v - mean_w) * (v - mean_w);
            double std_w = std::sqrt(var_w / static_cast<double>(wz_w.size()));
            if (std_w < 1.5) continue;

            WinData wd;
            wd.t0 = ts_w.front();
            wd.std_wz = std_w;
            wd.rel_t.resize(ts_w.size());
            wd.wz_zero.resize(ts_w.size());
            double norm2 = 0.0;
            for (std::size_t j = 0; j < ts_w.size(); ++j) {
                wd.rel_t[j] = ts_w[j] - wd.t0;
                wd.wz_zero[j] = wz_w[j] - mean_w;
                norm2 += wd.wz_zero[j] * wd.wz_zero[j];
            }
            wd.wz_norm = std::sqrt(norm2);
            active_wins.push_back(std::move(wd));
        }

        if (active_wins.empty()) return false;

        // Pick window with strongest turning motion for initial global fs + k0 discovery.
        std::size_t best_w_idx = 0;
        for (std::size_t j = 1; j < active_wins.size(); ++j) {
            if (active_wins[j].std_wz > active_wins[best_w_idx].std_wz) best_w_idx = j;
        }

        std::vector<double> cand_fs = {111.3888, 100.0};
        double fs_est = static_cast<double>(samples.size()) / std::max(1.0, span_s);
        if (fs_est > 80.0 && fs_est < 130.0) cand_fs.push_back(fs_est);

        double best_glob_corr = -1.0;
        double best_glob_fs = cand_fs.front();
        double best_glob_k = 0.0;
        {
            const auto& wd = active_wins[best_w_idx];
            // Subsample window by 2x during coarse global scan for speed.
            std::vector<double> sub_t, sub_w;
            double sub_norm2 = 0.0;
            for (std::size_t j = 0; j < wd.rel_t.size(); j += 2) {
                sub_t.push_back(wd.rel_t[j]);
                sub_w.push_back(wd.wz_zero[j]);
                sub_norm2 += wd.wz_zero[j] * wd.wz_zero[j];
            }
            double sub_norm = std::sqrt(sub_norm2);
            for (double fs : cand_fs) {
                const double k_max = static_cast<double>(samples.size() - 1) - wd.rel_t.back() * fs;
                for (double k = 0.0; k < k_max; k += 5.0) {
                    double c = evalWindowCorr(sub_t, sub_w, sub_norm, k, fs);
                    if (c > best_glob_corr) {
                        best_glob_corr = c;
                        best_glob_fs = fs;
                        best_glob_k = k;
                    }
                }
            }
            // Refine best_glob_k and fine-tune fs if needed
            for (double dk = -8.0; dk <= 8.0; dk += 0.5) {
                double c = evalWindowCorr(wd.rel_t, wd.wz_zero, wd.wz_norm, best_glob_k + dk, best_glob_fs);
                if (c > best_glob_corr) {
                    best_glob_corr = c;
                    best_glob_k += dk;
                }
            }
        }
        if (best_glob_corr < 0.70) return false;

        // Estimate tentative affine origin a0 from anchor window: k_approx(t) = best_glob_k + (t - t_anchor)*best_glob_fs.
        const double t_anchor0 = active_wins[best_w_idx].t0;
        struct Anchor { double t_s; double k_f; double corr; };
        std::vector<Anchor> anchors;
        for (const auto& wd : active_wins) {
            double k_guess = best_glob_k + (wd.t0 - t_anchor0) * best_glob_fs;
            double search_r = std::max(150.0, 0.03 * span_s * best_glob_fs);
            double c_best = -1.0, k_best = k_guess;
            for (double dk = -search_r; dk <= search_r; dk += 2.0) {
                double c = evalWindowCorr(wd.rel_t, wd.wz_zero, wd.wz_norm, k_guess + dk, best_glob_fs);
                if (c > c_best) { c_best = c; k_best = k_guess + dk; }
            }
            double k_coarse = k_best;
            for (double dk = -3.0; dk <= 3.0; dk += 0.05) {
                double c = evalWindowCorr(wd.rel_t, wd.wz_zero, wd.wz_norm, k_coarse + dk, best_glob_fs);
                if (c > c_best) { c_best = c; k_best = k_coarse + dk; }
            }
            if (c_best > 0.85) {
                anchors.push_back({wd.t0, k_best, c_best});
            }
        }

        const uint64_t st0 = samples.front().sttag_unwrapped;
        double slope_s_per_k = 1.0 / best_glob_fs;
        double intercept_t0 = t_anchor0 - best_glob_k * slope_s_per_k;

        if (anchors.size() >= 2) {
            double mean_k = 0.0, mean_t = 0.0, mean_corr = 0.0;
            for (const auto& a : anchors) {
                mean_k += a.k_f;
                mean_t += a.t_s;
                mean_corr += a.corr;
            }
            mean_k /= static_cast<double>(anchors.size());
            mean_t /= static_cast<double>(anchors.size());
            mean_corr /= static_cast<double>(anchors.size());

            double skk = 0.0, skt = 0.0;
            for (const auto& a : anchors) {
                double dk = a.k_f - mean_k;
                double dt = a.t_s - mean_t;
                skk += dk * dk;
                skt += dk * dt;
            }
            if (skk > 100.0) {
                slope_s_per_k = skt / skk;
                intercept_t0 = mean_t - slope_s_per_k * mean_k;
            }
            out_corr = mean_corr;
            double max_r = 0.0;
            for (const auto& a : anchors) {
                double r_ms = std::fabs(a.t_s - (intercept_t0 + slope_s_per_k * a.k_f)) * 1000.0;
                max_r = std::max(max_r, r_ms);
            }
            out_max_resid_ms = max_r;
        } else if (anchors.size() == 1) {
            intercept_t0 = anchors[0].t_s - anchors[0].k_f * slope_s_per_k;
            out_corr = anchors[0].corr;
            out_max_resid_ms = 0.0;
        } else {
            return false;
        }

        out_fs_hz = 1.0 / slope_s_per_k;

        // Map using unwrapped sTtag proportionality so any hypothetical dropped UBX frame keeps exact time.
        const double st_span = static_cast<double>(samples.back().sttag_unwrapped - st0);
        const double mean_st_per_sample = (samples.size() > 1 && st_span > 0.0)
                                              ? (st_span / static_cast<double>(samples.size() - 1))
                                              : 384.0;
        const double s_per_tick = slope_s_per_k / std::max(1.0, mean_st_per_sample);
        for (auto& s : samples) {
            s.mono_s = intercept_t0 + static_cast<double>(s.sttag_unwrapped - st0) * s_per_tick;
        }
        return true;
    }

    L2ImuSample toL2ImuSample(std::size_t idx) const {
        const auto& s = samples[idx];
        L2ImuSample out{};
        out.mono_s = s.mono_s;
        out.q = Quatd{};
        out.gyro_L = s.gyro_rad_s;
        out.accel_L = s.accel_m_s2;
        return out;
    }
};

} // namespace lidar_core
