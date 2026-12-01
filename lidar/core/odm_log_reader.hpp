#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "math3d.hpp"

namespace lidar_core {

struct OdmSample {
    double mono_s = 0.0;
    double v_axle_m_s = 0.0;  // Corrected with 1.05 scale factor, in m/s.
    int64_t left_steps = 0;
    int64_t right_steps = 0;
    bool is_stationary = true;
};

struct FusionGtSample {
    double mono_s = 0.0;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double enu_x_m = 0.0;   // East [m] relative to first valid RTK origin.
    double enu_y_m = 0.0;   // North [m] relative to first valid RTK origin.
    double heading_deg = 0.0;
    double speed_m_s = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double gyro_z_deg_s = 0.0;
    double hAcc_mm = 99999.0;
    bool is_stationary = false;
    bool is_rtk = false;
    bool is_dr = false;
};

struct LoggerGyroSample {
    double mono_s = 0.0;
    double ts_s = 0.0;
    double wz_deg_s = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
};

namespace detail {

inline bool extractJsonDouble(const std::string& json, const char* key, double& out) {
    std::string needle = std::string("\"") + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
    if (pos >= json.size() || json[pos] == 'n' || json[pos] == 't' || json[pos] == 'f') return false;
    const char* start = json.c_str() + pos;
    char* end = nullptr;
    double val = std::strtod(start, &end);
    if (end == start || !std::isfinite(val)) return false;
    out = val;
    return true;
}

inline bool extractJsonInt64(const std::string& json, const char* key, int64_t& out) {
    std::string needle = std::string("\"") + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
    if (pos >= json.size()) return false;
    const char* start = json.c_str() + pos;
    char* end = nullptr;
    long long val = std::strtoll(start, &end, 10);
    if (end == start) return false;
    out = static_cast<int64_t>(val);
    return true;
}

inline bool extractJsonBool(const std::string& json, const char* key, bool& out) {
    std::string needle = std::string("\"") + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
    if (json.compare(pos, 4, "true") == 0) { out = true; return true; }
    if (json.compare(pos, 5, "false") == 0) { out = false; return true; }
    return false;
}

inline bool extractJsonString(const std::string& json, const char* key, std::string& out) {
    std::string needle = std::string("\"") + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
    if (pos >= json.size() || json[pos] != '"') return false;
    ++pos;
    std::size_t end_q = json.find('"', pos);
    if (end_q == std::string::npos) return false;
    out = json.substr(pos, end_q - pos);
    return true;
}

} // namespace detail

/// Holds ODM odometry timeline and optional FUSION RTK ground-truth + GYRO from logger-*.dat.
class OdmLogTimeline {
public:
    static constexpr double kOdmScaleFactor = 1.05;

    double base_time_s = 0.0;
    std::vector<OdmSample> odm;
    std::vector<FusionGtSample> fusion;
    std::vector<LoggerGyroSample> gyro;

    bool has_origin = false;
    double origin_lat_deg = 0.0;
    double origin_lon_deg = 0.0;

    bool loadLoggerFile(const std::string& path,
                        double min_mono_s = 0.0,
                        double max_mono_s = 1e18,
                        bool load_full_gyro = false) {
        std::ifstream ifs(path);
        if (!ifs.is_open()) return false;

        odm.clear();
        fusion.clear();
        gyro.clear();
        has_origin = false;

        std::string line;
        if (!std::getline(ifs, line)) return false;
        if (line.rfind("BASE_TIME:", 0) == 0) {
            const char* p = line.c_str() + 10;
            char* end = nullptr;
            base_time_s = std::strtod(p, &end);
        }

        bool have_prev_steps = false;
        int64_t prev_l = 0, prev_r = 0;
        double last_change_s = -1.0;

        while (std::getline(ifs, line)) {
            if (line.empty()) continue;
            std::size_t sp1 = line.find(' ');
            if (sp1 == std::string::npos) continue;
            std::size_t sp2 = line.find(' ', sp1 + 1);
            if (sp2 == std::string::npos) continue;
            std::size_t sp3 = line.find(' ', sp2 + 1);
            if (sp3 == std::string::npos) continue;

            double offset_s = std::strtod(line.c_str(), nullptr);
            double mono_s = base_time_s + offset_s;
            if (!load_full_gyro && mono_s > max_mono_s) break;

            bool in_window = (mono_s >= min_mono_s && mono_s <= max_mono_s);
            if (!in_window && !load_full_gyro) continue;

            std::string endpoint = line.substr(sp1 + 1, sp2 - sp1 - 1);
            std::string topic = line.substr(sp2 + 1, sp3 - sp2 - 1);

            if ((in_window || load_full_gyro) &&
                endpoint == "ipc:///tmp/robot-gnss-imu" && topic == "GYRO") {
                std::string json = line.substr(sp3 + 1);
                LoggerGyroSample gs{};
                gs.mono_s = mono_s;
                gs.ts_s = mono_s;
                double ts_val = 0.0;
                if (detail::extractJsonDouble(json, "ts", ts_val) && ts_val > 0.0) {
                    gs.ts_s = ts_val;
                }
                if (detail::extractJsonDouble(json, "wz", gs.wz_deg_s)) {
                    detail::extractJsonDouble(json, "pitch", gs.pitch_deg);
                    detail::extractJsonDouble(json, "roll", gs.roll_deg);
                    gyro.push_back(gs);
                }
                continue;
            }

            if (!in_window) continue;

            if (endpoint == "ipc:///tmp/robot-drive" && topic == "ODM") {
                std::string json = line.substr(sp3 + 1);
                double lspd = 0.0, rspd = 0.0;
                int64_t lsteps = 0, rsteps = 0;
                if (!detail::extractJsonDouble(json, "left_speed", lspd) ||
                    !detail::extractJsonDouble(json, "right_speed", rspd)) {
                    continue;
                }
                detail::extractJsonInt64(json, "left_steps", lsteps);
                detail::extractJsonInt64(json, "right_steps", rsteps);
                int64_t host_ns = 0;
                if (detail::extractJsonInt64(json, "host_mono_ns", host_ns) && host_ns > 0) {
                    mono_s = static_cast<double>(host_ns) * 1e-9;
                }

                // Hoverboard ODM speeds are in mm/s, scaled by 1.05 empirical factor.
                double v_axle = ((lspd + rspd) * 0.5) / (kOdmScaleFactor * 1000.0);
                bool stationary = false;
                if (have_prev_steps) {
                    if (lsteps != prev_l || rsteps != prev_r || std::fabs(v_axle) > 0.020) {
                        last_change_s = mono_s;
                        stationary = false;
                    } else {
                        stationary = (mono_s - last_change_s >= 0.080) && (std::fabs(v_axle) < 0.020);
                    }
                } else {
                    last_change_s = mono_s;
                    stationary = (std::fabs(v_axle) < 0.020);
                    have_prev_steps = true;
                }
                prev_l = lsteps;
                prev_r = rsteps;
                if (stationary) v_axle = 0.0;

                odm.push_back({mono_s, v_axle, lsteps, rsteps, stationary});
            } else if (endpoint == "ipc:///tmp/robot-fusion" && topic == "SOLUTION") {
                std::string json = line.substr(sp3 + 1);
                FusionGtSample fs{};
                fs.mono_s = mono_s;
                if (!detail::extractJsonDouble(json, "lat", fs.lat_deg) ||
                    !detail::extractJsonDouble(json, "lon", fs.lon_deg)) {
                    continue;
                }
                detail::extractJsonDouble(json, "heading", fs.heading_deg);
                double spd_mm_s = 0.0;
                if (detail::extractJsonDouble(json, "speed", spd_mm_s)) {
                    fs.speed_m_s = spd_mm_s / 1000.0;
                }
                detail::extractJsonDouble(json, "pitch", fs.pitch_deg);
                detail::extractJsonDouble(json, "roll", fs.roll_deg);
                detail::extractJsonDouble(json, "gyroZ", fs.gyro_z_deg_s);
                detail::extractJsonDouble(json, "hAcc", fs.hAcc_mm);
                detail::extractJsonBool(json, "is_stationary", fs.is_stationary);
                std::string gps_sol, bestnav_pt;
                detail::extractJsonString(json, "gpsSol", gps_sol);
                detail::extractJsonString(json, "bestnav_pos_type", bestnav_pt);
                fs.is_dr = (gps_sol.find("DEAD") != std::string::npos) ||
                           (bestnav_pt.find("DEAD") != std::string::npos);
                fs.is_rtk = (!fs.is_dr && fs.hAcc_mm < 50.0 &&
                             (bestnav_pt.empty() || bestnav_pt == "NARROW_INT" || gps_sol == "NARROW_INT"));

                if (fs.lat_deg != 0.0 && fs.lon_deg != 0.0) {
                    if (!has_origin) {
                        origin_lat_deg = fs.lat_deg;
                        origin_lon_deg = fs.lon_deg;
                        has_origin = true;
                    }
                    const double meters_per_deg_lat = 111132.954;
                    const double meters_per_deg_lon = 111319.491 * std::cos(origin_lat_deg * kDegToRad);
                    fs.enu_x_m = (fs.lon_deg - origin_lon_deg) * meters_per_deg_lon;
                    fs.enu_y_m = (fs.lat_deg - origin_lat_deg) * meters_per_deg_lat;
                    fusion.push_back(fs);
                }
            }
        }
        return !odm.empty() || !fusion.empty();
    }

    bool interpolateOdm(double mono_s, double& v_axle_out, bool& stationary_out) const {
        if (odm.empty()) return false;
        auto it = std::lower_bound(
            odm.begin(), odm.end(), mono_s,
            [](const OdmSample& s, double t) { return s.mono_s < t; });
        if (it == odm.begin()) {
            if (std::fabs(it->mono_s - mono_s) > 0.30) return false;
            v_axle_out = it->v_axle_m_s;
            stationary_out = it->is_stationary;
            return true;
        }
        if (it == odm.end()) {
            const auto& back = odm.back();
            if (std::fabs(mono_s - back.mono_s) > 0.30) return false;
            v_axle_out = back.v_axle_m_s;
            stationary_out = back.is_stationary;
            return true;
        }
        const auto& b = *it;
        const auto& a = *(it - 1);
        double dt = b.mono_s - a.mono_s;
        if (dt > 0.50 || dt <= 1e-9) {
            v_axle_out = (std::fabs(mono_s - a.mono_s) <= std::fabs(b.mono_s - mono_s))
                             ? a.v_axle_m_s : b.v_axle_m_s;
            stationary_out = a.is_stationary && b.is_stationary;
            return true;
        }
        double alpha = std::clamp((mono_s - a.mono_s) / dt, 0.0, 1.0);
        v_axle_out = a.v_axle_m_s + alpha * (b.v_axle_m_s - a.v_axle_m_s);
        stationary_out = a.is_stationary && b.is_stationary;
        return true;
    }

    bool interpolateFusion(double mono_s, FusionGtSample& out) const {
        if (fusion.empty()) return false;
        auto it = std::lower_bound(
            fusion.begin(), fusion.end(), mono_s,
            [](const FusionGtSample& s, double t) { return s.mono_s < t; });
        if (it == fusion.begin()) {
            if (std::fabs(it->mono_s - mono_s) > 0.50) return false;
            out = *it;
            return true;
        }
        if (it == fusion.end()) {
            if (std::fabs(mono_s - fusion.back().mono_s) > 0.50) return false;
            out = fusion.back();
            return true;
        }
        const auto& b = *it;
        const auto& a = *(it - 1);
        double dt = b.mono_s - a.mono_s;
        if (dt <= 1e-9 || dt > 1.0) {
            out = (std::fabs(mono_s - a.mono_s) < std::fabs(b.mono_s - mono_s)) ? a : b;
            return std::min(std::fabs(mono_s - a.mono_s), std::fabs(b.mono_s - mono_s)) <= 0.50;
        }
        double alpha = std::clamp((mono_s - a.mono_s) / dt, 0.0, 1.0);
        out = a;
        out.mono_s = mono_s;
        out.enu_x_m = a.enu_x_m + alpha * (b.enu_x_m - a.enu_x_m);
        out.enu_y_m = a.enu_y_m + alpha * (b.enu_y_m - a.enu_y_m);
        out.speed_m_s = a.speed_m_s + alpha * (b.speed_m_s - a.speed_m_s);
        out.pitch_deg = a.pitch_deg + alpha * (b.pitch_deg - a.pitch_deg);
        out.roll_deg = a.roll_deg + alpha * (b.roll_deg - a.roll_deg);
        out.hAcc_mm = std::max(a.hAcc_mm, b.hAcc_mm);
        out.is_dr = a.is_dr || b.is_dr;
        out.is_rtk = a.is_rtk && b.is_rtk;
        double dh = std::fmod(b.heading_deg - a.heading_deg + 540.0, 360.0) - 180.0;
        out.heading_deg = std::fmod(a.heading_deg + alpha * dh + 360.0, 360.0);
        return true;
    }
};

} // namespace lidar_core
