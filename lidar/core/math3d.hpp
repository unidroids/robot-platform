#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace lidar_core {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3d() = default;
    Vec3d(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3d operator+(const Vec3d& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3d operator-(const Vec3d& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3d operator-() const { return {-x, -y, -z}; }
    Vec3d operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3d operator/(double s) const { return {x / s, y / s, z / s}; }
    Vec3d& operator+=(const Vec3d& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3d& operator-=(const Vec3d& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3d& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }

    double dot(const Vec3d& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3d cross(const Vec3d& o) const {
        return {
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        };
    }
    double norm2() const { return x * x + y * y + z * z; }
    double norm() const { return std::sqrt(norm2()); }
    Vec3d normalized() const {
        double n = norm();
        return (n > 1e-12) ? (*this / n) : Vec3d{0.0, 0.0, 0.0};
    }
};

inline Vec3d operator*(double s, const Vec3d& v) { return v * s; }

struct Mat3d {
    // Row-major 3x3 matrix.
    std::array<double, 9> m{{1,0,0, 0,1,0, 0,0,1}};

    static Mat3d identity() { return Mat3d{}; }
    static Mat3d zeros() {
        Mat3d r;
        r.m.fill(0.0);
        return r;
    }

    double& operator()(int r, int c) { return m[static_cast<std::size_t>(r * 3 + c)]; }
    double operator()(int r, int c) const { return m[static_cast<std::size_t>(r * 3 + c)]; }

    Vec3d operator*(const Vec3d& v) const {
        return {
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z
        };
    }

    Mat3d operator*(const Mat3d& o) const {
        Mat3d r = zeros();
        for (int i = 0; i < 3; ++i) {
            for (int k = 0; k < 3; ++k) {
                double aik = (*this)(i, k);
                for (int j = 0; j < 3; ++j) {
                    r(i, j) += aik * o(k, j);
                }
            }
        }
        return r;
    }

    Mat3d operator+(const Mat3d& o) const {
        Mat3d r;
        for (std::size_t i = 0; i < 9; ++i) r.m[i] = m[i] + o.m[i];
        return r;
    }

    Mat3d operator-(const Mat3d& o) const {
        Mat3d r;
        for (std::size_t i = 0; i < 9; ++i) r.m[i] = m[i] - o.m[i];
        return r;
    }

    Mat3d operator*(double s) const {
        Mat3d r;
        for (std::size_t i = 0; i < 9; ++i) r.m[i] = m[i] * s;
        return r;
    }

    Mat3d transpose() const {
        Mat3d r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r(i, j) = (*this)(j, i);
        return r;
    }

    double trace() const { return m[0] + m[4] + m[8]; }

    static Mat3d skew(const Vec3d& v) {
        Mat3d s;
        s.m = {
             0.0, -v.z,  v.y,
             v.z,  0.0, -v.x,
            -v.y,  v.x,  0.0
        };
        return s;
    }

    static Mat3d outer(const Vec3d& a, const Vec3d& b) {
        Mat3d r;
        r.m = {
            a.x * b.x, a.x * b.y, a.x * b.z,
            a.y * b.x, a.y * b.y, a.y * b.z,
            a.z * b.x, a.z * b.y, a.z * b.z
        };
        return r;
    }
};

struct Quatd {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Quatd normalized() const {
        double n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-12) return Quatd{};
        return {w / n, x / n, y / n, z / n};
    }

    Mat3d toMat3() const {
        Quatd q = normalized();
        double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
        double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
        double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
        Mat3d R;
        R.m = {
            1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
            2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
            2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)
        };
        return R;
    }
};

/// Exponential map so(3) -> SO(3) via Rodrigues formula.
inline Mat3d expSO3(const Vec3d& w) {
    double theta2 = w.norm2();
    Mat3d K = Mat3d::skew(w);
    if (theta2 < 1e-16) {
        // Small-angle 2nd-order expansion: I + K + 0.5*K^2.
        return Mat3d::identity() + K + (K * K) * 0.5;
    }
    double theta = std::sqrt(theta2);
    double inv_t = 1.0 / theta;
    double s = std::sin(theta) * inv_t;
    double c = (1.0 - std::cos(theta)) * (inv_t * inv_t);
    return Mat3d::identity() + K * s + (K * K) * c;
}

/// Logarithm map SO(3) -> so(3).
inline Vec3d logSO3(const Mat3d& R) {
    double tr = std::clamp((R.trace() - 1.0) * 0.5, -1.0, 1.0);
    double theta = std::acos(tr);
    if (theta < 1e-7) {
        return {
            0.5 * (R(2, 1) - R(1, 2)),
            0.5 * (R(0, 2) - R(2, 0)),
            0.5 * (R(1, 0) - R(0, 1))
        };
    }
    if (kPi - theta < 1e-5) {
        // Near 180 deg: extract axis from largest diagonal entry.
        Vec3d axis;
        if (R(0, 0) >= R(1, 1) && R(0, 0) >= R(2, 2)) {
            axis.x = std::sqrt(std::max(0.0, (R(0, 0) + 1.0) * 0.5));
            axis.y = (axis.x > 1e-9) ? R(0, 1) / (2.0 * axis.x) : 0.0;
            axis.z = (axis.x > 1e-9) ? R(0, 2) / (2.0 * axis.x) : 0.0;
        } else if (R(1, 1) >= R(2, 2)) {
            axis.y = std::sqrt(std::max(0.0, (R(1, 1) + 1.0) * 0.5));
            axis.x = (axis.y > 1e-9) ? R(0, 1) / (2.0 * axis.y) : 0.0;
            axis.z = (axis.y > 1e-9) ? R(1, 2) / (2.0 * axis.y) : 0.0;
        } else {
            axis.z = std::sqrt(std::max(0.0, (R(2, 2) + 1.0) * 0.5));
            axis.x = (axis.z > 1e-9) ? R(0, 2) / (2.0 * axis.z) : 0.0;
            axis.y = (axis.z > 1e-9) ? R(1, 2) / (2.0 * axis.z) : 0.0;
        }
        return axis.normalized() * theta;
    }
    double factor = theta / (2.0 * std::sin(theta));
    return {
        factor * (R(2, 1) - R(1, 2)),
        factor * (R(0, 2) - R(2, 0)),
        factor * (R(1, 0) - R(0, 1))
    };
}

/// Euler ZYX (yaw-pitch-roll) from rotation matrix (right-handed, +Z up, +X forward, +Y left).
inline void mat3ToRPY(const Mat3d& R, double& roll_rad, double& pitch_rad, double& yaw_rad) {
    double sy = -std::clamp(R(2, 0), -1.0, 1.0);
    pitch_rad = std::asin(sy);
    if (std::fabs(std::cos(pitch_rad)) > 1e-6) {
        roll_rad = std::atan2(R(2, 1), R(2, 2));
        yaw_rad = std::atan2(R(1, 0), R(0, 0));
    } else {
        roll_rad = std::atan2(-R(1, 2), R(1, 1));
        yaw_rad = 0.0;
    }
}

/// Build rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll).
inline Mat3d rpyToMat3(double roll_rad, double pitch_rad, double yaw_rad) {
    double cr = std::cos(roll_rad), sr = std::sin(roll_rad);
    double cp = std::cos(pitch_rad), sp = std::sin(pitch_rad);
    double cy = std::cos(yaw_rad), sy = std::sin(yaw_rad);
    Mat3d R;
    R.m = {
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp,     cp * sr,                cp * cr
    };
    return R;
}

using Vec6d = std::array<double, 6>;

inline Vec6d operator*(const Vec6d& v, double s) {
    return {v[0] * s, v[1] * s, v[2] * s, v[3] * s, v[4] * s, v[5] * s};
}

struct Mat6d {
    std::array<double, 36> m{};

    static Mat6d zeros() { return Mat6d{}; }
    static Mat6d identity() {
        Mat6d r;
        for (int i = 0; i < 6; ++i) r(i, i) = 1.0;
        return r;
    }

    double& operator()(int r, int c) { return m[static_cast<std::size_t>(r * 6 + c)]; }
    double operator()(int r, int c) const { return m[static_cast<std::size_t>(r * 6 + c)]; }
};

struct SE3d {
    Mat3d R = Mat3d::identity();
    Vec3d t{0.0, 0.0, 0.0};

    static SE3d identity() { return SE3d{}; }

    Vec3d transformPoint(const Vec3d& p) const { return R * p + t; }
    Vec3d transformVector(const Vec3d& v) const { return R * v; }

    SE3d operator*(const SE3d& o) const {
        return {R * o.R, R * o.t + t};
    }

    SE3d inverse() const {
        Mat3d Rt = R.transpose();
        return {Rt, -(Rt * t)};
    }
};

/// Exponential map se(3) -> SE(3) for twist xi = [v(0..2), w(3..5)].
inline SE3d expSE3(const Vec6d& xi) {
    Vec3d v{xi[0], xi[1], xi[2]};
    Vec3d w{xi[3], xi[4], xi[5]};
    double theta2 = w.norm2();
    Mat3d K = Mat3d::skew(w);
    Mat3d K2 = K * K;
    Mat3d R;
    Mat3d V;
    if (theta2 < 1e-16) {
        R = Mat3d::identity() + K + K2 * 0.5;
        V = Mat3d::identity() + K * 0.5 + K2 * (1.0 / 6.0);
    } else {
        double theta = std::sqrt(theta2);
        double st = std::sin(theta);
        double ct = std::cos(theta);
        double a = st / theta;
        double b = (1.0 - ct) / theta2;
        double c = (theta - st) / (theta2 * theta);
        R = Mat3d::identity() + K * a + K2 * b;
        V = Mat3d::identity() + K * b + K2 * c;
    }
    return {R, V * v};
}

/// Logarithm map SE(3) -> se(3), twist [v, w].
inline Vec6d logSE3(const SE3d& T) {
    Vec3d w = logSO3(T.R);
    double theta2 = w.norm2();
    Mat3d K = Mat3d::skew(w);
    Mat3d V_inv;
    if (theta2 < 1e-12) {
        V_inv = Mat3d::identity() - K * 0.5 + (K * K) * (1.0 / 12.0);
    } else {
        double theta = std::sqrt(theta2);
        double half_cot = 0.5 * theta / std::tan(0.5 * theta);
        double factor = (1.0 - half_cot) / theta2;
        V_inv = Mat3d::identity() - K * 0.5 + (K * K) * factor;
    }
    Vec3d v = V_inv * T.t;
    return {v.x, v.y, v.z, w.x, w.y, w.z};
}

/// Symmetric Jacobi eigensolver for NxN matrix (row-major). Sorts eigenvalues ascending.
template <int N>
inline void symmetricJacobiEigen(std::array<double, N * N> A,
                                 std::array<double, N>& evals,
                                 std::array<double, N * N>& evecs,
                                 int max_sweeps = 50) {
    evecs.fill(0.0);
    for (int i = 0; i < N; ++i) evecs[i * N + i] = 1.0;

    for (int sweep = 0; sweep < max_sweeps; ++sweep) {
        double max_off = 0.0;
        int p = 0, q = 1;
        for (int i = 0; i < N; ++i) {
            for (int j = i + 1; j < N; ++j) {
                double val = std::fabs(A[i * N + j]);
                if (val > max_off) {
                    max_off = val;
                    p = i;
                    q = j;
                }
            }
        }
        if (max_off < 1e-12) break;

        double app = A[p * N + p];
        double aqq = A[q * N + q];
        double apq = A[p * N + q];
        double tau = (aqq - app) / (2.0 * apq);
        double t = (tau >= 0.0)
            ? 1.0 / (tau + std::sqrt(1.0 + tau * tau))
            : -1.0 / (-tau + std::sqrt(1.0 + tau * tau));
        double c = 1.0 / std::sqrt(1.0 + t * t);
        double s = t * c;

        A[p * N + p] = app - t * apq;
        A[q * N + q] = aqq + t * apq;
        A[p * N + q] = 0.0;
        A[q * N + p] = 0.0;

        for (int r = 0; r < N; ++r) {
            if (r == p || r == q) continue;
            double arp = A[r * N + p];
            double arq = A[r * N + q];
            A[r * N + p] = A[p * N + r] = c * arp - s * arq;
            A[r * N + q] = A[q * N + r] = s * arp + c * arq;
        }
        for (int r = 0; r < N; ++r) {
            double vrp = evecs[r * N + p];
            double vrq = evecs[r * N + q];
            evecs[r * N + p] = c * vrp - s * vrq;
            evecs[r * N + q] = s * vrp + c * vrq;
        }
    }

    for (int i = 0; i < N; ++i) evals[i] = A[i * N + i];

    // Simple selection sort ascending so evals[0] is smallest.
    for (int i = 0; i < N - 1; ++i) {
        int min_idx = i;
        for (int j = i + 1; j < N; ++j) {
            if (evals[j] < evals[min_idx]) min_idx = j;
        }
        if (min_idx != i) {
            std::swap(evals[i], evals[min_idx]);
            for (int r = 0; r < N; ++r) {
                std::swap(evecs[r * N + i], evecs[r * N + min_idx]);
            }
        }
    }
}

/// Solve linear system A * x = rhs via Gaussian elimination with partial pivoting.
inline bool solveLinear6x6(Mat6d A, Vec6d rhs, Vec6d& x) {
    for (int col = 0; col < 6; ++col) {
        int piv = col;
        double max_v = std::fabs(A(col, col));
        for (int r = col + 1; r < 6; ++r) {
            double v = std::fabs(A(r, col));
            if (v > max_v) {
                max_v = v;
                piv = r;
            }
        }
        if (max_v < 1e-12) return false;
        if (piv != col) {
            for (int c = col; c < 6; ++c) std::swap(A(col, c), A(piv, c));
            std::swap(rhs[col], rhs[piv]);
        }
        double inv_diag = 1.0 / A(col, col);
        for (int r = col + 1; r < 6; ++r) {
            double f = A(r, col) * inv_diag;
            if (f == 0.0) continue;
            for (int c = col; c < 6; ++c) A(r, c) -= f * A(col, c);
            rhs[r] -= f * rhs[col];
        }
    }
    for (int r = 5; r >= 0; --r) {
        double sum = rhs[r];
        for (int c = r + 1; c < 6; ++c) sum -= A(r, c) * x[c];
        x[r] = sum / A(r, r);
    }
    return true;
}

} // namespace lidar_core
