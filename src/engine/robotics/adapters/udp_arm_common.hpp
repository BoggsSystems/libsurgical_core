#pragma once

#include "surgical_core/robotics/robot_arm_driver_interface.hpp"
#include "surgical_core/robotics/robot_virtual_fixture_controller.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace SurgicalCore::Robotics::Detail {

[[nodiscard]] inline uint64_t monotonic_steady_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

[[nodiscard]] inline uint32_t crc32_ieee(const void* data, size_t len) noexcept {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(bytes[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1U)));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

[[nodiscard]] inline bool resolve_ipv4_endpoint(
    const std::string& ipv4,
    uint16_t port,
    sockaddr_in& out_addr) noexcept
{
    std::memset(&out_addr, 0, sizeof(out_addr));
    out_addr.sin_family = AF_INET;
    out_addr.sin_port = htons(port);
    if (ipv4.empty() || ipv4 == "0.0.0.0") {
        out_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        return true;
    }
    return ::inet_pton(AF_INET, ipv4.c_str(), &out_addr.sin_addr) == 1;
}

inline void store_sockaddr(uint64_t (&dst)[4], const sockaddr_in& addr) noexcept {
    static_assert(sizeof(addr) <= sizeof(dst), "sockaddr_in exceeds storage");
    std::memset(dst, 0, sizeof(dst));
    std::memcpy(dst, &addr, sizeof(addr));
}

[[nodiscard]] inline sockaddr_in load_sockaddr(const uint64_t (&src)[4]) noexcept {
    sockaddr_in addr{};
    std::memcpy(&addr, src, sizeof(addr));
    return addr;
}

[[nodiscard]] inline int open_nonblocking_udp_socket(
    const std::string& bind_ipv4,
    uint16_t bind_port,
    int desired_buf_bytes,
    uint16_t& out_bound_port) noexcept
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return -1;
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(fd);
        return -1;
    }

    const int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    for (int sz = std::max(desired_buf_bytes, 65536); sz >= 65536; sz /= 2) {
        if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &sz, sizeof(sz)) == 0) {
            break;
        }
    }
    for (int sz = std::max(desired_buf_bytes, 65536); sz >= 65536; sz /= 2) {
        if (::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sz, sizeof(sz)) == 0) {
            break;
        }
    }

    sockaddr_in addr{};
    if (!resolve_ipv4_endpoint(bind_ipv4, bind_port, addr)) {
        ::close(fd);
        return -1;
    }

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }

    sockaddr_in actual{};
    socklen_t actual_len = sizeof(actual);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &actual_len) == 0) {
        out_bound_port = ntohs(actual.sin_port);
    } else {
        out_bound_port = bind_port;
    }
    return fd;
}

inline bool send_udp_datagram(
    int fd,
    const sockaddr_in& dst,
    const uint8_t* data,
    size_t len) noexcept
{
    if (fd < 0 || data == nullptr || len == 0U || dst.sin_port == 0U) {
        return false;
    }
    const ssize_t sent = ::sendto(
        fd,
        data,
        len,
        0,
        reinterpret_cast<const sockaddr*>(&dst),
        sizeof(dst));
    return sent == static_cast<ssize_t>(len);
}

inline void compute_7dof_fk_row_major_mm(
    const SerialRobotModel& model,
    const std::array<float, MAX_ROBOT_ARM_DOF>& q_rad,
    std::vector<float>& q_scratch,
    std::array<float, 16>& out_T_base_ee) noexcept
{
    if (q_scratch.size() != MAX_ROBOT_ARM_DOF) {
        // Guard only if caller bypassed connect(); normally pre-sized in connect().
        return;
    }
    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        q_scratch[i] = q_rad[i];
    }
    const auto T = model.forward_kinematics(q_scratch, nullptr);
    out_T_base_ee = T.m;
}

inline SurgicalCore::Registration::Matrix4x4f dh_transform_noalloc(
    float a_mm,
    float d_mm,
    float alpha_rad,
    float theta_rad) noexcept
{
    const float ct = std::cos(theta_rad);
    const float st = std::sin(theta_rad);
    const float ca = std::cos(alpha_rad);
    const float sa = std::sin(alpha_rad);

    SurgicalCore::Registration::Matrix4x4f T{};
    T.m = {
        ct, -st * ca,  st * sa, a_mm * ct,
        st,  ct * ca, -ct * sa, a_mm * st,
        0.0f,    sa,      ca,      d_mm,
        0.0f,   0.0f,    0.0f,     1.0f
    };
    return T;
}

inline bool cholesky_solve_6x6_noalloc(
    const double A[6][6],
    const double b[6],
    double x[6]) noexcept
{
    double L[6][6]{};
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = A[i][j];
            for (int k = 0; k < j; ++k) {
                sum -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (sum <= 1e-18) {
                    return false;
                }
                L[i][j] = std::sqrt(sum);
            } else {
                L[i][j] = sum / L[j][j];
            }
        }
    }

    double y[6]{};
    for (int i = 0; i < 6; ++i) {
        double sum = b[i];
        for (int k = 0; k < i; ++k) {
            sum -= L[i][k] * y[k];
        }
        y[i] = sum / L[i][i];
    }
    for (int i = 5; i >= 0; --i) {
        double sum = y[i];
        for (int k = i + 1; k < 6; ++k) {
            sum -= L[k][i] * x[k];
        }
        x[i] = sum / L[i][i];
    }
    return true;
}

/// Zero-allocation damped-least-squares 7-DoF IK solver for CartesianPose targets.
inline std::array<float, MAX_ROBOT_ARM_DOF> solve_7dof_cartesian_ik_noalloc(
    const SerialRobotModel& model,
    const std::array<float, MAX_ROBOT_ARM_DOF>& q_seed_rad,
    const std::array<float, 16>& T_target_row_major_mm,
    int max_iters = 12) noexcept
{
    std::array<float, MAX_ROBOT_ARM_DOF> q = q_seed_rad;
    const auto& links = model.links();
    if (links.size() != MAX_ROBOT_ARM_DOF) {
        return q;
    }

    for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
        q[i] = std::clamp(q[i], links[i].min_q_rad, links[i].max_q_rad);
    }

    constexpr double kLambda = 0.05;
    std::array<SurgicalCore::Registration::Matrix4x4f, MAX_ROBOT_ARM_DOF> frames{};

    for (int iter = 0; iter < max_iters; ++iter) {
        auto T = SurgicalCore::Registration::Matrix4x4f::identity();
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            frames[i] = T;
            const auto& l = links[i];
            T = T * dh_transform_noalloc(l.a_mm, l.d_mm, l.alpha_rad, q[i] + l.theta_offset_rad);
        }

        const double ex = static_cast<double>(T_target_row_major_mm[3] - T.m[3]);
        const double ey = static_cast<double>(T_target_row_major_mm[7] - T.m[7]);
        const double ez = static_cast<double>(T_target_row_major_mm[11] - T.m[11]);

        // Orientation error from rotation columns: 0.5 * sum_c (r_ee_c x r_tgt_c)
        double rx = 0.0;
        double ry = 0.0;
        double rz = 0.0;
        for (int col = 0; col < 3; ++col) {
            const double ax = static_cast<double>(T.m[0 * 4 + col]);
            const double ay = static_cast<double>(T.m[1 * 4 + col]);
            const double az = static_cast<double>(T.m[2 * 4 + col]);
            const double bx = static_cast<double>(T_target_row_major_mm[0 * 4 + col]);
            const double by = static_cast<double>(T_target_row_major_mm[1 * 4 + col]);
            const double bz = static_cast<double>(T_target_row_major_mm[2 * 4 + col]);
            rx += 0.5 * (ay * bz - az * by);
            ry += 0.5 * (az * bx - ax * bz);
            rz += 0.5 * (ax * by - ay * bx);
        }

        if ((ex * ex + ey * ey + ez * ez) < 1e-4 && (rx * rx + ry * ry + rz * rz) < 1e-6) {
            break;
        }

        // Convert linear mm to meters for well-conditioned 6x6 DLS with orientation rad
        const double err[6] = {
            ex * 0.001, ey * 0.001, ez * 0.001,
            rx, ry, rz
        };

        double J[6][MAX_ROBOT_ARM_DOF]{};
        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            const auto& Ti = frames[i];
            const double zx = static_cast<double>(Ti.m[2]);
            const double zy = static_cast<double>(Ti.m[6]);
            const double zz = static_cast<double>(Ti.m[10]);

            const double dx_m = static_cast<double>(T.m[3] - Ti.m[3]) * 0.001;
            const double dy_m = static_cast<double>(T.m[7] - Ti.m[7]) * 0.001;
            const double dz_m = static_cast<double>(T.m[11] - Ti.m[11]) * 0.001;

            // z_i x (p_ee - p_i)
            J[0][i] = zy * dz_m - zz * dy_m;
            J[1][i] = zz * dx_m - zx * dz_m;
            J[2][i] = zx * dy_m - zy * dx_m;
            J[3][i] = zx;
            J[4][i] = zy;
            J[5][i] = zz;
        }

        double A[6][6]{};
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                double s = (r == c) ? (kLambda * kLambda) : 0.0;
                for (size_t k = 0; k < MAX_ROBOT_ARM_DOF; ++k) {
                    s += J[r][k] * J[c][k];
                }
                A[r][c] = s;
            }
        }

        double y[6]{};
        if (!cholesky_solve_6x6_noalloc(A, err, y)) {
            break;
        }

        for (size_t i = 0; i < MAX_ROBOT_ARM_DOF; ++i) {
            double dq = 0.0;
            for (int r = 0; r < 6; ++r) {
                dq += J[r][i] * y[r];
            }
            dq = std::clamp(dq, -0.35, 0.35);
            q[i] = std::clamp(q[i] + static_cast<float>(dq), links[i].min_q_rad, links[i].max_q_rad);
        }
    }

    return q;
}

} // namespace SurgicalCore::Robotics::Detail
