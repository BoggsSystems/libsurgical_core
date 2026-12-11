#include "surgical_core/robotics/adapters/dvrk_crtk_driver.hpp"

#include "hal_driver_registry.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#ifdef SURGICAL_CORE_HAS_ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#endif

namespace SurgicalCore::Robotics {

namespace {

uint64_t monotonic_steady_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

size_t skip_ws(std::string_view s, size_t pos) noexcept {
    while (pos < s.size() && std::isspace(static_cast<unsigned char>(s[pos]))) {
        ++pos;
    }
    return pos;
}

size_t find_closing_quote(std::string_view s, size_t open_quote) noexcept {
    size_t i = open_quote + 1U;
    while (i < s.size()) {
        const unsigned char uc = static_cast<unsigned char>(s[i]);
        if (uc < 0x20U) {
            return std::string_view::npos;
        }
        if (s[i] == '\\') {
            if (i + 1U >= s.size()) {
                return std::string_view::npos;
            }
            i += 2U;
            continue;
        }
        if (s[i] == '"') {
            return i;
        }
        ++i;
    }
    return std::string_view::npos;
}

bool parse_strict_uint64(std::string_view raw, uint64_t& out) noexcept {
    if (raw.empty() || raw.size() >= 32U) {
        return false;
    }
    for (char c : raw) {
        if (c < '0' || c > '9') {
            return false;
        }
    }
    char buf[32]{};
    std::memcpy(buf, raw.data(), raw.size());
    buf[raw.size()] = '\0';
    errno = 0;
    char* end_ptr = nullptr;
    const unsigned long long val = std::strtoull(buf, &end_ptr, 10);
    if (errno == ERANGE || end_ptr != buf + raw.size()) {
        return false;
    }
    out = static_cast<uint64_t>(val);
    return true;
}

bool parse_strict_float(std::string_view raw, float& out) noexcept {
    if (raw.empty() || raw.size() >= 63U) {
        return false;
    }
    const char c0 = raw[0];
    if (!((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '+')) {
        return false;
    }
    if (raw.size() >= 2U && raw[0] == '0' && (raw[1] == 'x' || raw[1] == 'X')) {
        return false;
    }
    if (raw.size() >= 3U && (raw[0] == '-' || raw[0] == '+') && raw[1] == '0' &&
        (raw[2] == 'x' || raw[2] == 'X')) {
        return false;
    }
    for (char c : raw) {
        if (std::isspace(static_cast<unsigned char>(c)) || c == '\0') {
            return false;
        }
    }
    char buf[64]{};
    std::memcpy(buf, raw.data(), raw.size());
    buf[raw.size()] = '\0';
    errno = 0;
    char* end_ptr = nullptr;
    const float val = std::strtof(buf, &end_ptr);
    if (errno == ERANGE || end_ptr != buf + raw.size() || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

bool parse_strict_bool(std::string_view raw, bool& out) noexcept {
    if (raw == "true") {
        out = true;
        return true;
    }
    if (raw == "false") {
        out = false;
        return true;
    }
    return false;
}

bool parse_float_array(
    std::string_view arr_slice,
    float* out_vals,
    size_t max_elems,
    size_t& out_count) noexcept
{
    out_count = 0U;
    if (arr_slice.size() < 2U || arr_slice.front() != '[' || arr_slice.back() != ']') {
        return false;
    }
    size_t pos = skip_ws(arr_slice, 1U);
    const size_t end = arr_slice.size() - 1U;
    if (pos >= end) {
        return false; // Require at least 1 element for CRTK numeric arrays
    }

    while (pos < end) {
        pos = skip_ws(arr_slice, pos);
        if (pos >= end) {
            return false;
        }
        size_t tok_end = pos;
        while (tok_end < end && arr_slice[tok_end] != ',' &&
               !std::isspace(static_cast<unsigned char>(arr_slice[tok_end]))) {
            ++tok_end;
        }
        const std::string_view elem = arr_slice.substr(pos, tok_end - pos);
        float v = 0.0f;
        if (!parse_strict_float(elem, v)) {
            return false;
        }
        if (out_count >= max_elems) {
            return false;
        }
        out_vals[out_count++] = v;

        pos = skip_ws(arr_slice, tok_end);
        if (pos == end) {
            return true;
        }
        if (arr_slice[pos] != ',') {
            return false;
        }
        ++pos;
        pos = skip_ws(arr_slice, pos);
        if (pos >= end) {
            return false; // Trailing comma
        }
    }
    return false;
}

std::string_view extract_topic_leaf(std::string_view topic) noexcept {
    const size_t slash = topic.rfind('/');
    if (slash == std::string_view::npos) {
        return topic;
    }
    return topic.substr(slash + 1U);
}

bool is_finite_array(const float* data, size_t count) noexcept {
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(data[i])) {
            return false;
        }
    }
    return true;
}

uint32_t fnv1a_32(const uint8_t* data, size_t len) noexcept {
    uint32_t h = 2166136261U;
    for (size_t i = 0; i < len; ++i) {
        h ^= static_cast<uint32_t>(data[i]);
        h *= 16777619U;
    }
    return h;
}

std::string_view trim_cstr_view(const char* buf, size_t max_len) noexcept {
    size_t len = 0U;
    while (len < max_len && buf[len] != '\0') {
        ++len;
    }
    return std::string_view(buf, len);
}

int open_nonblocking_udp_socket(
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

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    for (int buf = std::max(desired_buf_bytes, 65536); buf >= 65536; buf /= 2) {
        if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buf, sizeof(buf)) == 0) {
            break;
        }
    }
    for (int buf = std::max(desired_buf_bytes, 65536); buf >= 65536; buf /= 2) {
        if (::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &buf, sizeof(buf)) == 0) {
            break;
        }
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(bind_port);
    if (bind_ipv4.empty() || bind_ipv4 == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, bind_ipv4.c_str(), &addr.sin_addr) != 1) {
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

} // namespace

// =============================================================================
// UdpJsonCrtkTransport
// =============================================================================

UdpJsonCrtkTransport::UdpJsonCrtkTransport(UdpJsonCrtkConfig config)
    : config_(std::move(config)) {
    peer_port_.store(config_.peer_port, std::memory_order_relaxed);
}

UdpJsonCrtkTransport::~UdpJsonCrtkTransport() {
    close();
}

std::string UdpJsonCrtkTransport::transport_name() const {
    return "UdpJsonCrtkTransport(" + config_.arm_namespace + ")";
}

bool UdpJsonCrtkTransport::open() {
    if (sock_fd_ >= 0) {
        return true;
    }

    sockaddr_in paddr{};
    paddr.sin_family = AF_INET;
    paddr.sin_port = htons(peer_port_.load(std::memory_order_acquire));
    const std::string& pip = config_.peer_ipv4.empty() ? std::string("127.0.0.1") : config_.peer_ipv4;
    if (::inet_pton(AF_INET, pip.c_str(), &paddr.sin_addr) != 1) {
        return false;
    }

    uint16_t actual_port = 0;
    const int fd = open_nonblocking_udp_socket(
        config_.bind_ipv4,
        config_.bind_port,
        config_.socket_buffer_bytes,
        actual_port);
    if (fd < 0) {
        return false;
    }

    sock_fd_ = fd;
    bound_port_ = actual_port;
    peer_addr_ = paddr;
    return true;
}

void UdpJsonCrtkTransport::close() {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    bound_port_ = 0;
}

void UdpJsonCrtkTransport::set_peer_port(uint16_t port) noexcept {
    peer_port_.store(port, std::memory_order_release);
    peer_addr_.sin_port = htons(port);
}

bool UdpJsonCrtkTransport::set_peer_endpoint(const std::string& ipv4, uint16_t port) {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, ipv4.c_str(), &addr.sin_addr) != 1) {
        return false;
    }
    config_.peer_ipv4 = ipv4;
    peer_addr_ = addr;
    peer_port_.store(port, std::memory_order_release);
    return true;
}

bool UdpJsonCrtkTransport::send_packet(const CrtkPacket& pkt) noexcept {
    if (sock_fd_ < 0) {
        return false;
    }
    const size_t n = format_crtk_json(pkt, config_.arm_namespace, tx_buf_.data(), tx_buf_.size());
    if (n == 0U) {
        return false;
    }
    return send_raw(std::string_view(tx_buf_.data(), n));
}

bool UdpJsonCrtkTransport::send_raw(std::string_view payload) noexcept {
    if (sock_fd_ < 0 || payload.empty() || payload.size() > kMaxDatagramBytes) {
        return false;
    }
    const uint16_t pport = peer_port_.load(std::memory_order_acquire);
    if (pport == 0U) {
        return false;
    }
    sockaddr_in dst = peer_addr_;
    dst.sin_port = htons(pport);

    const ssize_t sent = ::sendto(
        sock_fd_,
        payload.data(),
        payload.size(),
        0,
        reinterpret_cast<const sockaddr*>(&dst),
        sizeof(dst));
    if (sent == static_cast<ssize_t>(payload.size())) {
        tx_packets_.fetch_add(1ULL, std::memory_order_relaxed);
        return true;
    }
    return false;
}

bool UdpJsonCrtkTransport::recv_packet(CrtkPacket& out_pkt) noexcept {
    if (sock_fd_ < 0) {
        return false;
    }

    sockaddr_in src{};
    socklen_t src_len = sizeof(src);
    const ssize_t n = ::recvfrom(
        sock_fd_,
        rx_buf_.data(),
        rx_buf_.size(),
        0,
        reinterpret_cast<sockaddr*>(&src),
        &src_len);
    if (n <= 0) {
        return false;
    }

    if (config_.auto_learn_peer_port && src.sin_family == AF_INET && src.sin_port != 0U) {
        const uint16_t src_port = ntohs(src.sin_port);
        if (peer_port_.load(std::memory_order_relaxed) != src_port) {
            peer_addr_ = src;
            peer_port_.store(src_port, std::memory_order_release);
        }
    }

    const std::string_view sv(rx_buf_.data(), static_cast<size_t>(n));
    if (!parse_crtk_json(sv, out_pkt)) {
        rx_packets_dropped_malformed_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }
    rx_packets_valid_.fetch_add(1ULL, std::memory_order_relaxed);
    return true;
}

const char* UdpJsonCrtkTransport::operating_state_to_str(CrtkOperatingState st) noexcept {
    switch (st) {
        case CrtkOperatingState::DISABLED: return "DISABLED";
        case CrtkOperatingState::ENABLED:  return "ENABLED";
        case CrtkOperatingState::PAUSED:   return "PAUSED";
        case CrtkOperatingState::FAULT:    return "FAULT";
        default:                           return "DISABLED";
    }
}

bool UdpJsonCrtkTransport::str_to_operating_state(std::string_view s, CrtkOperatingState& out) noexcept {
    if (s == "DISABLED") { out = CrtkOperatingState::DISABLED; return true; }
    if (s == "ENABLED")  { out = CrtkOperatingState::ENABLED;  return true; }
    if (s == "PAUSED")   { out = CrtkOperatingState::PAUSED;   return true; }
    if (s == "FAULT")    { out = CrtkOperatingState::FAULT;    return true; }
    return false;
}

const char* UdpJsonCrtkTransport::state_command_to_str(CrtkStateCommand cmd) noexcept {
    switch (cmd) {
        case CrtkStateCommand::Enable:     return "enable";
        case CrtkStateCommand::Disable:    return "disable";
        case CrtkStateCommand::Home:       return "home";
        case CrtkStateCommand::Unhome:     return "unhome";
        case CrtkStateCommand::Pause:      return "pause";
        case CrtkStateCommand::Resume:     return "resume";
        case CrtkStateCommand::ClearFault: return "clear_fault";
        default:                           return "disable";
    }
}

bool UdpJsonCrtkTransport::str_to_state_command(std::string_view s, CrtkStateCommand& out) noexcept {
    if (s == "enable")      { out = CrtkStateCommand::Enable;     return true; }
    if (s == "disable")     { out = CrtkStateCommand::Disable;    return true; }
    if (s == "home")        { out = CrtkStateCommand::Home;       return true; }
    if (s == "unhome")      { out = CrtkStateCommand::Unhome;     return true; }
    if (s == "pause")       { out = CrtkStateCommand::Pause;      return true; }
    if (s == "resume")      { out = CrtkStateCommand::Resume;     return true; }
    if (s == "clear_fault") { out = CrtkStateCommand::ClearFault; return true; }
    return false;
}

void UdpJsonCrtkTransport::matrix_mm_to_pose_m_quat(
    const std::array<float, 16>& T_mm,
    std::array<float, 3>& out_pos_m,
    std::array<float, 4>& out_quat_xyzw) noexcept
{
    out_pos_m[0] = T_mm[3] * 0.001f;
    out_pos_m[1] = T_mm[7] * 0.001f;
    out_pos_m[2] = T_mm[11] * 0.001f;

    const double r00 = T_mm[0];
    const double r11 = T_mm[5];
    const double r22 = T_mm[10];
    const double trace = r00 + r11 + r22;

    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        qw = 0.25 * s;
        qx = (T_mm[9] - T_mm[6]) / s;
        qy = (T_mm[2] - T_mm[8]) / s;
        qz = (T_mm[4] - T_mm[1]) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
        qw = (T_mm[9] - T_mm[6]) / s;
        qx = 0.25 * s;
        qy = (T_mm[1] + T_mm[4]) / s;
        qz = (T_mm[2] + T_mm[8]) / s;
    } else if (r11 > r22) {
        const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
        qw = (T_mm[2] - T_mm[8]) / s;
        qx = (T_mm[1] + T_mm[4]) / s;
        qy = 0.25 * s;
        qz = (T_mm[6] + T_mm[9]) / s;
    } else {
        const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
        qw = (T_mm[4] - T_mm[1]) / s;
        qx = (T_mm[2] + T_mm[8]) / s;
        qy = (T_mm[6] + T_mm[9]) / s;
        qz = 0.25 * s;
    }

    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (norm > 1.0e-12 && std::isfinite(norm)) {
        out_quat_xyzw[0] = static_cast<float>(qx / norm);
        out_quat_xyzw[1] = static_cast<float>(qy / norm);
        out_quat_xyzw[2] = static_cast<float>(qz / norm);
        out_quat_xyzw[3] = static_cast<float>(qw / norm);
    } else {
        out_quat_xyzw = {0.0f, 0.0f, 0.0f, 1.0f};
    }
}

bool UdpJsonCrtkTransport::pose_m_quat_to_matrix_mm(
    const std::array<float, 3>& pos_m,
    const std::array<float, 4>& quat_xyzw,
    std::array<float, 16>& out_T_mm) noexcept
{
    if (!is_finite_array(pos_m.data(), 3U) || !is_finite_array(quat_xyzw.data(), 4U)) {
        return false;
    }
    const double qx = quat_xyzw[0];
    const double qy = quat_xyzw[1];
    const double qz = quat_xyzw[2];
    const double qw = quat_xyzw[3];
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(norm) || norm < 1.0e-6) {
        return false;
    }

    const double x = qx / norm;
    const double y = qy / norm;
    const double z = qz / norm;
    const double w = qw / norm;

    out_T_mm[0]  = static_cast<float>(1.0 - 2.0 * (y * y + z * z));
    out_T_mm[1]  = static_cast<float>(2.0 * (x * y - z * w));
    out_T_mm[2]  = static_cast<float>(2.0 * (x * z + y * w));
    out_T_mm[3]  = pos_m[0] * 1000.0f;

    out_T_mm[4]  = static_cast<float>(2.0 * (x * y + z * w));
    out_T_mm[5]  = static_cast<float>(1.0 - 2.0 * (x * x + z * z));
    out_T_mm[6]  = static_cast<float>(2.0 * (y * z - x * w));
    out_T_mm[7]  = pos_m[1] * 1000.0f;

    out_T_mm[8]  = static_cast<float>(2.0 * (x * z - y * w));
    out_T_mm[9]  = static_cast<float>(2.0 * (y * z + x * w));
    out_T_mm[10] = static_cast<float>(1.0 - 2.0 * (x * x + y * y));
    out_T_mm[11] = pos_m[2] * 1000.0f;

    out_T_mm[12] = 0.0f;
    out_T_mm[13] = 0.0f;
    out_T_mm[14] = 0.0f;
    out_T_mm[15] = 1.0f;
    return is_finite_array(out_T_mm.data(), 16U);
}

size_t UdpJsonCrtkTransport::format_crtk_json(
    const CrtkPacket& pkt,
    std::string_view arm_ns,
    char* out_buf,
    size_t buf_cap) noexcept
{
    if (!out_buf || buf_cap < 128U) {
        return 0U;
    }
    if (arm_ns.empty()) {
        arm_ns = "/PSM1";
    }
    const int ns_len = static_cast<int>(std::min<size_t>(arm_ns.size(), 64U));
    const char* ns_ptr = arm_ns.data();
    const unsigned long long seq = static_cast<unsigned long long>(pkt.seq_id);
    const unsigned long long ts = static_cast<unsigned long long>(pkt.timestamp_ns);
    const size_t dof = std::clamp<size_t>(pkt.dof, 1U, MAX_ROBOT_ARM_DOF);

    auto append_float_array = [](char* dst, size_t cap, size_t& pos, const float* vals, size_t count) -> bool {
        if (pos + 2U >= cap) {
            return false;
        }
        dst[pos++] = '[';
        for (size_t i = 0; i < count; ++i) {
            const float v = std::isfinite(vals[i]) ? vals[i] : 0.0f;
            const int w = std::snprintf(
                dst + pos,
                cap - pos,
                (i + 1U < count) ? "%.6f," : "%.6f",
                static_cast<double>(v));
            if (w <= 0 || pos + static_cast<size_t>(w) >= cap) {
                return false;
            }
            pos += static_cast<size_t>(w);
        }
        if (pos + 2U >= cap) {
            return false;
        }
        dst[pos++] = ']';
        return true;
    };

    if (pkt.kind == CrtkMessageKind::MeasuredCp || pkt.kind == CrtkMessageKind::ServoCp) {
        const char* leaf = (pkt.kind == CrtkMessageKind::MeasuredCp) ? "measured_cp" : "servo_cp";
        std::array<float, 3> pos_m{};
        std::array<float, 4> quat{};
        matrix_mm_to_pose_m_quat(pkt.T_matrix, pos_m, quat);
        const int n = std::snprintf(
            out_buf,
            buf_cap,
            "{\"topic\":\"%.*s/%s\",\"seq\":%llu,\"ts_ns\":%llu,"
            "\"pos\":[%.6f,%.6f,%.6f],\"quat\":[%.6f,%.6f,%.6f,%.6f]}",
            ns_len, ns_ptr, leaf, seq, ts,
            static_cast<double>(pos_m[0]), static_cast<double>(pos_m[1]), static_cast<double>(pos_m[2]),
            static_cast<double>(quat[0]), static_cast<double>(quat[1]),
            static_cast<double>(quat[2]), static_cast<double>(quat[3]));
        return (n > 0 && static_cast<size_t>(n) < buf_cap) ? static_cast<size_t>(n) : 0U;
    }

    if (pkt.kind == CrtkMessageKind::MeasuredJs) {
        const int hdr = std::snprintf(
            out_buf,
            buf_cap,
            "{\"topic\":\"%.*s/measured_js\",\"seq\":%llu,\"ts_ns\":%llu,\"q\":",
            ns_len, ns_ptr, seq, ts);
        if (hdr <= 0 || static_cast<size_t>(hdr) >= buf_cap) {
            return 0U;
        }
        size_t pos = static_cast<size_t>(hdr);
        if (!append_float_array(out_buf, buf_cap, pos, pkt.q_rad.data(), dof)) {
            return 0U;
        }
        const int mid1 = std::snprintf(out_buf + pos, buf_cap - pos, ",\"dq\":");
        if (mid1 <= 0 || pos + static_cast<size_t>(mid1) >= buf_cap) {
            return 0U;
        }
        pos += static_cast<size_t>(mid1);
        if (!append_float_array(out_buf, buf_cap, pos, pkt.dq_rad_s.data(), dof)) {
            return 0U;
        }
        const int mid2 = std::snprintf(out_buf + pos, buf_cap - pos, ",\"tau\":");
        if (mid2 <= 0 || pos + static_cast<size_t>(mid2) >= buf_cap) {
            return 0U;
        }
        pos += static_cast<size_t>(mid2);
        if (!append_float_array(out_buf, buf_cap, pos, pkt.tau_nm.data(), dof)) {
            return 0U;
        }
        if (pos + 2U >= buf_cap) {
            return 0U;
        }
        out_buf[pos++] = '}';
        out_buf[pos] = '\0';
        return pos;
    }

    if (pkt.kind == CrtkMessageKind::ServoJp || pkt.kind == CrtkMessageKind::ServoJf) {
        const bool is_jp = (pkt.kind == CrtkMessageKind::ServoJp);
        const char* leaf = is_jp ? "servo_jp" : "servo_jf";
        const char* field = is_jp ? "q" : "tau";
        const float* arr = is_jp ? pkt.q_rad.data() : pkt.tau_nm.data();
        const int hdr = std::snprintf(
            out_buf,
            buf_cap,
            "{\"topic\":\"%.*s/%s\",\"seq\":%llu,\"ts_ns\":%llu,\"%s\":",
            ns_len, ns_ptr, leaf, seq, ts, field);
        if (hdr <= 0 || static_cast<size_t>(hdr) >= buf_cap) {
            return 0U;
        }
        size_t pos = static_cast<size_t>(hdr);
        if (!append_float_array(out_buf, buf_cap, pos, arr, dof)) {
            return 0U;
        }
        if (pos + 2U >= buf_cap) {
            return 0U;
        }
        out_buf[pos++] = '}';
        out_buf[pos] = '\0';
        return pos;
    }

    if (pkt.kind == CrtkMessageKind::MeasuredCf) {
        const int n = std::snprintf(
            out_buf,
            buf_cap,
            "{\"topic\":\"%.*s/measured_cf\",\"seq\":%llu,\"ts_ns\":%llu,"
            "\"wrench\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f]}",
            ns_len, ns_ptr, seq, ts,
            static_cast<double>(pkt.wrench_6d[0]), static_cast<double>(pkt.wrench_6d[1]),
            static_cast<double>(pkt.wrench_6d[2]), static_cast<double>(pkt.wrench_6d[3]),
            static_cast<double>(pkt.wrench_6d[4]), static_cast<double>(pkt.wrench_6d[5]));
        return (n > 0 && static_cast<size_t>(n) < buf_cap) ? static_cast<size_t>(n) : 0U;
    }

    if (pkt.kind == CrtkMessageKind::OperatingState) {
        const int n = std::snprintf(
            out_buf,
            buf_cap,
            "{\"topic\":\"%.*s/operating_state\",\"seq\":%llu,\"ts_ns\":%llu,"
            "\"state\":\"%s\",\"is_homed\":%s,\"is_busy\":%s}",
            ns_len, ns_ptr, seq, ts,
            operating_state_to_str(pkt.operating_state),
            pkt.is_homed ? "true" : "false",
            pkt.is_busy ? "true" : "false");
        return (n > 0 && static_cast<size_t>(n) < buf_cap) ? static_cast<size_t>(n) : 0U;
    }

    if (pkt.kind == CrtkMessageKind::StateCommand) {
        const int n = std::snprintf(
            out_buf,
            buf_cap,
            "{\"topic\":\"%.*s/state_command\",\"seq\":%llu,\"ts_ns\":%llu,"
            "\"command\":\"%s\"}",
            ns_len, ns_ptr, seq, ts,
            state_command_to_str(pkt.state_command));
        return (n > 0 && static_cast<size_t>(n) < buf_cap) ? static_cast<size_t>(n) : 0U;
    }

    return 0U;
}

bool UdpJsonCrtkTransport::parse_crtk_json(
    std::string_view json_text,
    CrtkPacket& out_pkt) noexcept
{
    if (json_text.empty() || json_text.size() > kMaxDatagramBytes) {
        return false;
    }

    size_t pos = skip_ws(json_text, 0U);
    if (pos >= json_text.size() || json_text[pos] != '{') {
        return false;
    }
    ++pos;

    CrtkPacket parsed{};
    bool has_topic = false;
    bool has_pos = false;
    bool has_quat = false;
    bool has_T_mm = false;
    bool has_q = false;
    bool has_tau = false;
    bool has_wrench = false;
    bool has_op_state = false;
    bool has_state_cmd = false;
    std::array<float, 3> pos_m{};
    std::array<float, 4> quat_xyzw{0.0f, 0.0f, 0.0f, 1.0f};
    std::array<float, 16> T_mm{};

    pos = skip_ws(json_text, pos);
    if (pos >= json_text.size() || json_text[pos] == '}') {
        return false; // Empty object invalid
    }

    bool expect_entry = true;
    while (pos < json_text.size()) {
        pos = skip_ws(json_text, pos);
        if (pos >= json_text.size()) {
            return false;
        }
        if (json_text[pos] == '}') {
            if (expect_entry) {
                return false; // Trailing comma
            }
            pos = skip_ws(json_text, pos + 1U);
            if (pos != json_text.size()) {
                return false; // Trailing garbage after closing brace
            }
            break;
        }
        if (!expect_entry) {
            if (json_text[pos] != ',') {
                return false;
            }
            ++pos;
            expect_entry = true;
            continue;
        }

        if (json_text[pos] != '"') {
            return false;
        }
        const size_t key_end = find_closing_quote(json_text, pos);
        if (key_end == std::string_view::npos) {
            return false;
        }
        const std::string_view key = json_text.substr(pos + 1U, key_end - pos - 1U);
        pos = skip_ws(json_text, key_end + 1U);
        if (pos >= json_text.size() || json_text[pos] != ':') {
            return false;
        }
        pos = skip_ws(json_text, pos + 1U);
        if (pos >= json_text.size()) {
            return false;
        }

        // Parse value
        if (json_text[pos] == '"') {
            const size_t val_end = find_closing_quote(json_text, pos);
            if (val_end == std::string_view::npos) {
                return false;
            }
            const std::string_view val = json_text.substr(pos + 1U, val_end - pos - 1U);
            pos = val_end + 1U;

            if (key == "topic") {
                if (val.empty()) {
                    return false;
                }
                const std::string_view leaf = extract_topic_leaf(val);
                if (leaf == "measured_cp") {
                    parsed.kind = CrtkMessageKind::MeasuredCp;
                } else if (leaf == "measured_js") {
                    parsed.kind = CrtkMessageKind::MeasuredJs;
                } else if (leaf == "measured_cf") {
                    parsed.kind = CrtkMessageKind::MeasuredCf;
                } else if (leaf == "operating_state") {
                    parsed.kind = CrtkMessageKind::OperatingState;
                } else if (leaf == "servo_cp") {
                    parsed.kind = CrtkMessageKind::ServoCp;
                } else if (leaf == "servo_jp") {
                    parsed.kind = CrtkMessageKind::ServoJp;
                } else if (leaf == "servo_jf") {
                    parsed.kind = CrtkMessageKind::ServoJf;
                } else if (leaf == "state_command") {
                    parsed.kind = CrtkMessageKind::StateCommand;
                } else {
                    return false;
                }
                has_topic = true;
            } else if (key == "state") {
                if (!str_to_operating_state(val, parsed.operating_state)) {
                    return false;
                }
                has_op_state = true;
            } else if (key == "command") {
                if (!str_to_state_command(val, parsed.state_command)) {
                    return false;
                }
                has_state_cmd = true;
            }
        } else if (json_text[pos] == '[') {
            const size_t arr_start = pos;
            size_t arr_end = std::string_view::npos;
            for (size_t i = pos + 1U; i < json_text.size(); ++i) {
                if (json_text[i] == '[' || json_text[i] == '{' || json_text[i] == '"') {
                    return false; // Nested/non-numeric arrays rejected
                }
                if (json_text[i] == ']') {
                    arr_end = i;
                    break;
                }
            }
            if (arr_end == std::string_view::npos) {
                return false;
            }
            const std::string_view arr_slice = json_text.substr(arr_start, arr_end - arr_start + 1U);
            pos = arr_end + 1U;

            size_t count = 0U;
            if (key == "pos") {
                if (!parse_float_array(arr_slice, pos_m.data(), 3U, count) || count != 3U) {
                    return false;
                }
                has_pos = true;
            } else if (key == "quat") {
                if (!parse_float_array(arr_slice, quat_xyzw.data(), 4U, count) || count != 4U) {
                    return false;
                }
                has_quat = true;
            } else if (key == "T_mm") {
                if (!parse_float_array(arr_slice, T_mm.data(), 16U, count) || count != 16U) {
                    return false;
                }
                has_T_mm = true;
            } else if (key == "q") {
                if (!parse_float_array(arr_slice, parsed.q_rad.data(), MAX_ROBOT_ARM_DOF, count) || count == 0U) {
                    return false;
                }
                parsed.dof = static_cast<uint8_t>(count);
                has_q = true;
            } else if (key == "dq") {
                if (!parse_float_array(arr_slice, parsed.dq_rad_s.data(), MAX_ROBOT_ARM_DOF, count) || count == 0U) {
                    return false;
                }
            } else if (key == "tau") {
                if (!parse_float_array(arr_slice, parsed.tau_nm.data(), MAX_ROBOT_ARM_DOF, count) || count == 0U) {
                    return false;
                }
                if (!has_q) {
                    parsed.dof = static_cast<uint8_t>(count);
                }
                has_tau = true;
            } else if (key == "wrench") {
                if (!parse_float_array(arr_slice, parsed.wrench_6d.data(), 6U, count) || count != 6U) {
                    return false;
                }
                has_wrench = true;
            } else {
                std::array<float, 16> scratch{};
                if (!parse_float_array(arr_slice, scratch.data(), 16U, count)) {
                    return false;
                }
            }
        } else if (json_text[pos] == '{') {
            return false; // Nested objects not accepted in CRTK flat wire frames
        } else {
            const size_t val_start = pos;
            while (pos < json_text.size() && json_text[pos] != ',' && json_text[pos] != '}' &&
                   !std::isspace(static_cast<unsigned char>(json_text[pos]))) {
                ++pos;
            }
            const std::string_view raw = json_text.substr(val_start, pos - val_start);
            if (raw.empty()) {
                return false;
            }
            if (key == "seq") {
                if (!parse_strict_uint64(raw, parsed.seq_id)) {
                    return false;
                }
            } else if (key == "ts_ns") {
                if (!parse_strict_uint64(raw, parsed.timestamp_ns)) {
                    return false;
                }
            } else if (key == "is_homed") {
                if (!parse_strict_bool(raw, parsed.is_homed)) {
                    return false;
                }
            } else if (key == "is_busy") {
                if (!parse_strict_bool(raw, parsed.is_busy)) {
                    return false;
                }
            } else {
                // Must still be a valid primitive (bool or finite number)
                bool b_dummy = false;
                float f_dummy = 0.0f;
                if (!parse_strict_bool(raw, b_dummy) && !parse_strict_float(raw, f_dummy)) {
                    return false;
                }
            }
        }

        expect_entry = false;
        if (pos >= json_text.size()) {
            return false;
        }
    }

    if (!has_topic) {
        return false;
    }

    switch (parsed.kind) {
        case CrtkMessageKind::MeasuredCp:
        case CrtkMessageKind::ServoCp:
            if (has_pos && has_quat) {
                if (!pose_m_quat_to_matrix_mm(pos_m, quat_xyzw, parsed.T_matrix)) {
                    return false;
                }
            } else if (has_T_mm) {
                parsed.T_matrix = T_mm;
            } else {
                return false;
            }
            break;
        case CrtkMessageKind::MeasuredJs:
        case CrtkMessageKind::ServoJp:
            if (!has_q) {
                return false;
            }
            break;
        case CrtkMessageKind::ServoJf:
            if (!has_tau) {
                return false;
            }
            break;
        case CrtkMessageKind::MeasuredCf:
            if (!has_wrench) {
                return false;
            }
            break;
        case CrtkMessageKind::OperatingState:
            if (!has_op_state) {
                return false;
            }
            break;
        case CrtkMessageKind::StateCommand:
            if (!has_state_cmd) {
                return false;
            }
            break;
        default:
            return false;
    }

    out_pkt = parsed;
    return true;
}

// =============================================================================
// Optional ROS 2 rclcpp Transport Hook
// =============================================================================
#ifdef SURGICAL_CORE_HAS_ROS2

struct RclcppCrtkTransport::Impl {
    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr executor;
    std::thread spin_thread;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_servo_cp;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_servo_jp;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_servo_jf;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_cmd;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_raw_telemetry;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_measured_cp;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_measured_js;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_measured_cf;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_operating_state;
};

RclcppCrtkTransport::RclcppCrtkTransport(RclcppCrtkConfig config)
    : config_(std::move(config)) {}

RclcppCrtkTransport::~RclcppCrtkTransport() {
    close();
}

std::string RclcppCrtkTransport::transport_name() const {
    return "RclcppCrtkTransport(" + config_.arm_namespace + ")";
}

bool RclcppCrtkTransport::open() {
    if (open_.load(std::memory_order_acquire)) {
        return true;
    }
    if (!rclcpp::ok()) {
        int argc = 0;
        char** argv = nullptr;
        rclcpp::init(argc, argv);
    }

    impl_ = std::make_unique<Impl>();
    impl_->node = std::make_shared<rclcpp::Node>(config_.node_name);
    impl_->executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    impl_->executor->add_node(impl_->node);

    const auto qos = rclcpp::SensorDataQoS();
    impl_->pub_servo_cp = impl_->node->create_publisher<geometry_msgs::msg::PoseStamped>(
        config_.arm_namespace + "/servo_cp", qos);
    impl_->pub_servo_jp = impl_->node->create_publisher<sensor_msgs::msg::JointState>(
        config_.arm_namespace + "/servo_jp", qos);
    impl_->pub_servo_jf = impl_->node->create_publisher<sensor_msgs::msg::JointState>(
        config_.arm_namespace + "/servo_jf", qos);
    impl_->pub_state_cmd = impl_->node->create_publisher<std_msgs::msg::String>(
        config_.arm_namespace + "/state_command", 10);
    impl_->pub_raw_telemetry = impl_->node->create_publisher<std_msgs::msg::String>(
        config_.telemetry_prefix + "/events_json", qos);

    impl_->sub_measured_cp = impl_->node->create_subscription<geometry_msgs::msg::PoseStamped>(
        config_.arm_namespace + "/measured_cp",
        qos,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            CrtkPacket* slot = rx_ring_.claim_write_slot();
            if (!slot) {
                return;
            }
            *slot = CrtkPacket{};
            slot->kind = CrtkMessageKind::MeasuredCp;
            slot->timestamp_ns = static_cast<uint64_t>(msg->header.stamp.sec) * 1'000'000'000ULL +
                                 static_cast<uint64_t>(msg->header.stamp.nanosec);
            const std::array<float, 3> p_m{
                static_cast<float>(msg->pose.position.x),
                static_cast<float>(msg->pose.position.y),
                static_cast<float>(msg->pose.position.z)
            };
            const std::array<float, 4> q{
                static_cast<float>(msg->pose.orientation.x),
                static_cast<float>(msg->pose.orientation.y),
                static_cast<float>(msg->pose.orientation.z),
                static_cast<float>(msg->pose.orientation.w)
            };
            if (UdpJsonCrtkTransport::pose_m_quat_to_matrix_mm(p_m, q, slot->T_matrix)) {
                rx_ring_.commit_write_slot();
            }
        });

    impl_->sub_measured_js = impl_->node->create_subscription<sensor_msgs::msg::JointState>(
        config_.arm_namespace + "/measured_js",
        qos,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            CrtkPacket* slot = rx_ring_.claim_write_slot();
            if (!slot) {
                return;
            }
            *slot = CrtkPacket{};
            slot->kind = CrtkMessageKind::MeasuredJs;
            slot->timestamp_ns = static_cast<uint64_t>(msg->header.stamp.sec) * 1'000'000'000ULL +
                                 static_cast<uint64_t>(msg->header.stamp.nanosec);
            const size_t n = std::min(msg->position.size(), MAX_ROBOT_ARM_DOF);
            slot->dof = static_cast<uint8_t>(n);
            for (size_t i = 0; i < n; ++i) {
                slot->q_rad[i] = static_cast<float>(msg->position[i]);
                if (i < msg->velocity.size()) {
                    slot->dq_rad_s[i] = static_cast<float>(msg->velocity[i]);
                }
                if (i < msg->effort.size()) {
                    slot->tau_nm[i] = static_cast<float>(msg->effort[i]);
                }
            }
            rx_ring_.commit_write_slot();
        });

    impl_->sub_measured_cf = impl_->node->create_subscription<geometry_msgs::msg::WrenchStamped>(
        config_.arm_namespace + "/measured_cf",
        qos,
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
            CrtkPacket* slot = rx_ring_.claim_write_slot();
            if (!slot) {
                return;
            }
            *slot = CrtkPacket{};
            slot->kind = CrtkMessageKind::MeasuredCf;
            slot->wrench_6d = {
                static_cast<float>(msg->wrench.force.x),
                static_cast<float>(msg->wrench.force.y),
                static_cast<float>(msg->wrench.force.z),
                static_cast<float>(msg->wrench.torque.x),
                static_cast<float>(msg->wrench.torque.y),
                static_cast<float>(msg->wrench.torque.z)
            };
            rx_ring_.commit_write_slot();
        });

    impl_->sub_operating_state = impl_->node->create_subscription<std_msgs::msg::String>(
        config_.arm_namespace + "/operating_state",
        10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            CrtkPacket* slot = rx_ring_.claim_write_slot();
            if (!slot) {
                return;
            }
            if (UdpJsonCrtkTransport::parse_crtk_json(msg->data, *slot)) {
                rx_ring_.commit_write_slot();
            }
        });

    open_.store(true, std::memory_order_release);
    impl_->spin_thread = std::thread([this]() {
        while (open_.load(std::memory_order_acquire)) {
            impl_->executor->spin_some(std::chrono::milliseconds(1));
        }
    });
    return true;
}

void RclcppCrtkTransport::close() {
    open_.store(false, std::memory_order_release);
    if (impl_) {
        if (impl_->spin_thread.joinable()) {
            impl_->spin_thread.join();
        }
        if (impl_->executor) {
            impl_->executor->cancel();
        }
        impl_.reset();
    }
}

bool RclcppCrtkTransport::send_packet(const CrtkPacket& pkt) noexcept {
    if (!open_.load(std::memory_order_acquire) || !impl_) {
        return false;
    }
    try {
        if (pkt.kind == CrtkMessageKind::ServoCp) {
            geometry_msgs::msg::PoseStamped msg;
            std::array<float, 3> p_m{};
            std::array<float, 4> q{};
            UdpJsonCrtkTransport::matrix_mm_to_pose_m_quat(pkt.T_matrix, p_m, q);
            msg.pose.position.x = p_m[0];
            msg.pose.position.y = p_m[1];
            msg.pose.position.z = p_m[2];
            msg.pose.orientation.x = q[0];
            msg.pose.orientation.y = q[1];
            msg.pose.orientation.z = q[2];
            msg.pose.orientation.w = q[3];
            impl_->pub_servo_cp->publish(msg);
            return true;
        }
        if (pkt.kind == CrtkMessageKind::ServoJp || pkt.kind == CrtkMessageKind::ServoJf) {
            sensor_msgs::msg::JointState msg;
            const size_t n = std::clamp<size_t>(pkt.dof, 1U, MAX_ROBOT_ARM_DOF);
            if (pkt.kind == CrtkMessageKind::ServoJp) {
                msg.position.assign(pkt.q_rad.begin(), pkt.q_rad.begin() + n);
                impl_->pub_servo_jp->publish(msg);
            } else {
                msg.effort.assign(pkt.tau_nm.begin(), pkt.tau_nm.begin() + n);
                impl_->pub_servo_jf->publish(msg);
            }
            return true;
        }
        if (pkt.kind == CrtkMessageKind::StateCommand) {
            std_msgs::msg::String msg;
            msg.data = UdpJsonCrtkTransport::state_command_to_str(pkt.state_command);
            impl_->pub_state_cmd->publish(msg);
            return true;
        }
    } catch (...) {
        return false;
    }
    return false;
}

bool RclcppCrtkTransport::recv_packet(CrtkPacket& out_pkt) noexcept {
    const CrtkPacket* pkt = rx_ring_.peek();
    if (!pkt) {
        return false;
    }
    out_pkt = *pkt;
    rx_ring_.consume();
    return true;
}

bool RclcppCrtkTransport::send_raw(std::string_view payload) noexcept {
    if (!open_.load(std::memory_order_acquire) || !impl_ || !impl_->pub_raw_telemetry) {
        return false;
    }
    try {
        std_msgs::msg::String msg;
        msg.data.assign(payload.data(), payload.size());
        impl_->pub_raw_telemetry->publish(msg);
        return true;
    } catch (...) {
        return false;
    }
}

#endif // SURGICAL_CORE_HAS_ROS2

// =============================================================================
// DvrkCrtkArmDriver
// =============================================================================

DvrkCrtkArmDriver::DvrkCrtkArmDriver(
    DvrkCrtkArmConfig config,
    std::shared_ptr<ICrtkTransport> transport)
    : config_(std::move(config))
    , transport_(std::move(transport))
{
    config_.dof = static_cast<uint8_t>(std::clamp<uint8_t>(config_.dof, 1U, MAX_ROBOT_ARM_DOF));
    if (config_.udp.arm_namespace.empty() || config_.udp.arm_namespace == "/PSM1") {
        if (!config_.arm_namespace.empty()) {
            config_.udp.arm_namespace = config_.arm_namespace;
        }
    }
    if (!transport_) {
        transport_ = std::make_shared<UdpJsonCrtkTransport>(config_.udp);
    }
    state_.dof = config_.dof;
}

DvrkCrtkArmDriver::~DvrkCrtkArmDriver() {
    disconnect();
}

std::string DvrkCrtkArmDriver::driver_name() const {
    return "DvrkCrtkArmDriver(" + config_.arm_namespace + ")";
}

bool DvrkCrtkArmDriver::connect() {
    if (!transport_) {
        return false;
    }
    if (!transport_->open()) {
        return false;
    }
    connected_ = true;
    faulted_ = false;
    has_state_packet_ = false;
    hold_latched_ = false;
    active_commanding_ = false;
    tx_seq_ = 0;
    rx_packet_count_ = 0;
    state_ = RobotArmState{};
    state_.dof = config_.dof;
    crtk_state_ = CrtkOperatingStateInfo{};
    hold_q_rad_.fill(0.0f);
    hold_T_base_ee_ = state_.T_base_ee;
    return true;
}

void DvrkCrtkArmDriver::disconnect() {
    connected_ = false;
    if (transport_) {
        transport_->close();
    }
}

bool DvrkCrtkArmDriver::is_connected() const noexcept {
    return connected_ && transport_ && transport_->is_open();
}

bool DvrkCrtkArmDriver::send_state_command(CrtkStateCommand cmd) noexcept {
    if (!is_connected()) {
        return false;
    }
    if (cmd == CrtkStateCommand::ClearFault) {
        faulted_ = false;
        clear_fault_pending_ = true;
        clear_fault_grace_until_ns_ = monotonic_steady_ns() + 50'000'000ULL;
        state_.is_faulted = false;
        state_.reflex_or_estop_active = false;
    }
    CrtkPacket pkt{};
    pkt.kind = CrtkMessageKind::StateCommand;
    pkt.seq_id = ++tx_seq_;
    pkt.timestamp_ns = monotonic_steady_ns();
    pkt.dof = config_.dof;
    pkt.state_command = cmd;
    return transport_->send_packet(pkt);
}

bool DvrkCrtkArmDriver::enable_servo() {
    if (!is_connected() || faulted_) {
        return false;
    }
    if (!send_state_command(CrtkStateCommand::Enable)) {
        return false;
    }
    if (!send_state_command(CrtkStateCommand::Home)) {
        return false;
    }

    if (config_.enable_timeout_ms == 0U) {
        return true;
    }

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.enable_timeout_ms);
    RobotArmState tmp{};
    while (std::chrono::steady_clock::now() < deadline) {
        (void)poll_state(tmp);
        if (faulted_) {
            return false;
        }
        if (crtk_state_.state == CrtkOperatingState::ENABLED && crtk_state_.is_homed) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return crtk_state_.state == CrtkOperatingState::ENABLED && crtk_state_.is_homed;
}

bool DvrkCrtkArmDriver::quick_stop() {
    if (!is_connected()) {
        return false;
    }
    if (!hold_latched_) {
        hold_q_rad_ = state_.q_rad;
        hold_T_base_ee_ = state_.T_base_ee;
        hold_latched_ = true;
    }
    active_commanding_ = false;
    const bool hold_ok = transmit_hold_position();
    const bool pause_ok = send_state_command(CrtkStateCommand::Pause);
    return hold_ok && pause_ok;
}

void DvrkCrtkArmDriver::apply_packet(const CrtkPacket& pkt) noexcept {
    const uint64_t ts = (pkt.timestamp_ns != 0ULL) ? pkt.timestamp_ns : monotonic_steady_ns();

    switch (pkt.kind) {
        case CrtkMessageKind::MeasuredCp:
            if (is_finite_array(pkt.T_matrix.data(), 16U)) {
                state_.T_base_ee = pkt.T_matrix;
                state_.hw_timestamp_ns = ts;
                state_.seq_id = ++rx_packet_count_;
                has_state_packet_ = true;
            }
            break;
        case CrtkMessageKind::MeasuredJs: {
            const uint8_t n = static_cast<uint8_t>(std::clamp<uint8_t>(pkt.dof, 1U, config_.dof));
            if (is_finite_array(pkt.q_rad.data(), n)) {
                state_.dof = n;
                for (uint8_t i = 0; i < n; ++i) {
                    state_.q_rad[i] = pkt.q_rad[i];
                    state_.dq_rad_s[i] = std::isfinite(pkt.dq_rad_s[i]) ? pkt.dq_rad_s[i] : 0.0f;
                    state_.tau_nm[i] = std::isfinite(pkt.tau_nm[i]) ? pkt.tau_nm[i] : 0.0f;
                }
                state_.hw_timestamp_ns = ts;
                state_.seq_id = ++rx_packet_count_;
                has_state_packet_ = true;
            }
            break;
        }
        case CrtkMessageKind::MeasuredCf:
            if (is_finite_array(pkt.wrench_6d.data(), 6U)) {
                state_.external_wrench_6d = pkt.wrench_6d;
                state_.hw_timestamp_ns = ts;
                state_.seq_id = ++rx_packet_count_;
                has_state_packet_ = true;
            }
            break;
        case CrtkMessageKind::OperatingState:
            crtk_state_.state = pkt.operating_state;
            crtk_state_.is_homed = pkt.is_homed;
            crtk_state_.is_busy = pkt.is_busy;
            crtk_state_.seq_id = pkt.seq_id;
            crtk_state_.timestamp_ns = ts;

            if (pkt.operating_state == CrtkOperatingState::FAULT) {
                if (clear_fault_pending_ && monotonic_steady_ns() < clear_fault_grace_until_ns_) {
                    return;
                }
                clear_fault_pending_ = false;
                faulted_ = true;
            } else {
                clear_fault_pending_ = false;
            }

            if (faulted_) {
                state_.operating_state = RobotOperatingState::Faulted;
                state_.is_faulted = true;
                state_.is_ready = false;
                state_.reflex_or_estop_active = true;
                state_.tracking_quality = 0.0f;
            } else if (pkt.operating_state == CrtkOperatingState::DISABLED ||
                       pkt.operating_state == CrtkOperatingState::PAUSED) {
                state_.operating_state = RobotOperatingState::Disabled;
                state_.is_faulted = false;
                state_.is_ready = false;
                state_.reflex_or_estop_active = false;
            } else if (pkt.operating_state == CrtkOperatingState::ENABLED && !pkt.is_homed) {
                state_.operating_state = RobotOperatingState::Monitoring;
                state_.is_faulted = false;
                state_.is_ready = false;
                state_.reflex_or_estop_active = false;
            } else {
                state_.operating_state = active_commanding_
                    ? RobotOperatingState::Commanding
                    : RobotOperatingState::Homed;
                state_.is_faulted = false;
                state_.is_ready = true;
                state_.reflex_or_estop_active = false;
                state_.tracking_quality = 1.0f;
            }
            state_.hw_timestamp_ns = ts;
            state_.seq_id = ++rx_packet_count_;
            has_state_packet_ = true;
            break;
        default:
            break;
    }
}

bool DvrkCrtkArmDriver::poll_state(RobotArmState& out_state) noexcept {
    if (!is_connected()) {
        return false;
    }

    constexpr uint32_t kMaxDrainPerPoll = 32U;
    CrtkPacket pkt{};
    for (uint32_t i = 0; i < kMaxDrainPerPoll; ++i) {
        if (!transport_->recv_packet(pkt)) {
            break;
        }
        apply_packet(pkt);
    }

    if (!has_state_packet_) {
        return false;
    }
    out_state = state_;
    return true;
}

bool DvrkCrtkArmDriver::transmit_hold_position() noexcept {
    CrtkPacket jf{};
    jf.kind = CrtkMessageKind::ServoJf;
    jf.seq_id = ++tx_seq_;
    jf.timestamp_ns = monotonic_steady_ns();
    jf.dof = config_.dof;
    jf.tau_nm.fill(0.0f);
    (void)transport_->send_packet(jf);

    if (state_.operating_state == RobotOperatingState::Commanding ||
        hold_T_base_ee_[3] != 0.0f || hold_T_base_ee_[7] != 0.0f || hold_T_base_ee_[11] != 0.0f) {
        CrtkPacket cp{};
        cp.kind = CrtkMessageKind::ServoCp;
        cp.seq_id = ++tx_seq_;
        cp.timestamp_ns = monotonic_steady_ns();
        cp.dof = config_.dof;
        cp.T_matrix = hold_T_base_ee_;
        return transport_->send_packet(cp);
    }

    CrtkPacket jp{};
    jp.kind = CrtkMessageKind::ServoJp;
    jp.seq_id = ++tx_seq_;
    jp.timestamp_ns = monotonic_steady_ns();
    jp.dof = config_.dof;
    jp.q_rad = hold_q_rad_;
    return transport_->send_packet(jp);
}

bool DvrkCrtkArmDriver::send_command(const RobotArmCommand& cmd) noexcept {
    if (!is_connected()) {
        return false;
    }

    if (faulted_) {
        ++fault_veto_events_;
        active_commanding_ = false;
        return false;
    }

    if (!cmd.safety_gate) {
        if (!hold_latched_) {
            hold_q_rad_ = state_.q_rad;
            hold_T_base_ee_ = state_.T_base_ee;
            hold_latched_ = true;
        }
        ++safety_freeze_events_;
        active_commanding_ = false;
        return transmit_hold_position();
    }

    hold_latched_ = false;

    if (crtk_state_.state != CrtkOperatingState::ENABLED || !crtk_state_.is_homed) {
        if (cmd.mode != RobotControlMode::HoldPosition ||
            crtk_state_.state != CrtkOperatingState::ENABLED) {
            ++fault_veto_events_;
            return false;
        }
    }

    CrtkPacket pkt{};
    pkt.seq_id = ++tx_seq_;
    pkt.timestamp_ns = (cmd.command_timestamp_ns != 0ULL) ? cmd.command_timestamp_ns : monotonic_steady_ns();
    pkt.dof = static_cast<uint8_t>(std::clamp<uint8_t>(cmd.dof, 1U, config_.dof));

    switch (cmd.mode) {
        case RobotControlMode::HoldPosition: {
            hold_q_rad_ = state_.q_rad;
            hold_T_base_ee_ = state_.T_base_ee;
            active_commanding_ = false;
            return transmit_hold_position();
        }
        case RobotControlMode::JointPosition: {
            if (!is_finite_array(cmd.q_target_rad.data(), pkt.dof)) {
                return false;
            }
            pkt.kind = CrtkMessageKind::ServoJp;
            pkt.q_rad = cmd.q_target_rad;
            active_commanding_ = true;
            return transport_->send_packet(pkt);
        }
        case RobotControlMode::JointVelocity: {
            if (!is_finite_array(cmd.dq_target_rad_s.data(), pkt.dof)) {
                return false;
            }
            const float dt = 1.0f / static_cast<float>(std::max<uint32_t>(1U, config_.nominal_rate_hz));
            pkt.kind = CrtkMessageKind::ServoJp;
            for (uint8_t i = 0; i < pkt.dof; ++i) {
                pkt.q_rad[i] = state_.q_rad[i] + cmd.dq_target_rad_s[i] * dt;
            }
            active_commanding_ = true;
            return transport_->send_packet(pkt);
        }
        case RobotControlMode::JointTorque: {
            if (!is_finite_array(cmd.tau_ff_nm.data(), pkt.dof)) {
                return false;
            }
            pkt.kind = CrtkMessageKind::ServoJf;
            pkt.tau_nm = cmd.tau_ff_nm;
            active_commanding_ = true;
            return transport_->send_packet(pkt);
        }
        case RobotControlMode::CartesianPose: {
            if (!is_finite_array(cmd.T_target_base_ee.data(), 16U)) {
                return false;
            }
            pkt.kind = CrtkMessageKind::ServoCp;
            pkt.T_matrix = cmd.T_target_base_ee;
            active_commanding_ = true;
            return transport_->send_packet(pkt);
        }
        default:
            return false;
    }
}

// =============================================================================
// DvrkCrtkSensorDriver
// =============================================================================

DvrkCrtkSensorDriver::DvrkCrtkSensorDriver(
    DvrkCrtkSensorConfig config,
    std::shared_ptr<ICrtkTransport> transport)
    : config_(std::move(config))
    , transport_(std::move(transport))
{
    if (config_.udp.arm_namespace.empty() || config_.udp.arm_namespace == "/PSM1") {
        if (!config_.arm_namespace.empty()) {
            config_.udp.arm_namespace = config_.arm_namespace;
        }
    }
    if (!transport_) {
        transport_ = std::make_shared<UdpJsonCrtkTransport>(config_.udp);
    }
}

DvrkCrtkSensorDriver::~DvrkCrtkSensorDriver() {
    stop();
}

std::string DvrkCrtkSensorDriver::driver_name() const {
    return "DvrkCrtkSensorDriver(" + config_.arm_namespace + ")";
}

bool DvrkCrtkSensorDriver::start() {
    if (!transport_ || !transport_->open()) {
        return false;
    }
    running_ = true;
    faulted_ = false;
    has_prev_pos_ = false;
    latest_seq_ = 0;
    last_emitted_seq_ = 0;
    latest_ts_ns_ = 0;
    latest_wrench_6d_.fill(0.0f);
    crtk_state_ = CrtkOperatingStateInfo{};
    return true;
}

void DvrkCrtkSensorDriver::stop() {
    running_ = false;
    if (transport_) {
        transport_->close();
    }
}

bool DvrkCrtkSensorDriver::is_running() const noexcept {
    return running_ && transport_ && transport_->is_open();
}

bool DvrkCrtkSensorDriver::poll_next_frame(HAL::SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }

    constexpr uint32_t kMaxDrainPerPoll = 32U;
    CrtkPacket pkt{};
    for (uint32_t i = 0; i < kMaxDrainPerPoll; ++i) {
        if (!transport_->recv_packet(pkt)) {
            break;
        }
        const uint64_t ts = (pkt.timestamp_ns != 0ULL) ? pkt.timestamp_ns : monotonic_steady_ns();
        if (pkt.kind == CrtkMessageKind::MeasuredCp) {
            if (is_finite_array(pkt.T_matrix.data(), 16U)) {
                latest_T_mm_ = pkt.T_matrix;
                latest_ts_ns_ = ts;
                ++latest_seq_;
            }
        } else if (pkt.kind == CrtkMessageKind::MeasuredCf) {
            if (is_finite_array(pkt.wrench_6d.data(), 6U)) {
                latest_wrench_6d_ = pkt.wrench_6d;
                latest_ts_ns_ = ts;
                ++latest_seq_;
            }
        } else if (pkt.kind == CrtkMessageKind::OperatingState) {
            crtk_state_.state = pkt.operating_state;
            crtk_state_.is_homed = pkt.is_homed;
            crtk_state_.is_busy = pkt.is_busy;
            crtk_state_.seq_id = pkt.seq_id;
            crtk_state_.timestamp_ns = ts;
            if (pkt.operating_state == CrtkOperatingState::FAULT) {
                faulted_ = true;
            } else if (pkt.operating_state == CrtkOperatingState::DISABLED) {
                faulted_ = false;
            }
            latest_ts_ns_ = ts;
            ++latest_seq_;
        }
    }

    if (latest_seq_ == 0ULL || latest_seq_ == last_emitted_seq_) {
        return false;
    }
    last_emitted_seq_ = latest_seq_;

    out_frame = HAL::SensorFrameHeader{};
    out_frame.hw_timestamp_ns = latest_ts_ns_;
    out_frame.frame_seq = latest_seq_;
    out_frame.modality = config_.modality;
    out_frame.dtype_code = static_cast<uint8_t>(HAL::SensorDType::FLOAT32);
    out_frame.ecg_rwave_in_window = true;
    std::copy(latest_T_mm_.begin(), latest_T_mm_.end(), out_frame.T_sensor_to_world);

    const float px = latest_T_mm_[3];
    const float py = latest_T_mm_[7];
    const float pz = latest_T_mm_[11];
    if (has_prev_pos_) {
        out_frame.pose_delta_um[0] = (px - prev_pos_mm_[0]) * 1000.0f;
        out_frame.pose_delta_um[1] = (py - prev_pos_mm_[1]) * 1000.0f;
        out_frame.pose_delta_um[2] = (pz - prev_pos_mm_[2]) * 1000.0f;
    }
    prev_pos_mm_ = {px, py, pz};
    has_prev_pos_ = true;

    const float fx = latest_wrench_6d_[0];
    const float fy = latest_wrench_6d_[1];
    const float fz = latest_wrench_6d_[2];
    out_frame.force_newtons = std::sqrt(fx * fx + fy * fy + fz * fz);
    out_frame.confidence = faulted_ ? 0.0f : 1.0f;
    return true;
}

// =============================================================================
// Ros2CrtkTelemetrySink
// =============================================================================

Ros2CrtkTelemetrySink::Ros2CrtkTelemetrySink(
    Ros2CrtkTelemetryConfig config,
    std::shared_ptr<ICrtkTransport> transport)
    : config_(std::move(config))
    , transport_(std::move(transport))
{
    if (!transport_) {
        if (config_.udp.arm_namespace.empty() || config_.udp.arm_namespace == "/PSM1") {
            config_.udp.arm_namespace = config_.topic_prefix;
        }
        transport_ = std::make_shared<UdpJsonCrtkTransport>(config_.udp);
    }
}

Ros2CrtkTelemetrySink::~Ros2CrtkTelemetrySink() {
    stop();
}

std::string Ros2CrtkTelemetrySink::sink_name() const {
    return "Ros2CrtkTelemetrySink(" + config_.topic_prefix + ")";
}

bool Ros2CrtkTelemetrySink::start() {
    if (running_.load(std::memory_order_acquire)) {
        return true;
    }
    if (!transport_ || !transport_->open()) {
        return false;
    }
    transform_ring_.reset();
    status_ring_.reset();
    image_ring_.reset();
    published_transforms_.store(0ULL, std::memory_order_relaxed);
    published_statuses_.store(0ULL, std::memory_order_relaxed);
    published_image_summaries_.store(0ULL, std::memory_order_relaxed);
    dropped_packets_.store(0ULL, std::memory_order_relaxed);

    running_.store(true, std::memory_order_release);
    publisher_thread_ = std::thread(&Ros2CrtkTelemetrySink::publisher_loop, this);
    return true;
}

void Ros2CrtkTelemetrySink::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (was_running && publisher_thread_.joinable()) {
        publisher_thread_.join();
    }
    if (transport_) {
        transport_->close();
    }
}

bool Ros2CrtkTelemetrySink::publish_transform(const HAL::TelemetryTransformPacket& pkt) noexcept {
    if (!running_.load(std::memory_order_acquire)) {
        return false;
    }
    auto* slot = transform_ring_.claim_write_slot();
    if (!slot) {
        dropped_packets_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }
    *slot = pkt;
    transform_ring_.commit_write_slot();
    return true;
}

bool Ros2CrtkTelemetrySink::publish_status(const HAL::TelemetryStatusPacket& pkt) noexcept {
    if (!running_.load(std::memory_order_acquire)) {
        return false;
    }
    auto* slot = status_ring_.claim_write_slot();
    if (!slot) {
        dropped_packets_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }
    *slot = pkt;
    status_ring_.commit_write_slot();
    return true;
}

bool Ros2CrtkTelemetrySink::publish_image_slice(const HAL::TelemetryImageSlicePacket& pkt) noexcept {
    if (!running_.load(std::memory_order_acquire)) {
        return false;
    }
    auto* slot = image_ring_.claim_write_slot();
    if (!slot) {
        dropped_packets_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }

    TelemetryImageSummary summary{};
    summary.timestamp_ns = pkt.timestamp_ns;
    summary.frame_seq = pkt.frame_seq;
    summary.device_name = pkt.device_name;
    summary.width = pkt.width;
    summary.height = pkt.height;
    summary.channels = pkt.channels;
    summary.modality = pkt.modality;
    summary.dtype = pkt.dtype;
    summary.pixel_spacing_mm = pkt.pixel_spacing_mm;
    summary.T_image_to_world = pkt.T_image_to_world;
    const size_t bytes = std::min<size_t>(pkt.payload_bytes, HAL::TelemetryImageSlicePacket::kMaxInlineSliceBytes);
    summary.payload_bytes = static_cast<uint32_t>(bytes);
    summary.checksum_fnv1a = fnv1a_32(pkt.payload.data(), bytes);

    double sum = 0.0;
    float max_v = 0.0f;
    size_t elem_count = 0U;
    if (pkt.dtype == HAL::SensorDType::FLOAT32 && bytes >= sizeof(float)) {
        elem_count = bytes / sizeof(float);
        for (size_t i = 0; i < elem_count; ++i) {
            float v = 0.0f;
            std::memcpy(&v, pkt.payload.data() + i * sizeof(float), sizeof(float));
            if (std::isfinite(v)) {
                sum += static_cast<double>(v);
                max_v = std::max(max_v, v);
            }
        }
    } else if (pkt.dtype == HAL::SensorDType::UINT16 && bytes >= sizeof(uint16_t)) {
        elem_count = bytes / sizeof(uint16_t);
        for (size_t i = 0; i < elem_count; ++i) {
            uint16_t v = 0U;
            std::memcpy(&v, pkt.payload.data() + i * sizeof(uint16_t), sizeof(uint16_t));
            const float fv = static_cast<float>(v);
            sum += static_cast<double>(fv);
            max_v = std::max(max_v, fv);
        }
    } else if (bytes > 0U) {
        elem_count = bytes;
        for (size_t i = 0; i < elem_count; ++i) {
            const float fv = static_cast<float>(pkt.payload[i]);
            sum += static_cast<double>(fv);
            max_v = std::max(max_v, fv);
        }
    }
    summary.mean_intensity = (elem_count > 0U) ? static_cast<float>(sum / static_cast<double>(elem_count)) : 0.0f;
    summary.max_intensity = max_v;

    *slot = summary;
    image_ring_.commit_write_slot();
    return true;
}

bool Ros2CrtkTelemetrySink::emit_transform(const HAL::TelemetryTransformPacket& pkt) noexcept {
    std::array<float, 3> pos_m{};
    std::array<float, 4> quat{};
    UdpJsonCrtkTransport::matrix_mm_to_pose_m_quat(pkt.T_matrix, pos_m, quat);
    const std::string_view dev = trim_cstr_view(pkt.device_name.data(), pkt.device_name.size());
    const int n = std::snprintf(
        tx_buf_.data(),
        tx_buf_.size(),
        "{\"topic\":\"%s/telemetry/transform\",\"seq\":%llu,\"ts_ns\":%llu,"
        "\"device\":\"%.*s\",\"pos\":[%.6f,%.6f,%.6f],\"quat\":[%.6f,%.6f,%.6f,%.6f],"
        "\"min_sdf_um\":%d,\"residual_um\":%.3f,\"gate\":%s,\"clamped\":%s}",
        config_.topic_prefix.c_str(),
        static_cast<unsigned long long>(pkt.frame_seq),
        static_cast<unsigned long long>(pkt.timestamp_ns),
        static_cast<int>(dev.size()), dev.data(),
        static_cast<double>(pos_m[0]), static_cast<double>(pos_m[1]), static_cast<double>(pos_m[2]),
        static_cast<double>(quat[0]), static_cast<double>(quat[1]),
        static_cast<double>(quat[2]), static_cast<double>(quat[3]),
        static_cast<int>(pkt.min_sdf_um),
        static_cast<double>(pkt.registration_residual_um),
        pkt.actuation_gate ? "true" : "false",
        pkt.workspace_clamped ? "true" : "false");
    if (n <= 0 || static_cast<size_t>(n) >= tx_buf_.size()) {
        return false;
    }
    return transport_->send_raw(std::string_view(tx_buf_.data(), static_cast<size_t>(n)));
}

bool Ros2CrtkTelemetrySink::emit_status(const HAL::TelemetryStatusPacket& pkt) noexcept {
    const std::string_view msg = trim_cstr_view(pkt.status_message.data(), pkt.status_message.size());
    const int n = std::snprintf(
        tx_buf_.data(),
        tx_buf_.size(),
        "{\"topic\":\"%s/telemetry/status\",\"seq\":%llu,\"ts_ns\":%llu,"
        "\"cause\":%u,\"cleared\":%s,\"stale\":%s,\"stale_mask\":%u,"
        "\"min_conf\":%.4f,\"msg\":\"%.*s\"}",
        config_.topic_prefix.c_str(),
        static_cast<unsigned long long>(pkt.frame_seq),
        static_cast<unsigned long long>(pkt.timestamp_ns),
        static_cast<unsigned>(pkt.interlock_cause),
        pkt.interlock_cleared ? "true" : "false",
        pkt.has_stale_sensor ? "true" : "false",
        static_cast<unsigned>(pkt.stale_slot_mask),
        static_cast<double>(pkt.min_tracking_confidence),
        static_cast<int>(msg.size()), msg.data());
    if (n <= 0 || static_cast<size_t>(n) >= tx_buf_.size()) {
        return false;
    }
    return transport_->send_raw(std::string_view(tx_buf_.data(), static_cast<size_t>(n)));
}

bool Ros2CrtkTelemetrySink::emit_image_summary(const TelemetryImageSummary& img) noexcept {
    const std::string_view dev = trim_cstr_view(img.device_name.data(), img.device_name.size());
    const int n = std::snprintf(
        tx_buf_.data(),
        tx_buf_.size(),
        "{\"topic\":\"%s/telemetry/image_summary\",\"seq\":%llu,\"ts_ns\":%llu,"
        "\"device\":\"%.*s\",\"dims\":[%u,%u,%u],\"modality\":%u,\"dtype\":%u,"
        "\"payload_bytes\":%u,\"mean\":%.5f,\"max\":%.5f,\"fnv1a\":%u}",
        config_.topic_prefix.c_str(),
        static_cast<unsigned long long>(img.frame_seq),
        static_cast<unsigned long long>(img.timestamp_ns),
        static_cast<int>(dev.size()), dev.data(),
        static_cast<unsigned>(img.width),
        static_cast<unsigned>(img.height),
        static_cast<unsigned>(img.channels),
        static_cast<unsigned>(img.modality),
        static_cast<unsigned>(img.dtype),
        static_cast<unsigned>(img.payload_bytes),
        static_cast<double>(img.mean_intensity),
        static_cast<double>(img.max_intensity),
        static_cast<unsigned>(img.checksum_fnv1a));
    if (n <= 0 || static_cast<size_t>(n) >= tx_buf_.size()) {
        return false;
    }
    return transport_->send_raw(std::string_view(tx_buf_.data(), static_cast<size_t>(n)));
}

void Ros2CrtkTelemetrySink::publisher_loop() {
    while (running_.load(std::memory_order_acquire) ||
           !transform_ring_.empty() || !status_ring_.empty() || !image_ring_.empty()) {
        bool did_work = false;

        if (const auto* tf = transform_ring_.peek()) {
            if (emit_transform(*tf)) {
                published_transforms_.fetch_add(1ULL, std::memory_order_relaxed);
            }
            transform_ring_.consume();
            did_work = true;
        }
        if (const auto* st = status_ring_.peek()) {
            if (emit_status(*st)) {
                published_statuses_.fetch_add(1ULL, std::memory_order_relaxed);
            }
            status_ring_.consume();
            did_work = true;
        }
        if (const auto* img = image_ring_.peek()) {
            if (emit_image_summary(*img)) {
                published_image_summaries_.fetch_add(1ULL, std::memory_order_relaxed);
            }
            image_ring_.consume();
            did_work = true;
        }

        if (!did_work) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
    }
}

// =============================================================================
// SimulatedDvrkCrtkPeer
// =============================================================================

SimulatedDvrkCrtkPeer::SimulatedDvrkCrtkPeer(SimulatedDvrkPeerConfig config)
    : config_(std::move(config))
    , robot_model_(config_.dof == 6U
        ? SerialRobotModel::make_6dof_surgical_arm()
        : SerialRobotModel::make_7dof_surgical_arm())
{
    config_.dof = static_cast<uint8_t>(std::clamp<uint8_t>(config_.dof, 1U, MAX_ROBOT_ARM_DOF));
    if (config_.udp.arm_namespace.empty() || config_.udp.arm_namespace == "/PSM1") {
        config_.udp.arm_namespace = config_.arm_namespace;
    }
    config_.udp.auto_learn_peer_port = true;
    transport_ = std::make_shared<UdpJsonCrtkTransport>(config_.udp);

    state_.dof = config_.dof;
    std::vector<float> q0(config_.dof, 0.0f);
    const auto fk = robot_model_.forward_kinematics(q0);
    std::copy(std::begin(fk.m), std::end(fk.m), state_.T_base_ee.begin());
    target_T_mm_ = state_.T_base_ee;
}

SimulatedDvrkCrtkPeer::~SimulatedDvrkCrtkPeer() {
    stop();
}

bool SimulatedDvrkCrtkPeer::start() {
    if (running_.load(std::memory_order_acquire)) {
        return true;
    }
    if (!transport_ || !transport_->open()) {
        return false;
    }
    running_.store(true, std::memory_order_release);
    peer_thread_ = std::thread(&SimulatedDvrkCrtkPeer::peer_loop, this);
    return true;
}

void SimulatedDvrkCrtkPeer::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (was_running && peer_thread_.joinable()) {
        peer_thread_.join();
    }
    if (transport_) {
        transport_->close();
    }
}

void SimulatedDvrkCrtkPeer::inject_fault(bool fault_active) noexcept {
    fault_injected_.store(fault_active, std::memory_order_release);
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (fault_active) {
        crtk_state_.state = CrtkOperatingState::FAULT;
        state_.operating_state = RobotOperatingState::Faulted;
        state_.is_faulted = true;
        state_.is_ready = false;
        state_.reflex_or_estop_active = true;
    }
}

void SimulatedDvrkCrtkPeer::inject_heartbeat_dropout(bool drop_all_tx) noexcept {
    dropout_injected_.store(drop_all_tx, std::memory_order_release);
}

void SimulatedDvrkCrtkPeer::inject_external_wrench(const std::array<float, 6>& wrench_6d) noexcept {
    std::lock_guard<std::mutex> lock(state_mutex_);
    injected_wrench_ = wrench_6d;
    state_.external_wrench_6d = wrench_6d;
}

RobotArmState SimulatedDvrkCrtkPeer::current_state() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
}

CrtkOperatingStateInfo SimulatedDvrkCrtkPeer::current_crtk_state() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return crtk_state_;
}

void SimulatedDvrkCrtkPeer::handle_command_packet(const CrtkPacket& pkt) {
    rx_commands_.fetch_add(1ULL, std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (pkt.kind == CrtkMessageKind::StateCommand) {
        switch (pkt.state_command) {
            case CrtkStateCommand::Enable:
                if (!fault_injected_.load(std::memory_order_acquire) &&
                    crtk_state_.state != CrtkOperatingState::FAULT) {
                    crtk_state_.state = CrtkOperatingState::ENABLED;
                    state_.operating_state = crtk_state_.is_homed
                        ? RobotOperatingState::Homed
                        : RobotOperatingState::Monitoring;
                    state_.is_ready = crtk_state_.is_homed;
                }
                break;
            case CrtkStateCommand::Disable:
                if (crtk_state_.state != CrtkOperatingState::FAULT) {
                    crtk_state_.state = CrtkOperatingState::DISABLED;
                    crtk_state_.is_homed = false;
                    state_.operating_state = RobotOperatingState::Disabled;
                    state_.is_ready = false;
                }
                break;
            case CrtkStateCommand::Home:
                if (!fault_injected_.load(std::memory_order_acquire) &&
                    crtk_state_.state != CrtkOperatingState::FAULT) {
                    crtk_state_.state = CrtkOperatingState::ENABLED;
                    crtk_state_.is_homed = true;
                    state_.operating_state = RobotOperatingState::Homed;
                    state_.is_ready = true;
                }
                break;
            case CrtkStateCommand::Unhome:
                crtk_state_.is_homed = false;
                if (crtk_state_.state == CrtkOperatingState::ENABLED) {
                    state_.operating_state = RobotOperatingState::Monitoring;
                    state_.is_ready = false;
                }
                break;
            case CrtkStateCommand::Pause:
                if (crtk_state_.state == CrtkOperatingState::ENABLED) {
                    crtk_state_.state = CrtkOperatingState::PAUSED;
                    state_.operating_state = RobotOperatingState::Disabled;
                    state_.is_ready = false;
                }
                break;
            case CrtkStateCommand::Resume:
                if (crtk_state_.state == CrtkOperatingState::PAUSED &&
                    !fault_injected_.load(std::memory_order_acquire)) {
                    crtk_state_.state = CrtkOperatingState::ENABLED;
                    state_.operating_state = crtk_state_.is_homed
                        ? RobotOperatingState::Homed
                        : RobotOperatingState::Monitoring;
                    state_.is_ready = crtk_state_.is_homed;
                }
                break;
            case CrtkStateCommand::ClearFault:
                fault_injected_.store(false, std::memory_order_release);
                crtk_state_.state = CrtkOperatingState::DISABLED;
                crtk_state_.is_homed = false;
                state_.operating_state = RobotOperatingState::Disabled;
                state_.is_faulted = false;
                state_.is_ready = false;
                state_.reflex_or_estop_active = false;
                break;
            default:
                break;
        }
        return;
    }

    if (fault_injected_.load(std::memory_order_acquire) ||
        crtk_state_.state != CrtkOperatingState::ENABLED ||
        !crtk_state_.is_homed) {
        return;
    }

    if (pkt.kind == CrtkMessageKind::ServoJp) {
        target_q_rad_ = pkt.q_rad;
        has_target_q_ = true;
        has_target_T_ = false;
    } else if (pkt.kind == CrtkMessageKind::ServoCp) {
        target_T_mm_ = pkt.T_matrix;
        has_target_T_ = true;
        has_target_q_ = false;
    } else if (pkt.kind == CrtkMessageKind::ServoJf) {
        target_tau_nm_ = pkt.tau_nm;
    }
}

void SimulatedDvrkCrtkPeer::step_kinematics() {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (fault_injected_.load(std::memory_order_acquire)) {
        crtk_state_.state = CrtkOperatingState::FAULT;
        state_.operating_state = RobotOperatingState::Faulted;
        state_.is_faulted = true;
        state_.is_ready = false;
        state_.reflex_or_estop_active = true;
        state_.dq_rad_s.fill(0.0f);
        return;
    }

    state_.external_wrench_6d = injected_wrench_;
    if (crtk_state_.state != CrtkOperatingState::ENABLED || !crtk_state_.is_homed) {
        state_.dq_rad_s.fill(0.0f);
        return;
    }

    const float dt = 1.0f / static_cast<float>(std::max<uint32_t>(1U, config_.publish_rate_hz));
    if (has_target_q_) {
        constexpr float kAlpha = 0.45f;
        std::vector<float> q_vec(config_.dof, 0.0f);
        for (uint8_t i = 0; i < config_.dof; ++i) {
            const float prev = state_.q_rad[i];
            const float next = prev + kAlpha * (target_q_rad_[i] - prev);
            state_.q_rad[i] = next;
            state_.dq_rad_s[i] = (next - prev) / dt;
            q_vec[i] = next;
        }
        const auto fk = robot_model_.forward_kinematics(q_vec);
        std::copy(std::begin(fk.m), std::end(fk.m), state_.T_base_ee.begin());
        state_.operating_state = RobotOperatingState::Commanding;
    } else if (has_target_T_) {
        constexpr float kAlpha = 0.45f;
        std::array<float, 3> cur_p{};
        std::array<float, 4> cur_q{};
        std::array<float, 3> dst_p{};
        std::array<float, 4> dst_q{};
        UdpJsonCrtkTransport::matrix_mm_to_pose_m_quat(state_.T_base_ee, cur_p, cur_q);
        UdpJsonCrtkTransport::matrix_mm_to_pose_m_quat(target_T_mm_, dst_p, dst_q);

        // Shortest-arc quaternion NLERP
        const float dot = cur_q[0] * dst_q[0] + cur_q[1] * dst_q[1] +
                          cur_q[2] * dst_q[2] + cur_q[3] * dst_q[3];
        if (dot < 0.0f) {
            for (float& v : dst_q) {
                v = -v;
            }
        }
        std::array<float, 3> nxt_p{};
        std::array<float, 4> nxt_q{};
        for (size_t i = 0; i < 3U; ++i) {
            nxt_p[i] = cur_p[i] + kAlpha * (dst_p[i] - cur_p[i]);
        }
        for (size_t i = 0; i < 4U; ++i) {
            nxt_q[i] = cur_q[i] + kAlpha * (dst_q[i] - cur_q[i]);
        }
        (void)UdpJsonCrtkTransport::pose_m_quat_to_matrix_mm(nxt_p, nxt_q, state_.T_base_ee);
        state_.operating_state = RobotOperatingState::Commanding;
    }
    state_.tau_nm = target_tau_nm_;
}

void SimulatedDvrkCrtkPeer::publish_state_cycle() {
    if (dropout_injected_.load(std::memory_order_acquire)) {
        return;
    }
    if (transport_->peer_port() == 0U) {
        return;
    }

    RobotArmState st_snap{};
    CrtkOperatingStateInfo crtk_snap{};
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        st_snap = state_;
        crtk_snap = crtk_state_;
    }

    const uint64_t cycle = tx_cycles_.fetch_add(1ULL, std::memory_order_relaxed) + 1ULL;
    const uint64_t now_ns = monotonic_steady_ns();

    CrtkPacket op{};
    op.kind = CrtkMessageKind::OperatingState;
    op.seq_id = cycle;
    op.timestamp_ns = now_ns;
    op.dof = config_.dof;
    op.operating_state = crtk_snap.state;
    op.is_homed = crtk_snap.is_homed;
    op.is_busy = crtk_snap.is_busy;
    (void)transport_->send_packet(op);

    CrtkPacket js{};
    js.kind = CrtkMessageKind::MeasuredJs;
    js.seq_id = cycle;
    js.timestamp_ns = now_ns;
    js.dof = config_.dof;
    js.q_rad = st_snap.q_rad;
    js.dq_rad_s = st_snap.dq_rad_s;
    js.tau_nm = st_snap.tau_nm;
    (void)transport_->send_packet(js);

    CrtkPacket cp{};
    cp.kind = CrtkMessageKind::MeasuredCp;
    cp.seq_id = cycle;
    cp.timestamp_ns = now_ns;
    cp.dof = config_.dof;
    cp.T_matrix = st_snap.T_base_ee;
    (void)transport_->send_packet(cp);

    CrtkPacket cf{};
    cf.kind = CrtkMessageKind::MeasuredCf;
    cf.seq_id = cycle;
    cf.timestamp_ns = now_ns;
    cf.dof = config_.dof;
    cf.wrench_6d = st_snap.external_wrench_6d;
    (void)transport_->send_packet(cf);
}

void SimulatedDvrkCrtkPeer::peer_loop() {
    const auto period = std::chrono::microseconds(
        1'000'000ULL / std::max<uint32_t>(1U, config_.publish_rate_hz));
    auto next_tick = std::chrono::steady_clock::now();

    while (running_.load(std::memory_order_acquire)) {
        CrtkPacket cmd{};
        for (int i = 0; i < 32; ++i) {
            if (!transport_->recv_packet(cmd)) {
                break;
            }
            handle_command_packet(cmd);
        }

        step_kinematics();
        publish_state_cycle();

        next_tick += period;
        const auto now = std::chrono::steady_clock::now();
        if (next_tick > now) {
            std::this_thread::sleep_until(next_tick);
        } else {
            next_tick = now;
        }
    }
}

// =============================================================================
// JSON Factory Functions
// =============================================================================

namespace {

UdpJsonCrtkConfig parse_udp_config(const HAL::JsonConfigParser& p, const std::string& ns) {
    UdpJsonCrtkConfig udp{};
    udp.arm_namespace = ns;
    udp.bind_ipv4 = p.get_string("bind_ipv4", udp.bind_ipv4);
    udp.bind_port = static_cast<uint16_t>(p.get_uint("bind_port", udp.bind_port));
    udp.peer_ipv4 = p.get_string("peer_ipv4", udp.peer_ipv4);
    udp.peer_port = static_cast<uint16_t>(p.get_uint("peer_port", udp.peer_port));
    udp.auto_learn_peer_port = p.get_bool("auto_learn_peer_port", udp.auto_learn_peer_port);
    return udp;
}

} // namespace

std::shared_ptr<DvrkCrtkArmDriver> create_dvrk_crtk_arm_from_json(
    const std::string& json_config)
{
    HAL::JsonConfigParser p(json_config);
    DvrkCrtkArmConfig cfg{};
    cfg.arm_namespace = p.get_string("arm_namespace", cfg.arm_namespace);
    cfg.dof = static_cast<uint8_t>(std::clamp<uint64_t>(
        p.get_uint("dof", cfg.dof), 1ULL, MAX_ROBOT_ARM_DOF));
    cfg.nominal_rate_hz = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
    cfg.enable_timeout_ms = static_cast<uint32_t>(p.get_uint("enable_timeout_ms", cfg.enable_timeout_ms));
    cfg.udp = parse_udp_config(p, cfg.arm_namespace);
    return std::make_shared<DvrkCrtkArmDriver>(cfg);
}

std::shared_ptr<DvrkCrtkSensorDriver> create_dvrk_crtk_sensor_from_json(
    const std::string& json_config)
{
    HAL::JsonConfigParser p(json_config);
    DvrkCrtkSensorConfig cfg{};
    cfg.arm_namespace = p.get_string("arm_namespace", cfg.arm_namespace);
    cfg.nominal_rate_hz = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
    const std::string mod_str = p.get_string("modality", "");
    if (mod_str == "FORCE_BIO_TELEMETRY") {
        cfg.modality = HAL::SensorModality::FORCE_BIO_TELEMETRY;
    } else if (mod_str == "OPTICAL_TRACKER_6D") {
        cfg.modality = HAL::SensorModality::OPTICAL_TRACKER_6D;
    } else {
        const uint64_t mod_code = p.get_uint("modality", static_cast<uint64_t>(cfg.modality));
        if (mod_code <= static_cast<uint64_t>(HAL::SensorModality::FORCE_BIO_TELEMETRY)) {
            cfg.modality = static_cast<HAL::SensorModality>(mod_code);
        }
    }
    cfg.udp = parse_udp_config(p, cfg.arm_namespace);
    return std::make_shared<DvrkCrtkSensorDriver>(cfg);
}

std::shared_ptr<Ros2CrtkTelemetrySink> create_ros2_crtk_sink_from_json(
    const std::string& json_config)
{
    HAL::JsonConfigParser p(json_config);
    Ros2CrtkTelemetryConfig cfg{};
    cfg.topic_prefix = p.get_string("topic_prefix", cfg.topic_prefix);
    cfg.udp = parse_udp_config(p, cfg.topic_prefix);
    return std::make_shared<Ros2CrtkTelemetrySink>(cfg);
}

} // namespace SurgicalCore::Robotics
