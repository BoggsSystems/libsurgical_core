#include "lab_adapters/openigtlink_driver.hpp"

#include <algorithm>
#include <bit>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace SurgicalCore::HAL {

namespace {

uint64_t monotonic_steady_ns() noexcept {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

void write_be16(uint8_t* dst, uint16_t v) noexcept {
    dst[0] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    dst[1] = static_cast<uint8_t>(v & 0xFFU);
}

void write_be32(uint8_t* dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    dst[3] = static_cast<uint8_t>(v & 0xFFU);
}

void write_be64(uint8_t* dst, uint64_t v) noexcept {
    dst[0] = static_cast<uint8_t>((v >> 56) & 0xFFULL);
    dst[1] = static_cast<uint8_t>((v >> 48) & 0xFFULL);
    dst[2] = static_cast<uint8_t>((v >> 40) & 0xFFULL);
    dst[3] = static_cast<uint8_t>((v >> 32) & 0xFFULL);
    dst[4] = static_cast<uint8_t>((v >> 24) & 0xFFULL);
    dst[5] = static_cast<uint8_t>((v >> 16) & 0xFFULL);
    dst[6] = static_cast<uint8_t>((v >> 8) & 0xFFULL);
    dst[7] = static_cast<uint8_t>(v & 0xFFULL);
}

void write_be_f32(uint8_t* dst, float f) noexcept {
    write_be32(dst, std::bit_cast<uint32_t>(f));
}

uint16_t read_be16(const uint8_t* src) noexcept {
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(src[0]) << 8) |
        static_cast<uint16_t>(src[1]));
}

uint32_t read_be32(const uint8_t* src) noexcept {
    return (static_cast<uint32_t>(src[0]) << 24) |
           (static_cast<uint32_t>(src[1]) << 16) |
           (static_cast<uint32_t>(src[2]) << 8) |
           static_cast<uint32_t>(src[3]);
}

uint64_t read_be64(const uint8_t* src) noexcept {
    return (static_cast<uint64_t>(src[0]) << 56) |
           (static_cast<uint64_t>(src[1]) << 48) |
           (static_cast<uint64_t>(src[2]) << 40) |
           (static_cast<uint64_t>(src[3]) << 32) |
           (static_cast<uint64_t>(src[4]) << 24) |
           (static_cast<uint64_t>(src[5]) << 16) |
           (static_cast<uint64_t>(src[6]) << 8) |
           static_cast<uint64_t>(src[7]);
}

float read_be_f32(const uint8_t* src) noexcept {
    return std::bit_cast<float>(read_be32(src));
}

constexpr std::array<uint64_t, 256> make_ecma182_crc64_table() noexcept {
    std::array<uint64_t, 256> table{};
    for (size_t i = 0; i < 256U; ++i) {
        uint64_t crc = static_cast<uint64_t>(i) << 56;
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & (1ULL << 63)) != 0ULL) {
                crc = (crc << 1) ^ IgtlCodec::kEcma182Poly;
            } else {
                crc <<= 1;
            }
        }
        table[i] = crc;
    }
    return table;
}

inline constexpr auto kEcma182Table = make_ecma182_crc64_table();

void copy_padded_ascii(uint8_t* dst, size_t dst_len, std::string_view src) noexcept {
    std::memset(dst, 0, dst_len);
    const size_t n = std::min(dst_len, src.size());
    if (n > 0U) {
        std::memcpy(dst, src.data(), n);
    }
}

template <size_t N>
void extract_cstr(const uint8_t* src, size_t src_len, std::array<char, N>& dst) noexcept {
    dst.fill('\0');
    const size_t limit = std::min(src_len, N - 1U);
    for (size_t i = 0; i < limit; ++i) {
        if (src[i] == 0U) {
            break;
        }
        dst[i] = static_cast<char>(src[i]);
    }
}

bool decode_3x4_colwise(const uint8_t* src48, std::array<float, 16>& out_row_major) noexcept {
    float f[12]{};
    for (size_t i = 0; i < 12U; ++i) {
        f[i] = read_be_f32(src48 + i * 4U);
        if (!std::isfinite(f[i])) {
            return false;
        }
    }
    out_row_major = {
        f[0], f[3], f[6], f[9],
        f[1], f[4], f[7], f[10],
        f[2], f[5], f[8], f[11],
        0.0f, 0.0f, 0.0f, 1.0f
    };
    return true;
}

bool encode_3x4_colwise(uint8_t* dst48, const std::array<float, 16>& row_major) noexcept {
    const float f[12] = {
        row_major[0], row_major[4], row_major[8],
        row_major[1], row_major[5], row_major[9],
        row_major[2], row_major[6], row_major[10],
        row_major[3], row_major[7], row_major[11]
    };
    for (size_t i = 0; i < 12U; ++i) {
        if (!std::isfinite(f[i])) {
            return false;
        }
        write_be_f32(dst48 + i * 4U, f[i]);
    }
    return true;
}

size_t scalar_byte_width(uint8_t scalar_type) noexcept {
    switch (static_cast<IgtlCodec::ImageScalarType>(scalar_type)) {
        case IgtlCodec::ImageScalarType::INT8:
        case IgtlCodec::ImageScalarType::UINT8:   return 1U;
        case IgtlCodec::ImageScalarType::INT16:
        case IgtlCodec::ImageScalarType::UINT16:  return 2U;
        case IgtlCodec::ImageScalarType::INT32:
        case IgtlCodec::ImageScalarType::UINT32:
        case IgtlCodec::ImageScalarType::FLOAT32: return 4U;
        case IgtlCodec::ImageScalarType::FLOAT64: return 8U;
        default: return 0U;
    }
}

uint8_t dtype_to_igtl_scalar(SensorDType dtype) noexcept {
    switch (dtype) {
        case SensorDType::UINT8:   return static_cast<uint8_t>(IgtlCodec::ImageScalarType::UINT8);
        case SensorDType::UINT16:
        case SensorDType::FLOAT16: return static_cast<uint8_t>(IgtlCodec::ImageScalarType::UINT16);
        case SensorDType::FLOAT32:
        default:                   return static_cast<uint8_t>(IgtlCodec::ImageScalarType::FLOAT32);
    }
}

SensorDType igtl_scalar_to_dtype(uint8_t scalar_type) noexcept {
    switch (static_cast<IgtlCodec::ImageScalarType>(scalar_type)) {
        case IgtlCodec::ImageScalarType::INT8:
        case IgtlCodec::ImageScalarType::UINT8:   return SensorDType::UINT8;
        case IgtlCodec::ImageScalarType::INT16:
        case IgtlCodec::ImageScalarType::UINT16:  return SensorDType::UINT16;
        case IgtlCodec::ImageScalarType::FLOAT32:
        default:                                  return SensorDType::FLOAT32;
    }
}

void bswap_elements_inplace(uint8_t* buf, size_t total_bytes, size_t elem_width) noexcept {
    if (elem_width == 2U) {
        for (size_t i = 0; i + 1U < total_bytes; i += 2U) {
            std::swap(buf[i], buf[i + 1U]);
        }
    } else if (elem_width == 4U) {
        for (size_t i = 0; i + 3U < total_bytes; i += 4U) {
            std::swap(buf[i], buf[i + 3U]);
            std::swap(buf[i + 1U], buf[i + 2U]);
        }
    } else if (elem_width == 8U) {
        for (size_t i = 0; i + 7U < total_bytes; i += 8U) {
            std::swap(buf[i], buf[i + 7U]);
            std::swap(buf[i + 1U], buf[i + 6U]);
            std::swap(buf[i + 2U], buf[i + 5U]);
            std::swap(buf[i + 3U], buf[i + 4U]);
        }
    }
}

bool looks_like_70byte_tdata(const uint8_t* content, size_t content_len) noexcept {
    if (content_len < IgtlCodec::kTDataElementSize70 ||
        (content_len % IgtlCodec::kTDataElementSize70) != 0U) {
        return false;
    }
    const uint8_t tool_type = content[20];
    if (tool_type < 1U || tool_type > 4U) {
        return false;
    }
    // Verify name field is null-padded printable ASCII
    bool seen_null = false;
    for (size_t i = 0; i < 20U; ++i) {
        const uint8_t c = content[i];
        if (c == 0U) {
            seen_null = true;
        } else if (seen_null || c < 0x20U || c > 0x7EU) {
            return false;
        }
    }
    return content[0] != 0U;
}

int tcp_send_flags() noexcept {
#ifdef MSG_NOSIGNAL
    return MSG_NOSIGNAL;
#else
    return 0;
#endif
}

void configure_tcp_socket(int fd) noexcept {
#ifdef SO_NOSIGPIPE
    int nosig = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &nosig, sizeof(nosig));
#endif
    int nodelay = 1;
    (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

int open_tcp_listener(const std::string& bind_ipv4, uint16_t bind_port, uint16_t& out_port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return -1;
    }

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    configure_tcp_socket(fd);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(bind_port);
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
    if (::listen(fd, 8) < 0) {
        ::close(fd);
        return -1;
    }

    sockaddr_in actual{};
    socklen_t actual_len = sizeof(actual);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &actual_len) == 0) {
        out_port = ntohs(actual.sin_port);
    } else {
        out_port = bind_port;
    }
    return fd;
}

int connect_tcp_nonblocking(
    const std::string& host,
    uint16_t port,
    int desired_rcvbuf_bytes,
    uint32_t timeout_ms)
{
    if (host.empty() || port == 0U) {
        return -1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        addrinfo hints{};
        hints.ai_family   = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        addrinfo* res     = nullptr;
        const std::string port_str = std::to_string(port);
        if (::getaddrinfo(host.c_str(), port_str.c_str(), &hints, &res) != 0 || res == nullptr) {
            return -1;
        }
        std::memcpy(&addr, res->ai_addr, sizeof(addr));
        ::freeaddrinfo(res);
    }

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return -1;
    }
    configure_tcp_socket(fd);

    for (int rcv = std::max(desired_rcvbuf_bytes, 65536); rcv >= 65536; rcv /= 2) {
        if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv)) == 0) {
            break;
        }
    }

    const int rc = ::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (rc == 0) {
        return fd;
    }
    if (errno != EINPROGRESS) {
        ::close(fd);
        return -1;
    }

    pollfd pfd{};
    pfd.fd     = fd;
    pfd.events = POLLOUT;
    const int prc = ::poll(&pfd, 1, static_cast<int>(timeout_ms));
    if (prc <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        ::close(fd);
        return -1;
    }

    int so_err = 0;
    socklen_t so_len = sizeof(so_err);
    if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &so_len) < 0 || so_err != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

bool send_all_tcp(int fd, const uint8_t* data, size_t len, uint32_t timeout_ms = 50U) noexcept {
    if (fd < 0 || (data == nullptr && len > 0U)) {
        return false;
    }
    size_t sent = 0U;
    const int flags = tcp_send_flags();
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, flags);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            pollfd pfd{};
            pfd.fd     = fd;
            pfd.events = POLLOUT;
            const int prc = ::poll(&pfd, 1, static_cast<int>(timeout_ms));
            if (prc <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                return false;
            }
            continue;
        }
        return false;
    }
    return true;
}

SensorModality parse_modality_json(const JsonConfigParser& p, SensorModality def) {
    const std::string s = p.get_string("modality", "");
    if (!s.empty()) {
        if (s == "OPTICAL_TRACKER_6D")  return SensorModality::OPTICAL_TRACKER_6D;
        if (s == "ULTRASOUND_3D_PA")    return SensorModality::ULTRASOUND_3D_PA;
        if (s == "OCT_VOLUMETRIC")      return SensorModality::OCT_VOLUMETRIC;
        if (s == "STEREO_RGBD_CV")      return SensorModality::STEREO_RGBD_CV;
        if (s == "FLUORESCENCE_HYPER")  return SensorModality::FLUORESCENCE_HYPER;
        if (s == "FORCE_BIO_TELEMETRY") return SensorModality::FORCE_BIO_TELEMETRY;
    }
    const uint64_t code = p.get_uint("modality", static_cast<uint64_t>(def));
    if (code <= static_cast<uint64_t>(SensorModality::FORCE_BIO_TELEMETRY)) {
        return static_cast<SensorModality>(code);
    }
    return def;
}

} // namespace

// ============================================================================
// 1. IgtlCodec Implementation
// ============================================================================

namespace IgtlCodec {

uint64_t ecma182_crc64(const uint8_t* data, size_t len, uint64_t init_crc) noexcept {
    if (data == nullptr || len == 0U) {
        return init_crc;
    }
    uint64_t crc = init_crc;
    for (size_t i = 0; i < len; ++i) {
        crc = kEcma182Table[((crc >> 56) ^ data[i]) & 0xFFU] ^ (crc << 8);
    }
    return crc;
}

uint64_t ns_to_igtl_timestamp(uint64_t ns) noexcept {
    uint64_t sec = ns / 1'000'000'000ULL;
    const uint64_t rem_ns = ns % 1'000'000'000ULL;
    uint64_t frac = ((rem_ns << 32) + 500'000'000ULL) / 1'000'000'000ULL;
    if (frac >= (1ULL << 32)) {
        ++sec;
        frac -= (1ULL << 32);
    }
    return ((sec & 0xFFFFFFFFULL) << 32) | (frac & 0xFFFFFFFFULL);
}

uint64_t igtl_timestamp_to_ns(uint64_t igtl_ts) noexcept {
    const uint64_t sec  = (igtl_ts >> 32) & 0xFFFFFFFFULL;
    const uint64_t frac = igtl_ts & 0xFFFFFFFFULL;
    const uint64_t sub_ns = ((frac * 1'000'000'000ULL) + (1ULL << 31)) >> 32;
    return sec * 1'000'000'000ULL + sub_ns;
}

void encode_header(
    uint8_t* out_hdr_58,
    uint16_t version,
    std::string_view device_type,
    std::string_view device_name,
    uint64_t timestamp_raw,
    uint64_t body_size,
    uint64_t crc) noexcept
{
    write_be16(out_hdr_58 + 0U, version);
    copy_padded_ascii(out_hdr_58 + 2U, 12U, device_type);
    copy_padded_ascii(out_hdr_58 + 14U, 20U, device_name);
    write_be64(out_hdr_58 + 34U, timestamp_raw);
    write_be64(out_hdr_58 + 42U, body_size);
    write_be64(out_hdr_58 + 50U, crc);
}

bool decode_header(const uint8_t* hdr_58, IgtlHeader& out_hdr) noexcept {
    if (hdr_58 == nullptr) {
        return false;
    }
    out_hdr.version = read_be16(hdr_58 + 0U);
    extract_cstr(hdr_58 + 2U, 12U, out_hdr.device_type);
    extract_cstr(hdr_58 + 14U, 20U, out_hdr.device_name);
    out_hdr.timestamp_raw = read_be64(hdr_58 + 34U);
    out_hdr.body_size     = read_be64(hdr_58 + 42U);
    out_hdr.crc           = read_be64(hdr_58 + 50U);
    return true;
}

bool resolve_body_content(
    const IgtlHeader& hdr,
    const uint8_t* body,
    size_t body_len,
    const uint8_t*& out_content,
    size_t& out_content_len,
    IgtlExtendedHeader* out_ext) noexcept
{
    if (hdr.version == kVersionV1V2) {
        out_content     = body;
        out_content_len = body_len;
        if (out_ext != nullptr) {
            *out_ext = IgtlExtendedHeader{};
        }
        return true;
    }
    if (hdr.version == kVersionV3) {
        if (body == nullptr || body_len < kExtendedHeaderSize) {
            return false;
        }
        IgtlExtendedHeader ext{};
        ext.ext_header_size      = read_be16(body + 0U);
        ext.metadata_header_size = read_be16(body + 2U);
        ext.metadata_size        = read_be32(body + 4U);
        ext.msg_id               = read_be32(body + 8U);
        if (ext.ext_header_size < kExtendedHeaderSize) {
            return false;
        }
        const size_t total_overhead = static_cast<size_t>(ext.ext_header_size) +
                                      static_cast<size_t>(ext.metadata_header_size) +
                                      static_cast<size_t>(ext.metadata_size);
        if (total_overhead > body_len) {
            return false;
        }
        out_content     = body + ext.ext_header_size;
        out_content_len = body_len - total_overhead;
        if (out_ext != nullptr) {
            *out_ext = ext;
        }
        return true;
    }
    return false;
}

bool encode_transform_body(
    uint8_t* out_48,
    const std::array<float, 16>& T_row_major) noexcept
{
    if (out_48 == nullptr) {
        return false;
    }
    return encode_3x4_colwise(out_48, T_row_major);
}

bool decode_transform_body(
    const uint8_t* content,
    size_t content_len,
    std::array<float, 16>& out_T_row_major) noexcept
{
    if (content == nullptr || content_len < kTransformBodySize) {
        return false;
    }
    return decode_3x4_colwise(content, out_T_row_major);
}

size_t encode_tdata_body(
    uint8_t* out_buf,
    size_t out_capacity,
    const std::array<float, 16>* transforms,
    size_t count) noexcept
{
    if (out_buf == nullptr || transforms == nullptr || count == 0U) {
        return 0U;
    }
    const size_t total_bytes = count * kTDataElementSize48;
    if (total_bytes > out_capacity) {
        return 0U;
    }
    for (size_t i = 0; i < count; ++i) {
        if (!encode_3x4_colwise(out_buf + i * kTDataElementSize48, transforms[i])) {
            return 0U;
        }
    }
    return total_bytes;
}

bool decode_tdata_body(
    const uint8_t* content,
    size_t content_len,
    std::array<IgtlTransform, kMaxTDataTools>& out_tools,
    size_t& out_tool_count) noexcept
{
    out_tool_count = 0U;
    if (content == nullptr || content_len == 0U) {
        return false;
    }

    const bool div48 = (content_len % kTDataElementSize48) == 0U;
    const bool div70 = (content_len % kTDataElementSize70) == 0U;
    if (!div48 && !div70) {
        return false;
    }

    bool use_70 = false;
    if (div70 && !div48) {
        use_70 = true;
    } else if (div70 && div48) {
        use_70 = looks_like_70byte_tdata(content, content_len);
    }

    const size_t elem_size = use_70 ? kTDataElementSize70 : kTDataElementSize48;
    const size_t total_tools = content_len / elem_size;
    if (total_tools == 0U) {
        return false;
    }

    // Validate all tool matrices for NaN/Inf, storing up to kMaxTDataTools
    for (size_t i = 0; i < total_tools; ++i) {
        const uint8_t* elem = content + i * elem_size;
        std::array<float, 16> mat{};
        const uint8_t* mat_ptr = use_70 ? (elem + 22U) : elem;
        if (!decode_3x4_colwise(mat_ptr, mat)) {
            out_tool_count = 0U;
            return false;
        }
        if (i < kMaxTDataTools) {
            IgtlTransform& dst = out_tools[i];
            if (use_70) {
                extract_cstr(elem, 20U, dst.tool_name);
                dst.tool_type = elem[20];
            } else {
                dst.tool_name.fill('\0');
                dst.tool_name[0] = 'T';
                dst.tool_name[1] = static_cast<char>('0' + (i % 10U));
                dst.tool_type    = 2U;
            }
            dst.matrix_row_major = mat;
            ++out_tool_count;
        }
    }
    return true;
}

size_t encode_image_body(
    uint8_t* out_buf,
    size_t out_capacity,
    const IgtlImageHeader& img_hdr,
    const void* voxel_data,
    size_t voxel_bytes) noexcept
{
    if (out_buf == nullptr || (voxel_data == nullptr && voxel_bytes > 0U)) {
        return 0U;
    }
    const size_t elem_width = scalar_byte_width(img_hdr.scalar_type);
    if (elem_width == 0U || img_hdr.num_components == 0U) {
        return 0U;
    }
    const uint16_t sv_x = (img_hdr.subvol_size[0] != 0U) ? img_hdr.subvol_size[0] : img_hdr.size[0];
    const uint16_t sv_y = (img_hdr.subvol_size[1] != 0U) ? img_hdr.subvol_size[1] : img_hdr.size[1];
    const uint16_t sv_z = (img_hdr.subvol_size[2] != 0U) ? img_hdr.subvol_size[2] : img_hdr.size[2];
    const size_t expected_bytes = static_cast<size_t>(sv_x) *
                                  static_cast<size_t>(sv_y) *
                                  static_cast<size_t>(sv_z) *
                                  static_cast<size_t>(img_hdr.num_components) *
                                  elem_width;
    if (expected_bytes == 0U || voxel_bytes < expected_bytes ||
        kImageHeaderSize + expected_bytes > out_capacity) {
        return 0U;
    }

    // Scale orientation columns by spacing_mm for OpenIGTLink IMAGE header
    std::array<float, 16> scaled_T = img_hdr.matrix_row_major;
    const float sx = (img_hdr.spacing_mm[0] > 0.0f) ? img_hdr.spacing_mm[0] : 1.0f;
    const float sy = (img_hdr.spacing_mm[1] > 0.0f) ? img_hdr.spacing_mm[1] : 1.0f;
    const float sz = (img_hdr.spacing_mm[2] > 0.0f) ? img_hdr.spacing_mm[2] : 1.0f;
    scaled_T[0] *= sx; scaled_T[4] *= sx; scaled_T[8]  *= sx;
    scaled_T[1] *= sy; scaled_T[5] *= sy; scaled_T[9]  *= sy;
    scaled_T[2] *= sz; scaled_T[6] *= sz; scaled_T[10] *= sz;

    if (!encode_3x4_colwise(out_buf + 12U, scaled_T)) {
        return 0U;
    }

    write_be16(out_buf + 0U, img_hdr.version);
    out_buf[2] = img_hdr.num_components;
    out_buf[3] = img_hdr.scalar_type;
    out_buf[4] = img_hdr.endian;
    out_buf[5] = img_hdr.coordinate;
    write_be16(out_buf + 6U, img_hdr.size[0]);
    write_be16(out_buf + 8U, img_hdr.size[1]);
    write_be16(out_buf + 10U, img_hdr.size[2]);
    write_be16(out_buf + 60U, img_hdr.subvol_offset[0]);
    write_be16(out_buf + 62U, img_hdr.subvol_offset[1]);
    write_be16(out_buf + 64U, img_hdr.subvol_offset[2]);
    write_be16(out_buf + 66U, sv_x);
    write_be16(out_buf + 68U, sv_y);
    write_be16(out_buf + 70U, sv_z);

    uint8_t* dst_voxels = out_buf + kImageHeaderSize;
    std::memcpy(dst_voxels, voxel_data, expected_bytes);
    if (elem_width > 1U) {
        const bool want_big = (img_hdr.endian == static_cast<uint8_t>(ImageEndian::BIG));
        if ((std::endian::native == std::endian::little) == want_big) {
            bswap_elements_inplace(dst_voxels, expected_bytes, elem_width);
        }
    }
    return kImageHeaderSize + expected_bytes;
}

bool decode_image_body(
    const uint8_t* content,
    size_t content_len,
    IgtlImageHeader& out_img_hdr,
    uint8_t* out_slab,
    size_t out_slab_capacity,
    size_t& out_voxel_bytes) noexcept
{
    out_voxel_bytes = 0U;
    if (content == nullptr || content_len < kImageHeaderSize || out_slab == nullptr) {
        return false;
    }

    out_img_hdr.version        = read_be16(content + 0U);
    out_img_hdr.num_components = content[2];
    out_img_hdr.scalar_type    = content[3];
    out_img_hdr.endian         = content[4];
    out_img_hdr.coordinate     = content[5];
    out_img_hdr.size[0]        = read_be16(content + 6U);
    out_img_hdr.size[1]        = read_be16(content + 8U);
    out_img_hdr.size[2]        = read_be16(content + 10U);
    out_img_hdr.subvol_offset[0] = read_be16(content + 60U);
    out_img_hdr.subvol_offset[1] = read_be16(content + 62U);
    out_img_hdr.subvol_offset[2] = read_be16(content + 64U);
    out_img_hdr.subvol_size[0]   = read_be16(content + 66U);
    out_img_hdr.subvol_size[1]   = read_be16(content + 68U);
    out_img_hdr.subvol_size[2]   = read_be16(content + 70U);

    if (out_img_hdr.num_components == 0U ||
        (out_img_hdr.endian != static_cast<uint8_t>(ImageEndian::BIG) &&
         out_img_hdr.endian != static_cast<uint8_t>(ImageEndian::LITTLE))) {
        return false;
    }

    const size_t elem_width = scalar_byte_width(out_img_hdr.scalar_type);
    if (elem_width == 0U) {
        return false;
    }

    std::array<float, 16> raw_T{};
    if (!decode_3x4_colwise(content + 12U, raw_T)) {
        return false;
    }

    // Extract spacing_mm from column norms and normalize rotation matrix
    for (int col = 0; col < 3; ++col) {
        const float cx = raw_T[0 + col];
        const float cy = raw_T[4 + col];
        const float cz = raw_T[8 + col];
        const float norm = std::sqrt(cx * cx + cy * cy + cz * cz);
        out_img_hdr.spacing_mm[static_cast<size_t>(col)] = (norm > 1.0e-6f) ? norm : 1.0f;
        if (norm > 1.0e-6f) {
            const float inv = 1.0f / norm;
            raw_T[0 + col] = cx * inv;
            raw_T[4 + col] = cy * inv;
            raw_T[8 + col] = cz * inv;
        }
    }
    out_img_hdr.matrix_row_major = raw_T;

    const uint16_t sv_x = (out_img_hdr.subvol_size[0] != 0U) ? out_img_hdr.subvol_size[0] : out_img_hdr.size[0];
    const uint16_t sv_y = (out_img_hdr.subvol_size[1] != 0U) ? out_img_hdr.subvol_size[1] : out_img_hdr.size[1];
    const uint16_t sv_z = (out_img_hdr.subvol_size[2] != 0U) ? out_img_hdr.subvol_size[2] : out_img_hdr.size[2];
    if (sv_x == 0U || sv_y == 0U || sv_z == 0U) {
        return false;
    }
    if (static_cast<uint32_t>(out_img_hdr.subvol_offset[0]) + sv_x > out_img_hdr.size[0] ||
        static_cast<uint32_t>(out_img_hdr.subvol_offset[1]) + sv_y > out_img_hdr.size[1] ||
        static_cast<uint32_t>(out_img_hdr.subvol_offset[2]) + sv_z > out_img_hdr.size[2]) {
        return false;
    }

    const size_t voxel_bytes = static_cast<size_t>(sv_x) *
                               static_cast<size_t>(sv_y) *
                               static_cast<size_t>(sv_z) *
                               static_cast<size_t>(out_img_hdr.num_components) *
                               elem_width;
    if (voxel_bytes == 0U ||
        kImageHeaderSize + voxel_bytes > content_len ||
        voxel_bytes > out_slab_capacity) {
        return false;
    }

    std::memcpy(out_slab, content + kImageHeaderSize, voxel_bytes);
    if (elem_width > 1U) {
        const bool wire_is_big = (out_img_hdr.endian == static_cast<uint8_t>(ImageEndian::BIG));
        if ((std::endian::native == std::endian::little) == wire_is_big) {
            bswap_elements_inplace(out_slab, voxel_bytes, elem_width);
        }
    }
    out_voxel_bytes = voxel_bytes;
    return true;
}

size_t encode_status_body(
    uint8_t* out_buf,
    size_t out_capacity,
    uint16_t code,
    uint64_t sub_code,
    std::string_view error_name,
    std::string_view status_text) noexcept
{
    if (out_buf == nullptr) {
        return 0U;
    }
    const size_t text_len = status_text.size() + 1U; // include NUL terminator
    const size_t total_len = kStatusHeaderSize + text_len;
    if (total_len > out_capacity) {
        return 0U;
    }
    write_be16(out_buf + 0U, code);
    write_be64(out_buf + 2U, sub_code);
    copy_padded_ascii(out_buf + 10U, 20U, error_name);
    if (!status_text.empty()) {
        std::memcpy(out_buf + kStatusHeaderSize, status_text.data(), status_text.size());
    }
    out_buf[kStatusHeaderSize + status_text.size()] = 0U;
    return total_len;
}

bool decode_status_body(
    const uint8_t* content,
    size_t content_len,
    IgtlStatus& out_status) noexcept
{
    if (content == nullptr || content_len < kStatusHeaderSize) {
        return false;
    }
    out_status.code     = read_be16(content + 0U);
    out_status.sub_code = read_be64(content + 2U);
    extract_cstr(content + 10U, 20U, out_status.error_name);
    const size_t text_bytes = content_len - kStatusHeaderSize;
    extract_cstr(content + kStatusHeaderSize, text_bytes, out_status.status_text);
    return true;
}

size_t finalize_frame(
    uint8_t* frame_buf,
    size_t frame_capacity,
    uint16_t version,
    std::string_view device_type,
    std::string_view device_name,
    uint64_t timestamp_raw,
    size_t body_size) noexcept
{
    if (frame_buf == nullptr || kHeaderSize + body_size > frame_capacity) {
        return 0U;
    }
    const uint64_t crc = ecma182_crc64(frame_buf + kHeaderSize, body_size);
    encode_header(frame_buf, version, device_type, device_name, timestamp_raw, body_size, crc);
    return kHeaderSize + body_size;
}

} // namespace IgtlCodec

// ============================================================================
// 2. OpenIgtLinkClientDriver Implementation
// ============================================================================

OpenIgtLinkClientDriver::OpenIgtLinkClientDriver(OpenIgtLinkClientConfig cfg)
    : cfg_(std::move(cfg)) {}

OpenIgtLinkClientDriver::~OpenIgtLinkClientDriver() {
    stop();
}

std::string OpenIgtLinkClientDriver::driver_name() const {
    switch (cfg_.modality) {
        case SensorModality::ULTRASOUND_3D_PA: return "OpenIGTLink_TCP_Ultrasound3D_Client";
        case SensorModality::OCT_VOLUMETRIC:   return "OpenIGTLink_TCP_OCT_Client";
        case SensorModality::OPTICAL_TRACKER_6D:
        default:                               return "OpenIGTLink_TCP_OpticalTracker6D_Client";
    }
}

bool OpenIgtLinkClientDriver::start() {
    if (is_running()) {
        return true;
    }

    const size_t slab_bytes = std::max<size_t>(cfg_.max_image_bytes, 4096U);
    for (auto& slab : payload_slabs_) {
        slab.assign(slab_bytes, 0U);
    }
    next_slab_cursor_ = 0U;

    const size_t rx_cap = IgtlCodec::kHeaderSize + std::max<size_t>(cfg_.max_body_bytes, slab_bytes + 256U);
    rx_buf_.assign(rx_cap, 0U);
    rx_len_ = 0U;
    parse_state_ = RxParseState::READING_MESSAGE;
    oversized_remaining_ = 0ULL;
    has_prev_translation_ = false;
    prev_translation_mm_ = {0.0f, 0.0f, 0.0f};
    frame_seq_ = 0ULL;
    latest_tdata_count_ = 0U;
    tdata_seq_.store(0ULL, std::memory_order_release);

    completed_ring_.reset();
    status_ring_.reset();

    sock_fd_ = connect_tcp_nonblocking(
        cfg_.server_host, cfg_.server_port, cfg_.so_rcvbuf_bytes, cfg_.connect_timeout_ms);
    if (sock_fd_ < 0) {
        return false;
    }

    peer_connected_.store(true, std::memory_order_release);
    running_.store(true, std::memory_order_release);

    if (cfg_.spawn_rx_thread) {
        rx_thread_ = std::thread(&OpenIgtLinkClientDriver::rx_thread_loop, this);
    }
    return true;
}

void OpenIgtLinkClientDriver::stop() {
    running_.store(false, std::memory_order_release);
    peer_connected_.store(false, std::memory_order_release);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

void OpenIgtLinkClientDriver::rx_thread_loop() {
    while (running_.load(std::memory_order_acquire)) {
        const uint32_t parsed = drain_socket_nonblocking();
        if (parsed == 0U && sock_fd_ >= 0) {
            pollfd pfd{};
            pfd.fd     = sock_fd_;
            pfd.events = POLLIN;
            (void)::poll(&pfd, 1, 2);
        } else if (sock_fd_ < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
}

uint32_t OpenIgtLinkClientDriver::drain_socket_nonblocking() {
    if (sock_fd_ < 0 || !is_running()) {
        return 0U;
    }

    const uint64_t before = frames_received_.load(std::memory_order_relaxed) +
                            status_received_.load(std::memory_order_relaxed);

    for (uint32_t iter = 0; iter < 256U; ++iter) {
        if (parse_state_ == RxParseState::SKIPPING_OVERSIZED) {
            if (rx_len_ > 0U) {
                const size_t drop_now = static_cast<size_t>(
                    std::min<uint64_t>(rx_len_, oversized_remaining_));
                if (drop_now < rx_len_) {
                    std::memmove(rx_buf_.data(), rx_buf_.data() + drop_now, rx_len_ - drop_now);
                }
                rx_len_ -= drop_now;
                oversized_remaining_ -= drop_now;
                if (oversized_remaining_ == 0ULL) {
                    parse_state_ = RxParseState::READING_MESSAGE;
                    process_rx_buffer();
                    continue;
                }
            }

            const size_t chunk = static_cast<size_t>(
                std::min<uint64_t>(rx_buf_.size(), oversized_remaining_));
            if (chunk == 0U) {
                parse_state_ = RxParseState::READING_MESSAGE;
                continue;
            }
            const ssize_t n = ::recv(sock_fd_, rx_buf_.data(), chunk, MSG_DONTWAIT);
            if (n > 0) {
                oversized_remaining_ -= static_cast<uint64_t>(n);
                if (oversized_remaining_ == 0ULL) {
                    parse_state_ = RxParseState::READING_MESSAGE;
                }
                continue;
            }
            if (n == 0) {
                peer_connected_.store(false, std::memory_order_release);
                ::close(sock_fd_);
                sock_fd_ = -1;
                break;
            }
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            peer_connected_.store(false, std::memory_order_release);
            ::close(sock_fd_);
            sock_fd_ = -1;
            break;
        }

        const size_t avail = rx_buf_.size() - rx_len_;
        bool socket_drained = false;
        if (avail > 0U) {
            const ssize_t n = ::recv(sock_fd_, rx_buf_.data() + rx_len_, avail, MSG_DONTWAIT);
            if (n > 0) {
                rx_len_ += static_cast<size_t>(n);
            } else if (n == 0) {
                peer_connected_.store(false, std::memory_order_release);
                ::close(sock_fd_);
                sock_fd_ = -1;
                socket_drained = true;
            } else if (errno == EINTR) {
                continue;
            } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                socket_drained = true;
            } else {
                peer_connected_.store(false, std::memory_order_release);
                ::close(sock_fd_);
                sock_fd_ = -1;
                socket_drained = true;
            }
        }

        const size_t prev_len = rx_len_;
        process_rx_buffer();

        if (socket_drained && rx_len_ == prev_len) {
            break;
        }
        if (sock_fd_ < 0 && parse_state_ == RxParseState::READING_MESSAGE &&
            rx_len_ < IgtlCodec::kHeaderSize) {
            break;
        }
    }

    const uint64_t after = frames_received_.load(std::memory_order_relaxed) +
                           status_received_.load(std::memory_order_relaxed);
    return static_cast<uint32_t>(after - before);
}

void OpenIgtLinkClientDriver::process_rx_buffer() {
    size_t offset = 0U;

    while (parse_state_ == RxParseState::READING_MESSAGE &&
           (rx_len_ - offset) >= IgtlCodec::kHeaderSize) {
        IgtlCodec::IgtlHeader hdr{};
        (void)IgtlCodec::decode_header(rx_buf_.data() + offset, hdr);

        if (hdr.version != IgtlCodec::kVersionV1V2 && hdr.version != IgtlCodec::kVersionV3) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            offset += IgtlCodec::kHeaderSize;
            continue;
        }

        if (hdr.body_size > cfg_.max_body_bytes) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            oversized_drops_.fetch_add(1, std::memory_order_relaxed);
            offset += IgtlCodec::kHeaderSize;

            const size_t remaining_in_buf = rx_len_ - offset;
            if (hdr.body_size <= remaining_in_buf) {
                offset += static_cast<size_t>(hdr.body_size);
                continue;
            }
            oversized_remaining_ = hdr.body_size - remaining_in_buf;
            offset = rx_len_;
            parse_state_ = RxParseState::SKIPPING_OVERSIZED;
            break;
        }

        const size_t total_msg_bytes = IgtlCodec::kHeaderSize + static_cast<size_t>(hdr.body_size);
        if ((rx_len_ - offset) < total_msg_bytes) {
            break; // Wait for remainder of split TCP packet
        }

        const uint8_t* body_ptr = rx_buf_.data() + offset + IgtlCodec::kHeaderSize;
        const size_t body_len = static_cast<size_t>(hdr.body_size);
        const uint64_t computed_crc = IgtlCodec::ecma182_crc64(body_ptr, body_len);
        if (computed_crc != hdr.crc) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            crc_error_drops_.fetch_add(1, std::memory_order_relaxed);
        } else {
            handle_decoded_message(hdr, body_ptr, body_len);
        }

        offset += total_msg_bytes;
    }

    if (offset > 0U) {
        if (offset < rx_len_) {
            std::memmove(rx_buf_.data(), rx_buf_.data() + offset, rx_len_ - offset);
        }
        rx_len_ -= offset;
    }
}

void OpenIgtLinkClientDriver::handle_decoded_message(
    const IgtlCodec::IgtlHeader& hdr,
    const uint8_t* body,
    size_t body_len)
{
    const uint8_t* content = nullptr;
    size_t content_len = 0U;
    if (!IgtlCodec::resolve_body_content(hdr, body, body_len, content, content_len)) {
        dropped_packets_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    const std::string_view dev_type(hdr.device_type.data());
    const std::string_view dev_name(hdr.device_name.data());
    if (!cfg_.target_device_name.empty() && dev_name != cfg_.target_device_name) {
        return;
    }

    const uint64_t ts_ns = (hdr.timestamp_raw != 0ULL)
                               ? IgtlCodec::igtl_timestamp_to_ns(hdr.timestamp_raw)
                               : monotonic_steady_ns();

    if (dev_type == "STATUS") {
        IgtlCodec::IgtlStatus st{};
        if (!IgtlCodec::decode_status_body(content, content_len, st)) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        st.timestamp_ns = ts_ns;
        if (!cfg_.spawn_rx_thread && status_ring_.size() >= kStatusRingCapacity) {
            status_ring_.consume();
        }
        auto* slot = status_ring_.claim_write_slot();
        if (slot != nullptr) {
            *slot = st;
            status_ring_.commit_write_slot();
        }
        status_received_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    if (dev_type == "TRANSFORM") {
        if (cfg_.strict_modality_filter && is_volumetric()) {
            return;
        }
        std::array<float, 16> T{};
        if (!IgtlCodec::decode_transform_body(content, content_len, T)) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            nan_matrix_drops_.fetch_add(1, std::memory_order_relaxed);
            return;
        }

        SensorFrameHeader frame{};
        frame.hw_timestamp_ns     = ts_ns;
        frame.frame_seq           = ++frame_seq_;
        frame.modality            = SensorModality::OPTICAL_TRACKER_6D;
        frame.dtype_code          = static_cast<uint8_t>(SensorDType::FLOAT32);
        frame.ecg_rwave_in_window = true;
        std::copy(T.begin(), T.end(), std::begin(frame.T_sensor_to_world));
        update_pose_delta(frame);
        frame.confidence          = 1.0f;
        frame.zero_copy_data_ptr  = nullptr;
        frame.data_bytes          = 0ULL;

        push_frame_to_ring(frame);
        frames_received_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    if (dev_type == "TDATA") {
        if (cfg_.strict_modality_filter && is_volumetric()) {
            return;
        }
        std::array<IgtlCodec::IgtlTransform, IgtlCodec::kMaxTDataTools> tools{};
        size_t count = 0U;
        if (!IgtlCodec::decode_tdata_body(content, content_len, tools, count) || count == 0U) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            nan_matrix_drops_.fetch_add(1, std::memory_order_relaxed);
            return;
        }

        const uint64_t prev_seq = tdata_seq_.load(std::memory_order_relaxed);
        tdata_seq_.store(prev_seq + 1ULL, std::memory_order_release); // odd = writing
        for (size_t i = 0; i < count; ++i) {
            latest_tdata_[i] = tools[i];
        }
        latest_tdata_count_ = count;
        tdata_seq_.store(prev_seq + 2ULL, std::memory_order_release); // even = ready

        const size_t idx = (cfg_.target_tool_index < count) ? cfg_.target_tool_index : 0U;
        SensorFrameHeader frame{};
        frame.hw_timestamp_ns     = ts_ns;
        frame.frame_seq           = ++frame_seq_;
        frame.modality            = SensorModality::OPTICAL_TRACKER_6D;
        frame.dtype_code          = static_cast<uint8_t>(SensorDType::FLOAT32);
        frame.ecg_rwave_in_window = true;
        std::copy(tools[idx].matrix_row_major.begin(),
                  tools[idx].matrix_row_major.end(),
                  std::begin(frame.T_sensor_to_world));
        update_pose_delta(frame);
        frame.confidence          = 1.0f;
        frame.zero_copy_data_ptr  = nullptr;
        frame.data_bytes          = 0ULL;

        push_frame_to_ring(frame);
        frames_received_.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    if (dev_type == "IMAGE") {
        if (cfg_.strict_modality_filter && !is_volumetric()) {
            return;
        }
        // Protect queued slabs if ring is saturated
        if (completed_ring_.size() >= kSlabPoolSize - 1U) {
            if (!cfg_.spawn_rx_thread) {
                completed_ring_.consume();
            } else {
                dropped_packets_.fetch_add(1, std::memory_order_relaxed);
                return;
            }
        }

        const uint32_t slab_idx = next_slab_cursor_;
        auto& slab = payload_slabs_[slab_idx];
        IgtlCodec::IgtlImageHeader img_hdr{};
        size_t voxel_bytes = 0U;
        if (!IgtlCodec::decode_image_body(
                content, content_len, img_hdr, slab.data(), slab.size(), voxel_bytes)) {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        next_slab_cursor_ = (next_slab_cursor_ + 1U) % static_cast<uint32_t>(kSlabPoolSize);

        const uint16_t sv_x = (img_hdr.subvol_size[0] != 0U) ? img_hdr.subvol_size[0] : img_hdr.size[0];
        const uint16_t sv_y = (img_hdr.subvol_size[1] != 0U) ? img_hdr.subvol_size[1] : img_hdr.size[1];
        const uint16_t sv_z = (img_hdr.subvol_size[2] != 0U) ? img_hdr.subvol_size[2] : img_hdr.size[2];

        SensorFrameHeader frame{};
        frame.hw_timestamp_ns     = ts_ns;
        frame.frame_seq           = ++frame_seq_;
        frame.modality            = is_volumetric() ? cfg_.modality : SensorModality::ULTRASOUND_3D_PA;
        frame.dtype_code          = static_cast<uint8_t>(igtl_scalar_to_dtype(img_hdr.scalar_type));
        frame.ecg_rwave_in_window = true;
        frame.dims[0]             = sv_x;
        frame.dims[1]             = sv_y;
        frame.dims[2]             = sv_z;
        frame.dims[3]             = img_hdr.num_components;
        frame.voxel_um[0]         = img_hdr.spacing_mm[0] * 1000.0f;
        frame.voxel_um[1]         = img_hdr.spacing_mm[1] * 1000.0f;
        frame.voxel_um[2]         = img_hdr.spacing_mm[2] * 1000.0f;
        std::copy(img_hdr.matrix_row_major.begin(),
                  img_hdr.matrix_row_major.end(),
                  std::begin(frame.T_sensor_to_world));
        frame.confidence          = 1.0f;
        frame.zero_copy_data_ptr  = slab.data();
        frame.data_bytes          = voxel_bytes;

        push_frame_to_ring(frame);
        frames_received_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
}

void OpenIgtLinkClientDriver::update_pose_delta(SensorFrameHeader& frame) noexcept {
    const float tx = frame.T_sensor_to_world[3];
    const float ty = frame.T_sensor_to_world[7];
    const float tz = frame.T_sensor_to_world[11];
    if (has_prev_translation_) {
        frame.pose_delta_um[0] = (tx - prev_translation_mm_[0]) * 1000.0f;
        frame.pose_delta_um[1] = (ty - prev_translation_mm_[1]) * 1000.0f;
        frame.pose_delta_um[2] = (tz - prev_translation_mm_[2]) * 1000.0f;
    } else {
        has_prev_translation_ = true;
        frame.pose_delta_um[0] = 0.0f;
        frame.pose_delta_um[1] = 0.0f;
        frame.pose_delta_um[2] = 0.0f;
    }
    prev_translation_mm_ = {tx, ty, tz};
}

void OpenIgtLinkClientDriver::push_frame_to_ring(const SensorFrameHeader& frame) noexcept {
    auto* slot = completed_ring_.claim_write_slot();
    if (slot == nullptr) {
        if (!cfg_.spawn_rx_thread) {
            completed_ring_.consume();
            slot = completed_ring_.claim_write_slot();
        } else {
            dropped_packets_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
    }
    if (slot != nullptr) {
        *slot = frame;
        completed_ring_.commit_write_slot();
    }
}

bool OpenIgtLinkClientDriver::poll_next_frame(SensorFrameHeader& out_frame) {
    if (!is_running()) {
        return false;
    }
    if (!cfg_.spawn_rx_thread) {
        (void)drain_socket_nonblocking();
    }
    const auto* ptr = completed_ring_.peek();
    if (ptr == nullptr) {
        return false;
    }
    out_frame = *ptr;
    completed_ring_.consume();
    return true;
}

bool OpenIgtLinkClientDriver::poll_next_status(IgtlCodec::IgtlStatus& out_status) noexcept {
    if (!is_running()) {
        return false;
    }
    if (!cfg_.spawn_rx_thread) {
        (void)drain_socket_nonblocking();
    }
    const auto* ptr = status_ring_.peek();
    if (ptr == nullptr) {
        return false;
    }
    out_status = *ptr;
    status_ring_.consume();
    return true;
}

size_t OpenIgtLinkClientDriver::copy_latest_tdata(
    std::array<IgtlCodec::IgtlTransform, IgtlCodec::kMaxTDataTools>& out_tools) const noexcept
{
    for (int attempt = 0; attempt < 16; ++attempt) {
        const uint64_t s1 = tdata_seq_.load(std::memory_order_acquire);
        if ((s1 & 1ULL) != 0ULL) {
            continue;
        }
        const size_t count = latest_tdata_count_;
        for (size_t i = 0; i < count; ++i) {
            out_tools[i] = latest_tdata_[i];
        }
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint64_t s2 = tdata_seq_.load(std::memory_order_acquire);
        if (s1 == s2) {
            return count;
        }
    }
    return 0U;
}

std::shared_ptr<OpenIgtLinkClientDriver> create_openigtlink_client_from_json(
    const std::string& json_config)
{
    JsonConfigParser p(json_config);
    OpenIgtLinkClientConfig cfg{};
    const std::string host = p.get_string("server_host", "");
    cfg.server_host = !host.empty() ? host : p.get_string("host", cfg.server_host);

    const uint64_t port = p.get_uint("server_port", 0ULL);
    cfg.server_port = (port != 0ULL)
                          ? static_cast<uint16_t>(port)
                          : static_cast<uint16_t>(p.get_uint("port", cfg.server_port));

    cfg.modality             = parse_modality_json(p, cfg.modality);
    cfg.nominal_rate_hz      = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
    cfg.max_image_bytes      = static_cast<size_t>(p.get_uint("max_image_bytes", cfg.max_image_bytes));
    cfg.max_body_bytes       = static_cast<size_t>(p.get_uint("max_body_bytes", cfg.max_body_bytes));
    cfg.connect_timeout_ms   = static_cast<uint32_t>(p.get_uint("connect_timeout_ms", cfg.connect_timeout_ms));
    cfg.spawn_rx_thread      = p.get_bool("spawn_rx_thread", cfg.spawn_rx_thread);
    cfg.strict_modality_filter = p.get_bool("strict_modality_filter", cfg.strict_modality_filter);
    cfg.target_device_name   = p.get_string("target_device_name", cfg.target_device_name);
    cfg.target_tool_index    = static_cast<uint32_t>(p.get_uint("target_tool_index", cfg.target_tool_index));
    return std::make_shared<OpenIgtLinkClientDriver>(std::move(cfg));
}

// ============================================================================
// 3. OpenIgtLinkServerSink Implementation
// ============================================================================

OpenIgtLinkServerSink::OpenIgtLinkServerSink(OpenIgtLinkServerConfig cfg)
    : cfg_(std::move(cfg))
{
    client_fds_.fill(-1);
}

OpenIgtLinkServerSink::~OpenIgtLinkServerSink() {
    stop();
}

bool OpenIgtLinkServerSink::start() {
    if (is_running()) {
        return true;
    }

    tx_scratch_.assign(kTxScratchBytes, 0U);
    transform_ring_.reset();
    status_ring_.reset();
    image_ring_.reset();
    client_fds_.fill(-1);
    connected_clients_.store(0U, std::memory_order_release);

    uint16_t port = 0U;
    listen_fd_ = open_tcp_listener(cfg_.bind_ipv4, cfg_.bind_port, port);
    if (listen_fd_ < 0) {
        return false;
    }

    bound_port_.store(port, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    worker_thread_ = std::thread(&OpenIgtLinkServerSink::server_thread_loop, this);
    return true;
}

void OpenIgtLinkServerSink::stop() {
    running_.store(false, std::memory_order_release);
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
    for (size_t i = 0; i < kMaxClients; ++i) {
        close_client_slot(i);
    }
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    bound_port_.store(0U, std::memory_order_release);
    connected_clients_.store(0U, std::memory_order_release);
}

bool OpenIgtLinkServerSink::publish_transform(const TelemetryTransformPacket& pkt) noexcept {
    if (!is_running()) {
        return false;
    }
    auto* slot = transform_ring_.claim_write_slot();
    if (slot == nullptr) {
        dropped_tx_packets_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    *slot = pkt;
    transform_ring_.commit_write_slot();
    return true;
}

bool OpenIgtLinkServerSink::publish_status(const TelemetryStatusPacket& pkt) noexcept {
    if (!is_running()) {
        return false;
    }
    auto* slot = status_ring_.claim_write_slot();
    if (slot == nullptr) {
        dropped_tx_packets_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    *slot = pkt;
    status_ring_.commit_write_slot();
    return true;
}

bool OpenIgtLinkServerSink::publish_image_slice(const TelemetryImageSlicePacket& pkt) noexcept {
    if (!is_running()) {
        return false;
    }
    auto* slot = image_ring_.claim_write_slot();
    if (slot == nullptr) {
        dropped_tx_packets_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    *slot = pkt;
    image_ring_.commit_write_slot();
    return true;
}

void OpenIgtLinkServerSink::close_client_slot(size_t idx) {
    if (idx < kMaxClients && client_fds_[idx] >= 0) {
        ::close(client_fds_[idx]);
        client_fds_[idx] = -1;
        size_t active = 0U;
        for (int fd : client_fds_) {
            if (fd >= 0) {
                ++active;
            }
        }
        connected_clients_.store(active, std::memory_order_release);
    }
}

void OpenIgtLinkServerSink::accept_pending_clients() {
    if (listen_fd_ < 0) {
        return;
    }
    const size_t limit = std::min(cfg_.max_clients, kMaxClients);
    for (size_t attempt = 0; attempt < limit; ++attempt) {
        sockaddr_in cli_addr{};
        socklen_t cli_len = sizeof(cli_addr);
        const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&cli_addr), &cli_len);
        if (cfd < 0) {
            break;
        }
        configure_tcp_socket(cfd);

        bool stored = false;
        for (size_t i = 0; i < limit; ++i) {
            if (client_fds_[i] < 0) {
                client_fds_[i] = cfd;
                stored = true;
                break;
            }
        }
        if (!stored) {
            ::close(cfd);
            break;
        }
    }

    size_t active = 0U;
    for (int fd : client_fds_) {
        if (fd >= 0) {
            ++active;
        }
    }
    connected_clients_.store(active, std::memory_order_release);
}

void OpenIgtLinkServerSink::broadcast_tx_buffer(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0U) {
        return;
    }
    for (size_t i = 0; i < kMaxClients; ++i) {
        const int cfd = client_fds_[i];
        if (cfd < 0) {
            continue;
        }
        if (!send_all_tcp(cfd, data, len, 50U)) {
            close_client_slot(i);
        }
    }
}

void OpenIgtLinkServerSink::server_thread_loop() {
    while (running_.load(std::memory_order_acquire)) {
        accept_pending_clients();

        bool did_work = false;
        const size_t has_clients = connected_clients_.load(std::memory_order_acquire);

        while (const auto* pkt = transform_ring_.peek()) {
            did_work = true;
            if (has_clients > 0U) {
                const uint64_t ts_raw = IgtlCodec::ns_to_igtl_timestamp(pkt->timestamp_ns);
                std::string_view dev_name(pkt->device_name.data());
                if (dev_name.empty()) {
                    dev_name = cfg_.device_name;
                }
                if (IgtlCodec::encode_transform_body(
                        tx_scratch_.data() + IgtlCodec::kHeaderSize, pkt->T_matrix)) {
                    const size_t frame_bytes = IgtlCodec::finalize_frame(
                        tx_scratch_.data(),
                        tx_scratch_.size(),
                        IgtlCodec::kVersionV1V2,
                        "TRANSFORM",
                        dev_name,
                        ts_raw,
                        IgtlCodec::kTransformBodySize);
                    if (frame_bytes > 0U) {
                        broadcast_tx_buffer(tx_scratch_.data(), frame_bytes);
                        frames_sent_.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            }
            transform_ring_.consume();
        }

        while (const auto* pkt = status_ring_.peek()) {
            did_work = true;
            if (has_clients > 0U) {
                const uint64_t ts_raw = IgtlCodec::ns_to_igtl_timestamp(pkt->timestamp_ns);
                uint16_t code = static_cast<uint16_t>(IgtlCodec::StatusCode::STATUS_OK);
                std::string_view err_name = "OK";
                if (pkt->has_stale_sensor) {
                    code     = static_cast<uint16_t>(IgtlCodec::StatusCode::STATUS_TIME_OUT);
                    err_name = "STALE_SENSOR";
                } else if (!pkt->interlock_cleared) {
                    code     = static_cast<uint16_t>(IgtlCodec::StatusCode::STATUS_DISABLED);
                    err_name = "INTERLOCK";
                }
                const uint64_t sub_code = static_cast<uint64_t>(pkt->interlock_cause) |
                                          (static_cast<uint64_t>(pkt->stale_slot_mask) << 32);
                const std::string_view msg(pkt->status_message.data());
                const size_t body_bytes = IgtlCodec::encode_status_body(
                    tx_scratch_.data() + IgtlCodec::kHeaderSize,
                    tx_scratch_.size() - IgtlCodec::kHeaderSize,
                    code,
                    sub_code,
                    err_name,
                    msg);
                if (body_bytes > 0U) {
                    const size_t frame_bytes = IgtlCodec::finalize_frame(
                        tx_scratch_.data(),
                        tx_scratch_.size(),
                        IgtlCodec::kVersionV1V2,
                        "STATUS",
                        cfg_.device_name,
                        ts_raw,
                        body_bytes);
                    if (frame_bytes > 0U) {
                        broadcast_tx_buffer(tx_scratch_.data(), frame_bytes);
                        frames_sent_.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            }
            status_ring_.consume();
        }

        while (const auto* pkt = image_ring_.peek()) {
            did_work = true;
            if (has_clients > 0U && pkt->width > 0U && pkt->height > 0U && pkt->payload_bytes > 0U) {
                const uint64_t ts_raw = IgtlCodec::ns_to_igtl_timestamp(pkt->timestamp_ns);
                std::string_view dev_name(pkt->device_name.data());
                if (dev_name.empty()) {
                    dev_name = cfg_.device_name;
                }

                IgtlCodec::IgtlImageHeader ih{};
                ih.version        = 1U;
                ih.num_components = static_cast<uint8_t>(std::clamp<uint32_t>(pkt->channels, 1U, 4U));
                ih.scalar_type    = dtype_to_igtl_scalar(pkt->dtype);
                ih.endian         = cfg_.image_big_endian
                                        ? static_cast<uint8_t>(IgtlCodec::ImageEndian::BIG)
                                        : static_cast<uint8_t>(IgtlCodec::ImageEndian::LITTLE);
                ih.coordinate     = static_cast<uint8_t>(IgtlCodec::ImageCoordinate::RAS);
                ih.size           = {static_cast<uint16_t>(pkt->width),
                                     static_cast<uint16_t>(pkt->height),
                                     1U};
                ih.subvol_offset  = {0U, 0U, 0U};
                ih.subvol_size    = ih.size;
                ih.spacing_mm     = pkt->pixel_spacing_mm;
                ih.matrix_row_major = pkt->T_image_to_world;

                const size_t body_bytes = IgtlCodec::encode_image_body(
                    tx_scratch_.data() + IgtlCodec::kHeaderSize,
                    tx_scratch_.size() - IgtlCodec::kHeaderSize,
                    ih,
                    pkt->payload.data(),
                    pkt->payload_bytes);
                if (body_bytes > 0U) {
                    const size_t frame_bytes = IgtlCodec::finalize_frame(
                        tx_scratch_.data(),
                        tx_scratch_.size(),
                        IgtlCodec::kVersionV1V2,
                        "IMAGE",
                        dev_name,
                        ts_raw,
                        body_bytes);
                    if (frame_bytes > 0U) {
                        broadcast_tx_buffer(tx_scratch_.data(), frame_bytes);
                        frames_sent_.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            }
            image_ring_.consume();
        }

        if (!did_work && listen_fd_ >= 0) {
            pollfd pfd{};
            pfd.fd     = listen_fd_;
            pfd.events = POLLIN;
            (void)::poll(&pfd, 1, 2);
        }
    }
}

std::shared_ptr<OpenIgtLinkServerSink> create_openigtlink_server_from_json(
    const std::string& json_config)
{
    JsonConfigParser p(json_config);
    OpenIgtLinkServerConfig cfg{};
    const std::string ipv4 = p.get_string("bind_ipv4", "");
    cfg.bind_ipv4 = !ipv4.empty() ? ipv4 : p.get_string("bind_host", cfg.bind_ipv4);

    const uint64_t port = p.get_uint("bind_port", 0ULL);
    cfg.bind_port = (port != 0ULL)
                        ? static_cast<uint16_t>(port)
                        : static_cast<uint16_t>(p.get_uint("port", cfg.bind_port));

    cfg.device_name      = p.get_string("device_name", cfg.device_name);
    cfg.protocol_version = static_cast<uint16_t>(p.get_uint("protocol_version", cfg.protocol_version));
    cfg.image_big_endian = p.get_bool("image_big_endian", cfg.image_big_endian);
    return std::make_shared<OpenIgtLinkServerSink>(std::move(cfg));
}

// ============================================================================
// 4. SimulatedOpenIgtLinkPeer Implementation
// ============================================================================

SimulatedOpenIgtLinkPeer::SimulatedOpenIgtLinkPeer(SimulatedOpenIgtLinkPeerConfig cfg)
    : cfg_(std::move(cfg))
{
    for (auto& p : pose_offset_mm_) {
        p.store(0.0f, std::memory_order_relaxed);
    }
}

SimulatedOpenIgtLinkPeer::~SimulatedOpenIgtLinkPeer() {
    stop();
}

bool SimulatedOpenIgtLinkPeer::start() {
    if (is_running()) {
        return true;
    }

    uint16_t port = 0U;
    listen_fd_ = open_tcp_listener(cfg_.bind_ipv4, cfg_.bind_port, port);
    if (listen_fd_ < 0) {
        return false;
    }

    bound_port_.store(port, std::memory_order_release);
    client_connected_.store(false, std::memory_order_release);
    stream_paused_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    peer_thread_ = std::thread(&SimulatedOpenIgtLinkPeer::peer_thread_loop, this);
    return true;
}

void SimulatedOpenIgtLinkPeer::stop() {
    running_.store(false, std::memory_order_release);
    if (peer_thread_.joinable()) {
        peer_thread_.join();
    }
    {
        std::lock_guard<std::mutex> lock(tx_mutex_);
        if (client_fd_ >= 0) {
            ::close(client_fd_);
            client_fd_ = -1;
        }
    }
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    client_connected_.store(false, std::memory_order_release);
    bound_port_.store(0U, std::memory_order_release);
}

bool SimulatedOpenIgtLinkPeer::wait_for_client(uint32_t timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (running_.load(std::memory_order_acquire)) {
        if (client_connected_.load(std::memory_order_acquire)) {
            return true;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

void SimulatedOpenIgtLinkPeer::peer_thread_loop() {
    const uint32_t rate_hz = std::max<uint32_t>(cfg_.stream_rate_hz, 1U);
    const auto period = std::chrono::microseconds(1'000'000U / rate_hz);
    auto next_tick = std::chrono::steady_clock::now();
    uint64_t seq = 0ULL;

    std::vector<float> auto_voxels;
    if (cfg_.stream_volumetric_image) {
        const size_t nvox = static_cast<size_t>(cfg_.image_dims[0]) *
                            static_cast<size_t>(cfg_.image_dims[1]) *
                            static_cast<size_t>(cfg_.image_dims[2]);
        auto_voxels.assign(nvox, 0.25f);
    }

    while (running_.load(std::memory_order_acquire)) {
        if (!client_connected_.load(std::memory_order_acquire) && listen_fd_ >= 0) {
            sockaddr_in cli_addr{};
            socklen_t cli_len = sizeof(cli_addr);
            const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&cli_addr), &cli_len);
            if (cfd >= 0) {
                configure_tcp_socket(cfd);
                std::lock_guard<std::mutex> lock(tx_mutex_);
                if (client_fd_ >= 0) {
                    ::close(client_fd_);
                }
                client_fd_ = cfd;
                client_connected_.store(true, std::memory_order_release);
            }
        }

        if (cfg_.auto_stream &&
            client_connected_.load(std::memory_order_acquire) &&
            !stream_paused_.load(std::memory_order_acquire)) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_tick) {
                ++seq;
                const uint64_t now_ns = monotonic_steady_ns();
                const float dx = pose_offset_mm_[0].load(std::memory_order_acquire);
                const float dy = pose_offset_mm_[1].load(std::memory_order_acquire);
                const float dz = pose_offset_mm_[2].load(std::memory_order_acquire);
                const std::array<float, 16> T = {
                    1.0f, 0.0f, 0.0f, dx,
                    0.0f, 1.0f, 0.0f, dy,
                    0.0f, 0.0f, 1.0f, dz,
                    0.0f, 0.0f, 0.0f, 1.0f
                };
                if (cfg_.stream_volumetric_image && !auto_voxels.empty()) {
                    auto_voxels[0] = static_cast<float>(seq % 100U) * 0.01f;
                    (void)send_image(
                        cfg_.device_name,
                        cfg_.image_dims[0],
                        cfg_.image_dims[1],
                        cfg_.image_dims[2],
                        1U,
                        SensorDType::FLOAT32,
                        {0.039f, 0.039f, 0.015f},
                        T,
                        auto_voxels.data(),
                        auto_voxels.size() * sizeof(float),
                        now_ns);
                } else {
                    (void)send_transform(cfg_.device_name, T, now_ns);
                }
                next_tick = now + period;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

bool SimulatedOpenIgtLinkPeer::send_all_locked(const uint8_t* data, size_t len) {
    if (client_fd_ < 0) {
        return false;
    }
    if (!send_all_tcp(client_fd_, data, len, 100U)) {
        ::close(client_fd_);
        client_fd_ = -1;
        client_connected_.store(false, std::memory_order_release);
        return false;
    }
    return true;
}

bool SimulatedOpenIgtLinkPeer::wrap_and_send(
    uint16_t version,
    std::string_view device_type,
    std::string_view device_name,
    uint64_t timestamp_ns,
    const uint8_t* content,
    size_t content_len)
{
    const uint16_t ver = (version != 0U) ? version : cfg_.protocol_version;
    const size_t ext_len = (ver == IgtlCodec::kVersionV3) ? IgtlCodec::kExtendedHeaderSize : 0U;
    const size_t body_len = ext_len + content_len;
    std::vector<uint8_t> frame(IgtlCodec::kHeaderSize + body_len, 0U);

    if (ver == IgtlCodec::kVersionV3) {
        uint8_t* ext = frame.data() + IgtlCodec::kHeaderSize;
        write_be16(ext + 0U, static_cast<uint16_t>(IgtlCodec::kExtendedHeaderSize));
        write_be16(ext + 2U, 0U);
        write_be32(ext + 4U, 0U);
        write_be32(ext + 8U, static_cast<uint32_t>(packets_sent_.load(std::memory_order_relaxed) + 1ULL));
    }
    if (content_len > 0U && content != nullptr) {
        std::memcpy(frame.data() + IgtlCodec::kHeaderSize + ext_len, content, content_len);
    }

    const uint64_t ts_raw = (timestamp_ns != 0ULL) ? IgtlCodec::ns_to_igtl_timestamp(timestamp_ns) : 0ULL;
    const size_t total = IgtlCodec::finalize_frame(
        frame.data(), frame.size(), ver, device_type, device_name, ts_raw, body_len);
    if (total == 0U) {
        return false;
    }

    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!send_all_locked(frame.data(), total)) {
        return false;
    }
    packets_sent_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool SimulatedOpenIgtLinkPeer::send_transform(
    const std::string& device_name,
    const std::array<float, 16>& T_row_major,
    uint64_t timestamp_ns,
    uint16_t protocol_version)
{
    uint8_t body[IgtlCodec::kTransformBodySize]{};
    if (!IgtlCodec::encode_transform_body(body, T_row_major)) {
        return false;
    }
    return wrap_and_send(protocol_version, "TRANSFORM", device_name, timestamp_ns, body, sizeof(body));
}

bool SimulatedOpenIgtLinkPeer::send_tdata(
    const std::string& device_name,
    const std::vector<std::array<float, 16>>& tool_transforms,
    uint64_t timestamp_ns,
    uint16_t protocol_version)
{
    if (tool_transforms.empty()) {
        return false;
    }
    std::vector<uint8_t> body(tool_transforms.size() * IgtlCodec::kTDataElementSize48, 0U);
    const size_t n = IgtlCodec::encode_tdata_body(
        body.data(), body.size(), tool_transforms.data(), tool_transforms.size());
    if (n == 0U) {
        return false;
    }
    return wrap_and_send(protocol_version, "TDATA", device_name, timestamp_ns, body.data(), n);
}

bool SimulatedOpenIgtLinkPeer::send_image(
    const std::string& device_name,
    uint16_t width,
    uint16_t height,
    uint16_t depth,
    uint8_t num_components,
    SensorDType dtype,
    const std::array<float, 3>& spacing_mm,
    const std::array<float, 16>& T_row_major,
    const void* voxel_data,
    size_t voxel_bytes,
    uint64_t timestamp_ns,
    uint8_t endian,
    uint16_t protocol_version)
{
    IgtlCodec::IgtlImageHeader ih{};
    ih.version          = 1U;
    ih.num_components   = num_components;
    ih.scalar_type      = dtype_to_igtl_scalar(dtype);
    ih.endian           = endian;
    ih.coordinate       = static_cast<uint8_t>(IgtlCodec::ImageCoordinate::RAS);
    ih.size             = {width, height, depth};
    ih.subvol_offset    = {0U, 0U, 0U};
    ih.subvol_size      = ih.size;
    ih.spacing_mm       = spacing_mm;
    ih.matrix_row_major = T_row_major;

    std::vector<uint8_t> body(IgtlCodec::kImageHeaderSize + voxel_bytes, 0U);
    const size_t n = IgtlCodec::encode_image_body(
        body.data(), body.size(), ih, voxel_data, voxel_bytes);
    if (n == 0U) {
        return false;
    }
    return wrap_and_send(protocol_version, "IMAGE", device_name, timestamp_ns, body.data(), n);
}

bool SimulatedOpenIgtLinkPeer::send_status(
    const std::string& device_name,
    uint16_t code,
    uint64_t sub_code,
    const std::string& error_name,
    const std::string& status_text,
    uint64_t timestamp_ns,
    uint16_t protocol_version)
{
    std::vector<uint8_t> body(IgtlCodec::kStatusHeaderSize + status_text.size() + 1U, 0U);
    const size_t n = IgtlCodec::encode_status_body(
        body.data(), body.size(), code, sub_code, error_name, status_text);
    if (n == 0U) {
        return false;
    }
    return wrap_and_send(protocol_version, "STATUS", device_name, timestamp_ns, body.data(), n);
}

bool SimulatedOpenIgtLinkPeer::send_raw_bytes(const void* data, size_t len) {
    if (data == nullptr || len == 0U) {
        return false;
    }
    std::lock_guard<std::mutex> lock(tx_mutex_);
    return send_all_locked(static_cast<const uint8_t*>(data), len);
}

bool SimulatedOpenIgtLinkPeer::send_split_packet(
    const std::vector<uint8_t>& packet,
    size_t chunk_size,
    uint32_t inter_chunk_delay_us)
{
    if (packet.empty() || chunk_size == 0U) {
        return false;
    }
    size_t sent = 0U;
    while (sent < packet.size()) {
        const size_t n = std::min(chunk_size, packet.size() - sent);
        {
            std::lock_guard<std::mutex> lock(tx_mutex_);
            if (!send_all_locked(packet.data() + sent, n)) {
                return false;
            }
        }
        sent += n;
        if (sent < packet.size() && inter_chunk_delay_us > 0U) {
            std::this_thread::sleep_for(std::chrono::microseconds(inter_chunk_delay_us));
        }
    }
    packets_sent_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

} // namespace SurgicalCore::HAL
