#include "surgical_core/robotics/ethercat_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace SurgicalCore::Robotics {

namespace {

inline void write_u16_le(std::vector<uint8_t>& buf, uint16_t v) {
    buf.push_back(static_cast<uint8_t>(v & 0xFFU));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFU));
}

inline void write_u32_le(std::vector<uint8_t>& buf, uint32_t v) {
    buf.push_back(static_cast<uint8_t>(v & 0xFFU));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFU));
    buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFFU));
    buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFFU));
}

inline void write_u16_le_ptr(uint8_t* p, uint16_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

inline void write_u32_le_ptr(uint8_t* p, uint32_t v) noexcept {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

inline uint16_t read_u16_le(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t read_u32_le(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

} // namespace

std::vector<uint8_t> EtherCatFrameCodec::encode(const EtherCatFrame& frame) {
    size_t dgram_total_len = 0;
    for (const auto& dg : frame.datagrams) {
        dgram_total_len += 10 + dg.data.size() + 2;
    }

    std::vector<uint8_t> raw;
    raw.reserve(std::max<size_t>(60, 16 + dgram_total_len));

    // 14-byte Ethernet II header
    raw.insert(raw.end(), frame.dst_mac.begin(), frame.dst_mac.end());
    raw.insert(raw.end(), frame.src_mac.begin(), frame.src_mac.end());
    raw.push_back(static_cast<uint8_t>((ETHERCAT_ETHERTYPE >> 8) & 0xFFU));
    raw.push_back(static_cast<uint8_t>(ETHERCAT_ETHERTYPE & 0xFFU));

    // 2-byte EtherCAT frame header: bits [10:0] = length, bits [15:12] = type (0x1)
    const uint16_t ecat_hdr = static_cast<uint16_t>((dgram_total_len & 0x07FFU) | (0x1U << 12));
    write_u16_le(raw, ecat_hdr);

    for (size_t i = 0; i < frame.datagrams.size(); ++i) {
        const auto& dg = frame.datagrams[i];
        const bool more = (i + 1 < frame.datagrams.size());
        const uint16_t dlen = static_cast<uint16_t>(dg.data.size() & 0x07FFU);
        const uint16_t len_flags = dlen | (more ? 0x8000U : 0x0000U);

        raw.push_back(static_cast<uint8_t>(dg.cmd));
        raw.push_back(dg.idx);
        write_u32_le(raw, dg.addr);
        write_u16_le(raw, len_flags);
        write_u16_le(raw, dg.irq);
        raw.insert(raw.end(), dg.data.begin(), dg.data.end());
        write_u16_le(raw, dg.wkc);
    }

    // Pad to minimum Ethernet frame payload (60 bytes without FCS)
    if (raw.size() < 60) {
        raw.resize(60, 0x00U);
    }
    return raw;
}

bool EtherCatFrameCodec::decode(const std::vector<uint8_t>& raw, EtherCatFrame& out_frame) {
    if (raw.size() < 16) {
        return false;
    }

    std::copy_n(raw.data(), 6, out_frame.dst_mac.begin());
    std::copy_n(raw.data() + 6, 6, out_frame.src_mac.begin());
    const uint16_t ethertype = (static_cast<uint16_t>(raw[12]) << 8) | static_cast<uint16_t>(raw[13]);
    if (ethertype != ETHERCAT_ETHERTYPE) {
        return false;
    }

    const uint16_t ecat_hdr = read_u16_le(raw.data() + 14);
    const uint16_t ecat_type = (ecat_hdr >> 12) & 0x0FU;
    const uint16_t ecat_len = ecat_hdr & 0x07FFU;
    if (ecat_type != 0x1U) {
        return false;
    }
    if (16U + ecat_len > raw.size()) {
        return false;
    }

    out_frame.datagrams.clear();
    size_t pos = 16;
    const size_t end = 16U + ecat_len;
    while (pos < end) {
        if (pos + 12 > end) {
            return false;
        }
        EtherCatDatagram dg;
        dg.cmd = static_cast<EtherCatCommand>(raw[pos]);
        dg.idx = raw[pos + 1];
        dg.addr = read_u32_le(raw.data() + pos + 2);
        const uint16_t len_flags = read_u16_le(raw.data() + pos + 6);
        const uint16_t dlen = len_flags & 0x07FFU;
        const bool more = (len_flags & 0x8000U) != 0U;
        dg.irq = read_u16_le(raw.data() + pos + 8);
        pos += 10;

        if (pos + dlen + 2 > end) {
            return false;
        }
        dg.data.assign(raw.begin() + static_cast<std::ptrdiff_t>(pos),
                       raw.begin() + static_cast<std::ptrdiff_t>(pos + dlen));
        pos += dlen;
        dg.wkc = read_u16_le(raw.data() + pos);
        pos += 2;

        out_frame.datagrams.push_back(std::move(dg));
        if (!more) {
            break;
        }
    }

    return !out_frame.datagrams.empty();
}

void pack_axis_rx_pdo(const std::array<AxisCommand, NUM_ROBOT_AXES>& cmds, uint8_t* dst_72b) noexcept {
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        uint8_t* p = dst_72b + i * AXIS_PDO_BYTES;
        write_u16_le_ptr(p + 0, cmds[i].controlword);
        p[2] = static_cast<uint8_t>(static_cast<int8_t>(cmds[i].mode));
        p[3] = 0U;
        write_u32_le_ptr(p + 4, static_cast<uint32_t>(cmds[i].target_position_counts));
        write_u16_le_ptr(p + 8, static_cast<uint16_t>(cmds[i].target_torque_per_thousand));
        write_u16_le_ptr(p + 10, static_cast<uint16_t>(cmds[i].torque_offset_per_thousand));
    }
}

void unpack_axis_rx_pdo(const uint8_t* src_72b, std::array<AxisCommand, NUM_ROBOT_AXES>& cmds) noexcept {
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        const uint8_t* p = src_72b + i * AXIS_PDO_BYTES;
        cmds[i].controlword = read_u16_le(p + 0);
        cmds[i].mode = static_cast<Cia402ModeOfOperation>(static_cast<int8_t>(p[2]));
        cmds[i].target_position_counts = static_cast<int32_t>(read_u32_le(p + 4));
        cmds[i].target_torque_per_thousand = static_cast<int16_t>(read_u16_le(p + 8));
        cmds[i].torque_offset_per_thousand = static_cast<int16_t>(read_u16_le(p + 10));
    }
}

void pack_axis_tx_pdo(const std::array<AxisFeedback, NUM_ROBOT_AXES>& fb, uint8_t* dst_72b) noexcept {
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        uint8_t* p = dst_72b + i * AXIS_PDO_BYTES;
        write_u16_le_ptr(p + 0, fb[i].statusword);
        p[2] = static_cast<uint8_t>(static_cast<int8_t>(fb[i].mode_display));
        p[3] = fb[i].error_flags;
        write_u32_le_ptr(p + 4, static_cast<uint32_t>(fb[i].actual_position_counts));
        write_u16_le_ptr(p + 8, static_cast<uint16_t>(fb[i].actual_torque_per_thousand));
        write_u16_le_ptr(p + 10, static_cast<uint16_t>(fb[i].following_error_counts));
    }
}

void unpack_axis_tx_pdo(const uint8_t* src_72b, std::array<AxisFeedback, NUM_ROBOT_AXES>& fb) noexcept {
    for (size_t i = 0; i < NUM_ROBOT_AXES; ++i) {
        const uint8_t* p = src_72b + i * AXIS_PDO_BYTES;
        fb[i].statusword = read_u16_le(p + 0);
        fb[i].state = decode_cia402_state(fb[i].statusword);
        fb[i].mode_display = static_cast<Cia402ModeOfOperation>(static_cast<int8_t>(p[2]));
        fb[i].error_flags = p[3];
        fb[i].actual_position_counts = static_cast<int32_t>(read_u32_le(p + 4));
        fb[i].actual_torque_per_thousand = static_cast<int16_t>(read_u16_le(p + 8));
        fb[i].following_error_counts = static_cast<int16_t>(read_u16_le(p + 10));
    }
}

// =============================================================================
// PiDistributedClockSync (DC SYNC0)
// =============================================================================

PiDistributedClockSync::PiDistributedClockSync(double kp, double ki) noexcept
    : kp_(kp), ki_(ki) {}

void PiDistributedClockSync::configure(uint32_t sync0_cycle_ns, int64_t shift_time_ns) {
    nominal_cycle_ns_ = std::max<uint32_t>(sync0_cycle_ns, 50000U);
    shift_time_ns_ = shift_time_ns;
    compensated_cycle_ns_ = static_cast<int64_t>(nominal_cycle_ns_);
    has_lock_ = false;
    offset_ns_ = 0;
    last_phase_error_ns_ = 0;
    integral_err_ns_ = 0.0;
}

void PiDistributedClockSync::record_reference_clock_sample(uint64_t master_time_ns, uint64_t slave_dc_time_ns) {
    const int64_t raw_diff = static_cast<int64_t>(slave_dc_time_ns) - static_cast<int64_t>(master_time_ns);
    if (!has_lock_) {
        offset_ns_ = raw_diff;
        has_lock_ = true;
        last_phase_error_ns_ = 0;
        compensated_cycle_ns_ = static_cast<int64_t>(nominal_cycle_ns_);
        return;
    }

    // Residual phase error relative to initial offset (models drift between master monotonic clock & slave DC XTAL)
    const int64_t err = raw_diff - offset_ns_;
    last_phase_error_ns_ = err;
    integral_err_ns_ = std::clamp(integral_err_ns_ + static_cast<double>(err), -500000.0, 500000.0);

    // Adjust master cycle interval slightly so master SYNC0 launch tracks slave DC clock cleanly
    const double delta_ns = kp_ * static_cast<double>(err) + ki_ * integral_err_ns_;
    const int64_t max_trim = static_cast<int64_t>(nominal_cycle_ns_ / 50U); // +-2% trim clamp
    const int64_t clamped_trim = std::clamp(static_cast<int64_t>(std::llround(delta_ns)), -max_trim, max_trim);
    compensated_cycle_ns_ = static_cast<int64_t>(nominal_cycle_ns_) + clamped_trim;
}

uint64_t PiDistributedClockSync::next_sync0_deadline_ns(uint64_t now_ns) const noexcept {
    const int64_t step = std::max<int64_t>(compensated_cycle_ns_, 50000);
    return now_ns + static_cast<uint64_t>(step) + static_cast<uint64_t>(std::max<int64_t>(0, shift_time_ns_));
}

} // namespace SurgicalCore::Robotics
