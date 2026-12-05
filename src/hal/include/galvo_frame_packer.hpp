#pragma once

#include "fpga_bus_interface.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <vector>

namespace SurgicalCore::HAL {

/**
 * @brief Packed 64-bit galvo frame matching `smoh_pkg::galvo_frame_t` in SystemVerilog.
 *
 * Bit layout:
 *  - [15:0]  x_counts (int16_t)
 *  - [31:16] y_counts (int16_t)
 *  - [47:32] power_dac (uint16_t)
 *  - [48]    laser_gate
 *  - [49]    is_positive_margin
 *  - [52:50] xy2_ctrl (default 0b001)
 *  - [63:53] reserved (0)
 */
struct PackedGalvoFrame {
    uint64_t raw{0};

    [[nodiscard]] constexpr uint32_t lo() const noexcept {
        return static_cast<uint32_t>(raw & 0xFFFFFFFFULL);
    }

    [[nodiscard]] constexpr uint32_t hi() const noexcept {
        return static_cast<uint32_t>((raw >> 32) & 0xFFFFFFFFULL);
    }
};

class GalvoFramePacker {
public:
    static constexpr uint32_t kFramePeriodUs = 50; // 20 kHz pacer
    static constexpr uint8_t  kDefaultXy2Ctrl = 0x1;

    /// Packs pre-warped 16-bit XY2-100 counts and laser parameters into 64-bit FPGA FIFO word.
    [[nodiscard]] static constexpr PackedGalvoFrame pack_counts(
        int16_t x_counts,
        int16_t y_counts,
        uint16_t power_dac,
        bool laser_gate,
        bool is_positive_margin = true,
        uint8_t xy2_ctrl = kDefaultXy2Ctrl) noexcept
    {
        const uint64_t x_bits    = static_cast<uint16_t>(x_counts);
        const uint64_t y_bits    = static_cast<uint16_t>(y_counts);
        const uint64_t pwr_bits  = static_cast<uint64_t>(power_dac);
        const uint64_t gate_bit  = laser_gate ? 1ULL : 0ULL;
        const uint64_t margin_bit = is_positive_margin ? 1ULL : 0ULL;
        const uint64_t ctrl_bits = static_cast<uint64_t>(xy2_ctrl & 0x07U);

        return PackedGalvoFrame{
            x_bits |
            (y_bits << 16) |
            (pwr_bits << 32) |
            (gate_bit << 48) |
            (margin_bit << 49) |
            (ctrl_bits << 50)
        };
    }

    /// Converts GalvoCommand (microns / uJ) into 16-bit signed counts using field_half_span_um.
    [[nodiscard]] static PackedGalvoFrame pack_command(
        const GalvoCommand& cmd,
        float field_half_span_um = 10000.0f) noexcept
    {
        const auto to_counts = [field_half_span_um](float um) -> int16_t {
            if (field_half_span_um <= 0.0f) return 0;
            const float norm = std::clamp(um / field_half_span_um, -1.0f, 1.0f);
            return static_cast<int16_t>(std::lround(norm * 32767.0f));
        };

        const uint16_t power_dac = static_cast<uint16_t>(
            std::clamp(std::lround(cmd.energy_uj), 0L, 65535L)
        );
        const bool gate = cmd.energy_uj > 0.0f && cmd.dwell_time_us > 0;

        return pack_counts(
            to_counts(cmd.x_um),
            to_counts(cmd.y_um),
            power_dac,
            gate,
            cmd.is_positive_margin
        );
    }

    /// Expands a GalvoCommand into 20 kHz (50 us) frames for deterministic FIFO consumption.
    [[nodiscard]] static std::vector<PackedGalvoFrame> expand_to_20khz(
        const GalvoCommand& cmd,
        float field_half_span_um = 10000.0f)
    {
        const uint32_t ticks = std::max<uint32_t>(
            1U,
            (static_cast<uint32_t>(cmd.dwell_time_us) + kFramePeriodUs - 1U) / kFramePeriodUs
        );
        const PackedGalvoFrame frame = pack_command(cmd, field_half_span_um);
        return std::vector<PackedGalvoFrame>(ticks, frame);
    }

    /// Encodes a 20-bit XY2-100 serial word: {ctrl[2:0], data[15:0], even_parity}.
    [[nodiscard]] static constexpr uint32_t encode_xy2_100_word(
        int16_t counts,
        uint8_t ctrl = kDefaultXy2Ctrl) noexcept
    {
        const uint32_t upper19 =
            (static_cast<uint32_t>(ctrl & 0x07U) << 16) |
            static_cast<uint16_t>(counts);
        const uint32_t even_parity = static_cast<uint32_t>(std::popcount(upper19) & 1);
        return (upper19 << 1) | even_parity;
    }
};

} // namespace SurgicalCore::HAL
