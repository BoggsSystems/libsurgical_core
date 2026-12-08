#pragma once

#include "fpga_bus_interface.hpp"
#include <bit>
#include <cstdint>
#include <string>

namespace SurgicalCore::HAL {

enum class ActuatorPhyId : uint8_t {
    XY2_100      = 0,
    HIFU_SPI     = 1,
    ROBOT_CANFD  = 2,
    PIEZO_DAC    = 3,
    IRE_HV       = 4,
    FLUIDICS_PWM = 5
};

struct ActuatorSetpoint {
    int16_t  ch_a{0};
    int16_t  ch_b{0};
    uint16_t ch_c{0};
    bool     actuation_gate{false};
    bool     is_positive_margin{true};
    uint8_t  phy_submode{0};
};

/**
 * @brief Universal 64-bit Multi-PHY Actuator FIFO Frame matching `sc_pkg::actuator_frame_t`.
 *
 * Bit layout:
 *  - [15:0]  ch_a_counts (int16_t)
 *  - [31:16] ch_b_counts (int16_t)
 *  - [47:32] ch_c_counts (uint16_t)
 *  - [48]    actuation_gate
 *  - [49]    is_positive_margin
 *  - [52:50] phy_submode (3-bit)
 *  - [56:53] phy_id (4-bit ActuatorPhyId)
 *  - [62:57] seq_id (6-bit rolling counter)
 *  - [63]    even_parity (even parity across bits [62:0], so popcount(raw) % 2 == 0)
 */
struct PackedActuatorFrame {
    uint64_t raw{0};

    [[nodiscard]] constexpr uint32_t lo() const noexcept {
        return static_cast<uint32_t>(raw & 0xFFFFFFFFULL);
    }
    [[nodiscard]] constexpr uint32_t hi() const noexcept {
        return static_cast<uint32_t>((raw >> 32) & 0xFFFFFFFFULL);
    }
    [[nodiscard]] constexpr int16_t ch_a() const noexcept {
        return static_cast<int16_t>(static_cast<uint16_t>(raw & 0xFFFFULL));
    }
    [[nodiscard]] constexpr int16_t ch_b() const noexcept {
        return static_cast<int16_t>(static_cast<uint16_t>((raw >> 16) & 0xFFFFULL));
    }
    [[nodiscard]] constexpr uint16_t ch_c() const noexcept {
        return static_cast<uint16_t>((raw >> 32) & 0xFFFFULL);
    }
    [[nodiscard]] constexpr bool actuation_gate() const noexcept {
        return ((raw >> 48) & 0x1ULL) != 0ULL;
    }
    [[nodiscard]] constexpr bool is_positive_margin() const noexcept {
        return ((raw >> 49) & 0x1ULL) != 0ULL;
    }
    [[nodiscard]] constexpr uint8_t phy_submode() const noexcept {
        return static_cast<uint8_t>((raw >> 50) & 0x7ULL);
    }
    [[nodiscard]] constexpr ActuatorPhyId phy_id() const noexcept {
        return static_cast<ActuatorPhyId>((raw >> 53) & 0xFULL);
    }
    [[nodiscard]] constexpr uint8_t seq_id() const noexcept {
        return static_cast<uint8_t>((raw >> 57) & 0x3FULL);
    }
    [[nodiscard]] constexpr bool even_parity_bit() const noexcept {
        return ((raw >> 63) & 0x1ULL) != 0ULL;
    }
};

class ActuatorFramePacker {
public:
    [[nodiscard]] static constexpr PackedActuatorFrame pack(
        ActuatorPhyId phy_id,
        uint8_t seq_id,
        int16_t ch_a_counts,
        int16_t ch_b_counts,
        uint16_t ch_c_counts,
        bool actuation_gate,
        bool is_positive_margin = true,
        uint8_t phy_submode = 0) noexcept
    {
        const uint64_t a_bits    = static_cast<uint16_t>(ch_a_counts);
        const uint64_t b_bits    = static_cast<uint16_t>(ch_b_counts);
        const uint64_t c_bits    = static_cast<uint64_t>(ch_c_counts);
        const uint64_t gate_bit  = actuation_gate ? 1ULL : 0ULL;
        const uint64_t marg_bit  = is_positive_margin ? 1ULL : 0ULL;
        const uint64_t sub_bits  = static_cast<uint64_t>(phy_submode & 0x07U);
        const uint64_t phy_bits  = static_cast<uint64_t>(static_cast<uint8_t>(phy_id) & 0x0FU);
        const uint64_t seq_bits  = static_cast<uint64_t>(seq_id & 0x3FU);

        const uint64_t body =
            a_bits |
            (b_bits << 16) |
            (c_bits << 32) |
            (gate_bit << 48) |
            (marg_bit << 49) |
            (sub_bits << 50) |
            (phy_bits << 53) |
            (seq_bits << 57);

        const uint64_t parity_bit = ((std::popcount(body) & 1) != 0) ? 1ULL : 0ULL;
        return PackedActuatorFrame{body | (parity_bit << 63)};
    }

    [[nodiscard]] static constexpr PackedActuatorFrame pack_setpoint(
        ActuatorPhyId phy_id,
        uint8_t seq_id,
        const ActuatorSetpoint& sp) noexcept
    {
        return pack(phy_id,
                    seq_id,
                    sp.ch_a,
                    sp.ch_b,
                    sp.ch_c,
                    sp.actuation_gate,
                    sp.is_positive_margin,
                    sp.phy_submode);
    }

    [[nodiscard]] static constexpr bool verify_even_parity(uint64_t raw) noexcept {
        return (std::popcount(raw) & 1) == 0;
    }
};

class IActuatorDriver {
public:
    virtual ~IActuatorDriver() = default;

    [[nodiscard]] virtual std::string driver_name() const = 0;
    [[nodiscard]] virtual ActuatorPhyId phy_id() const noexcept = 0;
    [[nodiscard]] virtual uint32_t default_pacer_hz() const noexcept = 0;

    [[nodiscard]] virtual PackedActuatorFrame pack_setpoint(const ActuatorSetpoint& setpoint) = 0;
    virtual bool push_to_fpga(IFPGABus& fpga, const ActuatorSetpoint& setpoint) = 0;
};

} // namespace SurgicalCore::HAL
