#pragma once

#include "fpga_bus_interface.hpp"
#include "surgical_core/security/hardware_keystore.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>

namespace SurgicalCore::Safety {

/**
 * @brief Exact 64-byte (1 cache line) Zero-PHI Real-Time Telemetry Frame (FDA Section 524B / IEC 62304 Class C).
 *
 * Contains strictly deterministic hardware/kinematic telemetry — zero pointers, zero strings,
 * zero patient identifiers, and zero implicit uninitialized padding bytes.
 */
struct alignas(64) BlackBox524BFrame {
    uint64_t monotonic_ns{0};          // [0..7]
    uint64_t rtl_clk_tick{0};          // [8..15]
    uint32_t bar0_status_flags{0};     // [16..19]
    uint32_t bar0_interlock_cause{0};  // [20..23]
    int32_t  min_sdf_um{0};            // [24..27]
    uint32_t motion_disp_um{0};        // [28..31]
    int16_t  ch_a{0};                  // [32..33]
    int16_t  ch_b{0};                  // [34..35]
    uint16_t ch_c{0};                  // [36..37]
    uint8_t  phy_id{0};                // [38]
    uint8_t  gate_state{0};            // [39]
    uint32_t fifo_depth{0};            // [40..43]
    uint32_t fault_clk_delta{0};       // [44..47]
    uint32_t loop_latency_us{0};       // [48..51]
    uint32_t frame_seq_lo{0};          // [52..55]
    uint32_t zero_phi_guard{0};        // [56..59] (explicit zeroed guard, 0x5A504849 = "ZPHI")
    uint32_t crc32{0};                 // [60..63] IEEE 802.3 CRC-32 over bytes [0..59]
};

static_assert(sizeof(BlackBox524BFrame) == 64 && std::is_trivially_copyable_v<BlackBox524BFrame>,
              "BlackBox524BFrame must be an exact 64-byte trivially copyable Zero-PHI cache line");

struct FrozenFaultLedgerEntry {
    uint64_t                       entry_index{0};
    uint64_t                       freeze_timestamp_ns{0};
    std::string                    iso14971_hazard_id;
    uint32_t                       latched_interlock_cause{0};
    uint32_t                       max_fault_clk_delta{0};
    int32_t                        min_observed_sdf_um{0};
    uint32_t                       max_motion_disp_um{0};
    std::vector<BlackBox524BFrame> window_frames;
    std::string                    prev_chain_hash_sha256;
    std::string                    window_sha256_hex;
    std::string                    chain_hash_sha256;   // H_k = SHA256(H_{k-1} || window_bytes || hazard_id)
    std::string                    ecdsa_p256_sig_hex;  // OpenSSL ECDSA P-256 signature over H_k
};

struct WalRecoveryReport {
    bool                                valid{false};
    std::string                         error_reason;
    uint64_t                            recovered_frames{0};
    uint64_t                            recovered_checkpoints{0};
    std::string                         device_pubkey_pem;
    std::string                         tip_chain_hash_sha256;
    std::vector<BlackBox524BFrame>      tail_ring_frames;
    std::vector<FrozenFaultLedgerEntry> ledger_entries;
};

class BlackBox524BRecorder {
public:
    static constexpr size_t   kRingCapacity = 4096;
    static constexpr uint32_t kZeroPhiMagic = 0x5A504849U; // "ZPHI"
    static constexpr uint32_t kWalRecordMagic = 0x34323557U; // "W524"

    BlackBox524BRecorder();
    ~BlackBox524BRecorder();

    BlackBox524BRecorder(const BlackBox524BRecorder&) = delete;
    BlackBox524BRecorder& operator=(const BlackBox524BRecorder&) = delete;

    /// Loads an AES-256-GCM hardware-KEK-sealed ECDSA P-256 device identity key from disk,
    /// or seals the current device keypair if `sealed_key_path` does not yet exist (mode 0600 + fsync).
    bool load_or_seal_identity_key(
        const std::string& sealed_key_path,
        const std::array<uint8_t, 32>& kek);

    /// Delegates ECDSA P-256 ledger/WAL signing to an external hardware/PKCS#11 KeyStore,
    /// wiping any in-RAM private key PEM (`privkey_pem_`).
    bool set_hardware_keystore(
        std::shared_ptr<SurgicalCore::Security::IHardwareKeyStore> keystore,
        std::string key_label = "sc200-blackbox-524b");

    [[nodiscard]] bool has_hardware_keystore() const noexcept;

    /// Enables crash-safe append-only POSIX NVMe Write-Ahead Log (O_CREAT | O_RDWR | O_APPEND, 0600).
    /// Immediately fsyncs on any SAF-01 interlock fault frame (when fsync_on_fault == true) and every checkpoint.
    bool enable_persistent_wal(const std::string& wal_filepath, bool fsync_on_fault = true);
    void disable_persistent_wal() noexcept;
    [[nodiscard]] bool is_persistent_wal_enabled() const noexcept;
    bool sync_wal() noexcept;

    /// Recovers and cryptographically verifies an on-disk WAL journal (frame CRC-32, SHA-256 chain & ECDSA P-256).
    [[nodiscard]] static bool recover_and_verify_wal(
        const std::string& wal_filepath,
        WalRecoveryReport& out_report,
        const std::string& expected_pubkey_pem = {});

    /// Reloads a verified WAL journal into this recorder instance across process restarts and optionally resumes appending.
    bool recover_from_wal(const std::string& wal_filepath, bool continue_appending = true, bool fsync_on_fault = true);

    /// Lock-free hot-path frame recording into pre-allocated 4,096-frame circular buffer (per-slot sequence lock).
    void record_frame(BlackBox524BFrame frame) noexcept;

    /// Convenience helper sampling live BAR0 state from IFPGABus into a Zero-PHI 64-byte frame.
    void record_from_fpga(
        SurgicalCore::HAL::IFPGABus& fpga,
        uint64_t monotonic_ns,
        uint64_t rtl_clk_tick,
        int16_t ch_a,
        int16_t ch_b,
        uint16_t ch_c,
        uint8_t phy_id,
        uint8_t gate_state,
        uint32_t loop_latency_us) noexcept;

    [[nodiscard]] uint64_t total_frames_recorded() const noexcept {
        return published_seq_.load(std::memory_order_acquire);
    }

    [[nodiscard]] size_t current_window_size() const noexcept;

    /// Atomically reads a committed slot using per-slot sequence-lock consistency check (never returns a torn frame).
    [[nodiscard]] bool try_read_slot_consistent(size_t slot_idx, BlackBox524BFrame& out_frame) const noexcept;

    /// Freezes the current circular buffer window, hashes H_k = SHA256(H_{k-1} || window_bytes || hazard_id),
    /// signs H_k with OpenSSL ECDSA P-256, and appends an immutable forensic record to the ledger (and WAL).
    FrozenFaultLedgerEntry freeze_fault_window(const std::string& iso14971_hazard_id);

    /// Re-verifies every frame CRC-32, every SHA-256 chain link H_k, and every OpenSSL ECDSA P-256 signature.
    [[nodiscard]] bool verify_ledger_integrity() const;

    /// Synthesizes a self-verifying ISO 14971 / IEC 62304 / FDA 524B JSON compliance certificate.
    [[nodiscard]] std::string synthesize_vv_certificate_json() const;

    [[nodiscard]] const std::string& device_public_key_pem() const noexcept { return pubkey_pem_; }
    [[nodiscard]] std::vector<FrozenFaultLedgerEntry> get_ledger_snapshot() const;

#ifdef SURGICAL_CORE_TEST_HOOKS
    /// Test-only audit hook to simulate post-hoc tampering of a frozen ledger entry.
    bool tamper_ledger_entry_for_audit_test(size_t entry_idx, int32_t forged_min_sdf_um);
#endif

    [[nodiscard]] static uint32_t compute_frame_crc32(const BlackBox524BFrame& frame) noexcept;
    [[nodiscard]] static bool verify_frame_crc32(const BlackBox524BFrame& frame) noexcept;

    [[nodiscard]] static bool verify_ecdsa_p256_hex(
        const std::string& payload,
        const std::string& sig_hex,
        const std::string& pubkey_pem);

private:
    alignas(64) std::array<BlackBox524BFrame, kRingCapacity> ring_{};
    alignas(64) std::array<std::atomic<uint64_t>, kRingCapacity> slot_commit_seq_{};
    alignas(64) std::atomic<uint64_t> ticket_seq_{0};
    alignas(64) std::atomic<uint64_t> published_seq_{0};

    std::atomic<int>  wal_fd_{-1};
    std::atomic<bool> wal_fsync_on_fault_{true};
    std::string       wal_filepath_;

    mutable std::mutex ledger_mutex_;
    std::string privkey_pem_;
    std::string pubkey_pem_;
    std::shared_ptr<SurgicalCore::Security::IHardwareKeyStore> hardware_keystore_;
    std::string hardware_key_label_{"sc200-blackbox-524b"};
    std::vector<FrozenFaultLedgerEntry> ledger_;

    [[nodiscard]] std::string sign_ecdsa_p256_hex(const std::string& payload) const;
    bool append_wal_record_raw(uint16_t record_type, const void* payload, uint32_t payload_bytes, bool do_fsync) noexcept;
};

} // namespace SurgicalCore::Safety
