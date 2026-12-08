#pragma once

#include "safety_interface.hpp"
#include <atomic>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace SurgicalCore::Safety {

class IEC62304StateMachine : public IIEC62304StateMachine {
public:
    explicit IEC62304StateMachine(std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus);
    ~IEC62304StateMachine() override = default;

    [[nodiscard]] SurgicalState get_current_state() const noexcept override;

    bool transition_to(SurgicalState target_state) override;

    void set_provisioned(bool provisioned) override {
        provisioned_.store(provisioned, std::memory_order_release);
    }
    [[nodiscard]] bool is_provisioned() const noexcept override {
        return provisioned_.load(std::memory_order_acquire);
    }

    bool authorize_plan(const SurgeonAuthorization& auth) override;
    [[nodiscard]] bool is_plan_authorized() const noexcept override;

    void register_surgeon_public_key(
        const std::string& surgeon_id,
        const std::string& public_key_pem);

    [[nodiscard]] static bool generate_ecdsa_keypair_pem(
        std::string& out_private_pem,
        std::string& out_public_pem);

    [[nodiscard]] static bool sign_authorization_payload(
        SurgeonAuthorization& auth,
        const std::string& private_key_pem);

    [[nodiscard]] static bool verify_authorization_signature(
        const SurgeonAuthorization& auth,
        const std::string& public_key_pem);

    void set_foot_pedal_pressed(bool pressed) override;
    [[nodiscard]] bool is_foot_pedal_pressed() const noexcept override;

    void trip_interlock(InterlockSource source, const char* reason = nullptr) override;
    bool reset_interlock() override;

    void trigger_estop(const char* reason = "SURGEON_ESTOP_PRESSED") override;
    bool clear_estop() override;

    void feed_hardware_heartbeat() override;

    [[nodiscard]] const std::vector<SafetyTripRecord>& get_trip_history() const noexcept override;

private:
    std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus_;

    mutable std::mutex state_mutex_;
    SurgicalState current_state_{SurgicalState::STANDBY};

    std::atomic<bool> plan_authorized_{false};
    SurgeonAuthorization current_auth_{};

    std::atomic<bool> foot_pedal_pressed_{false};
    std::atomic<bool> estop_latched_{false};
    std::atomic<bool> interlock_tripped_{false};
    std::atomic<bool> provisioned_{true};

    std::vector<SafetyTripRecord> trip_history_;
    std::unordered_map<std::string, std::string> surgeon_public_keys_;

    bool is_valid_transition(SurgicalState from, SurgicalState to) const noexcept;
    void sync_hardware_shutter(SurgicalState state);
};

} // namespace SurgicalCore::Safety
