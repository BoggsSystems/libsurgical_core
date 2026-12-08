#include "iec62304_state_machine.hpp"
#include <chrono>
#include <cstring>
#include <openssl/bio.h>
#include <openssl/evp.h>
#include <openssl/pem.h>

namespace SurgicalCore::Safety {

namespace {

std::string build_authorization_message(const SurgeonAuthorization& auth) {
    return auth.surgeon_id + "|" + auth.plan_hash_sha256 + "|" +
           std::to_string(auth.timestamp_ns);
}

} // namespace

IEC62304StateMachine::IEC62304StateMachine(std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus)
    : fpga_bus_(std::move(fpga_bus)) {
    if (fpga_bus_) {
        sync_hardware_shutter(SurgicalState::STANDBY);
    }
}

SurgicalState IEC62304StateMachine::get_current_state() const noexcept {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_state_;
}

bool IEC62304StateMachine::is_valid_transition(SurgicalState from, SurgicalState to) const noexcept {
    // E-Stop can occur from any state
    if (to == SurgicalState::ESTOP_FAULT) {
        return true;
    }

    // Interlock can trip from any operational state
    if (to == SurgicalState::INTERLOCK_TRIPPED) {
        return (from != SurgicalState::ESTOP_FAULT && from != SurgicalState::INTERLOCK_TRIPPED);
    }

    // If E-Stop is currently latched, cannot transition anywhere except STANDBY upon physical clear
    if (estop_latched_.load(std::memory_order_relaxed)) {
        return false;
    }

    // If Interlock is currently tripped, cannot transition to active operational states
    if (interlock_tripped_.load(std::memory_order_relaxed) && 
        (to == SurgicalState::ARMED_READY || to == SurgicalState::ACTIVE_ABLATION)) {
        return false;
    }

    switch (from) {
        case SurgicalState::STANDBY:
            return (to == SurgicalState::PLANNING) &&
                   provisioned_.load(std::memory_order_acquire);

        case SurgicalState::PLANNING:
            // Must have plan authorized to go to ARMED_READY
            if (to == SurgicalState::ARMED_READY) {
                return plan_authorized_.load(std::memory_order_relaxed);
            }
            return (to == SurgicalState::STANDBY || to == SurgicalState::VETO_LOCKED_OUT);

        case SurgicalState::VETO_LOCKED_OUT:
            // Pre-ablation clinical veto: cannot arm or fire, can only return to PLANNING or STANDBY
            return (to == SurgicalState::PLANNING || to == SurgicalState::STANDBY);

        case SurgicalState::ARMED_READY:
            // Must have foot pedal pressed to fire
            if (to == SurgicalState::ACTIVE_ABLATION) {
                return foot_pedal_pressed_.load(std::memory_order_relaxed) &&
                       !interlock_tripped_.load(std::memory_order_relaxed);
            }
            return (to == SurgicalState::PLANNING || to == SurgicalState::STANDBY);

        case SurgicalState::ACTIVE_ABLATION:
            return (to == SurgicalState::PAUSED_VERIFY || 
                    to == SurgicalState::ARMED_READY || 
                    to == SurgicalState::STANDBY);

        case SurgicalState::PAUSED_VERIFY:
            return (to == SurgicalState::ARMED_READY || 
                    to == SurgicalState::PLANNING || 
                    to == SurgicalState::STANDBY);

        case SurgicalState::INTERLOCK_TRIPPED:
            // Can recover to PAUSED_VERIFY or STANDBY or PLANNING
            return (to == SurgicalState::PAUSED_VERIFY || 
                    to == SurgicalState::PLANNING || 
                    to == SurgicalState::STANDBY);

        case SurgicalState::ESTOP_FAULT:
            // Can only recover to STANDBY after hardware clear
            return (to == SurgicalState::STANDBY && !estop_latched_.load(std::memory_order_relaxed));

        default:
            return false;
    }
}

bool IEC62304StateMachine::transition_to(SurgicalState target_state) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (current_state_ == target_state) {
        return true;
    }

    if (!is_valid_transition(current_state_, target_state)) {
        return false;
    }

    current_state_ = target_state;
    sync_hardware_shutter(current_state_);
    return true;
}

void IEC62304StateMachine::register_surgeon_public_key(
    const std::string& surgeon_id,
    const std::string& public_key_pem) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    surgeon_public_keys_[surgeon_id] = public_key_pem;
}

bool IEC62304StateMachine::generate_ecdsa_keypair_pem(
    std::string& out_private_pem,
    std::string& out_public_pem) {
    EVP_PKEY* pkey = EVP_EC_gen("P-256");
    if (!pkey) return false;

    BIO* priv_bio = BIO_new(BIO_s_mem());
    BIO* pub_bio = BIO_new(BIO_s_mem());
    if (!priv_bio || !pub_bio) {
        if (priv_bio) BIO_free(priv_bio);
        if (pub_bio) BIO_free(pub_bio);
        EVP_PKEY_free(pkey);
        return false;
    }

    bool ok = (PEM_write_bio_PrivateKey(priv_bio, pkey, nullptr, nullptr, 0, nullptr, nullptr) == 1) &&
              (PEM_write_bio_PUBKEY(pub_bio, pkey) == 1);

    if (ok) {
        BUF_MEM* priv_mem = nullptr;
        BUF_MEM* pub_mem = nullptr;
        BIO_get_mem_ptr(priv_bio, &priv_mem);
        BIO_get_mem_ptr(pub_bio, &pub_mem);
        out_private_pem.assign(priv_mem->data, priv_mem->length);
        out_public_pem.assign(pub_mem->data, pub_mem->length);
    }

    BIO_free(priv_bio);
    BIO_free(pub_bio);
    EVP_PKEY_free(pkey);
    return ok;
}

bool IEC62304StateMachine::sign_authorization_payload(
    SurgeonAuthorization& auth,
    const std::string& private_key_pem) {
    BIO* bio = BIO_new_mem_buf(private_key_pem.data(), static_cast<int>(private_key_pem.size()));
    if (!bio) return false;
    EVP_PKEY* pkey = PEM_read_bio_PrivateKey(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    if (!pkey) return false;

    const std::string msg = build_authorization_message(auth);
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        EVP_PKEY_free(pkey);
        return false;
    }

    size_t sig_len = 0;
    bool ok = (EVP_DigestSignInit(ctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
              (EVP_DigestSign(ctx, nullptr, &sig_len,
                              reinterpret_cast<const unsigned char*>(msg.data()), msg.size()) == 1);
    if (ok) {
        auth.cryptographic_signature.resize(sig_len);
        ok = (EVP_DigestSign(ctx, auth.cryptographic_signature.data(), &sig_len,
                             reinterpret_cast<const unsigned char*>(msg.data()), msg.size()) == 1);
        if (ok) {
            auth.cryptographic_signature.resize(sig_len);
        }
    }

    EVP_MD_CTX_free(ctx);
    EVP_PKEY_free(pkey);
    return ok;
}

bool IEC62304StateMachine::verify_authorization_signature(
    const SurgeonAuthorization& auth,
    const std::string& public_key_pem) {
    if (auth.cryptographic_signature.empty() || public_key_pem.empty()) {
        return false;
    }

    BIO* bio = BIO_new_mem_buf(public_key_pem.data(), static_cast<int>(public_key_pem.size()));
    if (!bio) return false;
    EVP_PKEY* pkey = PEM_read_bio_PUBKEY(bio, nullptr, nullptr, nullptr);
    BIO_free(bio);
    if (!pkey) return false;

    const std::string msg = build_authorization_message(auth);
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        EVP_PKEY_free(pkey);
        return false;
    }

    bool ok = (EVP_DigestVerifyInit(ctx, nullptr, EVP_sha256(), nullptr, pkey) == 1) &&
              (EVP_DigestVerify(ctx, auth.cryptographic_signature.data(),
                                auth.cryptographic_signature.size(),
                                reinterpret_cast<const unsigned char*>(msg.data()), msg.size()) == 1);

    EVP_MD_CTX_free(ctx);
    EVP_PKEY_free(pkey);
    return ok;
}

bool IEC62304StateMachine::authorize_plan(const SurgeonAuthorization& auth) {
    if (!auth.is_valid || auth.surgeon_id.empty() || auth.plan_hash_sha256.empty()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    auto key_it = surgeon_public_keys_.find(auth.surgeon_id);
    if (key_it != surgeon_public_keys_.end()) {
        if (!verify_authorization_signature(auth, key_it->second)) {
            return false;
        }
    } else if (!auth.cryptographic_signature.empty() || !auth.signer_public_key_pem.empty()) {
        if (!verify_authorization_signature(auth, auth.signer_public_key_pem)) {
            return false;
        }
    }

    current_auth_ = auth;
    plan_authorized_.store(true, std::memory_order_release);
    return true;
}

bool IEC62304StateMachine::is_plan_authorized() const noexcept {
    return plan_authorized_.load(std::memory_order_relaxed);
}

void IEC62304StateMachine::set_foot_pedal_pressed(bool pressed) {
    foot_pedal_pressed_.store(pressed, std::memory_order_release);

    bool should_trip = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!pressed && current_state_ == SurgicalState::ACTIVE_ABLATION) {
            should_trip = true;
        }
    }
    if (should_trip) {
        trip_interlock(InterlockSource::FOOT_PEDAL_RELEASE, "FOOT_PEDAL_RELEASED_DURING_ABLATION");
    }
}

bool IEC62304StateMachine::is_foot_pedal_pressed() const noexcept {
    return foot_pedal_pressed_.load(std::memory_order_relaxed);
}

void IEC62304StateMachine::trip_interlock(InterlockSource source, const char* reason) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    interlock_tripped_.store(true, std::memory_order_release);

    SafetyTripRecord rec{};
    rec.timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    rec.source = source;
    rec.state_at_trip = current_state_;
    if (reason) {
        std::strncpy(rec.message, reason, sizeof(rec.message) - 1);
    }
    trip_history_.push_back(rec);

    current_state_ = SurgicalState::INTERLOCK_TRIPPED;
    sync_hardware_shutter(current_state_);

    if (fpga_bus_) {
        // Map safety interlock source to HAL cause
        SurgicalCore::HAL::InterlockCause hal_cause = SurgicalCore::HAL::InterlockCause::NONE;
        switch (source) {
            case InterlockSource::MOTION_WATCHDOG_DISPLACEMENT:
                hal_cause = SurgicalCore::HAL::InterlockCause::MOTION_WATCHDOG;
                break;
            case InterlockSource::FOOT_PEDAL_RELEASE:
                hal_cause = SurgicalCore::HAL::InterlockCause::FOOT_PEDAL_RELEASE;
                break;
            case InterlockSource::OPTICAL_FIBER_BREAK:
                hal_cause = SurgicalCore::HAL::InterlockCause::OPTICAL_FIBER_BREAK;
                break;
            case InterlockSource::FPGA_HEARTBEAT_TIMEOUT:
                hal_cause = SurgicalCore::HAL::InterlockCause::WATCHDOG_TIMEOUT;
                break;
            case InterlockSource::GALVO_POSITION_ERROR:
                hal_cause = SurgicalCore::HAL::InterlockCause::GALVO_POSITION_ERROR;
                break;
            default:
                hal_cause = SurgicalCore::HAL::InterlockCause::NONE;
                break;
        }
        fpga_bus_->trip_interlock(hal_cause);
    }
}

bool IEC62304StateMachine::reset_interlock() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (estop_latched_.load(std::memory_order_relaxed)) {
        return false; // Cannot clear interlock while E-Stop is active
    }

    interlock_tripped_.store(false, std::memory_order_release);
    if (fpga_bus_) {
        fpga_bus_->reset_interlock();
    }

    if (current_state_ == SurgicalState::INTERLOCK_TRIPPED) {
        current_state_ = SurgicalState::PAUSED_VERIFY;
        sync_hardware_shutter(current_state_);
    }
    return true;
}

void IEC62304StateMachine::trigger_estop(const char* reason) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    estop_latched_.store(true, std::memory_order_release);

    SafetyTripRecord rec{};
    rec.timestamp_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    rec.source = InterlockSource::E_STOP_BUTTON;
    rec.state_at_trip = current_state_;
    if (reason) {
        std::strncpy(rec.message, reason, sizeof(rec.message) - 1);
    }
    trip_history_.push_back(rec);

    current_state_ = SurgicalState::ESTOP_FAULT;
    sync_hardware_shutter(current_state_);

    if (fpga_bus_) {
        fpga_bus_->trip_interlock(SurgicalCore::HAL::InterlockCause::E_STOP_BUTTON);
    }
}

bool IEC62304StateMachine::clear_estop() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    estop_latched_.store(false, std::memory_order_release);
    interlock_tripped_.store(false, std::memory_order_release);

    if (fpga_bus_) {
        fpga_bus_->reset_interlock();
    }

    current_state_ = SurgicalState::STANDBY;
    sync_hardware_shutter(current_state_);
    return true;
}

void IEC62304StateMachine::feed_hardware_heartbeat() {
    if (fpga_bus_) {
        const uint64_t now_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        fpga_bus_->feed_watchdog(now_ns);
    }
}

const std::vector<SafetyTripRecord>& IEC62304StateMachine::get_trip_history() const noexcept {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return trip_history_;
}

void IEC62304StateMachine::sync_hardware_shutter(SurgicalState state) {
    if (!fpga_bus_) return;

    if (state == SurgicalState::ACTIVE_ABLATION) {
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_AOM_RF_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::AomGateState::ACTIVE_PULSING));
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::ShutterState::OPEN_FIRING));
    } else if (state == SurgicalState::ARMED_READY) {
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_AOM_RF_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::AomGateState::ARMED_GATED));
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::ShutterState::ARMED));
    } else if (state == SurgicalState::ESTOP_FAULT || state == SurgicalState::INTERLOCK_TRIPPED) {
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_AOM_RF_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::AomGateState::BLANKED_SAFE));
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::ShutterState::FAULT_TRIPPED));
    } else {
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_AOM_RF_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::AomGateState::BLANKED_SAFE));
        fpga_bus_->write_reg32(SurgicalCore::HAL::FPGARegisters::REG_SHUTTER_STATE,
                               static_cast<uint32_t>(SurgicalCore::HAL::ShutterState::DROPPED_SAFE));
    }
}

} // namespace SurgicalCore::Safety
