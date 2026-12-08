#define SURGICAL_CORE_C_BUILDING_DLL 1

#include "surgical_core/c_api/surgical_core_c.h"
#include "surgical_core/version.hpp"

#include "actuator_driver_interface.hpp"
#include "onnx_container_guard.hpp"
#include "procedure_profile_runner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <exception>
#include <filesystem>
#include <new>
#include <string>
#include <vector>

struct sc_appliance_handle {
    SurgicalCore::Benchmark::ProcedureProfileRunner runner{};
    bool                                            profile_loaded{false};
    bool                                            is_armed{false};
    bool                                            requested_silicon_mode{false};
    std::string                                     packet_tech_pubkey_pem{};
    std::string                                     packet_tech_cert_pem{};
    std::string                                     packet_tech_sig_hex{};
    std::string                                     cached_cert_json{};
};

namespace {

thread_local std::string g_tl_last_error;

void clear_last_error() noexcept {
    g_tl_last_error.clear();
}

void set_last_error(const char* msg) noexcept {
    try {
        g_tl_last_error = (msg != nullptr) ? msg : "Unknown error";
    } catch (...) {
        // Never throw from diagnostic setter
    }
}

void set_last_error(const std::string& msg) noexcept {
    set_last_error(msg.c_str());
}

size_t bounded_cstr_len(const char* s, size_t max_len) noexcept {
    if (s == nullptr) {
        return 0U;
    }
    const void* nul = std::memchr(s, '\0', max_len);
    if (nul == nullptr) {
        return max_len;
    }
    return static_cast<size_t>(static_cast<const char*>(nul) - s);
}

/**
 * @brief Linear-time O(N), zero-recursion preflight guard against adversarial JSON payloads.
 *
 * Rejects:
 *  - Oversized payloads (> SC_MAX_PROFILE_JSON_BYTES)
 *  - Excessive bracket/brace nesting (> SC_MAX_PROFILE_JSON_DEPTH, preventing parser stack overflow)
 *  - Unescaped RFC 8259 control characters (< 0x20) inside JSON strings
 *  - Non-standard bare NaN / Infinity tokens outside strings
 */
bool preflight_validate_json_packet(const char* json_str, size_t& out_len, std::string& out_err) {
    out_len = bounded_cstr_len(json_str, SC_MAX_PROFILE_JSON_BYTES + 1U);
    if (out_len == 0U) {
        out_err = "Empty WorkstationProfilePacket JSON payload";
        return false;
    }
    if (out_len > SC_MAX_PROFILE_JSON_BYTES) {
        out_err = "WorkstationProfilePacket JSON exceeds 1 MiB maximum size bound";
        return false;
    }

    bool in_string = false;
    bool escaped = false;
    uint32_t depth = 0U;
    std::array<char, SC_MAX_PROFILE_JSON_DEPTH + 2U> stack{};

    for (size_t i = 0U; i < out_len; ++i) {
        const unsigned char uc = static_cast<unsigned char>(json_str[i]);
        const char c = json_str[i];

        if (in_string) {
            if (escaped) {
                escaped = false;
                continue;
            }
            if (c == '\\') {
                escaped = true;
                continue;
            }
            if (c == '"') {
                in_string = false;
                continue;
            }
            if (uc < 0x20U) {
                out_err = "Unescaped control character (< 0x20) inside JSON string";
                return false;
            }
            continue;
        }

        if (c == '"') {
            in_string = true;
            continue;
        }

        if (c == '{' || c == '[') {
            ++depth;
            if (depth > SC_MAX_PROFILE_JSON_DEPTH) {
                out_err = "JSON bracket/brace nesting depth exceeds maximum safety limit (64)";
                return false;
            }
            stack[depth] = (c == '{') ? '}' : ']';
        } else if (c == '}' || c == ']') {
            if (depth == 0U || stack[depth] != c) {
                out_err = "Mismatched JSON closing bracket or brace";
                return false;
            }
            --depth;
        } else if ((c == 'N' && (i + 3U <= out_len) && std::memcmp(json_str + i, "NaN", 3U) == 0) ||
                   (c == 'I' && (i + 8U <= out_len) && std::memcmp(json_str + i, "Infinity", 8U) == 0)) {
            out_err = "Non-finite NaN/Infinity numeric token is forbidden in IEC 62304 profile JSON";
            return false;
        }
    }

    if (in_string) {
        out_err = "Unterminated JSON string literal";
        return false;
    }
    if (depth != 0U) {
        out_err = "Unclosed JSON object or array";
        return false;
    }
    return true;
}

/**
 * @brief Extracts a top-level or nested JSON string value for a given key (with `\n`, `\"`, `\\` unescaping)
 *        without recursion, used to pull optional X.509 / ECDSA fields from `ai_container`.
 */
std::string extract_optional_json_string_field(const std::string& json, const char* key_name) {
    const std::string quoted_key = std::string("\"") + key_name + "\"";
    size_t search_pos = 0U;
    while (search_pos < json.size()) {
        const size_t key_pos = json.find(quoted_key, search_pos);
        if (key_pos == std::string::npos) {
            return {};
        }
        size_t p = key_pos + quoted_key.size();
        while (p < json.size() && (json[p] == ' ' || json[p] == '\t' || json[p] == '\r' || json[p] == '\n')) {
            ++p;
        }
        if (p >= json.size() || json[p] != ':') {
            search_pos = p;
            continue;
        }
        ++p;
        while (p < json.size() && (json[p] == ' ' || json[p] == '\t' || json[p] == '\r' || json[p] == '\n')) {
            ++p;
        }
        if (p >= json.size() || json[p] != '"') {
            return {};
        }
        ++p; // opening quote of value
        std::string val;
        while (p < json.size()) {
            const char c = json[p++];
            if (c == '"') {
                return val;
            }
            if (c == '\\' && p < json.size()) {
                const char esc = json[p++];
                switch (esc) {
                    case '"':  val.push_back('"'); break;
                    case '\\': val.push_back('\\'); break;
                    case '/':  val.push_back('/'); break;
                    case 'b':  val.push_back('\b'); break;
                    case 'f':  val.push_back('\f'); break;
                    case 'n':  val.push_back('\n'); break;
                    case 'r':  val.push_back('\r'); break;
                    case 't':  val.push_back('\t'); break;
                    default:   val.push_back(esc); break;
                }
            } else {
                val.push_back(c);
            }
        }
        return {};
    }
    return {};
}

std::string resolve_onnx_uri_for_c_api(const std::string& onnx_uri) {
    std::string rel = onnx_uri;
    const std::string prefix = "file://";
    if (rel.rfind(prefix, 0U) == 0U) {
        rel = rel.substr(prefix.size());
    }
    if (!rel.empty() && rel.front() == '/' && std::filesystem::exists(rel)) {
        return rel;
    }
    while (!rel.empty() && rel.front() == '/') {
        rel.erase(rel.begin());
    }

    std::vector<std::string> candidates;
    candidates.push_back(rel);
#ifdef SURGICAL_CORE_ROOT_DIR_STR
    candidates.push_back(std::string(SURGICAL_CORE_ROOT_DIR_STR) + "/" + rel);
#endif
    candidates.push_back("../" + rel);
    candidates.push_back("../../" + rel);
    candidates.push_back("/Users/jeffboggs/libsurgical_core/" + rel);

    for (const auto& cand : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(cand, ec) && std::filesystem::is_regular_file(cand, ec)) {
            const auto canon = std::filesystem::canonical(cand, ec);
            return ec ? cand : canon.string();
        }
    }
    return rel;
}

bool validate_rigid_se3_matrix(const float m[16], std::string& out_err) {
    for (int i = 0; i < 16; ++i) {
        if (!std::isfinite(m[i])) {
            out_err = "SE(3) matrix contains non-finite (NaN or Inf) element";
            return false;
        }
    }

    // Homogeneous bottom row must be [0, 0, 0, 1]
    if (std::fabs(m[12]) > 1.0e-4f || std::fabs(m[13]) > 1.0e-4f ||
        std::fabs(m[14]) > 1.0e-4f || std::fabs(m[15] - 1.0f) > 1.0e-4f) {
        out_err = "SE(3) homogeneous bottom row must be [0, 0, 0, 1]";
        return false;
    }

    // Check SO(3) orthonormality: R * R^T == I_3
    const float r00 = m[0], r01 = m[1], r02 = m[2];
    const float r10 = m[4], r11 = m[5], r12 = m[6];
    const float r20 = m[8], r21 = m[9], r22 = m[10];

    const float n0 = r00 * r00 + r01 * r01 + r02 * r02;
    const float n1 = r10 * r10 + r11 * r11 + r12 * r12;
    const float n2 = r20 * r20 + r21 * r21 + r22 * r22;
    const float d01 = r00 * r10 + r01 * r11 + r02 * r12;
    const float d02 = r00 * r20 + r01 * r21 + r02 * r22;
    const float d12 = r10 * r20 + r11 * r21 + r12 * r22;

    if (std::fabs(n0 - 1.0f) > 2.0e-3f || std::fabs(n1 - 1.0f) > 2.0e-3f || std::fabs(n2 - 1.0f) > 2.0e-3f ||
        std::fabs(d01) > 2.0e-3f || std::fabs(d02) > 2.0e-3f || std::fabs(d12) > 2.0e-3f) {
        out_err = "SE(3) 3x3 rotation block is not orthonormal (R * R^T != I)";
        return false;
    }

    const float det =
        r00 * (r11 * r22 - r12 * r21) -
        r01 * (r10 * r22 - r12 * r20) +
        r02 * (r10 * r21 - r11 * r20);
    if (std::fabs(det - 1.0f) > 2.0e-3f) {
        out_err = "SE(3) 3x3 rotation block is not proper right-handed SO(3) (det(R) != +1)";
        return false;
    }

    return true;
}

class ScopedRequirePinnedRestore {
public:
    explicit ScopedRequirePinnedRestore(bool new_val) noexcept
        : prev_(SurgicalCore::AI::OnnxContainerGuard::require_pinned_authority()) {
        SurgicalCore::AI::OnnxContainerGuard::set_require_pinned_authority(new_val);
    }
    ~ScopedRequirePinnedRestore() {
        SurgicalCore::AI::OnnxContainerGuard::set_require_pinned_authority(prev_);
    }

private:
    bool prev_{false};
};

} // namespace

extern "C" {

const char* sc_status_string(sc_status_t status) {
    switch (status) {
        case SC_OK:                        return "SC_OK";
        case SC_ERR_INVALID_ARGUMENT:      return "SC_ERR_INVALID_ARGUMENT";
        case SC_ERR_BUFFER_TOO_SMALL:      return "SC_ERR_BUFFER_TOO_SMALL";
        case SC_ERR_JSON_PARSE:            return "SC_ERR_JSON_PARSE";
        case SC_ERR_PROFILE_NOT_FOUND:     return "SC_ERR_PROFILE_NOT_FOUND";
        case SC_ERR_NOT_LOADED:            return "SC_ERR_NOT_LOADED";
        case SC_ERR_NOT_ARMED:             return "SC_ERR_NOT_ARMED";
        case SC_ERR_CRYPTO_VETO:           return "SC_ERR_CRYPTO_VETO";
        case SC_ERR_BRIGHT_LINE_VETO:      return "SC_ERR_BRIGHT_LINE_VETO";
        case SC_ERR_INVALID_SE3_TRANSFORM: return "SC_ERR_INVALID_SE3_TRANSFORM";
        case SC_ERR_SAFETY_VETO:           return "SC_ERR_SAFETY_VETO";
        case SC_ERR_OUT_OF_MEMORY:         return "SC_ERR_OUT_OF_MEMORY";
        case SC_ERR_INTERNAL_EXCEPTION:    return "SC_ERR_INTERNAL_EXCEPTION";
        default:                           return "SC_ERR_UNKNOWN";
    }
}

const char* sc_last_error_message(void) {
    return g_tl_last_error.c_str();
}

const char* sc_sdk_version(void) {
    return SURGICAL_CORE_VERSION;
}

sc_appliance_handle_t* sc_appliance_create(void) {
    try {
        auto* h = new (std::nothrow) sc_appliance_handle();
        if (h == nullptr) {
            set_last_error("Out of memory allocating sc_appliance_handle_t");
            return nullptr;
        }
        clear_last_error();
        return h;
    } catch (const std::bad_alloc&) {
        set_last_error("std::bad_alloc constructing sc_appliance_handle_t");
        return nullptr;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return nullptr;
    } catch (...) {
        set_last_error("Unhandled C++ exception constructing sc_appliance_handle_t");
        return nullptr;
    }
}

void sc_appliance_destroy(sc_appliance_handle_t* handle) {
    if (handle == nullptr) {
        return;
    }
    try {
        delete handle;
    } catch (...) {
        // Destructors must never propagate exceptions across extern "C"
    }
}

sc_status_t sc_clear_trusted_authorities(void) {
    try {
        SurgicalCore::AI::OnnxContainerGuard::clear_trusted_authorities();
        clear_last_error();
        return SC_OK;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_clear_trusted_authorities");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_enroll_trusted_signer_pem(const char* pubkey_or_ca_pem) {
    try {
        if (pubkey_or_ca_pem == nullptr) {
            set_last_error("sc_enroll_trusted_signer_pem: pubkey_or_ca_pem is NULL");
            return SC_ERR_INVALID_ARGUMENT;
        }
        const size_t len = bounded_cstr_len(pubkey_or_ca_pem, 65537U);
        if (len == 0U || len > 65536U) {
            set_last_error("sc_enroll_trusted_signer_pem: empty or oversized PEM buffer");
            return SC_ERR_INVALID_ARGUMENT;
        }

        const std::string pem(pubkey_or_ca_pem, len);
        if (!SurgicalCore::AI::OnnxContainerGuard::enroll_trusted_signer_pubkey_pem(pem)) {
            set_last_error("OpenSSL rejected malformed or unsupported public key / X.509 CA PEM");
            return SC_ERR_CRYPTO_VETO;
        }

        clear_last_error();
        return SC_OK;
    } catch (const std::bad_alloc&) {
        set_last_error("Out of memory in sc_enroll_trusted_signer_pem");
        return SC_ERR_OUT_OF_MEMORY;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_enroll_trusted_signer_pem");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_load_canonical_profile(sc_appliance_handle_t* handle, const char* profile_id) {
    try {
        if (handle == nullptr || profile_id == nullptr) {
            set_last_error("sc_load_canonical_profile: NULL handle or profile_id");
            return SC_ERR_INVALID_ARGUMENT;
        }
        const size_t id_len = bounded_cstr_len(profile_id, 257U);
        if (id_len == 0U || id_len > 256U) {
            set_last_error("sc_load_canonical_profile: empty or invalid profile_id length");
            return SC_ERR_INVALID_ARGUMENT;
        }

        handle->profile_loaded = false;
        handle->is_armed = false;
        handle->requested_silicon_mode = false;
        handle->packet_tech_pubkey_pem.clear();
        handle->packet_tech_cert_pem.clear();
        handle->packet_tech_sig_hex.clear();
        handle->cached_cert_json.clear();

        std::string err;
        const std::string id_str(profile_id, id_len);
        if (!handle->runner.load_canonical_profile(id_str, err)) {
            set_last_error(err.empty() ? ("Unknown canonical profile: " + id_str) : err);
            return SC_ERR_PROFILE_NOT_FOUND;
        }

        handle->profile_loaded = true;
        clear_last_error();
        return SC_OK;
    } catch (const std::bad_alloc&) {
        set_last_error("Out of memory in sc_load_canonical_profile");
        return SC_ERR_OUT_OF_MEMORY;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_load_canonical_profile");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_load_workstation_packet_json(sc_appliance_handle_t* handle, const char* json_str) {
    try {
        if (handle == nullptr || json_str == nullptr) {
            set_last_error("sc_load_workstation_packet_json: NULL handle or json_str");
            return SC_ERR_INVALID_ARGUMENT;
        }

        handle->profile_loaded = false;
        handle->is_armed = false;
        handle->requested_silicon_mode = false;
        handle->packet_tech_pubkey_pem.clear();
        handle->packet_tech_cert_pem.clear();
        handle->packet_tech_sig_hex.clear();
        handle->cached_cert_json.clear();

        size_t json_len = 0U;
        std::string preflight_err;
        if (!preflight_validate_json_packet(json_str, json_len, preflight_err)) {
            set_last_error(preflight_err);
            return SC_ERR_JSON_PARSE;
        }

        const std::string payload(json_str, json_len);
        std::string parse_err;
        if (!handle->runner.load_profile_json(payload, parse_err)) {
            set_last_error(parse_err.empty() ? "Invalid WorkstationProfilePacket v2.0 schema" : parse_err);
            return SC_ERR_JSON_PARSE;
        }

        handle->packet_tech_pubkey_pem = extract_optional_json_string_field(payload, "technician_pubkey_pem");
        handle->packet_tech_cert_pem   = extract_optional_json_string_field(payload, "technician_cert_pem");
        handle->packet_tech_sig_hex    = extract_optional_json_string_field(payload, "technician_ecdsa_sig_hex");
        const std::string target_mode  = extract_optional_json_string_field(payload, "execution_target_mode");
        handle->requested_silicon_mode = (target_mode == "PHYSICAL_SILICON");

        handle->profile_loaded = true;
        clear_last_error();
        return SC_OK;
    } catch (const std::bad_alloc&) {
        set_last_error("Out of memory in sc_load_workstation_packet_json");
        return SC_ERR_OUT_OF_MEMORY;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_load_workstation_packet_json");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_set_world_to_actuator_se3(
    sc_appliance_handle_t* handle,
    const float mat4x4_row_major[16])
{
    try {
        if (handle == nullptr || mat4x4_row_major == nullptr) {
            set_last_error("sc_set_world_to_actuator_se3: NULL handle or matrix pointer");
            return SC_ERR_INVALID_ARGUMENT;
        }

        std::string se3_err;
        if (!validate_rigid_se3_matrix(mat4x4_row_major, se3_err)) {
            set_last_error(se3_err);
            return SC_ERR_INVALID_SE3_TRANSFORM;
        }

        std::array<float, 16> arr{};
        std::copy(mat4x4_row_major, mat4x4_row_major + 16, arr.begin());
        handle->runner.set_world_to_actuator_transform(arr);

        clear_last_error();
        return SC_OK;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_set_world_to_actuator_se3");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_set_max_registration_error_um(sc_appliance_handle_t* handle, float max_err_um) {
    try {
        if (handle == nullptr) {
            set_last_error("sc_set_max_registration_error_um: NULL handle");
            return SC_ERR_INVALID_ARGUMENT;
        }
        if (!std::isfinite(max_err_um) || max_err_um <= 0.0f || max_err_um > 1.0e6f) {
            set_last_error("sc_set_max_registration_error_um: max_err_um must be finite in (0, 1e6] um");
            return SC_ERR_INVALID_ARGUMENT;
        }

        handle->runner.set_max_registration_error_um(max_err_um);
        clear_last_error();
        return SC_OK;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_set_max_registration_error_um");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_configure_and_arm(sc_appliance_handle_t* handle) {
    try {
        if (handle == nullptr) {
            set_last_error("sc_configure_and_arm: NULL handle");
            return SC_ERR_INVALID_ARGUMENT;
        }
        if (!handle->profile_loaded) {
            set_last_error("sc_configure_and_arm: No WorkstationProfilePacket loaded");
            return SC_ERR_NOT_LOADED;
        }

        handle->is_armed = false;
        const auto& prof = handle->runner.profile();

        // 1. Bright-Line Regulatory Lockout if PHYSICAL_SILICON requested on synthetic ONNX container
        const auto exec_mode = handle->requested_silicon_mode
            ? SurgicalCore::AI::ExecutionTargetMode::PHYSICAL_SILICON
            : SurgicalCore::AI::ExecutionTargetMode::VIRTUAL_HIL;

        if (exec_mode == SurgicalCore::AI::ExecutionTargetMode::PHYSICAL_SILICON &&
            prof.ai_container.is_synthetic_benchmark_only) {
            set_last_error(SurgicalCore::AI::OnnxContainerGuard::kSyntheticSiliconVetoMsg);
            return SC_ERR_BRIGHT_LINE_VETO;
        }

        // 2. Enforce Root-CA / Pinned Trusted Signer Verification whenever authorities are enrolled
        const bool has_enrolled_authorities =
            (SurgicalCore::AI::OnnxContainerGuard::trusted_authority_count() > 0U) ||
            SurgicalCore::AI::OnnxContainerGuard::require_pinned_authority();

        const bool has_explicit_packet_crypto =
            !handle->packet_tech_pubkey_pem.empty() ||
            !handle->packet_tech_cert_pem.empty() ||
            !handle->packet_tech_sig_hex.empty();

        if (has_enrolled_authorities || has_explicit_packet_crypto ||
            exec_mode == SurgicalCore::AI::ExecutionTargetMode::PHYSICAL_SILICON) {
            SurgicalCore::AI::OnnxContainerManifest manifest{};
            manifest.onnx_path                   = resolve_onnx_uri_for_c_api(prof.ai_container.onnx_uri);
            manifest.expected_sha256_hex         = prof.ai_container.onnx_sha256;
            manifest.is_synthetic_benchmark_only = prof.ai_container.is_synthetic_benchmark_only;
            manifest.customer_signoff_id         = prof.ai_container.customer_liability_signoff_id;
            manifest.technician_pubkey_pem       = handle->packet_tech_pubkey_pem;
            manifest.technician_cert_pem         = handle->packet_tech_cert_pem;
            manifest.technician_ecdsa_sig_hex    = handle->packet_tech_sig_hex;

            std::string guard_reason;
            bool guard_ok = false;
            {
                ScopedRequirePinnedRestore pin_guard(has_enrolled_authorities);
                guard_ok = SurgicalCore::AI::OnnxContainerGuard::validate_for_arming(
                    manifest, exec_mode, guard_reason);
            }
            if (!guard_ok) {
                set_last_error(guard_reason);
                if (guard_reason == SurgicalCore::AI::OnnxContainerGuard::kSyntheticSiliconVetoMsg) {
                    return SC_ERR_BRIGHT_LINE_VETO;
                }
                return SC_ERR_CRYPTO_VETO;
            }
        }

        // 3. Arm underlying ProcedureProfileRunner (temporarily relaxing internal HIL ephemeral self-sign check
        //    only after the caller's packet already passed strict Root-CA pinning above).
        std::string arm_err;
        bool armed_ok = false;
        {
            ScopedRequirePinnedRestore hil_internal_guard(false);
            armed_ok = handle->runner.configure_and_arm(arm_err);
        }
        if (!armed_ok) {
            set_last_error(arm_err.empty() ? "Failed to arm ProcedureProfileRunner" : arm_err);
            return SC_ERR_CRYPTO_VETO;
        }

        handle->is_armed = true;
        handle->cached_cert_json.clear();
        clear_last_error();
        return SC_OK;
    } catch (const std::bad_alloc&) {
        set_last_error("Out of memory in sc_configure_and_arm");
        return SC_ERR_OUT_OF_MEMORY;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_configure_and_arm");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_step_closed_loop_tick(
    sc_appliance_handle_t* handle,
    sc_tick_telemetry_t* out_telemetry)
{
    try {
        if (handle == nullptr || out_telemetry == nullptr) {
            set_last_error("sc_step_closed_loop_tick: NULL handle or out_telemetry pointer");
            return SC_ERR_INVALID_ARGUMENT;
        }
        std::memset(out_telemetry, 0, sizeof(*out_telemetry));

        if (!handle->is_armed) {
            set_last_error("sc_step_closed_loop_tick: Appliance is not armed");
            return SC_ERR_NOT_ARMED;
        }

        double loop_ms = 0.0;
        double onnx_ms = 0.0;
        int32_t min_sdf_um = 0;
        const bool tick_ok = handle->runner.step_closed_loop_tick(&loop_ms, &onnx_ms, &min_sdf_um);
        const auto kin = handle->runner.last_kinematics_telemetry();

        out_telemetry->loop_latency_ms  = loop_ms;
        out_telemetry->onnx_inference_ms = onnx_ms;
        out_telemetry->min_sdf_um       = min_sdf_um;

        for (size_t i = 0U; i < 3U; ++i) {
            out_telemetry->target_sensor_mm[i]    = kin.target_centroid_sensor_mm[i];
            out_telemetry->target_world_mm[i]     = kin.target_world_mm[i];
            out_telemetry->target_actuator_mm[i]  = kin.target_actuator_mm[i];
            out_telemetry->clamped_actuator_mm[i] = kin.clamped_actuator_mm[i];
        }

        out_telemetry->registration_residual_um  = kin.registration_residual_um;
        out_telemetry->max_registration_error_um = kin.max_registration_error_um;
        out_telemetry->primary_phy_id            = static_cast<uint8_t>(kin.last_packed_frame.phy_id());
        out_telemetry->phy_submode               = kin.last_setpoint.phy_submode;

        const bool vetoed = (!tick_ok) || kin.registration_veto_triggered;
        out_telemetry->actuation_gate              = (!vetoed && kin.last_setpoint.actuation_gate) ? 1U : 0U;
        out_telemetry->is_positive_margin          = kin.last_setpoint.is_positive_margin ? 1U : 0U;
        out_telemetry->workspace_clamped           = kin.workspace_clamped ? 1U : 0U;
        out_telemetry->registration_veto_triggered = kin.registration_veto_triggered ? 1U : 0U;
        out_telemetry->interlock_tripped           = vetoed ? 1U : 0U;
        out_telemetry->frame_parity_ok             =
            SurgicalCore::HAL::ActuatorFramePacker::verify_even_parity(kin.last_packed_frame.raw) ? 1U : 0U;

        out_telemetry->ch_a                     = kin.last_setpoint.ch_a;
        out_telemetry->ch_b                     = kin.last_setpoint.ch_b;
        out_telemetry->ch_c                     = vetoed ? static_cast<uint16_t>(0U) : kin.last_setpoint.ch_c;
        out_telemetry->reserved_pad             = 0U;
        out_telemetry->packed_frame64           = kin.last_packed_frame.raw;
        out_telemetry->blackbox_frames_recorded = handle->runner.blackbox_recorder().total_frames_recorded();
        handle->cached_cert_json.clear();

        if (vetoed) {
            if (kin.registration_veto_triggered) {
                set_last_error(
                    "SAF-01 registration residual veto triggered (" +
                    std::to_string(kin.registration_residual_um) + " um > " +
                    std::to_string(kin.max_registration_error_um) + " um); actuation gate dropped");
            } else {
                set_last_error("SAF-01 hardware interlock tripped during closed-loop tick; actuation gate dropped");
            }
            return SC_ERR_SAFETY_VETO;
        }

        clear_last_error();
        return SC_OK;
    } catch (const std::bad_alloc&) {
        set_last_error("Out of memory in sc_step_closed_loop_tick");
        return SC_ERR_OUT_OF_MEMORY;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_step_closed_loop_tick");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_inject_registration_residual_um(sc_appliance_handle_t* handle, float err_um) {
    try {
        if (handle == nullptr) {
            set_last_error("sc_inject_registration_residual_um: NULL handle");
            return SC_ERR_INVALID_ARGUMENT;
        }
        if (!std::isfinite(err_um) || err_um < 0.0f || err_um > 1.0e7f) {
            set_last_error("sc_inject_registration_residual_um: err_um must be finite in [0, 1e7] um");
            return SC_ERR_INVALID_ARGUMENT;
        }

        handle->runner.inject_registration_residual_um(err_um);
        clear_last_error();
        return SC_OK;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_inject_registration_residual_um");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

sc_status_t sc_export_524b_certificate_json(
    sc_appliance_handle_t* handle,
    char* out_buf,
    size_t buf_cap,
    size_t* out_written)
{
    try {
        if (handle == nullptr) {
            set_last_error("sc_export_524b_certificate_json: NULL handle");
            return SC_ERR_INVALID_ARGUMENT;
        }

        if (handle->cached_cert_json.empty()) {
            handle->cached_cert_json = handle->runner.export_vv_certificate_json();
        }
        const std::string& cert_json = handle->cached_cert_json;

        // Size-query mode: out_buf == NULL && buf_cap == 0 && out_written != NULL
        if (out_buf == nullptr) {
            if (buf_cap != 0U || out_written == nullptr) {
                set_last_error("sc_export_524b_certificate_json: NULL out_buf requires buf_cap == 0 and non-NULL out_written");
                return SC_ERR_INVALID_ARGUMENT;
            }
            *out_written = cert_json.size() + 1U;
            clear_last_error();
            return SC_OK;
        }

        if (buf_cap > SC_MAX_EXPORT_BUFFER_CAP) {
            set_last_error("sc_export_524b_certificate_json: buf_cap exceeds 64 MiB SC_MAX_EXPORT_BUFFER_CAP sanity bound");
            return SC_ERR_INVALID_ARGUMENT;
        }

        const size_t required_cap = cert_json.size() + 1U;
        if (buf_cap < required_cap) {
            if (buf_cap > 0U) {
                out_buf[0] = '\0';
            }
            if (out_written != nullptr) {
                *out_written = required_cap;
            }
            set_last_error(
                "sc_export_524b_certificate_json: buffer too small (have " +
                std::to_string(buf_cap) + ", need " + std::to_string(required_cap) + ")");
            return SC_ERR_BUFFER_TOO_SMALL;
        }

        std::memcpy(out_buf, cert_json.data(), cert_json.size());
        out_buf[cert_json.size()] = '\0';
        if (out_written != nullptr) {
            *out_written = cert_json.size();
        }

        clear_last_error();
        return SC_OK;
    } catch (const std::bad_alloc&) {
        set_last_error("Out of memory in sc_export_524b_certificate_json");
        return SC_ERR_OUT_OF_MEMORY;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return SC_ERR_INTERNAL_EXCEPTION;
    } catch (...) {
        set_last_error("Unhandled exception in sc_export_524b_certificate_json");
        return SC_ERR_INTERNAL_EXCEPTION;
    }
}

uint64_t sc_pack_actuator_frame64(
    uint8_t phy_id,
    uint8_t submode,
    bool gate,
    uint8_t seq4,
    int16_t ch_a,
    int16_t ch_b,
    int16_t ch_c)
{
    const auto packed = SurgicalCore::HAL::ActuatorFramePacker::pack(
        static_cast<SurgicalCore::HAL::ActuatorPhyId>(phy_id & 0x0FU),
        static_cast<uint8_t>(seq4 & 0x3FU),
        ch_a,
        ch_b,
        static_cast<uint16_t>(ch_c),
        gate,
        /*is_positive_margin=*/true,
        static_cast<uint8_t>(submode & 0x07U));
    return packed.raw;
}

int sc_verify_actuator_frame_parity(uint64_t raw_frame) {
    return SurgicalCore::HAL::ActuatorFramePacker::verify_even_parity(raw_frame) ? 1 : 0;
}

} // extern "C"
