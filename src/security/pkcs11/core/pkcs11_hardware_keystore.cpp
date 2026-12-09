#include "pkcs11_hardware_keystore.hpp"
#include "pkcs11_min.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <iomanip>
#include <openssl/asn1.h>
#include <openssl/bio.h>
#include <openssl/bn.h>
#include <openssl/core_names.h>
#include <openssl/ec.h>
#include <openssl/evp.h>
#include <openssl/obj_mac.h>
#include <openssl/param_build.h>
#include <openssl/pem.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#include <sstream>

namespace SurgicalCore::Security {

namespace {

// OID 1.2.840.10045.3.1.7 (prime256v1 / secp256r1 / NIST P-256)
constexpr uint8_t kEcParamsP256Der[] = {
    0x06, 0x08, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x03, 0x01, 0x07
};

std::string trim_pkcs11_padded(const CK_UTF8CHAR* buf, size_t len) {
    std::string s(reinterpret_cast<const char*>(buf), len);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\0')) {
        s.pop_back();
    }
    return s;
}

std::string format_ckr(const char* op, CK_RV rv) {
    std::ostringstream oss;
    oss << op << " failed with CKR=0x" << std::hex << std::setw(8) << std::setfill('0') << rv;
    return oss.str();
}

std::string bytes_to_hex(const uint8_t* data, size_t len) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (size_t i = 0; i < len; ++i) {
        oss << std::setw(2) << static_cast<unsigned int>(data[i]);
    }
    return oss.str();
}

bool raw_rs_to_asn1_der(const uint8_t* rs, size_t rs_len, std::vector<uint8_t>& out_der, std::string& out_error) {
    if (!rs || rs_len != 64U) {
        out_error = "Expected 64-byte raw ECDSA P-256 r||s signature from CKM_ECDSA";
        return false;
    }
    BIGNUM* r_bn = BN_bin2bn(rs, 32, nullptr);
    BIGNUM* s_bn = BN_bin2bn(rs + 32, 32, nullptr);
    ECDSA_SIG* sig = ECDSA_SIG_new();
    if (!r_bn || !s_bn || !sig) {
        BN_free(r_bn);
        BN_free(s_bn);
        ECDSA_SIG_free(sig);
        out_error = "OpenSSL allocation failure converting ECDSA_SIG";
        return false;
    }
    if (ECDSA_SIG_set0(sig, r_bn, s_bn) != 1) {
        BN_free(r_bn);
        BN_free(s_bn);
        ECDSA_SIG_free(sig);
        out_error = "ECDSA_SIG_set0 failed";
        return false;
    }
    const int der_len = i2d_ECDSA_SIG(sig, nullptr);
    if (der_len <= 0) {
        ECDSA_SIG_free(sig);
        out_error = "i2d_ECDSA_SIG sizing failed";
        return false;
    }
    out_der.resize(static_cast<size_t>(der_len));
    unsigned char* p = out_der.data();
    if (i2d_ECDSA_SIG(sig, &p) != der_len) {
        ECDSA_SIG_free(sig);
        out_der.clear();
        out_error = "i2d_ECDSA_SIG serialization failed";
        return false;
    }
    ECDSA_SIG_free(sig);
    return true;
}

bool ec_point_to_spki_pem(
    const std::vector<uint8_t>& raw_attr,
    std::string& out_spki_pem,
    EVP_PKEY** out_evp_pkey,
    std::string& out_error)
{
    // CKA_EC_POINT is typically DER OCTET STRING: 0x04 <len=0x41> 0x04 <X:32> <Y:32>
    const uint8_t* pt = raw_attr.data();
    size_t pt_len = raw_attr.size();
    if (pt_len == 67 && pt[0] == 0x04 && pt[1] == 0x41 && pt[2] == 0x04) {
        pt += 2;
        pt_len = 65;
    } else if (pt_len == 65 && pt[0] == 0x04) {
        // Already uncompressed point
    } else {
        out_error = "Unsupported CKA_EC_POINT encoding length=" + std::to_string(pt_len);
        return false;
    }

    OSSL_PARAM_BLD* bld = OSSL_PARAM_BLD_new();
    if (!bld) {
        out_error = "OSSL_PARAM_BLD_new failed";
        return false;
    }
    if (OSSL_PARAM_BLD_push_utf8_string(bld, OSSL_PKEY_PARAM_GROUP_NAME, "prime256v1", 0) != 1 ||
        OSSL_PARAM_BLD_push_octet_string(bld, OSSL_PKEY_PARAM_PUB_KEY, pt, pt_len) != 1) {
        OSSL_PARAM_BLD_free(bld);
        out_error = "OSSL_PARAM_BLD_push failed for EC P-256 public point";
        return false;
    }
    OSSL_PARAM* params = OSSL_PARAM_BLD_to_param(bld);
    OSSL_PARAM_BLD_free(bld);
    if (!params) {
        out_error = "OSSL_PARAM_BLD_to_param failed";
        return false;
    }

    EVP_PKEY_CTX* pctx = EVP_PKEY_CTX_new_from_name(nullptr, "EC", nullptr);
    EVP_PKEY* pkey = nullptr;
    const bool ok = pctx &&
                    (EVP_PKEY_fromdata_init(pctx) == 1) &&
                    (EVP_PKEY_fromdata(pctx, &pkey, EVP_PKEY_PUBLIC_KEY, params) == 1) &&
                    (pkey != nullptr);
    OSSL_PARAM_free(params);
    EVP_PKEY_CTX_free(pctx);
    if (!ok) {
        EVP_PKEY_free(pkey);
        out_error = "EVP_PKEY_fromdata failed constructing EC P-256 SPKI";
        return false;
    }

    BIO* bio = BIO_new(BIO_s_mem());
    if (!bio || PEM_write_bio_PUBKEY(bio, pkey) != 1) {
        BIO_free(bio);
        EVP_PKEY_free(pkey);
        out_error = "PEM_write_bio_PUBKEY failed";
        return false;
    }
    BUF_MEM* bptr = nullptr;
    BIO_get_mem_ptr(bio, &bptr);
    out_spki_pem.assign(bptr->data, bptr->length);
    BIO_free(bio);

    if (out_evp_pkey) {
        *out_evp_pkey = pkey;
    } else {
        EVP_PKEY_free(pkey);
    }
    return true;
}

} // namespace

struct Pkcs11HardwareKeyStore::Impl {
    Pkcs11KeyStoreConfig config;
    void*                dl_handle{nullptr};
    CK_FUNCTION_LIST_PTR p11{nullptr};
    CK_SLOT_ID           slot_id{0};
    CK_SESSION_HANDLE    session{CK_INVALID_HANDLE};
    bool                 initialized{false};
    bool                 logged_in{false};
    bool                 hardware_backed{false};
    std::string          resolved_module_path;
    std::string          manufacturer_id;
    std::string          active_token_label;

    bool find_object_by_label(
        CK_OBJECT_CLASS obj_class,
        const std::string& label,
        CK_OBJECT_HANDLE& out_handle) const
    {
        if (!p11 || session == CK_INVALID_HANDLE) {
            return false;
        }
        std::vector<CK_BYTE> label_bytes(label.begin(), label.end());
        CK_OBJECT_CLASS cls = obj_class;
        CK_ATTRIBUTE tmpl[2] = {
            {CKA_CLASS, &cls, sizeof(cls)},
            {CKA_LABEL, label_bytes.data(), static_cast<CK_ULONG>(label_bytes.size())}
        };
        if (p11->C_FindObjectsInit(session, tmpl, 2) != CKR_OK) {
            return false;
        }
        CK_OBJECT_HANDLE found = CK_INVALID_HANDLE;
        CK_ULONG count = 0;
        const CK_RV rv = p11->C_FindObjects(session, &found, 1, &count);
        p11->C_FindObjectsFinal(session);
        if (rv == CKR_OK && count == 1 && found != CK_INVALID_HANDLE) {
            out_handle = found;
            return true;
        }
        return false;
    }

    bool read_bool_attr(CK_OBJECT_HANDLE handle, CK_ATTRIBUTE_TYPE type, bool& out_val) const {
        CK_BBOOL b = CK_FALSE;
        CK_ATTRIBUTE attr{type, &b, sizeof(b)};
        if (p11->C_GetAttributeValue(session, handle, &attr, 1) != CKR_OK) {
            return false;
        }
        out_val = (b == CK_TRUE);
        return true;
    }

    bool read_bytes_attr(CK_OBJECT_HANDLE handle, CK_ATTRIBUTE_TYPE type, std::vector<uint8_t>& out) const {
        CK_ATTRIBUTE attr{type, nullptr, 0};
        if (p11->C_GetAttributeValue(session, handle, &attr, 1) != CKR_OK ||
            attr.ulValueLen == CK_UNAVAILABLE_INFORMATION ||
            attr.ulValueLen == 0) {
            return false;
        }
        out.resize(attr.ulValueLen);
        attr.pValue = out.data();
        return p11->C_GetAttributeValue(session, handle, &attr, 1) == CKR_OK;
    }
};

Pkcs11HardwareKeyStore::Pkcs11HardwareKeyStore(Pkcs11KeyStoreConfig config)
    : impl_(std::make_unique<Impl>())
{
    impl_->config = std::move(config);
}

Pkcs11HardwareKeyStore::~Pkcs11HardwareKeyStore() {
    shutdown();
}

std::vector<std::string> Pkcs11HardwareKeyStore::candidate_module_paths(const std::string& explicit_path) {
    std::vector<std::string> paths;
    if (!explicit_path.empty()) {
        paths.push_back(explicit_path);
    }
    if (const char* env_mod = std::getenv("SURGICAL_PKCS11_MODULE")) {
        if (*env_mod != '\0') {
            paths.emplace_back(env_mod);
        }
    }
    paths.emplace_back("/opt/homebrew/opt/softhsm/lib/softhsm/libsofthsm2.so");
    paths.emplace_back("/usr/lib/softhsm/libsofthsm2.so");
    paths.emplace_back("/usr/lib/aarch64-linux-gnu/softhsm/libsofthsm2.so");
    paths.emplace_back("/usr/lib/aarch64-linux-gnu/libckteec.so.0");
    paths.emplace_back("/usr/lib/libckteec.so.0");
    return paths;
}

std::string Pkcs11HardwareKeyStore::resolve_module_path(const std::string& explicit_path) {
    std::error_code ec;
    for (const auto& candidate : candidate_module_paths(explicit_path)) {
        if (std::filesystem::exists(candidate, ec)) {
            return candidate;
        }
    }
    return {};
}

bool Pkcs11HardwareKeyStore::initialize(std::string& out_error) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (impl_->initialized) {
        return true;
    }

    const std::string mod_path = resolve_module_path(impl_->config.module_path);
    if (mod_path.empty()) {
        out_error = "No PKCS#11 shared module found (checked SoftHSM2 & OP-TEE libckteec.so.0)";
        return false;
    }

    void* handle = dlopen(mod_path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle) {
        const char* dl_err = dlerror();
        out_error = std::string("dlopen(") + mod_path + ") failed: " + (dl_err ? dl_err : "unknown");
        return false;
    }

    auto get_fn_list = reinterpret_cast<CK_C_GetFunctionList>(dlsym(handle, "C_GetFunctionList"));
    if (!get_fn_list) {
        dlclose(handle);
        out_error = "dlsym(C_GetFunctionList) failed in " + mod_path;
        return false;
    }

    CK_FUNCTION_LIST_PTR p11 = nullptr;
    CK_RV rv = get_fn_list(&p11);
    if (rv != CKR_OK || !p11) {
        dlclose(handle);
        out_error = format_ckr("C_GetFunctionList", rv);
        return false;
    }

    CK_C_INITIALIZE_ARGS init_args{};
    init_args.flags = CKF_OS_LOCKING_OK;
    rv = p11->C_Initialize(&init_args);
    if (rv != CKR_OK && rv != CKR_CRYPTOKI_ALREADY_INITIALIZED) {
        dlclose(handle);
        out_error = format_ckr("C_Initialize", rv);
        return false;
    }

    CK_ULONG slot_count = 0;
    rv = p11->C_GetSlotList(CK_TRUE, nullptr, &slot_count);
    if (rv != CKR_OK || slot_count == 0) {
        dlclose(handle);
        out_error = "No initialized PKCS#11 token slots present";
        return false;
    }

    std::vector<CK_SLOT_ID> slots(slot_count);
    rv = p11->C_GetSlotList(CK_TRUE, slots.data(), &slot_count);
    if (rv != CKR_OK) {
        dlclose(handle);
        out_error = format_ckr("C_GetSlotList", rv);
        return false;
    }

    CK_SLOT_ID chosen_slot = slots[0];
    bool matched_slot = false;
    CK_TOKEN_INFO chosen_tok{};
    for (CK_ULONG i = 0; i < slot_count; ++i) {
        CK_TOKEN_INFO tok{};
        if (p11->C_GetTokenInfo(slots[i], &tok) != CKR_OK) {
            continue;
        }
        if ((tok.flags & CKF_TOKEN_INITIALIZED) == 0) {
            continue;
        }
        const std::string lbl = trim_pkcs11_padded(tok.label, sizeof(tok.label));
        if (impl_->config.token_label.empty() || lbl == impl_->config.token_label) {
            chosen_slot = slots[i];
            chosen_tok = tok;
            matched_slot = true;
            break;
        }
    }
    if (!matched_slot) {
        dlclose(handle);
        out_error = "PKCS#11 token with label '" + impl_->config.token_label + "' not found";
        return false;
    }

    CK_SESSION_HANDLE session = CK_INVALID_HANDLE;
    rv = p11->C_OpenSession(chosen_slot, CKF_SERIAL_SESSION | CKF_RW_SESSION, nullptr, nullptr, &session);
    if (rv != CKR_OK || session == CK_INVALID_HANDLE) {
        dlclose(handle);
        out_error = format_ckr("C_OpenSession", rv);
        return false;
    }

    if (!impl_->config.user_pin.empty()) {
        std::vector<CK_UTF8CHAR> pin(impl_->config.user_pin.begin(), impl_->config.user_pin.end());
        rv = p11->C_Login(session, CKU_USER, pin.data(), static_cast<CK_ULONG>(pin.size()));
        if (rv != CKR_OK) {
            p11->C_CloseSession(session);
            dlclose(handle);
            out_error = format_ckr("C_Login(CKU_USER)", rv);
            return false;
        }
        impl_->logged_in = true;
    }

    impl_->dl_handle = handle;
    impl_->p11 = p11;
    impl_->slot_id = chosen_slot;
    impl_->session = session;
    impl_->resolved_module_path = mod_path;
    impl_->hardware_backed = (mod_path.find("libckteec") != std::string::npos);
    impl_->manufacturer_id = trim_pkcs11_padded(chosen_tok.manufacturerID, sizeof(chosen_tok.manufacturerID));
    impl_->active_token_label = trim_pkcs11_padded(chosen_tok.label, sizeof(chosen_tok.label));
    impl_->initialized = true;
    return true;
}

void Pkcs11HardwareKeyStore::shutdown() noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!impl_->initialized) {
        return;
    }
    if (impl_->p11 && impl_->session != CK_INVALID_HANDLE) {
        if (impl_->logged_in) {
            impl_->p11->C_Logout(impl_->session);
        }
        impl_->p11->C_CloseSession(impl_->session);
    }
    if (impl_->p11 && impl_->config.finalize_on_destroy) {
        impl_->p11->C_Finalize(nullptr);
    }
    if (impl_->dl_handle) {
        dlclose(impl_->dl_handle);
    }
    impl_->dl_handle = nullptr;
    impl_->p11 = nullptr;
    impl_->session = CK_INVALID_HANDLE;
    impl_->logged_in = false;
    impl_->initialized = false;
}

bool Pkcs11HardwareKeyStore::is_initialized() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return impl_->initialized;
}

KeyStoreStatus Pkcs11HardwareKeyStore::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    KeyStoreStatus st{};
    st.initialized = impl_->initialized;
    st.hardware_backed = impl_->hardware_backed;
    st.module_path = impl_->resolved_module_path;
    st.token_label = impl_->active_token_label;
    st.manufacturer_id = impl_->manufacturer_id;
    return st;
}

bool Pkcs11HardwareKeyStore::ensure_ecdsa_p256_key(
    const std::string& key_label,
    KeyMetadata& out_meta,
    std::string& out_error)
{
    if (find_ecdsa_p256_key(key_label, out_meta, out_error)) {
        return true;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!impl_->initialized) {
        out_error = "Pkcs11HardwareKeyStore not initialized";
        return false;
    }
    if (key_label.empty()) {
        out_error = "key_label must be non-empty";
        return false;
    }

    std::vector<CK_BYTE> label_bytes(key_label.begin(), key_label.end());
    std::array<uint8_t, 8> key_id_bytes{};
    for (size_t i = 0; i < key_label.size(); ++i) {
        key_id_bytes[i % key_id_bytes.size()] ^= static_cast<uint8_t>(key_label[i]);
    }

    CK_BBOOL ck_true = CK_TRUE;
    CK_BBOOL ck_false = CK_FALSE;
    CK_KEY_TYPE ec_type = CKK_EC;

    CK_ATTRIBUTE pub_tmpl[] = {
        {CKA_TOKEN, &ck_true, sizeof(ck_true)},
        {CKA_KEY_TYPE, &ec_type, sizeof(ec_type)},
        {CKA_VERIFY, &ck_true, sizeof(ck_true)},
        {CKA_LABEL, label_bytes.data(), static_cast<CK_ULONG>(label_bytes.size())},
        {CKA_ID, key_id_bytes.data(), static_cast<CK_ULONG>(key_id_bytes.size())},
        {CKA_EC_PARAMS, const_cast<uint8_t*>(kEcParamsP256Der), sizeof(kEcParamsP256Der)},
    };

    CK_ATTRIBUTE priv_tmpl[] = {
        {CKA_TOKEN, &ck_true, sizeof(ck_true)},
        {CKA_PRIVATE, &ck_true, sizeof(ck_true)},
        {CKA_SIGN, &ck_true, sizeof(ck_true)},
        {CKA_SENSITIVE, &ck_true, sizeof(ck_true)},
        {CKA_EXTRACTABLE, &ck_false, sizeof(ck_false)},
        {CKA_LABEL, label_bytes.data(), static_cast<CK_ULONG>(label_bytes.size())},
        {CKA_ID, key_id_bytes.data(), static_cast<CK_ULONG>(key_id_bytes.size())},
    };

    CK_MECHANISM mech{CKM_EC_KEY_PAIR_GEN, nullptr, 0};
    CK_OBJECT_HANDLE pub_handle = CK_INVALID_HANDLE;
    CK_OBJECT_HANDLE priv_handle = CK_INVALID_HANDLE;
    const CK_RV rv = impl_->p11->C_GenerateKeyPair(
        impl_->session,
        &mech,
        pub_tmpl,
        static_cast<CK_ULONG>(sizeof(pub_tmpl) / sizeof(pub_tmpl[0])),
        priv_tmpl,
        static_cast<CK_ULONG>(sizeof(priv_tmpl) / sizeof(priv_tmpl[0])),
        &pub_handle,
        &priv_handle);
    if (rv != CKR_OK) {
        out_error = format_ckr("C_GenerateKeyPair(EC P-256)", rv);
        return false;
    }

    std::vector<uint8_t> ec_point;
    if (!impl_->read_bytes_attr(pub_handle, CKA_EC_POINT, ec_point)) {
        out_error = "Generated ECDSA P-256 public key missing CKA_EC_POINT";
        return false;
    }

    std::string spki_pem;
    if (!ec_point_to_spki_pem(ec_point, spki_pem, nullptr, out_error)) {
        return false;
    }

    bool sensitive = false;
    bool extractable = true;
    (void)impl_->read_bool_attr(priv_handle, CKA_SENSITIVE, sensitive);
    (void)impl_->read_bool_attr(priv_handle, CKA_EXTRACTABLE, extractable);

    out_meta.key_label = key_label;
    out_meta.key_id_hex = bytes_to_hex(key_id_bytes.data(), key_id_bytes.size());
    out_meta.sensitive = sensitive;
    out_meta.non_extractable = !extractable;
    out_meta.public_key_spki_pem = std::move(spki_pem);
    return true;
}

bool Pkcs11HardwareKeyStore::find_ecdsa_p256_key(
    const std::string& key_label,
    KeyMetadata& out_meta,
    std::string& out_error) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!impl_->initialized) {
        out_error = "Pkcs11HardwareKeyStore not initialized";
        return false;
    }
    CK_OBJECT_HANDLE pub_handle = CK_INVALID_HANDLE;
    CK_OBJECT_HANDLE priv_handle = CK_INVALID_HANDLE;
    if (!impl_->find_object_by_label(CKO_PUBLIC_KEY, key_label, pub_handle) ||
        !impl_->find_object_by_label(CKO_PRIVATE_KEY, key_label, priv_handle)) {
        out_error = "ECDSA P-256 keypair '" + key_label + "' not found on token";
        return false;
    }

    std::vector<uint8_t> ec_point;
    if (!impl_->read_bytes_attr(pub_handle, CKA_EC_POINT, ec_point)) {
        out_error = "Public key missing CKA_EC_POINT";
        return false;
    }
    std::string spki_pem;
    if (!ec_point_to_spki_pem(ec_point, spki_pem, nullptr, out_error)) {
        return false;
    }

    std::vector<uint8_t> id_bytes;
    (void)impl_->read_bytes_attr(priv_handle, CKA_ID, id_bytes);
    bool sensitive = false;
    bool extractable = true;
    (void)impl_->read_bool_attr(priv_handle, CKA_SENSITIVE, sensitive);
    (void)impl_->read_bool_attr(priv_handle, CKA_EXTRACTABLE, extractable);

    out_meta.key_label = key_label;
    out_meta.key_id_hex = bytes_to_hex(id_bytes.data(), id_bytes.size());
    out_meta.sensitive = sensitive;
    out_meta.non_extractable = !extractable;
    out_meta.public_key_spki_pem = std::move(spki_pem);
    return true;
}

bool Pkcs11HardwareKeyStore::export_public_key_spki_pem(
    const std::string& key_label,
    std::string& out_spki_pem,
    std::string& out_error) const
{
    KeyMetadata meta;
    if (!find_ecdsa_p256_key(key_label, meta, out_error)) {
        return false;
    }
    out_spki_pem = std::move(meta.public_key_spki_pem);
    return true;
}

bool Pkcs11HardwareKeyStore::sign_sha256_digest_der(
    const std::string& key_label,
    const uint8_t* digest32,
    size_t digest_len,
    std::vector<uint8_t>& out_der_sig,
    std::string& out_error) const
{
    if (!digest32 || digest_len != 32U) {
        out_error = "CKM_ECDSA expects an exact 32-byte SHA-256 digest";
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!impl_->initialized) {
        out_error = "Pkcs11HardwareKeyStore not initialized";
        return false;
    }
    CK_OBJECT_HANDLE priv_handle = CK_INVALID_HANDLE;
    if (!impl_->find_object_by_label(CKO_PRIVATE_KEY, key_label, priv_handle)) {
        out_error = "Private key '" + key_label + "' not found on token";
        return false;
    }

    CK_MECHANISM mech{CKM_ECDSA, nullptr, 0};
    CK_RV rv = impl_->p11->C_SignInit(impl_->session, &mech, priv_handle);
    if (rv != CKR_OK) {
        out_error = format_ckr("C_SignInit(CKM_ECDSA)", rv);
        return false;
    }

    std::array<uint8_t, 128> raw_sig{};
    CK_ULONG raw_len = static_cast<CK_ULONG>(raw_sig.size());
    rv = impl_->p11->C_Sign(
        impl_->session,
        const_cast<CK_BYTE_PTR>(digest32),
        static_cast<CK_ULONG>(digest_len),
        raw_sig.data(),
        &raw_len);
    if (rv != CKR_OK) {
        out_error = format_ckr("C_Sign(CKM_ECDSA)", rv);
        return false;
    }

    return raw_rs_to_asn1_der(raw_sig.data(), static_cast<size_t>(raw_len), out_der_sig, out_error);
}

bool Pkcs11HardwareKeyStore::sign_payload_ecdsa_p256_der(
    const std::string& key_label,
    const std::string& payload,
    std::vector<uint8_t>& out_der_sig,
    std::string& out_error) const
{
    std::array<uint8_t, 32> digest{};
    unsigned int md_len = 0;
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        out_error = "EVP_MD_CTX_new failed";
        return false;
    }
    const bool hashed =
        (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) == 1) &&
        (EVP_DigestUpdate(ctx, payload.data(), payload.size()) == 1) &&
        (EVP_DigestFinal_ex(ctx, digest.data(), &md_len) == 1) &&
        (md_len == 32U);
    EVP_MD_CTX_free(ctx);
    if (!hashed) {
        out_error = "SHA-256 digest computation failed";
        return false;
    }
    return sign_sha256_digest_der(key_label, digest.data(), digest.size(), out_der_sig, out_error);
}

bool Pkcs11HardwareKeyStore::generate_csr_pem(
    const std::string& key_label,
    const std::string& common_name,
    const std::vector<std::string>& subject_alt_names,
    std::string& out_csr_pem,
    std::string& out_error) const
{
    std::vector<uint8_t> ec_point;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!impl_->initialized) {
            out_error = "Pkcs11HardwareKeyStore not initialized";
            return false;
        }
        CK_OBJECT_HANDLE pub_handle = CK_INVALID_HANDLE;
        if (!impl_->find_object_by_label(CKO_PUBLIC_KEY, key_label, pub_handle) ||
            !impl_->read_bytes_attr(pub_handle, CKA_EC_POINT, ec_point)) {
            out_error = "Public key '" + key_label + "' missing from token";
            return false;
        }
    }

    std::string spki_pem;
    EVP_PKEY* pubkey = nullptr;
    if (!ec_point_to_spki_pem(ec_point, spki_pem, &pubkey, out_error)) {
        return false;
    }

    X509_REQ* req = X509_REQ_new();
    if (!req) {
        EVP_PKEY_free(pubkey);
        out_error = "X509_REQ_new failed";
        return false;
    }

    X509_REQ_set_version(req, X509_REQ_VERSION_1);
    X509_NAME* name = X509_NAME_new();
    if (!name) {
        X509_REQ_free(req);
        EVP_PKEY_free(pubkey);
        out_error = "X509_NAME_new failed";
        return false;
    }
    X509_NAME_add_entry_by_txt(
        name, "O", MBSTRING_ASC,
        reinterpret_cast<const unsigned char*>("Boggs Systems SC-200"), -1, -1, 0);
    X509_NAME_add_entry_by_txt(
        name, "CN", MBSTRING_ASC,
        reinterpret_cast<const unsigned char*>(common_name.c_str()), -1, -1, 0);
    X509_REQ_set_subject_name(req, name);
    X509_NAME_free(name);
    X509_REQ_set_pubkey(req, pubkey);

    if (!subject_alt_names.empty()) {
        std::string san_csv;
        for (size_t i = 0; i < subject_alt_names.size(); ++i) {
            if (i > 0) {
                san_csv += ",";
            }
            san_csv += subject_alt_names[i];
        }
        STACK_OF(X509_EXTENSION)* exts = sk_X509_EXTENSION_new_null();
        X509_EXTENSION* san_ext = X509V3_EXT_conf_nid(nullptr, nullptr, NID_subject_alt_name, san_csv.c_str());
        if (!exts || !san_ext) {
            sk_X509_EXTENSION_pop_free(exts, X509_EXTENSION_free);
            X509_EXTENSION_free(san_ext);
            X509_REQ_free(req);
            EVP_PKEY_free(pubkey);
            out_error = "Failed building SAN extension for CSR";
            return false;
        }
        sk_X509_EXTENSION_push(exts, san_ext);
        X509_REQ_add_extensions(req, exts);
        sk_X509_EXTENSION_pop_free(exts, X509_EXTENSION_free);
    }

    // Set signatureAlgorithm = ecdsa-with-SHA256 before serializing TBS
    X509_ALGOR* alg = X509_ALGOR_new();
    X509_ALGOR_set0(alg, OBJ_nid2obj(NID_ecdsa_with_SHA256), V_ASN1_UNDEF, nullptr);
    X509_REQ_set1_signature_algo(req, alg);
    X509_ALGOR_free(alg);

    unsigned char* tbs_der = nullptr;
    const int tbs_len = i2d_re_X509_REQ_tbs(req, &tbs_der);
    if (tbs_len <= 0 || !tbs_der) {
        OPENSSL_free(tbs_der);
        X509_REQ_free(req);
        EVP_PKEY_free(pubkey);
        out_error = "i2d_re_X509_REQ_tbs failed";
        return false;
    }

    std::string tbs_str(reinterpret_cast<const char*>(tbs_der), static_cast<size_t>(tbs_len));
    OPENSSL_free(tbs_der);

    std::vector<uint8_t> der_sig;
    if (!sign_payload_ecdsa_p256_der(key_label, tbs_str, der_sig, out_error)) {
        X509_REQ_free(req);
        EVP_PKEY_free(pubkey);
        return false;
    }

    ASN1_BIT_STRING* sig_bits = ASN1_BIT_STRING_new();
#if OPENSSL_VERSION_NUMBER >= 0x40000000L
    const bool set_sig_ok = sig_bits &&
        (ASN1_BIT_STRING_set1(sig_bits, der_sig.data(), der_sig.size(), 0) == 1);
#else
    const bool set_sig_ok = sig_bits &&
        (ASN1_STRING_set(sig_bits, der_sig.data(), static_cast<int>(der_sig.size())) == 1);
    if (set_sig_ok) {
        sig_bits->flags &= ~(ASN1_STRING_FLAG_BITS_LEFT | 0x07);
        sig_bits->flags |= ASN1_STRING_FLAG_BITS_LEFT;
    }
#endif
    if (!set_sig_ok) {
        ASN1_BIT_STRING_free(sig_bits);
        X509_REQ_free(req);
        EVP_PKEY_free(pubkey);
        out_error = "ASN1_BIT_STRING signature assignment failed for CSR";
        return false;
    }
    X509_REQ_set0_signature(req, sig_bits);

    if (X509_REQ_verify(req, pubkey) != 1) {
        X509_REQ_free(req);
        EVP_PKEY_free(pubkey);
        out_error = "Generated CSR failed OpenSSL X509_REQ_verify";
        return false;
    }

    BIO* bio = BIO_new(BIO_s_mem());
    if (!bio || PEM_write_bio_X509_REQ(bio, req) != 1) {
        BIO_free(bio);
        X509_REQ_free(req);
        EVP_PKEY_free(pubkey);
        out_error = "PEM_write_bio_X509_REQ failed";
        return false;
    }
    BUF_MEM* bptr = nullptr;
    BIO_get_mem_ptr(bio, &bptr);
    out_csr_pem.assign(bptr->data, bptr->length);
    BIO_free(bio);
    X509_REQ_free(req);
    EVP_PKEY_free(pubkey);
    return true;
}

bool Pkcs11HardwareKeyStore::sign_tls13_certificate_verify(
    const std::string& key_label,
    const uint8_t* transcript_hash32,
    size_t hash_len,
    std::vector<uint8_t>& out_der_sig,
    std::string& out_error) const
{
    if (!transcript_hash32 || hash_len != 32U) {
        out_error = "TLS 1.3 CertificateVerify requires a 32-byte SHA-256 transcript hash";
        return false;
    }
    // RFC 8446 Section 4.4.3 CertificateVerify signature input:
    // 64 x 0x20 || "TLS 1.3, server CertificateVerify" (or client) || 0x00 || transcript_hash
    std::string payload;
    payload.reserve(64 + 34 + 32);
    payload.append(64, ' ');
    payload.append("TLS 1.3, client CertificateVerify");
    payload.push_back('\0');
    payload.append(reinterpret_cast<const char*>(transcript_hash32), hash_len);
    return sign_payload_ecdsa_p256_der(key_label, payload, out_der_sig, out_error);
}

bool Pkcs11HardwareKeyStore::verify_private_key_non_extractable(const std::string& key_label) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!impl_->initialized) {
        return false;
    }
    CK_OBJECT_HANDLE priv_handle = CK_INVALID_HANDLE;
    if (!impl_->find_object_by_label(CKO_PRIVATE_KEY, key_label, priv_handle)) {
        return false;
    }
    bool sensitive = false;
    bool extractable = true;
    if (!impl_->read_bool_attr(priv_handle, CKA_SENSITIVE, sensitive) ||
        !impl_->read_bool_attr(priv_handle, CKA_EXTRACTABLE, extractable)) {
        return false;
    }
    if (!sensitive || extractable) {
        return false;
    }
    // Attempt to read raw CKA_VALUE — SoftHSM2 / OP-TEE MUST deny with CKR_ATTRIBUTE_SENSITIVE or invalid
    CK_BYTE buf[64]{};
    CK_ATTRIBUTE val_attr{CKA_VALUE, buf, sizeof(buf)};
    const CK_RV rv = impl_->p11->C_GetAttributeValue(impl_->session, priv_handle, &val_attr, 1);
    return rv != CKR_OK;
}

} // namespace SurgicalCore::Security
