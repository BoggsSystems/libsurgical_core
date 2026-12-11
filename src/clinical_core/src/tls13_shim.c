#include <openssl/asn1.h>
#include <openssl/bio.h>
#include <openssl/bn.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/rand.h>
#include <openssl/ssl.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void format_openssl_error(const char* prefix, char* err_buf, size_t err_cap) {
    if (!err_buf || err_cap == 0) {
        return;
    }
    unsigned long code = ERR_get_error();
    if (code != 0) {
        char msg[256] = {0};
        ERR_error_string_n(code, msg, sizeof(msg));
        snprintf(err_buf, err_cap, "%s: %s", prefix, msg);
    } else {
        snprintf(err_buf, err_cap, "%s", prefix);
    }
    ERR_clear_error();
}

static int load_ca_from_mem(SSL_CTX* ctx, const char* pem, size_t len, char* err_buf, size_t err_cap) {
    if (!pem || len == 0) {
        return 1;
    }
    BIO* bio = BIO_new_mem_buf(pem, (int)len);
    if (!bio) {
        format_openssl_error("BIO_new_mem_buf(CA) failed", err_buf, err_cap);
        return 0;
    }
    X509_STORE* store = SSL_CTX_get_cert_store(ctx);
    int loaded = 0;
    X509* cert = NULL;
    while ((cert = PEM_read_bio_X509(bio, NULL, NULL, NULL)) != NULL) {
        if (X509_STORE_add_cert(store, cert) == 1) {
            loaded++;
        }
        X509_free(cert);
    }
    ERR_clear_error();
    BIO_free(bio);
    if (loaded == 0) {
        snprintf(err_buf, err_cap, "No X509 certificates parsed from CA PEM buffer");
        return 0;
    }
    return 1;
}

static int load_cert_chain_from_mem(SSL_CTX* ctx, const char* pem, size_t len, char* err_buf, size_t err_cap) {
    BIO* bio = BIO_new_mem_buf(pem, (int)len);
    if (!bio) {
        format_openssl_error("BIO_new_mem_buf(cert) failed", err_buf, err_cap);
        return 0;
    }
    X509* leaf = PEM_read_bio_X509(bio, NULL, NULL, NULL);
    if (!leaf) {
        format_openssl_error("PEM_read_bio_X509(leaf) failed", err_buf, err_cap);
        BIO_free(bio);
        return 0;
    }
    if (SSL_CTX_use_certificate(ctx, leaf) != 1) {
        format_openssl_error("SSL_CTX_use_certificate failed", err_buf, err_cap);
        X509_free(leaf);
        BIO_free(bio);
        return 0;
    }
    X509_free(leaf);

    X509* ca = NULL;
    while ((ca = PEM_read_bio_X509(bio, NULL, NULL, NULL)) != NULL) {
        if (SSL_CTX_add_extra_chain_cert(ctx, ca) != 1) {
            X509_free(ca);
            break;
        }
    }
    ERR_clear_error();
    BIO_free(bio);
    return 1;
}

static int load_key_from_mem(SSL_CTX* ctx, const char* pem, size_t len, char* err_buf, size_t err_cap) {
    BIO* bio = BIO_new_mem_buf(pem, (int)len);
    if (!bio) {
        format_openssl_error("BIO_new_mem_buf(key) failed", err_buf, err_cap);
        return 0;
    }
    EVP_PKEY* pkey = PEM_read_bio_PrivateKey(bio, NULL, NULL, NULL);
    BIO_free(bio);
    if (!pkey) {
        format_openssl_error("PEM_read_bio_PrivateKey failed", err_buf, err_cap);
        return 0;
    }
    if (SSL_CTX_use_PrivateKey(ctx, pkey) != 1) {
        format_openssl_error("SSL_CTX_use_PrivateKey failed", err_buf, err_cap);
        EVP_PKEY_free(pkey);
        return 0;
    }
    EVP_PKEY_free(pkey);
    if (SSL_CTX_check_private_key(ctx) != 1) {
        format_openssl_error("SSL_CTX_check_private_key mismatch", err_buf, err_cap);
        return 0;
    }
    return 1;
}

SSL_CTX* sc_tls_ctx_new_client(
    const char* ca_pem_path,
    const char* ca_pem,
    size_t ca_pem_len,
    const char* client_cert_path,
    const char* client_cert_pem,
    size_t client_cert_pem_len,
    const char* client_key_path,
    const char* client_key_pem,
    size_t client_key_pem_len,
    int verify_peer,
    char* err_buf,
    size_t err_cap)
{
    ERR_clear_error();
    SSL_CTX* ctx = SSL_CTX_new(TLS_client_method());
    if (!ctx) {
        format_openssl_error("SSL_CTX_new(TLS_client_method) failed", err_buf, err_cap);
        return NULL;
    }

    if (SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION) != 1 ||
        SSL_CTX_set_max_proto_version(ctx, TLS1_3_VERSION) != 1) {
        format_openssl_error("Failed to enforce TLS1_3_VERSION", err_buf, err_cap);
        SSL_CTX_free(ctx);
        return NULL;
    }

    if (verify_peer) {
        SSL_CTX_set_verify(ctx, SSL_VERIFY_PEER, NULL);
        if (ca_pem && ca_pem_len > 0) {
            if (!load_ca_from_mem(ctx, ca_pem, ca_pem_len, err_buf, err_cap)) {
                SSL_CTX_free(ctx);
                return NULL;
            }
        } else if (ca_pem_path && ca_pem_path[0] != '\0') {
            if (SSL_CTX_load_verify_locations(ctx, ca_pem_path, NULL) != 1) {
                format_openssl_error("SSL_CTX_load_verify_locations failed", err_buf, err_cap);
                SSL_CTX_free(ctx);
                return NULL;
            }
        } else {
            if (SSL_CTX_set_default_verify_paths(ctx) != 1) {
                format_openssl_error("SSL_CTX_set_default_verify_paths failed", err_buf, err_cap);
                SSL_CTX_free(ctx);
                return NULL;
            }
        }
    } else {
        SSL_CTX_set_verify(ctx, SSL_VERIFY_NONE, NULL);
    }

    if (client_cert_pem && client_cert_pem_len > 0) {
        if (!load_cert_chain_from_mem(ctx, client_cert_pem, client_cert_pem_len, err_buf, err_cap)) {
            SSL_CTX_free(ctx);
            return NULL;
        }
    } else if (client_cert_path && client_cert_path[0] != '\0') {
        if (SSL_CTX_use_certificate_chain_file(ctx, client_cert_path) != 1) {
            format_openssl_error("SSL_CTX_use_certificate_chain_file failed", err_buf, err_cap);
            SSL_CTX_free(ctx);
            return NULL;
        }
    }

    if (client_key_pem && client_key_pem_len > 0) {
        if (!load_key_from_mem(ctx, client_key_pem, client_key_pem_len, err_buf, err_cap)) {
            SSL_CTX_free(ctx);
            return NULL;
        }
    } else if (client_key_path && client_key_path[0] != '\0') {
        if (SSL_CTX_use_PrivateKey_file(ctx, client_key_path, SSL_FILETYPE_PEM) != 1 ||
            SSL_CTX_check_private_key(ctx) != 1) {
            format_openssl_error("Client private key load/check failed", err_buf, err_cap);
            SSL_CTX_free(ctx);
            return NULL;
        }
    }

    return ctx;
}

SSL_CTX* sc_tls_ctx_new_server(
    const char* server_cert_pem,
    size_t server_cert_len,
    const char* server_key_pem,
    size_t server_key_len,
    const char* client_ca_pem,
    size_t client_ca_len,
    int require_client_cert,
    int max_tls_version_override,
    char* err_buf,
    size_t err_cap)
{
    ERR_clear_error();
    SSL_CTX* ctx = SSL_CTX_new(TLS_server_method());
    if (!ctx) {
        format_openssl_error("SSL_CTX_new(TLS_server_method) failed", err_buf, err_cap);
        return NULL;
    }

    if (max_tls_version_override > 0) {
        if (SSL_CTX_set_min_proto_version(ctx, max_tls_version_override) != 1 ||
            SSL_CTX_set_max_proto_version(ctx, max_tls_version_override) != 1) {
            format_openssl_error("Failed to set server TLS protocol override", err_buf, err_cap);
            SSL_CTX_free(ctx);
            return NULL;
        }
    } else {
        if (SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION) != 1 ||
            SSL_CTX_set_max_proto_version(ctx, TLS1_3_VERSION) != 1) {
            format_openssl_error("Failed to enforce server TLS1_3_VERSION", err_buf, err_cap);
            SSL_CTX_free(ctx);
            return NULL;
        }
    }

    if (!load_cert_chain_from_mem(ctx, server_cert_pem, server_cert_len, err_buf, err_cap) ||
        !load_key_from_mem(ctx, server_key_pem, server_key_len, err_buf, err_cap)) {
        SSL_CTX_free(ctx);
        return NULL;
    }

    if (require_client_cert) {
        if (!load_ca_from_mem(ctx, client_ca_pem, client_ca_len, err_buf, err_cap)) {
            SSL_CTX_free(ctx);
            return NULL;
        }
        SSL_CTX_set_verify(ctx, SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT, NULL);
    }

    return ctx;
}

void sc_tls_ctx_free(SSL_CTX* ctx) {
    if (ctx) {
        SSL_CTX_free(ctx);
    }
}

SSL* sc_tls_connect_fd(
    SSL_CTX* ctx,
    int fd,
    const char* host,
    int verify_hostname,
    int is_ip,
    char* err_buf,
    size_t err_cap)
{
    ERR_clear_error();
    SSL* ssl = SSL_new(ctx);
    if (!ssl) {
        format_openssl_error("SSL_new failed", err_buf, err_cap);
        return NULL;
    }
    if (SSL_set_fd(ssl, fd) != 1) {
        format_openssl_error("SSL_set_fd failed", err_buf, err_cap);
        SSL_free(ssl);
        return NULL;
    }

    if (host && host[0] != '\0') {
        if (!is_ip) {
            SSL_set_tlsext_host_name(ssl, host);
        }
        if (verify_hostname) {
            X509_VERIFY_PARAM* param = SSL_get0_param(ssl);
            if (is_ip) {
                if (X509_VERIFY_PARAM_set1_ip_asc(param, host) != 1) {
                    format_openssl_error("X509_VERIFY_PARAM_set1_ip_asc failed", err_buf, err_cap);
                    SSL_free(ssl);
                    return NULL;
                }
            } else {
                if (X509_VERIFY_PARAM_set1_host(param, host, 0) != 1) {
                    format_openssl_error("X509_VERIFY_PARAM_set1_host failed", err_buf, err_cap);
                    SSL_free(ssl);
                    return NULL;
                }
            }
        }
    }

    if (SSL_connect(ssl) != 1) {
        long vr = SSL_get_verify_result(ssl);
        if (vr != X509_V_OK) {
            snprintf(err_buf, err_cap, "TLS 1.3 peer verification failed: %s (code %ld)",
                     X509_verify_cert_error_string(vr), vr);
            ERR_clear_error();
        } else {
            format_openssl_error("SSL_connect failed", err_buf, err_cap);
        }
        SSL_free(ssl);
        return NULL;
    }

    if (SSL_version(ssl) != TLS1_3_VERSION) {
        snprintf(err_buf, err_cap, "Negotiated protocol is not TLS 1.3 (got %s)", SSL_get_version(ssl));
        SSL_shutdown(ssl);
        SSL_free(ssl);
        return NULL;
    }

    return ssl;
}

SSL* sc_tls_accept_fd(SSL_CTX* ctx, int fd, char* err_buf, size_t err_cap) {
    ERR_clear_error();
    SSL* ssl = SSL_new(ctx);
    if (!ssl) {
        format_openssl_error("SSL_new(server) failed", err_buf, err_cap);
        return NULL;
    }
    if (SSL_set_fd(ssl, fd) != 1) {
        format_openssl_error("SSL_set_fd(server) failed", err_buf, err_cap);
        SSL_free(ssl);
        return NULL;
    }
    if (SSL_accept(ssl) != 1) {
        format_openssl_error("SSL_accept failed", err_buf, err_cap);
        SSL_free(ssl);
        return NULL;
    }
    return ssl;
}

int sc_tls_read(SSL* ssl, void* buf, int len, int* out_eof, char* err_buf, size_t err_cap) {
    if (out_eof) {
        *out_eof = 0;
    }
    ERR_clear_error();
    int n = SSL_read(ssl, buf, len);
    if (n > 0) {
        return n;
    }
    int err = SSL_get_error(ssl, n);
    if (err == SSL_ERROR_ZERO_RETURN) {
        if (out_eof) {
            *out_eof = 1;
        }
        return 0;
    }
    format_openssl_error("SSL_read failed", err_buf, err_cap);
    return -1;
}

int sc_tls_write(SSL* ssl, const void* buf, int len, char* err_buf, size_t err_cap) {
    ERR_clear_error();
    int n = SSL_write(ssl, buf, len);
    if (n > 0) {
        return n;
    }
    format_openssl_error("SSL_write failed", err_buf, err_cap);
    return -1;
}

void sc_tls_shutdown_and_free(SSL* ssl) {
    if (ssl) {
        SSL_shutdown(ssl);
        SSL_free(ssl);
    }
}

const char* sc_tls_version_str(SSL* ssl) {
    return ssl ? SSL_get_version(ssl) : "NONE";
}

/* Ephemeral ECDSA P-256 X.509 certificate generator for self-contained TLS 1.3 tests */
static int add_x509_ext(X509* cert, X509* issuer, int nid, const char* value) {
    X509V3_CTX ctx;
    X509V3_set_ctx_nodb(&ctx);
    X509V3_set_ctx(&ctx, issuer ? issuer : cert, cert, NULL, NULL, 0);
    X509_EXTENSION* ext = X509V3_EXT_conf_nid(NULL, &ctx, nid, value);
    if (!ext) {
        return 0;
    }
    int ok = X509_add_ext(cert, ext, -1);
    X509_EXTENSION_free(ext);
    return ok == 1;
}

static int bio_to_buf(BIO* bio, char* out, size_t cap, size_t* out_len) {
    BUF_MEM* bptr = NULL;
    BIO_get_mem_ptr(bio, &bptr);
    if (!bptr || bptr->length + 1 > cap) {
        return 0;
    }
    memcpy(out, bptr->data, bptr->length);
    out[bptr->length] = '\0';
    *out_len = bptr->length;
    return 1;
}

int sc_tls_generate_self_signed_ca_and_leaf(
    const char* cn,
    const char* san_ext,
    int is_client,
    const char* ca_cert_in_pem,
    const char* ca_key_in_pem,
    char* cert_out,
    size_t cert_cap,
    size_t* cert_len,
    char* key_out,
    size_t key_cap,
    size_t* key_len)
{
    int ok = 0;
    EVP_PKEY* pkey = EVP_EC_gen("P-256");
    EVP_PKEY* ca_pkey = NULL;
    X509* ca_cert = NULL;
    X509* cert = X509_new();
    BIO* cert_bio = BIO_new(BIO_s_mem());
    BIO* key_bio = BIO_new(BIO_s_mem());
    BIGNUM* bn = BN_new();

    if (!pkey || !cert || !cert_bio || !key_bio || !bn) {
        goto cleanup;
    }

    if (ca_cert_in_pem && ca_key_in_pem) {
        BIO* cb = BIO_new_mem_buf(ca_cert_in_pem, -1);
        BIO* kb = BIO_new_mem_buf(ca_key_in_pem, -1);
        if (cb) {
            ca_cert = PEM_read_bio_X509(cb, NULL, NULL, NULL);
            BIO_free(cb);
        }
        if (kb) {
            ca_pkey = PEM_read_bio_PrivateKey(kb, NULL, NULL, NULL);
            BIO_free(kb);
        }
        if (!ca_cert || !ca_pkey) {
            goto cleanup;
        }
    }

    X509_set_version(cert, 2); /* X.509 v3 */
    BN_pseudo_rand(bn, 64, 0, 0);
    BN_to_ASN1_INTEGER(bn, X509_get_serialNumber(cert));
    X509_gmtime_adj(X509_getm_notBefore(cert), -60);
    X509_gmtime_adj(X509_getm_notAfter(cert), 365L * 24L * 3600L);
    X509_set_pubkey(cert, pkey);

    X509_NAME* name = X509_get_subject_name(cert);
    X509_NAME_add_entry_by_txt(name, "O", MBSTRING_ASC, (const unsigned char*)"SurgicalCore", -1, -1, 0);
    X509_NAME_add_entry_by_txt(name, "CN", MBSTRING_ASC, (const unsigned char*)cn, -1, -1, 0);

    if (ca_cert) {
        X509_set_issuer_name(cert, X509_get_subject_name(ca_cert));
        if (!add_x509_ext(cert, ca_cert, NID_basic_constraints, "critical,CA:FALSE")) {
            goto cleanup;
        }
        if (!add_x509_ext(cert, ca_cert, NID_key_usage, "critical,digitalSignature,keyEncipherment")) {
            goto cleanup;
        }
        if (!add_x509_ext(cert, ca_cert, NID_ext_key_usage, is_client ? "clientAuth" : "serverAuth")) {
            goto cleanup;
        }
        if (san_ext && san_ext[0] != '\0') {
            if (!add_x509_ext(cert, ca_cert, NID_subject_alt_name, san_ext)) {
                goto cleanup;
            }
        }
        if (X509_sign(cert, ca_pkey, EVP_sha256()) <= 0) {
            goto cleanup;
        }
    } else {
        X509_set_issuer_name(cert, name);
        if (!add_x509_ext(cert, NULL, NID_basic_constraints, "critical,CA:TRUE")) {
            goto cleanup;
        }
        if (!add_x509_ext(cert, NULL, NID_key_usage, "critical,keyCertSign,cRLSign")) {
            goto cleanup;
        }
        if (X509_sign(cert, pkey, EVP_sha256()) <= 0) {
            goto cleanup;
        }
    }

    if (PEM_write_bio_X509(cert_bio, cert) != 1 ||
        PEM_write_bio_PrivateKey(key_bio, pkey, NULL, NULL, 0, NULL, NULL) != 1) {
        goto cleanup;
    }

    if (!bio_to_buf(cert_bio, cert_out, cert_cap, cert_len) ||
        !bio_to_buf(key_bio, key_out, key_cap, key_len)) {
        goto cleanup;
    }
    ok = 1;

cleanup:
    BN_free(bn);
    BIO_free(cert_bio);
    BIO_free(key_bio);
    X509_free(cert);
    X509_free(ca_cert);
    EVP_PKEY_free(ca_pkey);
    EVP_PKEY_free(pkey);
    ERR_clear_error();
    return ok;
}

int sc_crypto_random_bytes(uint8_t* out, size_t len) {
    if (!out || len == 0) {
        return 0;
    }
    return RAND_bytes(out, (int)len) == 1 ? 1 : 0;
}

int sc_crypto_sha256(const uint8_t* data, size_t len, uint8_t out32[32]) {
    if (!out32 || (!data && len > 0)) {
        return 0;
    }
    unsigned int out_len = 0;
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    if (!ctx) {
        return 0;
    }
    int ok = EVP_DigestInit_ex(ctx, EVP_sha256(), NULL) == 1 &&
             (len == 0 || EVP_DigestUpdate(ctx, data, len) == 1) &&
             EVP_DigestFinal_ex(ctx, out32, &out_len) == 1 &&
             out_len == 32;
    EVP_MD_CTX_free(ctx);
    return ok ? 1 : 0;
}

int sc_aes256_gcm_seal(
    const uint8_t key[32],
    const uint8_t iv[12],
    const uint8_t* aad,
    size_t aad_len,
    const uint8_t* pt,
    size_t pt_len,
    uint8_t* ct_out,
    uint8_t tag_out[16]
) {
    if (!key || !iv || !tag_out || (pt_len > 0 && (!pt || !ct_out))) {
        return 0;
    }
    EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
    if (!ctx) {
        return 0;
    }
    int len = 0;
    int total = 0;
    int ok = EVP_EncryptInit_ex(ctx, EVP_aes_256_gcm(), NULL, NULL, NULL) == 1 &&
             EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_IVLEN, 12, NULL) == 1 &&
             EVP_EncryptInit_ex(ctx, NULL, NULL, key, iv) == 1;
    if (ok && aad && aad_len > 0) {
        ok = EVP_EncryptUpdate(ctx, NULL, &len, aad, (int)aad_len) == 1;
    }
    if (ok && pt_len > 0) {
        ok = EVP_EncryptUpdate(ctx, ct_out, &len, pt, (int)pt_len) == 1;
        total += len;
    }
    if (ok) {
        ok = EVP_EncryptFinal_ex(ctx, ct_out + total, &len) == 1;
        total += len;
    }
    if (ok) {
        ok = EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_GET_TAG, 16, tag_out) == 1;
    }
    EVP_CIPHER_CTX_free(ctx);
    ERR_clear_error();
    return ok ? 1 : 0;
}

int sc_aes256_gcm_open(
    const uint8_t key[32],
    const uint8_t iv[12],
    const uint8_t* aad,
    size_t aad_len,
    const uint8_t* ct,
    size_t ct_len,
    const uint8_t tag[16],
    uint8_t* pt_out
) {
    if (!key || !iv || !tag || (ct_len > 0 && (!ct || !pt_out))) {
        return 0;
    }
    EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
    if (!ctx) {
        return 0;
    }
    int len = 0;
    int ok = EVP_DecryptInit_ex(ctx, EVP_aes_256_gcm(), NULL, NULL, NULL) == 1 &&
             EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_IVLEN, 12, NULL) == 1 &&
             EVP_DecryptInit_ex(ctx, NULL, NULL, key, iv) == 1;
    if (ok && aad && aad_len > 0) {
        ok = EVP_DecryptUpdate(ctx, NULL, &len, aad, (int)aad_len) == 1;
    }
    if (ok && ct_len > 0) {
        ok = EVP_DecryptUpdate(ctx, pt_out, &len, ct, (int)ct_len) == 1;
    }
    if (ok) {
        ok = EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_TAG, 16, (void*)tag) == 1 &&
             EVP_DecryptFinal_ex(ctx, pt_out + (ct_len > 0 ? len : 0), &len) == 1;
    }
    EVP_CIPHER_CTX_free(ctx);
    ERR_clear_error();
    return ok ? 1 : 0;
}
