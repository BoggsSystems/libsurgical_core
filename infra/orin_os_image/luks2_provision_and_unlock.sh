#!/usr/bin/env bash
# SC-200 Orin NX LUKS2 Encryption Enrollment & OP-TEE Hardware Unlock Hook
# Protects /var/lib/surgical_core (524B WAL journals, calibration, clinical scratch) at rest.
# IRON-BIRD-VERIFY: Physical LUKS2 enrollment and OP-TEE key unsealing require Jetson Orin NX + /dev/teepriv0.

set -euo pipefail

DRY_RUN=0
ACTION="unlock"
DEVICE="/dev/nvme0n1p3"
MAPPER_NAME="sc200_data"
PKCS11_MODULE="${SURGICAL_PKCS11_MODULE:-/usr/lib/aarch64-linux-gnu/libckteec.so.0}"
OPTEE_KEY_LABEL="${SURGICAL_LUKS_KEY_LABEL:-sc200-luks2-kek}"
SEALED_BLOB="/etc/surgical_core/luks2_optee_kek.sealed"

usage() {
    cat <<EOF
Usage: $0 [--provision | --unlock] [--device /dev/nvme0n1p3] [--mapper sc200_data] [--dry-run]
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --provision) ACTION="provision"; shift ;;
        --unlock) ACTION="unlock"; shift ;;
        --device) DEVICE="$2"; shift 2 ;;
        --mapper) MAPPER_NAME="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown argument: $1" >&2; usage; exit 2 ;;
    esac
done

derive_optee_keyfile() {
    local out_keyfile="$1"
    if [[ "$DRY_RUN" -eq 1 ]]; then
        echo "[DRY-RUN] Would unseal 256-bit LUKS2 key via OP-TEE PKCS#11 (${PKCS11_MODULE}, label=${OPTEE_KEY_LABEL})"
        return 0
    fi
    if [[ ! -c /dev/teepriv0 && ! -c /dev/tee0 ]]; then
        echo "[ERROR] OP-TEE device (/dev/teepriv0) unavailable; refusing non-hardware key unlock (IRON-BIRD-VERIFY)" >&2
        exit 1
    fi
    if [[ ! -f "$PKCS11_MODULE" ]]; then
        echo "[ERROR] OP-TEE PKCS#11 module missing: ${PKCS11_MODULE}" >&2
        exit 1
    fi
    # Unseal deterministic hardware-bound KEK via pkcs11-tool / OP-TEE TA
    pkcs11-tool --module "$PKCS11_MODULE" --login --slot-index 0 \
        --label "$OPTEE_KEY_LABEL" --decrypt --mechanism AES-KEY-WRAP \
        --input-file "$SEALED_BLOB" --output-file "$out_keyfile"
    chmod 0400 "$out_keyfile"
}

run_provision() {
    echo "[LUKS2] Provisioning AES-XTS-PLAIN64 (512-bit) + Argon2id on ${DEVICE}..."
    if [[ "$DRY_RUN" -eq 1 ]]; then
        echo "[DRY-RUN] cryptsetup luksFormat --type luks2 --cipher aes-xts-plain64 --key-size 512 --hash sha256 --pbkdf argon2id --batch-mode ${DEVICE} <optee-keyfile>"
        echo "[DRY-RUN] cryptsetup luksOpen ${DEVICE} ${MAPPER_NAME} --key-file <optee-keyfile>"
        echo "[DRY-RUN] mkfs.ext4 -L sc200_data /dev/mapper/${MAPPER_NAME}"
        return 0
    fi
    if [[ "$(id -u)" -ne 0 ]]; then
        echo "[ERROR] --provision requires root privileges on target Orin NX" >&2
        exit 1
    fi
    if [[ ! -b "$DEVICE" ]]; then
        echo "[ERROR] Block device not found: ${DEVICE}" >&2
        exit 1
    fi
    command -v cryptsetup >/dev/null 2>&1 || { echo "[ERROR] cryptsetup not installed" >&2; exit 1; }

    local tmp_key
    tmp_key="$(mktemp /run/sc200_luks_key.XXXXXX)"
    trap 'shred -u "$tmp_key" 2>/dev/null || rm -f "$tmp_key"' EXIT

    if [[ ! -f "$SEALED_BLOB" ]]; then
        mkdir -p "$(dirname "$SEALED_BLOB")"
        head -c 32 /dev/urandom > "$tmp_key"
        chmod 0400 "$tmp_key"
        echo "[LUKS2] Sealing initial 256-bit KEK into OP-TEE (${SEALED_BLOB})..."
        pkcs11-tool --module "$PKCS11_MODULE" --login --slot-index 0 \
            --label "$OPTEE_KEY_LABEL" --encrypt --mechanism AES-KEY-WRAP \
            --input-file "$tmp_key" --output-file "$SEALED_BLOB"
        chmod 0600 "$SEALED_BLOB"
    else
        derive_optee_keyfile "$tmp_key"
    fi

    cryptsetup luksFormat \
        --type luks2 \
        --cipher aes-xts-plain64 \
        --key-size 512 \
        --hash sha256 \
        --pbkdf argon2id \
        --pbkdf-memory 262144 \
        --pbkdf-parallel 2 \
        --batch-mode \
        "$DEVICE" "$tmp_key"

    cryptsetup luksOpen "$DEVICE" "$MAPPER_NAME" --key-file "$tmp_key"
    mkfs.ext4 -F -L "$MAPPER_NAME" "/dev/mapper/${MAPPER_NAME}"
}

run_unlock() {
    echo "[LUKS2] Unlocking ${DEVICE} -> /dev/mapper/${MAPPER_NAME} via OP-TEE..."
    if [[ "$DRY_RUN" -eq 1 ]]; then
        derive_optee_keyfile "/dev/null"
        echo "[DRY-RUN] cryptsetup luksOpen --allow-discards ${DEVICE} ${MAPPER_NAME} --key-file <optee-keyfile>"
        return 0
    fi
    if [[ "$(id -u)" -ne 0 ]]; then
        echo "[ERROR] --unlock requires root privileges" >&2
        exit 1
    fi
    if [[ -e "/dev/mapper/${MAPPER_NAME}" ]]; then
        echo "[LUKS2] Mapper /dev/mapper/${MAPPER_NAME} already unlocked."
        return 0
    fi
    local tmp_key
    tmp_key="$(mktemp /run/sc200_luks_key.XXXXXX)"
    trap 'shred -u "$tmp_key" 2>/dev/null || rm -f "$tmp_key"' EXIT
    derive_optee_keyfile "$tmp_key"
    cryptsetup luksOpen "$DEVICE" "$MAPPER_NAME" --key-file "$tmp_key"
}

if [[ "$ACTION" == "provision" ]]; then
    run_provision
else
    run_unlock
fi
