#!/usr/bin/env bash
# Stage-8A Contract-Manufacturer Cleanroom Diagnostic Image Recipe (sc200-fat-diag.img)
# Builds a read-only diagnostic rootfs containing ONLY sc200-fat-runner & diagnostic tools,
# and STRICTLY VERIFIES zero proprietary clinical DSP binaries, ONNX weights, or Ottawa PKI keys.
# IRON-BIRD-VERIFY: Final squashfs/ext4 target packaging runs on Linux build host.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
STAGE_DIR=""
OUTPUT_IMG="${REPO_ROOT}/out/sc200-fat-diag.img"
DRY_RUN=0
VERIFY_ONLY=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --stage-dir) STAGE_DIR="$2"; shift 2 ;;
        --output-img) OUTPUT_IMG="$2"; shift 2 ;;
        --verify-rootfs) VERIFY_ONLY=1; shift ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help)
            echo "Usage: $0 [--stage-dir DIR] [--output-img PATH] [--verify-rootfs] [--dry-run]"
            exit 0
            ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done

# Forbidden patterns that MUST NEVER appear inside the Stage-8A CM diagnostic image
FORBIDDEN_PATTERNS=(
    "*.onnx"
    "*.engine"
    "*.trt"
    "*ottawa*"
    "*root_ca_privkey*"
    "*surgical_appliance_daemon*"
    "*libsurgical_ablation*"
    "*libsurgical_clinical*"
    "*libsurgical_ai*"
    "*.p12"
    "*.pfx"
)

verify_cleanroom_rootfs() {
    local rootfs="$1"
    if [[ ! -d "$rootfs" ]]; then
        echo "[ERROR] Rootfs directory does not exist: $rootfs" >&2
        exit 1
    fi
    local violations=0
    for pat in "${FORBIDDEN_PATTERNS[@]}"; do
        while IFS= read -r -d '' match; do
            echo "[CLEANROOM-VETO] Forbidden proprietary/PKI artifact found in Stage-8A rootfs: $match" >&2
            violations=$((violations + 1))
        done < <(find "$rootfs" -iname "$pat" -print0 2>/dev/null)
    done

    # Also reject any private key PEM headers anywhere under /etc or /opt
    if grep -rnE "BEGIN (EC |RSA )?PRIVATE KEY" "$rootfs" >/dev/null 2>&1; then
        echo "[CLEANROOM-VETO] Private key material detected in Stage-8A diagnostic rootfs!" >&2
        violations=$((violations + 1))
    fi

    if [[ "$violations" -gt 0 ]]; then
        echo "[ERROR] Cleanroom audit FAILED with ${violations} violation(s). Refusing to emit sc200-fat-diag.img." >&2
        exit 1
    fi
    echo "[CLEANROOM-PASS] Zero proprietary DSP binaries, ONNX weights, or Ottawa PKI keys present in ${rootfs}."
}

if [[ "$VERIFY_ONLY" -eq 1 ]]; then
    if [[ -z "$STAGE_DIR" ]]; then
        echo "[ERROR] --verify-rootfs requires --stage-dir DIR" >&2
        exit 2
    fi
    verify_cleanroom_rootfs "$STAGE_DIR"
    exit 0
fi

if [[ "$DRY_RUN" -eq 1 ]]; then
    tmp_stage="$(mktemp -d)"
    trap 'rm -rf "$tmp_stage"' EXIT
    mkdir -p "${tmp_stage}/opt/sc200-fat/schemas" \
             "${tmp_stage}/etc/sysctl.d" \
             "${tmp_stage}/boot/extlinux"
    cp "${REPO_ROOT}/scripts/fat_runner/sc200_fat_runner.py" "${tmp_stage}/opt/sc200-fat/"
    cp "${REPO_ROOT}/scripts/fat_runner/schema_validator.py" "${tmp_stage}/opt/sc200-fat/"
    cp "${REPO_ROOT}/scripts/fat_runner/sc200-fat-runner" "${tmp_stage}/opt/sc200-fat/"
    cp "${REPO_ROOT}/scripts/fat_runner/schemas/sc200_fat_attestation_schema.json" "${tmp_stage}/opt/sc200-fat/schemas/"
    cp "${SCRIPT_DIR}/extlinux.conf" "${tmp_stage}/boot/extlinux/extlinux.conf"
    cp "${SCRIPT_DIR}/99-sc200-rt.conf" "${tmp_stage}/etc/sysctl.d/99-sc200-rt.conf"
    verify_cleanroom_rootfs "$tmp_stage"
    echo "[DRY-RUN] Verified cleanroom Stage-8A staging tree; would package read-only squashfs/ext4 into ${OUTPUT_IMG}."
    exit 0
fi

if [[ "$(uname -s)" != "Linux" ]]; then
    echo "[ERROR] Live sc200-fat-diag.img creation requires Linux mksquashfs/mkfs.ext4 (use --dry-run; IRON-BIRD-VERIFY)." >&2
    exit 1
fi

if [[ -z "$STAGE_DIR" ]]; then
    STAGE_DIR="$(mktemp -d)"
    trap 'rm -rf "$STAGE_DIR"' EXIT
fi

mkdir -p "${STAGE_DIR}/opt/sc200-fat/schemas" "${STAGE_DIR}/etc/sysctl.d" "${STAGE_DIR}/boot/extlinux" "$(dirname "$OUTPUT_IMG")"
install -m 0755 "${REPO_ROOT}/scripts/fat_runner/sc200-fat-runner" "${STAGE_DIR}/opt/sc200-fat/sc200-fat-runner"
install -m 0644 "${REPO_ROOT}/scripts/fat_runner/sc200_fat_runner.py" "${STAGE_DIR}/opt/sc200-fat/sc200_fat_runner.py"
install -m 0644 "${REPO_ROOT}/scripts/fat_runner/schema_validator.py" "${STAGE_DIR}/opt/sc200-fat/schema_validator.py"
install -m 0644 "${REPO_ROOT}/scripts/fat_runner/schemas/sc200_fat_attestation_schema.json" "${STAGE_DIR}/opt/sc200-fat/schemas/sc200_fat_attestation_schema.json"
install -m 0644 "${SCRIPT_DIR}/extlinux.conf" "${STAGE_DIR}/boot/extlinux/extlinux.conf"
install -m 0644 "${SCRIPT_DIR}/99-sc200-rt.conf" "${STAGE_DIR}/etc/sysctl.d/99-sc200-rt.conf"

verify_cleanroom_rootfs "$STAGE_DIR"

if command -v mksquashfs >/dev/null 2>&1; then
    mksquashfs "$STAGE_DIR" "$OUTPUT_IMG" -comp zstd -noappend -all-root
else
    echo "[ERROR] mksquashfs not found for read-only sc200-fat-diag.img packaging" >&2
    exit 1
fi
sha256sum "$OUTPUT_IMG" > "${OUTPUT_IMG}.sha256"
echo "[OK] Built read-only cleanroom Stage-8A image: ${OUTPUT_IMG}"
