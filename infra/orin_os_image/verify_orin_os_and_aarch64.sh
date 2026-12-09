#!/usr/bin/env bash
# Automated Verification for SC-200 Orin PREEMPT_RT Recipes & aarch64 Portable Header Cross-Checks

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

echo "[1/5] Checking bash syntax (bash -n) on all infra/orin_os_image/*.sh..."
for sh_file in "${SCRIPT_DIR}"/*.sh; do
    bash -n "$sh_file"
    echo "  OK: $(basename "$sh_file")"
done

echo "[2/5] Verifying extlinux.conf RT isolation & PCIe Gen2 ASPM parameters..."
EXTLINUX="${SCRIPT_DIR}/extlinux.conf"
for token in "isolcpus=2-5" "nohz_full=2-5" "rcu_nocbs=2-5" "irqaffinity=0-1" "pcie_aspm=off"; do
    grep -q "$token" "$EXTLINUX" || { echo "FAIL: Missing '$token' in extlinux.conf" >&2; exit 1; }
done
echo "  OK: extlinux.conf isolation tokens verified."

echo "[3/5] Verifying surgical_appliance_daemon.service hardening & RT settings..."
UNIT="${SCRIPT_DIR}/surgical_appliance_daemon.service"
for directive in "CPUAffinity=2-5" "CPUSchedulingPolicy=fifo" "LimitMEMLOCK=infinity" "NoNewPrivileges=yes" "ProtectSystem=strict" "/dev/surgical_fpga0" "WatchdogSec="; do
    grep -q "$directive" "$UNIT" || { echo "FAIL: Missing '$directive' in surgical_appliance_daemon.service" >&2; exit 1; }
done
grep -q "surgical_fpga0" "${SCRIPT_DIR}/99-surgical-fpga.rules" || { echo "FAIL: Missing udev rule for surgical_fpga0" >&2; exit 1; }
grep -q "compatible=boggs-sc200-orin-nx" "${SCRIPT_DIR}/rauc_system.conf" || { echo "FAIL: Invalid rauc_system.conf" >&2; exit 1; }
echo "  OK: systemd unit, udev rule, and RAUC config verified."

echo "[4/5] Running dry-run checks on OS scripts..."
"${SCRIPT_DIR}/build_orin_preempt_rt_image.sh" --dry-run
"${SCRIPT_DIR}/build_stage8a_fat_diag_img.sh" --dry-run
"${SCRIPT_DIR}/luks2_provision_and_unlock.sh" --dry-run
"${SCRIPT_DIR}/sc200_ab_ota_health_gate.sh" --dry-run

echo "[5/5] Running clang++ -target aarch64-unknown-linux-gnu -fsyntax-only portable header checks..."
CLANG_BIN="$(command -v clang++)"
CXX_STD="-std=c++23"
if ! "$CLANG_BIN" -std=c++23 -fsyntax-only -x c++ -c - <<< 'int main() { return 0; }' >/dev/null 2>&1; then
    CXX_STD="-std=c++2b"
fi

# Pure C / freestanding headers check directly under -target aarch64-unknown-linux-gnu
"$CLANG_BIN" -target aarch64-unknown-linux-gnu -std=c11 -Wall -Wextra -fsyntax-only \
    -x c-header "${REPO_ROOT}/include/surgical_core/c_api/surgical_core_c.h"
"$CLANG_BIN" -target aarch64-unknown-linux-gnu "$CXX_STD" -Wall -Wextra -fsyntax-only \
    -x c++-header "${REPO_ROOT}/include/surgical_core/version.hpp"

if [[ -f "${REPO_ROOT}/src/security/pkcs11/include/pkcs11_min.h" ]]; then
    "$CLANG_BIN" -target aarch64-unknown-linux-gnu -std=c11 -Wall -Wextra -fsyntax-only \
        -x c-header "${REPO_ROOT}/src/security/pkcs11/include/pkcs11_min.h"
fi

# Check whether Linux aarch64 C++ STL sysroot headers are present; if not (macOS host),
# validate full C++23 syntax on arm64 (aarch64) Darwin SDK target as well.
if "$CLANG_BIN" -target aarch64-unknown-linux-gnu "$CXX_STD" -fsyntax-only -x c++ -c - <<< '#include <cstdint>' >/dev/null 2>&1; then
    AARCH64_CXX_TARGET="aarch64-unknown-linux-gnu"
else
    AARCH64_CXX_TARGET="arm64-apple-darwin"
    echo "  Note: Linux glibc/libstdc++ sysroot absent on macOS host; checking C++ STL headers with -target ${AARCH64_CXX_TARGET} (${CXX_STD})."
fi

CXX_HEADERS=(
    "${REPO_ROOT}/include/surgical_core/version.hpp"
    "${REPO_ROOT}/src/ai/include/onnx_container_guard.hpp"
)
if [[ -f "${REPO_ROOT}/include/surgical_core/security/hardware_keystore.hpp" ]]; then
    CXX_HEADERS+=("${REPO_ROOT}/include/surgical_core/security/hardware_keystore.hpp")
fi
if [[ -f "${REPO_ROOT}/src/security/pkcs11/include/pkcs11_hardware_keystore.hpp" ]]; then
    CXX_HEADERS+=("${REPO_ROOT}/src/security/pkcs11/include/pkcs11_hardware_keystore.hpp")
fi
if [[ -f "${REPO_ROOT}/src/ai/tensorrt/include/tensorrt_inference_backend.hpp" ]]; then
    CXX_HEADERS+=("${REPO_ROOT}/src/ai/tensorrt/include/tensorrt_inference_backend.hpp")
fi

for hdr in "${CXX_HEADERS[@]}"; do
    "$CLANG_BIN" -target "$AARCH64_CXX_TARGET" "$CXX_STD" -Wall -Wextra -fsyntax-only \
        -I"${REPO_ROOT}/include" \
        -I"${REPO_ROOT}/src/ai/include" \
        -I"${REPO_ROOT}/src/ai/core" \
        -I"${REPO_ROOT}/src/ai/tensorrt/include" \
        -I"${REPO_ROOT}/src/engine/oct_reconstruction/include" \
        -I"${REPO_ROOT}/src/security/pkcs11/include" \
        -x c++-header "$hdr"
    echo "  OK (${AARCH64_CXX_TARGET}): ${hdr#${REPO_ROOT}/}"
done

echo "[PASS] Orin OS recipes & aarch64 syntax checks succeeded."
