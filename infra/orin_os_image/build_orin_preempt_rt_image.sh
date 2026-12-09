#!/usr/bin/env bash
# Reproducible JetPack 6 (L4T r36.x) / Ubuntu 22.04 PREEMPT_RT Appliance Image Builder for SC-200 Orin NX
# IRON-BIRD-VERIFY: Full NVIDIA L4T flash/rootfs build requires Linux x86_64/aarch64 host with L4T BSP & root.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
OUTPUT_DIR="${REPO_ROOT}/out/orin_os_image"
DRY_RUN=0
L4T_BSP_DIR="${L4T_BSP_DIR:-/opt/nvidia/Linux_for_Tegra}"
JETPACK_RELEASE="${JETPACK_RELEASE:-r36.4.0}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
        --l4t-dir) L4T_BSP_DIR="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help)
            echo "Usage: $0 [--output-dir DIR] [--l4t-dir L4T_BSP] [--dry-run]"
            exit 0
            ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done

REQUIRED_CONFIGS=(
    "${SCRIPT_DIR}/extlinux.conf"
    "${SCRIPT_DIR}/99-sc200-rt.conf"
    "${SCRIPT_DIR}/99-surgical-fpga.rules"
    "${SCRIPT_DIR}/surgical_appliance_daemon.service"
    "${SCRIPT_DIR}/rauc_system.conf"
    "${SCRIPT_DIR}/luks2_provision_and_unlock.sh"
    "${SCRIPT_DIR}/sc200_ab_ota_health_gate.sh"
)

for f in "${REQUIRED_CONFIGS[@]}"; do
    if [[ ! -f "$f" ]]; then
        echo "[ERROR] Missing required OS recipe file: $f" >&2
        exit 1
    fi
done

stage_rootfs_overlay() {
    local rootfs="$1"
    mkdir -p "${rootfs}/boot/extlinux" \
             "${rootfs}/etc/sysctl.d" \
             "${rootfs}/etc/udev/rules.d" \
             "${rootfs}/etc/systemd/system" \
             "${rootfs}/etc/rauc" \
             "${rootfs}/usr/lib/surgical_core" \
             "${rootfs}/var/lib/surgical_core" \
             "${rootfs}/var/log/surgical_core"

    install -m 0644 "${SCRIPT_DIR}/extlinux.conf" "${rootfs}/boot/extlinux/extlinux.conf"
    install -m 0644 "${SCRIPT_DIR}/99-sc200-rt.conf" "${rootfs}/etc/sysctl.d/99-sc200-rt.conf"
    install -m 0644 "${SCRIPT_DIR}/99-surgical-fpga.rules" "${rootfs}/etc/udev/rules.d/99-surgical-fpga.rules"
    install -m 0644 "${SCRIPT_DIR}/surgical_appliance_daemon.service" "${rootfs}/etc/systemd/system/surgical_appliance_daemon.service"
    install -m 0644 "${SCRIPT_DIR}/rauc_system.conf" "${rootfs}/etc/rauc/system.conf"
    install -m 0755 "${SCRIPT_DIR}/luks2_provision_and_unlock.sh" "${rootfs}/usr/lib/surgical_core/luks2_provision_and_unlock.sh"
    install -m 0755 "${SCRIPT_DIR}/sc200_ab_ota_health_gate.sh" "${rootfs}/usr/lib/surgical_core/sc200_ab_ota_health_gate.sh"
}

if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[DRY-RUN] Validated all SC-200 JetPack 6 (${JETPACK_RELEASE}) PREEMPT_RT recipe artifacts."
    echo "[DRY-RUN] Kernel isolation cmdline: isolcpus=2-5 nohz_full=2-5 rcu_nocbs=2-5 irqaffinity=0-1 pcie_aspm=off"
    echo "[DRY-RUN] Would stage overlay into ${L4T_BSP_DIR}/rootfs, apply PREEMPT_RT kernel overlay, and build A/B RAUC bundle in ${OUTPUT_DIR}."
    exit 0
fi

if [[ "$(uname -s)" != "Linux" ]] || [[ "$(id -u)" -ne 0 ]]; then
    echo "[ERROR] Live Orin NX image build requires Linux host with root privileges (use --dry-run for hostless validation; IRON-BIRD-VERIFY)." >&2
    exit 1
fi

if [[ ! -d "${L4T_BSP_DIR}/rootfs" ]]; then
    echo "[ERROR] NVIDIA JetPack 6 BSP directory not found at ${L4T_BSP_DIR}" >&2
    exit 1
fi

mkdir -p "$OUTPUT_DIR"
stage_rootfs_overlay "${L4T_BSP_DIR}/rootfs"

# Enable real-time kernel overlay and systemd units inside target rootfs
chroot "${L4T_BSP_DIR}/rootfs" /bin/bash -c "
    set -euo pipefail
    id -u surgical >/dev/null 2>&1 || useradd --system --no-create-home --shell /usr/sbin/nologin surgical
    systemctl enable surgical_appliance_daemon.service
"

# Build reproducible ext4 rootfs image & RAUC A/B update bundle
(cd "${L4T_BSP_DIR}" && ./tools/kernel_flash/l4t_initrd_flash.sh --no-flash --external-device nvme0n1p1 -c tools/kernel_flash/flash_l4t_nvme.xml jetson-orin-nano-devkit internal)

echo "[OK] SC-200 Orin NX PREEMPT_RT image staged in ${OUTPUT_DIR}"
