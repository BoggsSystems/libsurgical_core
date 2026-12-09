#!/usr/bin/env bash
# SC-200 Orin NX nvbootctrl / RAUC A/B Atomic OTA Health Gate & Rollback Guard
# Verifies PREEMPT_RT cmdline, Artix-7 PCIe Gen2 (5.0 GT/s) link, /dev/surgical_fpga0,
# and surgical_appliance_daemon.service before marking boot slot healthy.
# IRON-BIRD-VERIFY: Live slot commit/rollback requires physical Jetson Orin NX nvbootctrl + Artix-7 FPGA.

set -euo pipefail

DRY_RUN=0
POST_INSTALL=0
ALLOW_ROLLBACK_REBOOT=0
EXPECTED_CMDLINE_TOKENS=("isolcpus=2-5" "nohz_full=2-5" "rcu_nocbs=2-5" "irqaffinity=0-1" "pcie_aspm=off")

while [[ $# -gt 0 ]]; do
    case "$1" in
        --dry-run) DRY_RUN=1; shift ;;
        --post-install) POST_INSTALL=1; shift ;;
        --reboot-on-fail) ALLOW_ROLLBACK_REBOOT=1; shift ;;
        -h|--help)
            echo "Usage: $0 [--dry-run] [--post-install] [--reboot-on-fail]"
            exit 0
            ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done

if [[ "$POST_INSTALL" -eq 1 ]]; then
    echo "[OTA-GATE] RAUC post-install hook: staged new rootfs slot; reboot required for verification."
    exit 0
fi

fail_and_rollback() {
    local reason="$1"
    echo "[OTA-GATE][FAIL] ${reason}" >&2
    if [[ "$DRY_RUN" -eq 1 ]]; then
        echo "[DRY-RUN] Would invoke: rauc status mark-bad booted && nvbootctrl set-active-boot-slot <fallback>"
        exit 1
    fi
    if command -v rauc >/dev/null 2>&1; then
        rauc status mark-bad booted || true
    fi
    if command -v nvbootctrl >/dev/null 2>&1; then
        local cur_slot next_slot
        cur_slot="$(nvbootctrl get-current-slot 2>/dev/null || echo 0)"
        next_slot=$(( cur_slot == 0 ? 1 : 0 ))
        echo "[OTA-GATE] Rolling back nvbootctrl active slot ${cur_slot} -> ${next_slot}" >&2
        nvbootctrl set-active-boot-slot "$next_slot" || true
    fi
    if [[ "$ALLOW_ROLLBACK_REBOOT" -eq 1 ]]; then
        systemctl reboot || reboot
    fi
    exit 1
}

check_live_health() {
    # 1. Verify PREEMPT_RT kernel cmdline isolation flags
    local cmdline
    cmdline="$(cat /proc/cmdline)"
    for tok in "${EXPECTED_CMDLINE_TOKENS[@]}"; do
        if [[ "$cmdline" != *"$tok"* ]]; then
            fail_and_rollback "Missing kernel cmdline parameter: ${tok}"
        fi
    done

    # 2. Verify Xilinx Artix-7 TE0712-02 PCIe Gen2 (5.0 GT/s) endpoint link
    local fpga_pci_dir=""
    for dev_dir in /sys/bus/pci/devices/*; do
        if [[ -f "${dev_dir}/vendor" && -f "${dev_dir}/device" ]]; then
            local ven dev
            ven="$(cat "${dev_dir}/vendor")"
            dev="$(cat "${dev_dir}/device")"
            if [[ "$ven" == "0x10ee" && "$dev" == "0x7024" ]]; then
                fpga_pci_dir="$dev_dir"
                break
            fi
        fi
    done
    if [[ -z "$fpga_pci_dir" ]]; then
        fail_and_rollback "Artix-7 PCIe endpoint (10ee:7024) not enumerated on PCIe bus"
    fi
    local link_speed
    link_speed="$(cat "${fpga_pci_dir}/current_link_speed" 2>/dev/null || echo unknown)"
    if [[ "$link_speed" != *"5.0 GT/s"* ]]; then
        fail_and_rollback "Degraded or unexpected PCIe link speed '${link_speed}' (expected SC-200 Gen2 5.0 GT/s)"
    fi

    # 3. Verify /dev/surgical_fpga0 device node and surgical_appliance_daemon.service
    if [[ ! -c /dev/surgical_fpga0 ]]; then
        fail_and_rollback "/dev/surgical_fpga0 character device missing"
    fi
    if ! systemctl is-active --quiet surgical_appliance_daemon.service; then
        fail_and_rollback "surgical_appliance_daemon.service is not active"
    fi

    # 4. Mark A/B OTA slot healthy
    if command -v nvbootctrl >/dev/null 2>&1; then
        nvbootctrl mark-boot-successful
    fi
    if command -v rauc >/dev/null 2>&1; then
        rauc status mark-good booted
    fi
    echo "[OTA-GATE][PASS] SC-200 slot verified (PREEMPT_RT, PCIe Gen2 5.0 GT/s, /dev/surgical_fpga0, daemon active)."
}

if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[DRY-RUN] Verifying A/B OTA gate configuration syntax & required cmdline tokens: ${EXPECTED_CMDLINE_TOKENS[*]}"
    echo "[DRY-RUN] Would check PCIe 10ee:7024 current_link_speed == '5.0 GT/s PCIe', /dev/surgical_fpga0, systemd daemon, then run nvbootctrl mark-boot-successful + rauc status mark-good."
    exit 0
fi

check_live_health
