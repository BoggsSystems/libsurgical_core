# ==============================================================================
# SurgicalCore Zone-A Safety & Multi-Modal Actuator FPGA Constraints (.xdc)
# Module:  Trenz Electronic TE0712-02-72I33-A (Xilinx Artix-7 XC7A100T-2FGG484I)
# Carrier: Boggs Systems SC200-PCB-MEZZ-REV2
# Top:     sc_artix7_pcie_top
# PCIe:    SC-200 REV 2.2 - Gen2 ONLY (5.0 GT/s/lane, 8b/10b), x1/x2/x4 via PCIE_LINK_WIDTH
#          (default x4), 100 MHz HCSL REFCLK on MGTREFCLK0_216. Never Gen3 (8.0 GT/s).
# IRON-BIRD-VERIFY: GTP lane/REFCLK package pins against the TE0712-02 B2B schematic, and
#          `lspci -vv` LnkSta "Speed 5GT/s, Width x4" on the Orin NX root port.
# ==============================================================================

# ------------------------------------------------------------------------------
# 1. Configuration, Bitstream Security (AES-256 HMAC) & Quad-SPI Flash (SPIx4)
# ------------------------------------------------------------------------------
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 50 [current_design]
set_property BITSTREAM.CONFIG.SPI_FALL_EDGE YES [current_design]
set_property CONFIG_MODE SPIx4 [current_design]

# IEC 62304 Class C Firmware Integrity: AES-256 Bitstream Encryption Policy
# (Enabled via -encrypt / keyfile when SC200_ENABLE_BITSTREAM_AES256=1 in production builds)
set_property BITSTREAM.ENCRYPTION.ENCRYPT NO [current_design]

# ------------------------------------------------------------------------------
# 2. Primary Clocks (100 MHz Real-Time System Clock & 100 MHz PCIe MGT RefClk)
# ------------------------------------------------------------------------------
# Bank 15 (2.5V VCCO) 100.000 MHz Low-Jitter LVDS Oscillator on TE0712 B2B (MRCC pair)
set_property -dict {PACKAGE_PIN J19 IOSTANDARD LVDS_25 DIFF_TERM TRUE} [get_ports sys_clk_100m_p]
set_property -dict {PACKAGE_PIN H19 IOSTANDARD LVDS_25 DIFF_TERM TRUE} [get_ports sys_clk_100m_n]
create_clock -period 10.000 -name sys_clk_100m [get_ports sys_clk_100m_p]
set_input_jitter sys_clk_100m 0.050

# GTP Quad 216 100.000 MHz HCSL PCIe Gen2 Reference Clock (MGTREFCLK0, dedicated input,
# no IOSTANDARD; AC-coupled HCSL from the carrier clock buffer) & PERST#
set_property PACKAGE_PIN F6 [get_ports pcie_refclk_100m_p]
set_property PACKAGE_PIN E6 [get_ports pcie_refclk_100m_n]
create_clock -period 10.000 -name pcie_refclk_100m [get_ports pcie_refclk_100m_p]

set_property -dict {PACKAGE_PIN AB7 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports pcie_perst_n]
set_false_path -from [get_ports pcie_perst_n]

# GTP Quad 216 PCIe Gen2 Differential Transceiver Lanes (XC7A100T-FGG484)
# Lane 0 is always present; lanes 1..3 exist only for PCIE_LINK_WIDTH = 2 / 4, hence -quiet.
set_property PACKAGE_PIN B8  [get_ports {pcie_rx_p[0]}]
set_property PACKAGE_PIN A8  [get_ports {pcie_rx_n[0]}]
set_property PACKAGE_PIN B4  [get_ports {pcie_tx_p[0]}]
set_property PACKAGE_PIN A4  [get_ports {pcie_tx_n[0]}]

set_property -quiet PACKAGE_PIN D11 [get_ports -quiet {pcie_rx_p[1]}]
set_property -quiet PACKAGE_PIN C11 [get_ports -quiet {pcie_rx_n[1]}]
set_property -quiet PACKAGE_PIN D5  [get_ports -quiet {pcie_tx_p[1]}]
set_property -quiet PACKAGE_PIN C5  [get_ports -quiet {pcie_tx_n[1]}]

set_property -quiet PACKAGE_PIN B10 [get_ports -quiet {pcie_rx_p[2]}]
set_property -quiet PACKAGE_PIN A10 [get_ports -quiet {pcie_rx_n[2]}]
set_property -quiet PACKAGE_PIN B6  [get_ports -quiet {pcie_tx_p[2]}]
set_property -quiet PACKAGE_PIN A6  [get_ports -quiet {pcie_tx_n[2]}]

set_property -quiet PACKAGE_PIN D9  [get_ports -quiet {pcie_rx_p[3]}]
set_property -quiet PACKAGE_PIN C9  [get_ports -quiet {pcie_rx_n[3]}]
set_property -quiet PACKAGE_PIN D7  [get_ports -quiet {pcie_tx_p[3]}]
set_property -quiet PACKAGE_PIN C7  [get_ports -quiet {pcie_tx_n[3]}]

# ------------------------------------------------------------------------------
# 3. Dual-Clock CDC Timing Constraints (pcie_user_clk <-> 100 MHz sys_clk)
# ------------------------------------------------------------------------------
# pcie_user_clk = 125 MHz (x1/x2 Gen2) or 250 MHz (x4 Gen2, 64-bit interface per PG054).
# Bound Gray-coded req/ack pointers, the handshake-stable CDC payload bus and the SAF-01
# MSI fault synchronizer to one period of the fastest clock (4.0 ns) for every link width.
set_max_delay -datapath_only 4.000 \
    -from [get_clocks -of_objects [get_pins u_pcie_ep/user_clk_out]] \
    -to   [get_clocks sys_clk_100m]

set_max_delay -datapath_only 4.000 \
    -from [get_clocks sys_clk_100m] \
    -to   [get_clocks -of_objects [get_pins u_pcie_ep/user_clk_out]]

# ------------------------------------------------------------------------------
# 4. PHY 0: Differential LVDS_25 XY2-100 Galvo Bus (Bank 15, VCCO = 2.5V)
# ------------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN H13 IOSTANDARD LVDS_25} [get_ports xy2_sendclk_p]
set_property -dict {PACKAGE_PIN G13 IOSTANDARD LVDS_25} [get_ports xy2_sendclk_n]
set_property -dict {PACKAGE_PIN G15 IOSTANDARD LVDS_25} [get_ports xy2_sync_p]
set_property -dict {PACKAGE_PIN G16 IOSTANDARD LVDS_25} [get_ports xy2_sync_n]
set_property -dict {PACKAGE_PIN J14 IOSTANDARD LVDS_25} [get_ports xy2_chx_p]
set_property -dict {PACKAGE_PIN H14 IOSTANDARD LVDS_25} [get_ports xy2_chx_n]
set_property -dict {PACKAGE_PIN G17 IOSTANDARD LVDS_25} [get_ports xy2_chy_p]
set_property -dict {PACKAGE_PIN G18 IOSTANDARD LVDS_25} [get_ports xy2_chy_n]
set_property -dict {PACKAGE_PIN J15 IOSTANDARD LVDS_25 DIFF_TERM TRUE} [get_ports xy2_status_rx_p]
set_property -dict {PACKAGE_PIN H15 IOSTANDARD LVDS_25 DIFF_TERM TRUE} [get_ports xy2_status_rx_n]

# ------------------------------------------------------------------------------
# 5. Zone-A Hardware Safety Interlock Inputs (Bank 34, VCCO = 3.3V LVCMOS33)
# ------------------------------------------------------------------------------
# Pull-downs ensure open-wire defaults to fail-safe tripped state (0)
set_property -dict {PACKAGE_PIN T1  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports estop_closed_ok_i]
set_property -dict {PACKAGE_PIN U1  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports brake_locked_ok_i]
set_property -dict {PACKAGE_PIN U2  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports fiber_ok_i]
set_property -dict {PACKAGE_PIN V2  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports foot_pedal_i]
set_property -dict {PACKAGE_PIN R3  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports shutter_closed_sensor_i]
set_property -dict {PACKAGE_PIN R2  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports ecg_rwave_ok_i]

# ------------------------------------------------------------------------------
# 6. SAF-01 / PHY 0, PHY 1 (HIFU SPI) & PHY 2 (ISO 11898-1 CAN-FD) (Bank 34 3.3V)
# ------------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN W2  IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports laser_gate_o]
set_property -dict {PACKAGE_PIN Y2  IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 12} [get_ports shutter_24v_en_o]
set_property -dict {PACKAGE_PIN W1  IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports aiming_beam_en_o]

set_property -dict {PACKAGE_PIN Y1  IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports hifu_spi_cs_n_o]
set_property -dict {PACKAGE_PIN AA1 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports hifu_spi_sclk_o]
set_property -dict {PACKAGE_PIN AB1 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports hifu_spi_mosi_o]
set_property -dict {PACKAGE_PIN AB2 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports hifu_rf_gate_o]
set_property -dict {PACKAGE_PIN AB3 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports hifu_crowbar_n_o]

set_property -dict {PACKAGE_PIN AA3 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports canfd_tx_o]
set_property -dict {PACKAGE_PIN Y3  IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 12} [get_ports robot_brake_release_24v_o]

# ------------------------------------------------------------------------------
# 7. PHY 3 (24-bit SPI DAC), PHY 4 (IRE HV), PHY 5 (16-bit PWMs) & LEDs (Bank 14 3.3V)
# ------------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN P15 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports piezo_gate_o]
set_property -dict {PACKAGE_PIN R16 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports piezo_dac_sclk_o]
set_property -dict {PACKAGE_PIN P16 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports piezo_dac_sync_n_o]
set_property -dict {PACKAGE_PIN R17 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports piezo_dac_sdin_o]

set_property -dict {PACKAGE_PIN P17 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports ire_hv_pulse_o]
set_property -dict {PACKAGE_PIN N13 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports {ire_electrode_bank_o[0]}]
set_property -dict {PACKAGE_PIN N14 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports {ire_electrode_bank_o[1]}]
set_property -dict {PACKAGE_PIN P14 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports {ire_electrode_bank_o[2]}]
set_property -dict {PACKAGE_PIN R14 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports {ire_electrode_bank_o[3]}]

set_property -dict {PACKAGE_PIN T14 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports fluidics_gate_o]
set_property -dict {PACKAGE_PIN T15 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports fluidics_pwm_pin_a_o]
set_property -dict {PACKAGE_PIN U15 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports fluidics_pwm_pin_b_o]
set_property -dict {PACKAGE_PIN V15 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports fluidics_pwm_pin_c_o]

set_property -dict {PACKAGE_PIN U16 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports led_pcie_link_up_o]
set_property -dict {PACKAGE_PIN P20 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8}  [get_ports led_saf01_fault_o]
