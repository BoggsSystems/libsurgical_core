# ==============================================================================
# SurgicalCore Stage-8A Factory Diagnostic FPGA Constraints (.xdc) (IB-001)
# Module:  Trenz Electronic TE0712-02-72I33-A (Xilinx Artix-7 XC7A100T-2FGG484I)
# Carrier: Boggs Systems SC200-PCB-MEZZ-REV2
# Top:     sc_artix7_diag_pcie_top
# PCIe:    SC-200 REV 2.2 - Gen2 ONLY (5.0 GT/s/lane, 8b/10b), x1/x2/x4 via PCIE_LINK_WIDTH
#          (default x4), 100 MHz HCSL REFCLK on MGTREFCLK0_216. Never Gen3 (8.0 GT/s).
# IRON-BIRD-VERIFY (IB-002): Verify package pins against TE0712-02 + carrier schematic.
# ==============================================================================

set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 50 [current_design]
set_property BITSTREAM.CONFIG.SPI_FALL_EDGE YES [current_design]
set_property CONFIG_MODE SPIx4 [current_design]

# Primary Clocks (Bank 15 MRCC 100 MHz LVDS_25 & GTP Quad 216 100 MHz HCSL RefClk)
set_property -dict {PACKAGE_PIN J19 IOSTANDARD LVDS_25 DIFF_TERM TRUE} [get_ports sys_clk_100m_p]
set_property -dict {PACKAGE_PIN H19 IOSTANDARD LVDS_25 DIFF_TERM TRUE} [get_ports sys_clk_100m_n]
create_clock -period 10.000 -name sys_clk_100m [get_ports sys_clk_100m_p]
set_input_jitter sys_clk_100m 0.050

set_property PACKAGE_PIN F6 [get_ports pcie_refclk_100m_p]
set_property PACKAGE_PIN E6 [get_ports pcie_refclk_100m_n]
create_clock -period 10.000 -name pcie_refclk_100m [get_ports pcie_refclk_100m_p]

set_property -dict {PACKAGE_PIN AB7 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports pcie_perst_n]
set_false_path -from [get_ports pcie_perst_n]

# GTP Quad 216 PCIe Gen2 Differential Transceiver Lanes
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

# Stage-8A Fault & Interlock Inputs (Bank 34 LVCMOS33; pull-downs fail-safe E-Stop/shutter)
set_property -dict {PACKAGE_PIN T1  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports estop_closed_ok_i]
set_property -dict {PACKAGE_PIN R3  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports shutter_closed_sensor_i]
set_property -dict {PACKAGE_PIN U1  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports fault_inject_i]

# Actuation Enable Gates, 24V Shutter Coil & 20 kHz Pacer (Bank 34 LVCMOS33)
set_property -dict {PACKAGE_PIN W2  IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports {actuation_en_o[0]}]
set_property -dict {PACKAGE_PIN AB2 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports {actuation_en_o[1]}]
set_property -dict {PACKAGE_PIN Y3  IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports {actuation_en_o[2]}]
set_property -dict {PACKAGE_PIN W1  IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports {actuation_en_o[3]}]
set_property -dict {PACKAGE_PIN Y1  IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports {actuation_en_o[4]}]
set_property -dict {PACKAGE_PIN AA1 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports {actuation_en_o[5]}]
set_property -dict {PACKAGE_PIN Y2  IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 12} [get_ports shutter_24v_en_o]
set_property -dict {PACKAGE_PIN AB1 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8}  [get_ports pacer_tick_o]

# 6-PHY Electrical Loopback Harness (Bank 14 LVCMOS33)
set_property -dict {PACKAGE_PIN P15 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8} [get_ports {phy_lb_tx_o[0]}]
set_property -dict {PACKAGE_PIN R16 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8} [get_ports {phy_lb_tx_o[1]}]
set_property -dict {PACKAGE_PIN P16 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8} [get_ports {phy_lb_tx_o[2]}]
set_property -dict {PACKAGE_PIN R17 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8} [get_ports {phy_lb_tx_o[3]}]
set_property -dict {PACKAGE_PIN P17 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8} [get_ports {phy_lb_tx_o[4]}]
set_property -dict {PACKAGE_PIN N13 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 8} [get_ports {phy_lb_tx_o[5]}]

set_property -dict {PACKAGE_PIN N14 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {phy_lb_rx_i[0]}]
set_property -dict {PACKAGE_PIN P14 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {phy_lb_rx_i[1]}]
set_property -dict {PACKAGE_PIN R14 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {phy_lb_rx_i[2]}]
set_property -dict {PACKAGE_PIN T14 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {phy_lb_rx_i[3]}]
set_property -dict {PACKAGE_PIN T15 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {phy_lb_rx_i[4]}]
set_property -dict {PACKAGE_PIN U15 IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {phy_lb_rx_i[5]}]

# Carrier Status LEDs (Bank 14 LVCMOS33)
set_property -dict {PACKAGE_PIN U16 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8} [get_ports led_pcie_link_up_o]
set_property -dict {PACKAGE_PIN P20 IOSTANDARD LVCMOS33 SLEW SLOW DRIVE 8} [get_ports led_saf01_fault_o]
