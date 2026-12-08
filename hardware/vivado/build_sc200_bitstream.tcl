# ==============================================================================
# SurgicalCore SC200 Zone-A FPGA Non-Interactive Vivado Batch Build Script
# Target:  Trenz TE0712-02-72I33-A (Xilinx Artix-7 XC7A100T-2FGG484I)
# Carrier: Boggs Systems SC200-PCB-MEZZ-REV2
# Usage:   vivado -mode batch -source hardware/vivado/build_sc200_bitstream.tcl
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set hw_dir     [file normalize "$script_dir/.."]
set rtl_dir    "$hw_dir/rtl"
set xdc_file   "$hw_dir/constraints/sc200_te0712_xc7a100t.xdc"
set out_dir    "$hw_dir/vivado/out_sc200_xc7a100t"
set ip_dir     "$out_dir/ip"

set part_name  "xc7a100tfgg484-2"
set top_module "sc_artix7_pcie_top"

file mkdir $out_dir
file mkdir $ip_dir

puts "=== \[SC200\] Initializing In-Memory Project for $part_name ==="
create_project -in_memory -part $part_name
set_property target_language Verilog [current_project]

# ------------------------------------------------------------------------------
# 1. Instantiate & Synthesize Xilinx 7-Series PCIe Endpoint IP (pcie_7x_0)
#    Vendor: 0x10EE (Xilinx) / Device: 0x7024, Subvendor: 0xB066 (Boggs Systems)
#    Gen2 x4, 64-bit AXI4-Stream @ 125 MHz, 4 KiB BAR0 MMIO, MSI Interrupts
# ------------------------------------------------------------------------------
puts "=== \[SC200\] Generating pcie_7x_0 Endpoint IP (Gen2 x4, BAR0 4KB, MSI) ==="
create_ip -name pcie_7x -vendor xilinx.com -library ip -module_name pcie_7x_0 -dir $ip_dir

set_property -dict [list \
    CONFIG.Link_Speed                        {5.0_GT/s} \
    CONFIG.Maximum_Link_Width                {X4} \
    CONFIG.Interface_Width                   {64_bit} \
    CONFIG.User_Clk_Freq                     {125} \
    CONFIG.Ref_Clk_Freq                      {100_MHz} \
    CONFIG.Vendor_ID                         {10EE} \
    CONFIG.Device_ID                         {7024} \
    CONFIG.Revision_ID                       {01} \
    CONFIG.Subsystem_Vendor_ID               {B066} \
    CONFIG.Subsystem_ID                      {0200} \
    CONFIG.Class_Code_Base                   {11} \
    CONFIG.Class_Code_Sub                    {80} \
    CONFIG.Bar0_Enabled                      {true} \
    CONFIG.Bar0_Type                         {Memory} \
    CONFIG.Bar0_64bit                        {false} \
    CONFIG.Bar0_Prefetchable                 {false} \
    CONFIG.Bar0_Scale                        {Kilobytes} \
    CONFIG.Bar0_Size                         {4} \
    CONFIG.MSI_Enabled                       {true} \
    CONFIG.Multiple_Message_Capable          {1_vector} \
    CONFIG.Legacy_Interrupt                  {NONE} \
] [get_ips pcie_7x_0]

generate_target {synthesis} [get_ips pcie_7x_0]
synth_ip [get_ips pcie_7x_0]

# ------------------------------------------------------------------------------
# 2. Load SurgicalCore SystemVerilog RTL & Physical Constraints
# ------------------------------------------------------------------------------
puts "=== \[SC200\] Reading SurgicalCore SystemVerilog RTL & XDC ==="
read_verilog -sv [list \
    "$rtl_dir/sc_pkg.sv" \
    "$rtl_dir/sc_galvo_fifo.sv" \
    "$rtl_dir/sc_safety_saf01.sv" \
    "$rtl_dir/sc_pacer_20khz.sv" \
    "$rtl_dir/sc_xy2_100_phy.sv" \
    "$rtl_dir/sc_hifu_spi_phy.sv" \
    "$rtl_dir/sc_robot_canfd_phy.sv" \
    "$rtl_dir/sc_ire_hv_phy.sv" \
    "$rtl_dir/sc_actuator_demux.sv" \
    "$rtl_dir/sc_reg_axi_lite.sv" \
    "$rtl_dir/sc_fpga_top.sv" \
    "$rtl_dir/sc_pcie_axi_bridge.sv" \
    "$rtl_dir/sc_artix7_pcie_top.sv" \
]

read_xdc $xdc_file

# Optional Production AES-256 Bitstream Encryption Key (.nky)
if {[info exists ::env(SC200_AES256_NKY_FILE)] && [file exists $::env(SC200_AES256_NKY_FILE)]} {
    puts "=== \[SC200\] Enabling Production AES-256 Bitstream Encryption ==="
    set_property BITSTREAM.ENCRYPTION.ENCRYPT YES [current_design]
    set_property BITSTREAM.ENCRYPTION.KEYFILE $::env(SC200_AES256_NKY_FILE) [current_design]
}

# ------------------------------------------------------------------------------
# 3. Synthesis, Optimization, Placement, Physical Opt & Routing
# ------------------------------------------------------------------------------
puts "=== \[SC200\] Running Synthesis ($top_module) ==="
synth_design -top $top_module -part $part_name -flatten_hierarchy rebuilt
write_checkpoint -force "$out_dir/post_synth.dcp"
report_utilization -file "$out_dir/post_synth_utilization.rpt"

puts "=== \[SC200\] Running Opt / Place / PhysOpt / Route ==="
opt_design -directive Explore
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
write_checkpoint -force "$out_dir/post_route.dcp"

# ------------------------------------------------------------------------------
# 4. Reports & Strict Timing Closure Gate (IEC 62304 Class C: WNS >= 0.0 ns)
# ------------------------------------------------------------------------------
report_utilization    -file "$out_dir/post_route_utilization.rpt"
report_timing_summary -file "$out_dir/post_route_timing_summary.rpt" -max_paths 20
report_cdc            -file "$out_dir/post_route_cdc.rpt"
report_drc            -file "$out_dir/post_route_drc.rpt"

set worst_setup_path [get_timing_paths -max_paths 1 -nworst 1 -setup]
set wns [get_property SLACK $worst_setup_path]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]

puts [format "=== \[SC200\] Post-Route Timing Summary: WNS = %.3f ns | WHS = %.3f ns ===" $wns $whs]
if {$wns < 0.0 || $whs < 0.0} {
    puts "ERROR: \[SC200\] Timing closure FAILED (WNS=$wns ns, WHS=$whs ns). Aborting bitstream generation!"
    exit 1
}

# ------------------------------------------------------------------------------
# 5. Generate FPGA Bitstream (.bit) & TE0712 32MB SPIx4 QSPI Flash Image (.mcs)
# ------------------------------------------------------------------------------
set bit_file "$out_dir/sc200_te0712_xc7a100t.bit"
set mcs_file "$out_dir/sc200_te0712_xc7a100t.mcs"

puts "=== \[SC200\] Writing Bitstream ($bit_file) & SPIx4 QSPI Image ($mcs_file) ==="
write_bitstream -force $bit_file
write_cfgmem -force -format mcs -size 32 -interface SPIx4 \
    -loadbit "up 0x00000000 $bit_file" \
    -file $mcs_file

puts "=== \[SC200\] Build Complete: WNS=$wns ns (>= 0.0 ns), .bit and .mcs ready ==="
exit 0
