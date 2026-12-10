# ==============================================================================
# SurgicalCore SC200 Stage-8A Diagnostic Bitstream Vivado Batch Build Script (IB-001)
# Target:  Trenz TE0712-02-72I33-A (Xilinx Artix-7 XC7A100T-2FGG484I)
# Top:     sc_artix7_diag_pcie_top
# Contract: SC-200 REV 2.2 - PCIe Gen2 ONLY (5.0 GT/s), x1/x2/x4 (default x4),
#           100 MHz HCSL REFCLK, ZERO clinical DSP/trajectory/SDF IP.
# Usage:   vivado -mode batch -source hardware/vivado/build_sc200_diag_bitstream.tcl
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set hw_dir     [file normalize "$script_dir/.."]
set rtl_dir    "$hw_dir/rtl"
set xdc_file   "$hw_dir/constraints/sc200_diag_te0712_xc7a100t.xdc"
set out_dir    "$hw_dir/vivado/out_sc200_diag_xc7a100t"
set ip_dir     "$out_dir/ip"

set part_name  "xc7a100tfgg484-2"
set top_module "sc_artix7_diag_pcie_top"

set pcie_lanes 4
if {[info exists ::env(SC200_PCIE_LINK_WIDTH)]} {
    set pcie_lanes $::env(SC200_PCIE_LINK_WIDTH)
}
if {[lsearch -exact {1 2 4} $pcie_lanes] < 0} {
    puts "ERROR: \[SC200-DIAG\] SC200_PCIE_LINK_WIDTH must be 1, 2 or 4 (got $pcie_lanes)"
    exit 1
}
set pcie_link_speed "5.0_GT/s"
set pcie_user_clk_mhz [expr {$pcie_lanes == 4 ? 250 : 125}]

file mkdir $out_dir
file mkdir $ip_dir

puts "=== \[SC200-DIAG\] Initializing Stage-8A In-Memory Project for $part_name ==="
create_project -in_memory -part $part_name
set_property target_language Verilog [current_project]

create_ip -name pcie_7x -vendor xilinx.com -library ip -module_name pcie_7x_0 -dir $ip_dir

set_property -dict [list \
    CONFIG.Link_Speed                        $pcie_link_speed \
    CONFIG.Maximum_Link_Width                "X$pcie_lanes" \
    CONFIG.Interface_Width                   {64_bit} \
    CONFIG.User_Clk_Freq                     $pcie_user_clk_mhz \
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
    CONFIG.shared_logic_in_core              {true} \
] [get_ips pcie_7x_0]

generate_target {synthesis} [get_ips pcie_7x_0]
synth_ip [get_ips pcie_7x_0]

set rtl_files [list \
    "$rtl_dir/sc_pkg.sv" \
    "$rtl_dir/sc_fpga_diag_fat.sv" \
    "$rtl_dir/sc_pcie_axi_bridge.sv" \
    "$rtl_dir/sc_artix7_diag_pcie_top.sv" \
]

# Cleanroom Stage-8A IP check: reject clinical DSP/PHY or simulation-only sources
foreach f $rtl_files {
    if {[string match "*sim_stub*" $f] || [string match "*/tb_*" $f] ||
        [string match "*actuator_demux*" $f] || [string match "*galvo*" $f] ||
        [string match "*xy2_100*" $f] || [string match "*hifu*" $f] || [string match "*ire_hv*" $f]} {
        puts "ERROR: \[SC200-DIAG\] Disallowed clinical/sim source in Stage-8A list: $f"
        exit 1
    }
}
read_verilog -sv $rtl_files
read_xdc $xdc_file

puts "=== \[SC200-DIAG\] Running Synthesis ($top_module) ==="
synth_design -top $top_module -part $part_name -flatten_hierarchy rebuilt -generic PCIE_LINK_WIDTH=$pcie_lanes
write_checkpoint -force "$out_dir/post_synth.dcp"
report_utilization -file "$out_dir/post_synth_utilization.rpt"

puts "=== \[SC200-DIAG\] Running Opt / Place / PhysOpt / Route ==="
opt_design -directive Explore
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
write_checkpoint -force "$out_dir/post_route.dcp"

report_utilization    -file "$out_dir/post_route_utilization.rpt"
report_timing_summary -file "$out_dir/post_route_timing_summary.rpt" -max_paths 20
report_cdc            -file "$out_dir/post_route_cdc.rpt"
report_drc            -file "$out_dir/post_route_drc.rpt"

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts [format "=== \[SC200-DIAG\] Post-Route Timing Summary: WNS = %.3f ns | WHS = %.3f ns ===" $wns $whs]
if {$wns < 0.0 || $whs < 0.0} {
    puts "ERROR: \[SC200-DIAG\] Timing closure FAILED (WNS=$wns ns, WHS=$whs ns)."
    exit 1
}

set bit_file "$out_dir/sc200_fat_diag.bit"
set mcs_file "$out_dir/sc200_fat_diag.mcs"
puts "=== \[SC200-DIAG\] Writing Stage-8A Bitstream ($bit_file) & QSPI MCS ($mcs_file) ==="
write_bitstream -force $bit_file
write_cfgmem -force -format mcs -size 32 -interface SPIx4 \
    -loadbit "up 0x00000000 $bit_file" \
    -file $mcs_file

puts "=== \[SC200-DIAG\] Build Complete: WNS=$wns ns, sc200_fat_diag.bit and .mcs ready ==="
exit 0
