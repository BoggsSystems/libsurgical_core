# =============================================================================================
# SC-200 REV 2.2 RTL / Verilator CTest gate (owner: rtl-verilator)
#   - FpgaDiagFatVerilatorTestSuite : Verilator C++ testbench of the Stage-8A diagnostic
#                                     bitstream top (hardware/rtl/sc_fpga_diag_fat.sv)
#   - FpgaDiagFatRtlTestSuite       : Icarus Verilog self-checking suite (tb_sc_fpga_diag_fat.sv)
#   - FpgaArtix7PcieTopRtlTestSuite : Icarus suite driving real PCIe Gen2 MWr/MRd/CplD TLPs
#                                     through pcie_7x_0_sim_stub -> sc_pcie_axi_bridge -> sc_fpga_top
# The 20-profile MultimodalE2EProfilesTestSuite runs on VerilatorFPGABus (Vsc_artix7_pcie_top)
# automatically whenever surgical_hal is built with SURGICAL_CORE_HAS_VERILATOR.
# =============================================================================================

if(TARGET surgical_hal_rtl_models)
    add_executable(test_fpga_diag_fat_verilator test_fpga_diag_fat_verilator.cpp)
    target_link_libraries(test_fpga_diag_fat_verilator PRIVATE surgical_hal_rtl_models)
    add_test(NAME FpgaDiagFatVerilatorTestSuite COMMAND test_fpga_diag_fat_verilator)
    set_tests_properties(FpgaDiagFatVerilatorTestSuite PROPERTIES TIMEOUT 300)
    set_tests_properties(MultimodalE2EProfilesTestSuite PROPERTIES TIMEOUT 1500)
else()
    message(STATUS "Verilator not found: FpgaDiagFatVerilatorTestSuite not registered "
                   "(MultimodalE2EProfilesTestSuite falls back to VirtualFPGABus).")
endif()

if(NOT IVERILOG_BIN)
    find_program(IVERILOG_BIN NAMES iverilog PATHS /opt/homebrew/bin /usr/local/bin /usr/bin)
endif()
if(NOT VVP_BIN)
    find_program(VVP_BIN NAMES vvp PATHS /opt/homebrew/bin /usr/local/bin /usr/bin)
endif()

if(IVERILOG_BIN AND VVP_BIN)
    set(SC_RTLV_DIR "${SURGICAL_CORE_ROOT_DIR}/hardware/rtl")

    # Stage-8A factory diagnostic bitstream (no clinical DSP / trajectory / SDF ablation logic)
    set(SC_DIAG_FAT_SOURCES
        "${SC_RTLV_DIR}/sc_pkg.sv"
        "${SC_RTLV_DIR}/sc_fpga_diag_fat.sv"
        "${SC_RTLV_DIR}/tb_sc_fpga_diag_fat.sv"
    )
    add_test(
        NAME FpgaDiagFatRtlTestSuite
        COMMAND /bin/sh -c "\"${IVERILOG_BIN}\" -g2012 -DSIMULATION -o \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga_diag_fat.vvp\" \"${SC_RTLV_DIR}/sc_pkg.sv\" \"${SC_RTLV_DIR}/sc_fpga_diag_fat.sv\" \"${SC_RTLV_DIR}/tb_sc_fpga_diag_fat.sv\" && \"${VVP_BIN}\" -n \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_fpga_diag_fat.vvp\""
    )
    set_tests_properties(FpgaDiagFatRtlTestSuite PROPERTIES
        PASS_REGULAR_EXPRESSION "ALL [0-9]+ CHECKS PASSED"
        FAIL_REGULAR_EXPRESSION "FAIL"
        TIMEOUT 300)

    # Physical Artix-7 top + simulation-only pcie_7x_0 Gen2 endpoint model
    set(SC_PCIE_TOP_SOURCES
        "${SC_RTLV_DIR}/sc_pkg.sv"
        "${SC_RTLV_DIR}/sc_galvo_fifo.sv"
        "${SC_RTLV_DIR}/sc_pacer_20khz.sv"
        "${SC_RTLV_DIR}/sc_xy2_100_phy.sv"
        "${SC_RTLV_DIR}/sc_hifu_spi_phy.sv"
        "${SC_RTLV_DIR}/sc_robot_canfd_phy.sv"
        "${SC_RTLV_DIR}/sc_ire_hv_phy.sv"
        "${SC_RTLV_DIR}/sc_actuator_demux.sv"
        "${SC_RTLV_DIR}/sc_safety_saf01.sv"
        "${SC_RTLV_DIR}/sc_reg_axi_lite.sv"
        "${SC_RTLV_DIR}/sc_fpga_top.sv"
        "${SC_RTLV_DIR}/sc_pcie_axi_bridge.sv"
        "${SC_RTLV_DIR}/pcie_7x_0_sim_stub.sv"
        "${SC_RTLV_DIR}/sc_artix7_pcie_top.sv"
        "${SC_RTLV_DIR}/tb_sc_artix7_pcie_top.sv"
    )
    set(SC_PCIE_TOP_QUOTED ${SC_PCIE_TOP_SOURCES})
    list(TRANSFORM SC_PCIE_TOP_QUOTED PREPEND "\"")
    list(TRANSFORM SC_PCIE_TOP_QUOTED APPEND "\"")
    string(JOIN " " SC_PCIE_TOP_JOINED ${SC_PCIE_TOP_QUOTED})
    add_test(
        NAME FpgaArtix7PcieTopRtlTestSuite
        COMMAND /bin/sh -c "\"${IVERILOG_BIN}\" -g2012 -DSC200_PCIE_SIM -DSIMULATION -o \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_artix7_pcie_top.vvp\" ${SC_PCIE_TOP_JOINED} 2>&1 | grep -v 'sorry: constant selects' ; \"${VVP_BIN}\" -n \"${CMAKE_CURRENT_BINARY_DIR}/tb_sc_artix7_pcie_top.vvp\""
    )
    set_tests_properties(FpgaArtix7PcieTopRtlTestSuite PROPERTIES
        PASS_REGULAR_EXPRESSION "TB_SC_ARTIX7_PCIE_TOP: ALL [0-9]+ CHECKS PASSED"
        FAIL_REGULAR_EXPRESSION "FAIL"
        TIMEOUT 300)
endif()
