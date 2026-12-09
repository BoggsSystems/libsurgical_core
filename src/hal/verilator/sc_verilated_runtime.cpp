// Verilator runtime glue for the SC-200 RTL model library (surgical_hal_rtl_models).
//
// verilated.cpp references the legacy SystemC-style `sc_time_stamp()` hook for $finish/$stop/
// $error diagnostics. The SC-200 harnesses (VerilatorFPGABus, FpgaDiagFatVerilatorTestSuite)
// keep their own picosecond time bases and never advance VerilatedContext time, so the hook
// reports 0. (It must not query VerilatedContext::time(): that legacy path calls back into
// sc_time_stamp() and would recurse.)
#include "verilated.h"

double sc_time_stamp() {
    return 0.0;
}
