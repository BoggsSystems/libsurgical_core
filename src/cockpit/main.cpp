#include "cockpit_factory.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#include "virtual_framegrabber.hpp"
#include "virtual_stereo_camera.hpp"

#include <iostream>
#include <iomanip>
#include <string>
#include <chrono>
#include <thread>
#include <csignal>
#include <atomic>

using namespace SurgicalCore::Cockpit;
using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

namespace {
    std::atomic<bool> g_running{true};
    void signal_handler(int) {
        g_running.store(false, std::memory_order_relaxed);
    }
}

void print_header(const CockpitBundle& cockpit) {
    auto hud = cockpit.safety_hud_vm->get_hud_state();
    auto patient = cockpit.workflow_service->get_active_patient();
    auto surgeon = cockpit.workflow_service->get_active_surgeon();
    uint32_t stage = cockpit.workflow_vm->get_current_stage();

    std::cout << "\033[2J\033[H"; // Clear screen and move to top
    std::cout << "================================================================================\n";
    std::cout << "  SURGICAL CORE WORKSTATION - 4K SURGEON COCKPIT RUNTIME\n";
    std::cout << "  [System Status: " << hud.state_text << "]  [Alert: " 
              << (hud.alert_level == AlertLevel::GREEN_SAFE ? "\033[32mGREEN SAFE\033[0m" : 
                  (hud.alert_level == AlertLevel::YELLOW_WARNING ? "\033[33mYELLOW WARNING\033[0m" : "\033[31mRED TRIPPED\033[0m"))
              << "]  [Laser: " << (hud.is_laser_firing ? "\033[31mFIRING (ACTIVE)\033[0m" : (hud.is_laser_armed ? "\033[33mARMED\033[0m" : "DISABLED")) << "]\n";
    std::cout << "================================================================================\n";
    std::cout << "  Surgeon: " << (surgeon.display_name.empty() ? "(Not Authenticated)" : surgeon.display_name)
              << " | Role: " << surgeon.role << "\n";
    std::cout << "  Patient: " << (patient.full_name.empty() ? "(None Selected)" : patient.full_name)
              << " [" << patient.patient_id << "] | Site: " << patient.anatomical_location << "\n";
    std::cout << "  Diagnosis: " << patient.presumptive_diagnosis << " | Current Stage: " << stage << "\n";
    std::cout << "--------------------------------------------------------------------------------\n";
}

void print_mpr_viewports(const CockpitBundle& cockpit) {
    auto pos = cockpit.viewport_vm->get_crosshair();
    auto depth = cockpit.viewport_vm->get_slice_depth();
    auto area = cockpit.margin_vm->get_margin_area_mm2();
    bool floor_violated = cockpit.margin_vm->is_floor_violated();

    std::cout << "  [MULTI-PLANAR RECONSTRUCTION (MPR) VIEWPORTS]\n";
    std::cout << "  ┌─────────────────────────────────┬─────────────────────────────────┐\n";
    std::cout << "  │ 1. 3D Raymarched SVO (Persp)    │ 2. En Face Optical Cut (XY)     │\n";
    std::cout << "  │    Digital H&E Staining: ON     │    Depth: " << std::fixed << std::setprecision(3) << depth << " mm               │\n";
    std::cout << "  │    Cursor: (" << pos.x_mm << ", " << pos.y_mm << ", " << pos.z_mm << ") mm │    Margin Area: " << std::setprecision(2) << area << " mm²        │\n";
    std::cout << "  ├─────────────────────────────────┼─────────────────────────────────┤\n";
    std::cout << "  │ 3. Cross-Section B-Scan (XZ)    │ 4. Cross-Section B-Scan (YZ)    │\n";
    std::cout << "  │    Deep Reticular Margin Cut    │    Lateral Margin Boundaries    │\n";
    std::cout << "  │    Tumor Floor: " << (floor_violated ? "\033[31mVIOLATION BLOCKED\033[0m" : "\033[32mPROTECTED\033[0m") << "         │    Digital Cryosection: ACTIVE  │\n";
    std::cout << "  └─────────────────────────────────┴─────────────────────────────────┘\n";
    std::cout << "--------------------------------------------------------------------------------\n";
}

void print_telemetry_hud(const CockpitBundle& cockpit) {
    auto hud = cockpit.safety_hud_vm->get_hud_state();
    auto metrics = cockpit.workflow_vm->get_metrics();

    std::cout << "  [SURGICAL TELEMETRY & CLEARANCE METRICS]\n";
    std::cout << "  • Watchdog Displacement: " << std::fixed << std::setprecision(1) << hud.watchdog_displacement_um << " µm (Limit: 100.0 µm)\n";
    std::cout << "  • Deadman Foot Pedal:    " << (hud.is_foot_pedal_pressed ? "\033[32mDEPRESSED (ENGAGED)\033[0m" : "RELEASED") << "\n";
    std::cout << "  • Smoke Evacuation Flow: " << std::setprecision(1) << hud.smoke_evac_flow_l_min << " L/min (Nominal >= 20.0 L/min)\n";
    std::cout << "  • Margin Clearance:      " << std::setprecision(1) << metrics.margin_clearance_percent << "% " 
              << (metrics.is_margin_negative ? "\033[32m[100% CLEAR - NEGATIVE MARGINS]\033[0m" : "\033[33m[RESIDUAL TUMOR DETECTED]\033[0m") << "\n";
    std::cout << "  • Residual Tumor Volume: " << std::setprecision(3) << metrics.residual_tumor_volume_mm3 << " mm³\n";
    std::cout << "--------------------------------------------------------------------------------\n";
}

void print_ai_margin_clock(const CockpitBundle& cockpit) {
    if (!cockpit.ai_margin_vm) return;
    auto ai_hud = cockpit.ai_margin_vm->get_margin_hud_state();

    std::cout << "  [LIVE 3D AI MARGIN RADAR CLOCK & AMBER ALERT STATUS]\n";

    auto get_sym = [&](int hour) -> std::string {
        int idx = hour - 1;
        float dist = ai_hud.sector_clearance_um[idx];
        if (ai_hud.sector_amber_warning[idx] || dist <= 20.0f) {
            return "\033[1;33m[⚠ " + std::to_string(static_cast<int>(dist)) + "µm]\033[0m";
        }
        return "\033[32m[● " + std::to_string(static_cast<int>(dist)) + "µm]\033[0m";
    };

    std::cout << "                  12:00 (Sup) " << get_sym(12) << "\n";
    std::cout << "          11:00 " << get_sym(11) << "        1:00 " << get_sym(1) << "\n";
    std::cout << "       10:00 " << get_sym(10) << "              2:00 " << get_sym(2) << "\n";
    std::cout << "    9:00 (Med) " << get_sym(9) << "          3:00 (Lat) " << get_sym(3) << "\n";
    std::cout << "        8:00 " << get_sym(8) << "              4:00 " << get_sym(4) << "\n";
    std::cout << "          7:00 " << get_sym(7) << "        5:00 " << get_sym(5) << "\n";
    std::cout << "                   6:00 (Inf/Deep) " << get_sym(6) << "\n";
    std::cout << "  ──────────────────────────────────────────────────────────────────────────────\n";

    if (ai_hud.has_amber_alert) {
        std::cout << "  \033[43;30m ALERT \033[0m \033[1;33m" << ai_hud.last_alert_summary << "\033[0m\n";
    } else {
        std::cout << "  \033[42;30m CLEAR \033[0m \033[32m" << ai_hud.last_alert_summary << "\033[0m\n";
    }

    std::cout << "  • AI Marching Cubes Mesh: " << ai_hud.mesh_vertex_count << " Vertices, " 
              << ai_hud.mesh_triangle_count << " Triangles | Latency: " 
              << std::fixed << std::setprecision(2) << ai_hud.ai_inference_latency_ms << " ms\n";
    std::cout << "  • Audio Alert Cues:       " << (ai_hud.audio_alert_enabled ? "\033[32mENABLED (440-880 Hz)\033[0m" : "MUTED")
              << " | Pipeline Mode: " << (ai_hud.is_streaming_active ? "\033[32mONLINE STREAMING\033[0m" : "STANDBY") << "\n";
    std::cout << "================================================================================\n";
}

void print_menu() {
    std::cout << "  COMMAND ACTIONS:\n";
    std::cout << "   [1] Tap RFID Badge (Dr. Sarah Lin)    [2] Select Patient Worklist (Jane Doe)\n";
    std::cout << "   [3] Run Automated Pre-Flight Checks   [4] Move MPR Crosshair Cursor\n";
    std::cout << "   [5] Active Stylus: Expand Margin Cuff [6] Active Stylus: Push Inward (Floor Test)\n";
    std::cout << "   [7] Cryptographic Authorize Plan      [8] Depress Foot Pedal & Fire Laser\n";
    std::cout << "   [9] Crater Rescan & Margin Verify     [0] Advance Stage / Conclude Procedure\n";
    std::cout << "   [s] Trigger Live AI Optical Sweep     [a] Toggle Audio Alert Cue\n";
    std::cout << "   [e] Trigger Emergency Stop (E-Stop)   [r] Reset Interlocks\n";
    std::cout << "   [q] Quit Standalone Cockpit\n";
    std::cout << "--------------------------------------------------------------------------------\n";
    std::cout << "  Select action > " << std::flush;
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // Initialize Virtual Hardware & Safety State Machine
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();

    // Baseline reference pose
    TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000ULL;
    baseline.z_mm = 150.0f;
    baseline.confidence = 1.0f;
    watchdog->set_reference_pose(baseline);

    // Instantiate Cockpit MVVM + Service Layer Bundle
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    // Auto-badge in default surgeon and load patient if requested or run interactively
    std::string input;
    while (g_running.load(std::memory_order_relaxed)) {
        print_header(cockpit);
        print_mpr_viewports(cockpit);
        print_telemetry_hud(cockpit);
        print_ai_margin_clock(cockpit);
        print_menu();

        if (!(std::cin >> input)) {
            break;
        }

        if (input == "q" || input == "Q") {
            break;
        } else if (input == "1") {
            cockpit.workflow_vm->badge_in("RFID_TAG_98721A");
        } else if (input == "2") {
            cockpit.workflow_vm->select_patient("MRN_839201");
        } else if (input == "3") {
            cockpit.workflow_vm->run_preflight_checks();
        } else if (input == "4") {
            auto cur = cockpit.viewport_vm->get_crosshair();
            cockpit.viewport_vm->set_crosshair(cur.x_mm + 0.25f, cur.y_mm + 0.15f, cur.z_mm + 0.10f);
        } else if (input == "5") {
            cockpit.margin_vm->expand_safety_margin(0.50f); // Add 0.5 mm cuff
        } else if (input == "6") {
            // Test pushing inward past floor
            StylusEvent ev{};
            ev.tool = StylusToolMode::MARGIN_PUSH_PULL;
            ev.action = StylusAction::DRAG;
            ev.hit_world_mm = {0.20f, 0.0f, 0.5f}; // Closer than 1.0mm floor
            cockpit.margin_vm->on_stylus_event(ev);
        } else if (input == "7") {
            cockpit.workflow_vm->authorize_plan("8492");
        } else if (input == "8") {
            cockpit.safety_hud_vm->set_foot_pedal(true);
            if (cockpit.workflow_vm->start_ablation()) {
                print_header(cockpit);
                print_mpr_viewports(cockpit);
                print_telemetry_hud(cockpit);
                print_ai_margin_clock(cockpit);
                std::cout << "\n  \033[31m[FIRING]\033[0m Streaming 20 kHz XY2-100 galvo trajectory across tumor margin...\n";
                std::this_thread::sleep_for(std::chrono::milliseconds(1200));
                cockpit.safety_hud_vm->set_foot_pedal(false);
            }
        } else if (input == "9") {
            cockpit.workflow_vm->verify_rescan();
        } else if (input == "0") {
            auto metrics = cockpit.workflow_vm->get_metrics();
            if (metrics.is_margin_negative) {
                cockpit.workflow_vm->conclude();
            } else {
                cockpit.workflow_vm->advance_stage();
            }
        } else if (input == "s" || input == "S") {
            if (cockpit.ai_margin_vm) {
                cockpit.ai_margin_vm->trigger_optical_sweep(64);
            }
        } else if (input == "a" || input == "A") {
            if (cockpit.ai_margin_vm) {
                cockpit.ai_margin_vm->toggle_audio_alert();
            }
        } else if (input == "e" || input == "E") {
            cockpit.safety_hud_vm->trigger_estop("PHYSICAL_MUSHROOM_BUTTON");
        } else if (input == "r" || input == "R") {
            sm->clear_estop();
            cockpit.safety_hud_vm->reset_fault();
        }
    }

    std::cout << "\nShutting down Surgeon Cockpit safely... Laser Shutter DROPPED_SAFE.\n";
    return 0;
}
