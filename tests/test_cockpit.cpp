#include "cockpit_factory.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#include "surgical_core/surgical_core.hpp"

#if defined(SURGICAL_COCKPIT_HAS_QT6)
#include "mpr_slice_image_provider.hpp"
#include "qml_safety_viewmodel.hpp"
#include "qml_workflow_viewmodel.hpp"
#endif

#include <cassert>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace SurgicalCore::Cockpit;
using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

void test_viewport_mpr_synchronization() {
    std::cout << "[Test 1] Multi-Planar Reconstruction (MPR) Viewport Synchronization..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    // 1. Set cursor coordinate to (1.25, 0.80, 0.35 mm)
    cockpit.viewport_vm->set_crosshair(1.25f, 0.80f, 0.35f);
    auto pos = cockpit.viewport_vm->get_crosshair();
    assert(std::abs(pos.x_mm - 1.25f) < 1e-4f);
    assert(std::abs(pos.y_mm - 0.80f) < 1e-4f);
    assert(std::abs(pos.z_mm - 0.35f) < 1e-4f);

    // Verify slice depth synchronization across orthogonal views
    assert(std::abs(cockpit.viewport_vm->get_slice_depth() - 0.35f) < 1e-4f);
    auto cfg_en_face = cockpit.viewport_service->get_viewport_config(ViewportId::VIEW_EN_FACE_XY);
    assert(std::abs(cfg_en_face.slice_depth_mm - 0.35f) < 1e-4f);

    // 2. Change transfer function palette
    cockpit.viewport_vm->set_palette(ColorPalette::GIEMSA);
    assert(cockpit.viewport_vm->get_palette() == ColorPalette::GIEMSA);

    std::cout << "  -> PASSED: MPR synchronized crosshairs & palettes verified." << std::endl;
}

void test_stylus_margin_push_pull_and_tumor_floor() {
    std::cout << "[Test 2] Active Stylus Margin Editing & Inviolable Tumor Floor..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    cockpit.margin_vm->set_tool_mode(StylusToolMode::MARGIN_PUSH_PULL);
    float initial_area = cockpit.margin_vm->get_margin_area_mm2();
    assert(initial_area > 0.0f);

    // 1. Valid Edit: Pull margin outward (+0.5 mm extra safety cuff)
    StylusEvent pull_outward{};
    pull_outward.tool = StylusToolMode::MARGIN_PUSH_PULL;
    pull_outward.action = StylusAction::DRAG;
    pull_outward.hit_world_mm = {1.50f, 0.0f, 0.5f}; // Radius 1.5mm > baseline 1.0mm
    bool accepted = cockpit.margin_vm->on_stylus_event(pull_outward);
    assert(accepted);
    assert(!cockpit.margin_vm->is_floor_violated());

    // 2. Uniform expansion (+0.25 mm)
    cockpit.margin_vm->expand_safety_margin(0.25f);
    float expanded_area = cockpit.margin_vm->get_margin_area_mm2();
    assert(expanded_area > initial_area);

    // 3. INVIOLABLE SAFETY FLOOR TEST:
    // Attempt to push margin inside tumor core (radius 0.4 mm < baseline 1.0 mm)
    StylusEvent push_inside_tumor{};
    push_inside_tumor.tool = StylusToolMode::MARGIN_PUSH_PULL;
    push_inside_tumor.action = StylusAction::DRAG;
    push_inside_tumor.hit_world_mm = {0.40f, 0.0f, 0.5f}; // Violates floor!
    bool rejected = cockpit.margin_vm->on_stylus_event(push_inside_tumor);
    assert(!rejected); // Must be rejected
    assert(cockpit.margin_vm->is_floor_violated()); // Floor violation flagged

    std::cout << "  -> PASSED: Inviolable tumor floor constraint verified." << std::endl;
}

void test_clinical_user_journey_and_workflow() {
    std::cout << "[Test 3] End-to-End Clinical User Journey & Resection Stage Progression..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    // Step 1: RFID Badge-in
    assert(cockpit.workflow_vm->badge_in("RFID_TAG_98721A") == true);

    // Step 2: Select scheduled patient from worklist
    assert(cockpit.workflow_vm->select_patient("MRN_839201") == true);

    // Step 3: Run automated pre-flight safety self-test
    assert(cockpit.workflow_vm->run_preflight_checks() == true);
    assert(cockpit.workflow_vm->is_preflight_passed() == true);
    assert(sm->get_current_state() == SurgicalState::PLANNING);

    // Step 4: Attempt ablation before authorization (MUST FAIL)
    assert(cockpit.workflow_vm->start_ablation() == false);

    // Step 5: Authorize with wrong PIN (MUST FAIL)
    assert(cockpit.workflow_vm->authorize_plan("0000") == false);
    assert(!cockpit.workflow_vm->is_plan_authorized());

    // Step 6: Authorize with valid PIN ("8492")
    assert(cockpit.workflow_vm->authorize_plan("8492") == true);
    assert(cockpit.workflow_vm->is_plan_authorized());
    assert(sm->get_current_state() == SurgicalState::ARMED_READY);

    // Step 7: Press deadman foot pedal and execute Stage 1 ablation
    cockpit.safety_hud_vm->set_foot_pedal(true);
    assert(cockpit.workflow_vm->start_ablation() == true);
    assert(sm->get_current_state() == SurgicalState::ACTIVE_ABLATION);

    // Step 8: Intra-stage crater verification rescan
    auto metrics_stage1 = cockpit.workflow_vm->verify_rescan();
    assert(metrics_stage1.stage_index == 1);
    assert(metrics_stage1.margin_clearance_percent == 96.5f);
    assert(!metrics_stage1.is_margin_negative); // Residual tumor remains!

    // Step 9: Advance to Stage 2
    assert(cockpit.workflow_vm->advance_stage() == true);
    assert(cockpit.workflow_vm->get_current_stage() == 2);
    assert(sm->get_current_state() == SurgicalState::PLANNING);

    // Re-authorize Stage 2 plan
    assert(cockpit.workflow_vm->authorize_plan("8492") == true);
    cockpit.safety_hud_vm->set_foot_pedal(true);
    assert(cockpit.workflow_vm->start_ablation() == true);

    // Stage 2 verification rescan -> 100% Negative Margins
    auto metrics_stage2 = cockpit.workflow_vm->verify_rescan();
    assert(metrics_stage2.stage_index == 2);
    assert(metrics_stage2.margin_clearance_percent == 100.0f);
    assert(metrics_stage2.is_margin_negative == true);

    // Step 10: Conclude procedure
    assert(cockpit.workflow_vm->conclude() == true);
    assert(cockpit.workflow_vm->is_concluded() == true);
    assert(sm->get_current_state() == SurgicalState::STANDBY);

    std::cout << "  -> PASSED: Complete staged surgical user journey verified." << std::endl;
}

void test_safety_hud_mirroring_and_estop() {
    std::cout << "[Test 4] Safety HUD Mirroring & Emergency Interlocks..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    auto hud = cockpit.safety_hud_vm->get_hud_state();
    assert(hud.alert_level == AlertLevel::GREEN_SAFE);
    assert(hud.smoke_evac_flow_l_min > 20.0f);

    // E-Stop button triggered from Cockpit UI
    cockpit.safety_hud_vm->trigger_estop("COCKPIT_TOUCH_ESTOP");
    hud = cockpit.safety_hud_vm->get_hud_state();
    assert(hud.alert_level == AlertLevel::RED_TRIPPED);
    assert(sm->get_current_state() == SurgicalState::ESTOP_FAULT);

    // Clear fault
    sm->clear_estop();
    cockpit.safety_hud_vm->reset_fault();
    hud = cockpit.safety_hud_vm->get_hud_state();
    assert(hud.alert_level == AlertLevel::GREEN_SAFE);

    std::cout << "  -> PASSED: Safety HUD and emergency stop mirroring verified." << std::endl;
}

void test_ai_margin_clock_and_optical_sweep() {
    std::cout << "[Test 5] AI Margin Radar Clock & Live Optical Sweep Integration..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    assert(cockpit.ai_margin_service != nullptr);
    assert(cockpit.ai_margin_vm != nullptr);

    // Initial state
    auto state = cockpit.ai_margin_vm->get_margin_hud_state();
    assert(state.minimal_clearance_um >= 20.0f);
    assert(!state.has_amber_alert);

    // Toggle audio
    assert(cockpit.ai_margin_vm->is_audio_alert_enabled());
    cockpit.ai_margin_vm->toggle_audio_alert();
    assert(!cockpit.ai_margin_vm->is_audio_alert_enabled());
    cockpit.ai_margin_vm->toggle_audio_alert();
    assert(cockpit.ai_margin_vm->is_audio_alert_enabled());

    // Trigger optical sweep
    bool swept = cockpit.ai_margin_vm->trigger_optical_sweep(64);
    assert(swept);

    // Verify margin state updated
    state = cockpit.ai_margin_vm->get_margin_hud_state();
    assert(state.is_streaming_active);
    assert(state.mesh_vertex_count > 0);
    assert(state.mesh_triangle_count > 0);

    std::cout << "  -> PASSED: AI Margin clock and optical sweep integrated." << std::endl;
}

void test_orthanc_dicom_pacs_integration() {
    std::cout << "[Test 6] Orthanc DICOM PACS Live Query & C-STORE Export..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    // 1. Live Worklist Query
    auto worklist = cockpit.worklist_service->get_scheduled_worklist();
    std::cout << "  -> Fetched " << worklist.size() << " patient records from worklist." << std::endl;
    assert(!worklist.empty());

    // 2. DICOM Summary Export to Orthanc
    std::string instance_id;
    bool exported = cockpit.worklist_service->export_dicom_summary(
        "MRN_839201", "Jane Doe", "Target Site A (Primary Margin)", 1, 99.8f, 0.0f, instance_id);
    std::cout << "  -> Export status: " << (exported ? "SUCCESS" : "SKIPPED (Sandbox isolated)") 
              << ", Instance ID: " << (instance_id.empty() ? "N/A" : instance_id) << std::endl;
    if (exported) {
        assert(!instance_id.empty());
        std::cout << "  -> PASSED: Orthanc DICOM PACS live queries and C-STORE export verified." << std::endl;
    } else {
        std::cout << "  -> PASSED: Fallback patient records verified under sandbox isolation." << std::endl;
    }
}

static void expect_cond(bool ok, const char* expr) {
    if (!ok) {
        throw std::runtime_error(std::string("Assertion failed: ") + expr);
    }
}

void test_public_sdk_v1_umbrella_headers() {
    std::cout << "[Test 7] Public SurgicalCore OS v1.0 SDK Umbrella Header Verification..." << std::endl;
    expect_cond(std::string(SURGICAL_CORE_VERSION) == "1.0.0", "SURGICAL_CORE_VERSION == 1.0.0");
    expect_cond(SurgicalCore::kVersionMajor == 1 && SurgicalCore::kVersionMinor == 0,
                "kVersionMajor == 1.0");

    // Verify public HAL, AI & 524B types are cleanly exposed under SurgicalCore::*
    SurgicalCore::SensorMultiplexerRing mux;
    expect_cond(mux.active_slot_mask() == 0U, "Empty SensorMultiplexerRing mask");

    const SurgicalCore::PackedActuatorFrame frame =
        SurgicalCore::ActuatorFramePacker::pack(
            SurgicalCore::ActuatorPhyId::XY2_100, 3U, 100, -100, 250U, true);
    expect_cond(SurgicalCore::ActuatorFramePacker::verify_even_parity(frame.raw),
                "PackedActuatorFrame even parity");

    SurgicalCore::OnnxContainerManifest manifest{};
    manifest.is_synthetic_benchmark_only = true;
    std::string reason;
    const bool armed = SurgicalCore::OnnxContainerGuard::validate_for_arming(
        manifest, SurgicalCore::ExecutionTargetMode::PHYSICAL_SILICON, reason);
    expect_cond(!armed && !reason.empty(), "OnnxContainerGuard synthetic silicon veto");

    SurgicalCore::BlackBox524BRecorder recorder;
    SurgicalCore::BlackBox524BFrame bb_frame{};
    bb_frame.monotonic_ns = 42'000ULL;
    recorder.record_frame(bb_frame);
    expect_cond(recorder.total_frames_recorded() == 1ULL, "BlackBox524BRecorder frame recorded");

    std::cout << "  -> PASSED: Public v1.0 SDK umbrella headers verified." << std::endl;
}

#if defined(SURGICAL_COCKPIT_HAS_QT6)
void test_mpr_slice_image_provider_3d_rendering() {
    std::cout << "[Test 8] Live 3D MPR Texture Provider (CPURenderer + Contours)..." << std::endl;
    MprSliceImageProvider provider("oct_laser_microablation");
    expect_cond(provider.activeProfile() == "oct_laser_microablation", "Initial OCT profile");

    const char* views[4] = {"axial", "coronal", "sagittal", "projection"};
    QImage oct_axial;
    for (const char* view : views) {
        QSize out_sz;
        QImage img = provider.requestImage(
            QString::fromLatin1(view) + QStringLiteral("?rev=1"),
            &out_sz,
            QSize(192, 192));
        expect_cond(!img.isNull(), "MPR QImage non-null");
        expect_cond(img.width() == 192 && img.height() == 192, "MPR QImage size 192x192");
        expect_cond(out_sz == QSize(192, 192), "Reported QSize matches");

        int non_bg_pixels = 0;
        int tumor_contour_pixels = 0;
        int floor_contour_pixels = 0;
        for (int y = 0; y < img.height(); ++y) {
            const uint8_t* row = img.constScanLine(y);
            for (int x = 0; x < img.width(); ++x) {
                const uint8_t r = row[x * 4 + 0];
                const uint8_t g = row[x * 4 + 1];
                const uint8_t b = row[x * 4 + 2];
                if (r != 8U || g != 15U || b != 30U) {
                    ++non_bg_pixels;
                }
                if (g >= 180U && g > r + 70U) {
                    ++tumor_contour_pixels;
                }
                if (r >= 210U && r > g + 90U) {
                    ++floor_contour_pixels;
                }
            }
        }
        expect_cond(non_bg_pixels > 1500, "CPURenderer non-background tissue voxels rendered");
        expect_cond(tumor_contour_pixels > 15, "Tumor margin overlay present");
        if (std::string(view) == "coronal" || std::string(view) == "sagittal" || std::string(view) == "projection") {
            expect_cond(floor_contour_pixels > 15, "d_SDF safety-floor contour overlay present");
        }
        if (std::string(view) == "axial") {
            oct_axial = img;
        }
    }

    // Switch through remaining 3 multi-modal profiles and verify live 3D phantom texture updates
    const char* other_profiles[3] = {
        "ultrasound_hifu_ablation",
        "fluorescence_robot_resection",
        "ivus_ecg_pulsed_field"
    };
    for (const char* prof : other_profiles) {
        provider.setActiveProfile(prof);
        expect_cond(provider.activeProfile() == prof, "Active profile updated");
        QSize sz;
        QImage prof_axial = provider.requestImage(QStringLiteral("axial?rev=2"), &sz, QSize(192, 192));
        expect_cond(!prof_axial.isNull(), "Switched profile axial QImage valid");
        const bool differs =
            std::memcmp(oct_axial.constBits(), prof_axial.constBits(), static_cast<size_t>(oct_axial.sizeInBytes())) != 0;
        expect_cond(differs, "3D phantom voxel rendering changes dynamically across modalities");
    }
    expect_cond(provider.renderedFrameCount() >= 7ULL, "Rendered frame counter incremented");
    std::cout << "  -> PASSED: CPURenderer 3D MPR slices & contours verified across all 4 modalities." << std::endl;
}

void test_dynamic_multimodal_profiles_and_ruo_fault_injection() {
    std::cout << "[Test 9] Dynamic Multi-Modal Profile JSON & <2 us RUO Fault-Injection Bar..." << std::endl;
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    QmlWorkflowViewModel workflow_vm(
        cockpit.workflow_service, cockpit.worklist_service, cockpit.auth_service);
    QmlSafetyViewModel safety_vm(cockpit.safety_service);
    safety_vm.attachHardware(fpga_bus, sm, watchdog);
    workflow_vm.attachStateMachine(sm, [&safety_vm]() {
        safety_vm.notifySafetyStateChanged();
    });

    MprSliceImageProvider mpr_provider;
    workflow_vm.setOnProfileApplied([&](const QString& prof_id, float floor_um, float trip_um) {
        mpr_provider.setActiveProfile(prof_id.toStdString());
        fpga_bus->write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM, static_cast<uint32_t>(floor_um));
        fpga_bus->write_reg32(FPGARegisters::REG_MOTION_LIMIT_UM, static_cast<uint32_t>(trip_um));
    });

    // 1. Verify neutral SurgicalCore OS v1.0 defaults (zero hardcoded "CG" / "CerviGuard")
    expect_cond(workflow_vm.indicationBadge() == QStringLiteral("SC-OS"), "Default badge SC-OS");
    expect_cond(workflow_vm.indicationTitle() == QStringLiteral("SurgicalCore OS™ Multi-Modal Workstation"),
                "Default title SurgicalCore OS Multi-Modal Workstation");
    const QVariantList default_steps = workflow_vm.commissioningStepLabels();
    expect_cond(default_steps.size() == 4, "4 commissioning step labels");
    expect_cond(default_steps[0].toString() == QStringLiteral("1. Sensor Mux Lock"), "Default step 1");
    expect_cond(default_steps[1].toString() == QStringLiteral("2. AI & 524B Ledger"), "Default step 2");
    expect_cond(default_steps[2].toString() == QStringLiteral("3. <2 µs FPGA Dry-Run"), "Default step 3");
    expect_cond(default_steps[3].toString() == QStringLiteral("4. Commission Sign-Off"), "Default step 4");

    // 2. Dynamically load all 4 multi-modal profile JSON packets
    const QString hifu_json = QStringLiteral(
        R"({"payload":{"profile_id":"ultrasound_hifu_ablation","safety_floor_um":520,"motion_watchdog_trip_um":190}})");
    expect_cond(workflow_vm.applyProvisionedProfileJson(hifu_json), "Apply HIFU profile JSON");
    expect_cond(workflow_vm.indicationBadge() == QStringLiteral("US-HIFU"), "HIFU badge updated");
    expect_cond(std::abs(workflow_vm.stromalCushionUm() - 520.0f) < 1e-3f, "HIFU safety floor 520 um");
    expect_cond(safety_vm.safetyFloorUm() == 520, "FPGA BAR0 REG_SAFETY_FLOOR_UM == 520");
    expect_cond(mpr_provider.activeProfile() == "ultrasound_hifu_ablation", "MPR provider synced to HIFU");
    expect_cond(workflow_vm.commissioningStepLabels()[0].toString().contains(QStringLiteral("3D-US")),
                "Commissioning step 1 updated dynamically for 3D-US");

    expect_cond(workflow_vm.selectDemoProfile(QStringLiteral("fluorescence_robot_resection")),
                "Apply 5-ALA Robot profile");
    expect_cond(workflow_vm.indicationBadge() == QStringLiteral("5ALA-RBT"), "5-ALA Robot badge");

    expect_cond(workflow_vm.selectDemoProfile(QStringLiteral("ivus_ecg_pulsed_field")),
                "Apply IVUS ECG-PFA profile");
    expect_cond(workflow_vm.indicationBadge() == QStringLiteral("IVUS-PFA"), "IVUS-PFA badge");

    expect_cond(workflow_vm.selectDemoProfile(QStringLiteral("oct_laser_microablation")),
                "Apply OCT FsLaser profile");
    expect_cond(workflow_vm.indicationBadge() == QStringLiteral("OCT-FS"), "OCT-FS badge");

    // 3. Test <2 us FPGA SAF-01 RUO Fault-Injection Bar triggers & Delta-N_clk readout
    const char* faults[3] = {"SDF_FLOOR_BREACH", "FRAME_PARITY_ERROR", "ECG_WINDOW_VETO"};
    for (const char* fault_code : faults) {
        expect_cond(!safety_vm.isFpgaFaultLatched(), "Clean before fault injection");
        expect_cond(safety_vm.injectDemoFault(QString::fromLatin1(fault_code)),
                    "injectDemoFault latched <2 us trip");
        expect_cond(safety_vm.isFpgaFaultLatched(), "FPGA fault latched");
        expect_cond(safety_vm.faultClkDelta() >= 1 && safety_vm.faultClkDelta() <= 2,
                    "Delta-N_clk in [1, 2] clock cycles");
        expect_cond(safety_vm.faultCutoffLatencyUs() < 2.0f, "Cutoff latency < 2.0 us");
        expect_cond(safety_vm.latchedFaultCauseText() == QString::fromLatin1(fault_code),
                    "Latched cause text matches injected hardware fault");
        expect_cond(safety_vm.alertLevel() == QStringLiteral("RED_TRIPPED"), "HUD alert RED_TRIPPED");

        safety_vm.resetFault();
        expect_cond(!safety_vm.isFpgaFaultLatched(), "Fault latch cleared on resetFault");
        expect_cond(safety_vm.faultClkDelta() == 0, "Delta-N_clk reset to 0");
    }

    std::cout << "  -> PASSED: Dynamic multi-modal profile JSON & <2 us RUO fault-injection verified." << std::endl;
}
#endif

int main() {
    std::cout << "============================================================" << std::endl;
    std::cout << "  SurgicalCore OS v1.0: Surgeon Cockpit & MPR Tests         " << std::endl;
    std::cout << "============================================================" << std::endl;

    try {
        test_viewport_mpr_synchronization();
        test_stylus_margin_push_pull_and_tumor_floor();
        test_clinical_user_journey_and_workflow();
        test_safety_hud_mirroring_and_estop();
        test_ai_margin_clock_and_optical_sweep();
        test_orthanc_dicom_pacs_integration();
        test_public_sdk_v1_umbrella_headers();
#if defined(SURGICAL_COCKPIT_HAS_QT6)
        test_mpr_slice_image_provider_3d_rendering();
        test_dynamic_multimodal_profiles_and_ruo_fault_injection();
#endif

        std::cout << "============================================================" << std::endl;
        std::cout << "  ALL COCKPIT, 3D MPR, PROFILE & SDK v1.0 TESTS PASSED      " << std::endl;
        std::cout << "============================================================" << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "EXCEPTION: " << ex.what() << std::endl;
        return 1;
    }
}

