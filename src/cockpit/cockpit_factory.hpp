#pragma once

#include "cockpit_types.hpp"
#include "cockpit_services.hpp"
#include "cockpit_viewmodels.hpp"
#include "viewport_sync_service.hpp"
#include "margin_edit_service.hpp"
#include "safety_monitor_service.hpp"
#include "surgical_workflow_service.hpp"
#include "auth_and_worklist_service.hpp"
#include "ai_margin_service.hpp"
#include "vulkan_renderer.hpp"

#include <memory>

namespace SurgicalCore::Cockpit {

struct CockpitBundle {
    // Services
    std::shared_ptr<IViewportSyncService> viewport_service;
    std::shared_ptr<IMarginEditService> margin_service;
    std::shared_ptr<ISafetyMonitorService> safety_service;
    std::shared_ptr<ISurgicalWorkflowService> workflow_service;
    std::shared_ptr<IPatientWorklistService> worklist_service;
    std::shared_ptr<ICryptographicAuthService> auth_service;
    std::shared_ptr<IAIMarginService> ai_margin_service;

    // Optional GPU Renderer & Embedded :8443 mTLS Profile Server
    std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer;
    std::shared_ptr<IMtlsProfileServer> mtls_server;

    // ViewModels
    std::shared_ptr<ViewportViewModel> viewport_vm;
    std::shared_ptr<MarginEditorViewModel> margin_vm;
    std::shared_ptr<SafetyHUDViewModel> safety_hud_vm;
    std::shared_ptr<SurgicalWorkflowViewModel> workflow_vm;
    std::shared_ptr<AIMarginHUDViewModel> ai_margin_vm;
};

class CockpitFactory {
public:
    static CockpitBundle create_cockpit(
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine,
        std::shared_ptr<SurgicalCore::Safety::IMotionWatchdog> watchdog,
        std::shared_ptr<IMtlsProfileServer> mtls_server = nullptr,
        std::shared_ptr<SurgicalCore::Renderer::VulkanRenderer> renderer = nullptr) {

        CockpitBundle bundle{};
        bundle.viewport_service = std::make_shared<ViewportSyncService>();
        bundle.margin_service = std::make_shared<MarginEditService>();
        bundle.safety_service = std::make_shared<SafetyMonitorService>(state_machine, watchdog);

        auto wf_service = std::make_shared<SurgicalWorkflowService>(state_machine);
        if (!renderer) {
            renderer = std::make_shared<SurgicalCore::Renderer::VulkanRenderer>();
        }
        wf_service->attach_renderer(renderer);
        wf_service->attach_viewport_service(bundle.viewport_service);
        if (mtls_server) {
            wf_service->attach_mtls_server(mtls_server);
        }

        bundle.workflow_service = wf_service;
        bundle.renderer = std::move(renderer);
        bundle.mtls_server = std::move(mtls_server);
        bundle.worklist_service = std::make_shared<PatientWorklistService>();
        bundle.auth_service = std::make_shared<CryptographicAuthService>();
        bundle.ai_margin_service = std::make_shared<AIMarginService>();

        bundle.viewport_vm = std::make_shared<ViewportViewModel>(bundle.viewport_service);
        bundle.margin_vm = std::make_shared<MarginEditorViewModel>(bundle.margin_service);
        bundle.safety_hud_vm = std::make_shared<SafetyHUDViewModel>(bundle.safety_service);
        bundle.workflow_vm = std::make_shared<SurgicalWorkflowViewModel>(
            bundle.workflow_service, bundle.worklist_service, bundle.auth_service);
        bundle.ai_margin_vm = std::make_shared<AIMarginHUDViewModel>(bundle.ai_margin_service);

        return bundle;
    }
};

} // namespace SurgicalCore::Cockpit
