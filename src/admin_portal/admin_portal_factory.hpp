#pragma once

#include "enterprise_types.hpp"
#include "enterprise_interfaces.hpp"
#include "encrypted_local_store.hpp"
#include "fda_audit_logger.hpp"
#include "dicom_spool_manager.hpp"
#include "flight_recorder.hpp"
#include "enterprise_gateways.hpp"
#include "admin_portal_server.hpp"

#include <memory>

namespace SurgicalCore::AdminPortal {

struct AdminPortalBundle {
    std::shared_ptr<IEncryptedLocalStore> local_store;
    std::shared_ptr<IFDAAuditLogger> audit_logger;
    std::shared_ptr<IDICOMSpoolManager> spool_manager;
    std::shared_ptr<IFlightRecorder> flight_recorder;
    std::shared_ptr<IEnterpriseRBACManager> rbac_manager;
    std::shared_ptr<IBiomedicalCalibrator> calibrator;
    std::shared_ptr<IHospitalEnterpriseGateway> hospital_gateway;
    std::shared_ptr<AdminPortalServer> server;
};

class AdminPortalFactory {
public:
    static AdminPortalBundle create_bundle(
        std::shared_ptr<SurgicalCore::HAL::IFPGABus> fpga_bus,
        std::shared_ptr<SurgicalCore::Safety::IIEC62304StateMachine> state_machine) {
        
        AdminPortalBundle bundle{};
        bundle.local_store = std::make_shared<EncryptedLocalStore>();
        bundle.audit_logger = std::make_shared<FDAAuditLogger>();
        bundle.spool_manager = std::make_shared<DICOMSpoolManager>();
        bundle.flight_recorder = std::make_shared<FlightRecorder>();

        bundle.rbac_manager = std::make_shared<EnterpriseRBACManager>(bundle.local_store);
        bundle.calibrator = std::make_shared<BiomedicalCalibrator>(
            fpga_bus, state_machine, bundle.local_store);
        bundle.hospital_gateway = std::make_shared<HospitalEnterpriseGateway>();

        bundle.server = std::make_shared<AdminPortalServer>(
            bundle.rbac_manager,
            bundle.calibrator,
            bundle.audit_logger,
            bundle.spool_manager,
            bundle.flight_recorder
        );

        return bundle;
    }
};

} // namespace SurgicalCore::AdminPortal
