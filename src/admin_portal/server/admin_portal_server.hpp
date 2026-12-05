#pragma once

#include "enterprise_interfaces.hpp"
#include <string>
#include <memory>
#include <functional>

namespace SurgicalCore::AdminPortal {

struct HTTPRequest {
    std::string method{"GET"};
    std::string path{"/"};
    std::string authorization_header;
    std::string body;
};

struct HTTPResponse {
    int status_code{200};
    std::string content_type{"application/json"};
    std::string body;
};

class AdminPortalServer {
public:
    AdminPortalServer(
        std::shared_ptr<IEnterpriseRBACManager> rbac_mgr,
        std::shared_ptr<IBiomedicalCalibrator> calibrator,
        std::shared_ptr<IFDAAuditLogger> audit_logger,
        std::shared_ptr<IDICOMSpoolManager> spool_mgr,
        std::shared_ptr<IFlightRecorder> flight_recorder);
    ~AdminPortalServer() = default;

    // Dispatches HTTP request to internal route handlers
    [[nodiscard]] HTTPResponse handle_request(const HTTPRequest& req);

private:
    std::shared_ptr<IEnterpriseRBACManager> rbac_mgr_;
    std::shared_ptr<IBiomedicalCalibrator> calibrator_;
    std::shared_ptr<IFDAAuditLogger> audit_logger_;
    std::shared_ptr<IDICOMSpoolManager> spool_mgr_;
    std::shared_ptr<IFlightRecorder> flight_recorder_;

    HTTPResponse handle_login(const HTTPRequest& req);
    HTTPResponse handle_users(const HTTPRequest& req);
    HTTPResponse handle_calibrate(const HTTPRequest& req);
    HTTPResponse handle_audit_export(const HTTPRequest& req);
    HTTPResponse handle_flight_recorder_dump(const HTTPRequest& req);

    // AI Simulation & Training Studio Endpoints
    HTTPResponse handle_studio_generate_phantom(const HTTPRequest& req);
    HTTPResponse handle_studio_batch_generate(const HTTPRequest& req);
    HTTPResponse handle_studio_training_status(const HTTPRequest& req);
    HTTPResponse handle_studio_export_weights(const HTTPRequest& req);
    HTTPResponse handle_studio_static(const HTTPRequest& req);
};

} // namespace SurgicalCore::AdminPortal
