#include "admin_portal_factory.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#include <iostream>
#include <cassert>

using namespace SurgicalCore::AdminPortal;
using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

void test_studio_api_endpoints() {
    std::cout << "[TEST] Simulation & Training Studio REST API Endpoints...\n";

    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto bundle = AdminPortalFactory::create_bundle(fpga_bus, sm);
    auto& server = *bundle.server;

    // 1. Test POST /api/v1/studio/generate_phantom
    {
        HTTPRequest req;
        req.method = "POST";
        req.path = "/api/v1/studio/generate_phantom";

        auto res = server.handle_request(req);
        assert(res.status_code == 200);
        assert(res.content_type == "application/json");
        assert(res.body.find("\"status\": \"SUCCESS\"") != std::string::npos);
        assert(res.body.find("\"tumor_type\": \"TARGET_PATHOLOGY\"") != std::string::npos);
        assert(res.body.find("\"vertex_count\"") != std::string::npos);
        assert(res.body.find("\"triangle_count\"") != std::string::npos);

        std::cout << "       -> POST /api/v1/studio/generate_phantom: 200 OK\n";
    }

    // 2. Test POST /api/v1/studio/batch_generate
    {
        HTTPRequest req;
        req.method = "POST";
        req.path = "/api/v1/studio/batch_generate";

        auto res = server.handle_request(req);
        assert(res.status_code == 200);
        assert(res.body.find("\"status\": \"QUEUED\"") != std::string::npos);
        assert(res.body.find("\"batch_size\": 5000") != std::string::npos);

        std::cout << "       -> POST /api/v1/studio/batch_generate: 200 OK\n";
    }

    // 3. Test GET /api/v1/studio/training_status
    {
        HTTPRequest req;
        req.method = "GET";
        req.path = "/api/v1/studio/training_status";

        auto res = server.handle_request(req);
        assert(res.status_code == 200);
        assert(res.body.find("\"val_dice\"") != std::string::npos);

        std::cout << "       -> GET /api/v1/studio/training_status: 200 OK\n";
    }

    // 4. Test POST /api/v1/studio/export_weights
    {
        HTTPRequest req;
        req.method = "POST";
        req.path = "/api/v1/studio/export_weights";

        auto res = server.handle_request(req);
        assert(res.status_code == 200);
        assert(res.body.find("\"onnx_path\": \"models/swinunetr_margin_v1.onnx\"") != std::string::npos);
        assert(res.body.find("\"engine_path\": \"models/swinunetr_margin_v1.engine\"") != std::string::npos);

        std::cout << "       -> POST /api/v1/studio/export_weights: 200 OK\n";
    }

    // 5. Test GET /studio static serve
    {
        HTTPRequest req;
        req.method = "GET";
        req.path = "/studio";

        auto res = server.handle_request(req);
        assert(res.status_code == 200);
        assert(res.content_type == "text/html");
        assert(res.body.find("SurgicalCore AI Studio") != std::string::npos);

        std::cout << "       -> GET /studio static page: 200 OK\n";
    }

    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "====================================================\n";
    std::cout << "   SIMULATION & TRAINING STUDIO API TEST SUITE      \n";
    std::cout << "====================================================\n";

    test_studio_api_endpoints();

    std::cout << "\n[ALL TESTS PASSED]\n";
    return 0;
}
