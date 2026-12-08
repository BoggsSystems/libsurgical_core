#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>
#include <QQuickWindow>
#include <QDir>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTimer>
#include <arpa/inet.h>
#include <iostream>
#include <netdb.h>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

#include "cockpit_factory.hpp"
#include "safety_factory.hpp"
#include "core/iec62304_state_machine.hpp"
#include "encrypted_local_store.hpp"
#include "virtual_fpga_bus.hpp"
#include "mpr_slice_image_provider.hpp"
#include "qml_ai_margin_viewmodel.hpp"
#include "qml_workflow_viewmodel.hpp"
#include "qml_safety_viewmodel.hpp"

using namespace SurgicalCore::Cockpit;
using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

namespace {

bool http_request(
    const std::string& host,
    uint16_t port,
    const std::string& method,
    const std::string& path,
    const std::string& body,
    int& out_status,
    std::string& out_body) {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    const std::string port_str = std::to_string(port);
    if (::getaddrinfo(host.c_str(), port_str.c_str(), &hints, &res) != 0 || !res) {
        return false;
    }
    const int fd = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        ::freeaddrinfo(res);
        return false;
    }
    if (::connect(fd, res->ai_addr, res->ai_addrlen) < 0) {
        ::close(fd);
        ::freeaddrinfo(res);
        return false;
    }
    ::freeaddrinfo(res);

    std::ostringstream req;
    req << method << " " << path << " HTTP/1.1\r\n"
        << "Host: " << host << ":" << port << "\r\n"
        << "Content-Type: application/json\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Connection: close\r\n\r\n"
        << body;
    const std::string wire = req.str();
    ::send(fd, wire.data(), wire.size(), 0);

    std::string raw;
    char buf[4096];
    ssize_t n = 0;
    while ((n = ::recv(fd, buf, sizeof(buf), 0)) > 0) {
        raw.append(buf, static_cast<size_t>(n));
    }
    ::close(fd);

    const size_t hdr_end = raw.find("\r\n\r\n");
    if (hdr_end == std::string::npos) return false;
    const std::string status_line = raw.substr(0, raw.find("\r\n"));
    std::istringstream sl(status_line);
    std::string http_ver;
    sl >> http_ver >> out_status;
    out_body = raw.substr(hdr_end + 4);
    return true;
}

std::vector<uint8_t> hex_to_bytes(const std::string& hex) {
    std::vector<uint8_t> out;
    if (hex.size() % 2 != 0) return out;
    out.reserve(hex.size() / 2);
    for (size_t i = 0; i < hex.size(); i += 2) {
        out.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    }
    return out;
}

} // namespace

int main(int argc, char* argv[]) {
    // Configure high-DPI scaling for Retina and 4K surgical displays
    QGuiApplication::setOrganizationName("SurgicalCore");
    QGuiApplication::setOrganizationDomain("surgicalcore.medical");
    QGuiApplication::setApplicationName("SurgicalCockpit");
    QQuickStyle::setStyle("Basic");

    QGuiApplication app(argc, argv);

    // 1. Initialize Virtual Hardware & Safety State Machine
    auto fpga_bus = std::make_shared<VirtualFPGABus>();
    auto sm = SafetyFactory::create_state_machine(fpga_bus);
    auto watchdog = SafetyFactory::create_motion_watchdog();

    TrackingPose baseline{};
    baseline.timestamp_ns = 1'000'000ULL;
    baseline.z_mm = 150.0f;
    baseline.confidence = 1.0f;
    {
        MotionLimits init_limits = watchdog->get_limits();
        init_limits.enable_active_tracking_compensation = true;
        init_limits.active_tracking_capture_mm = 0.250f;
        init_limits.tracking_slew_rate_mm_s = 1.20f;
        init_limits.tracking_servo_gain = 0.94f;
        watchdog->configure_limits(init_limits);
    }
    watchdog->set_reference_pose(baseline);

    // 2. Instantiate Cockpit MVVM + Service Layer Bundle
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    // 3. Instantiate Qt QML ViewModels & wire live hardware/safety handles
    QmlWorkflowViewModel workflow_vm(cockpit.workflow_service, cockpit.worklist_service, cockpit.auth_service);
    QmlSafetyViewModel safety_vm(cockpit.safety_service);
    QmlAIMarginViewModel ai_margin_vm(cockpit.ai_margin_service);

    safety_vm.attachHardware(fpga_bus, sm, watchdog);
    workflow_vm.attachStateMachine(sm, [&safety_vm]() {
        safety_vm.notifySafetyStateChanged();
    });

    // 4. Set up QQmlApplicationEngine & Live 3D MPR Texture Provider (CPURenderer-backed)
    QQmlApplicationEngine engine;
    auto* mpr_provider = new MprSliceImageProvider("oct_laser_microablation");
    engine.addImageProvider(QStringLiteral("mpr"), mpr_provider);

    fpga_bus->write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM, 150U);
    fpga_bus->write_reg32(FPGARegisters::REG_MIN_SDF_UM, 10000U);

    workflow_vm.setOnProfileApplied([mpr_provider, fpga_bus, watchdog, &safety_vm](
        const QString& prof_id,
        float safety_floor_um,
        float watchdog_trip_um) {
        mpr_provider->setActiveProfile(prof_id.toStdString());
        if (safety_floor_um > 0.0f) {
            fpga_bus->write_reg32(FPGARegisters::REG_SAFETY_FLOOR_UM,
                                  static_cast<uint32_t>(safety_floor_um));
        }
        if (watchdog_trip_um > 0.0f) {
            fpga_bus->write_reg32(FPGARegisters::REG_MOTION_LIMIT_UM,
                                  static_cast<uint32_t>(watchdog_trip_um));
            MotionLimits lim = watchdog->get_limits();
            lim.max_displacement_mm = watchdog_trip_um * 1e-3f;
            watchdog->configure_limits(lim);
        }
        safety_vm.notifySafetyStateChanged();
    });

    QObject::connect(&engine, &QQmlApplicationEngine::warnings, [](const QList<QQmlError>& warnings) {
        for (const auto& w : warnings) {
            std::cerr << "[QML Warning] " << w.toString().toStdString() << std::endl;
        }
    });

    // Expose ViewModels as Context Properties
    engine.rootContext()->setContextProperty("workflowVM", &workflow_vm);
    engine.rootContext()->setContextProperty("safetyVM", &safety_vm);
    engine.rootContext()->setContextProperty("aiMarginVM", &ai_margin_vm);

    // Add import path for QML files
    QString qmlDir = QDir(app.applicationDirPath()).filePath("../../../src/cockpit/qml");
    if (QDir(qmlDir).exists()) {
        engine.addImportPath(qmlDir);
    }
    engine.addImportPath(":/");

    // Load Main QML
    engine.loadFromModule("SurgicalCockpit", "Main");

    if (engine.rootObjects().isEmpty()) {
        const QUrl qrcUrl(QStringLiteral("qrc:/qt/qml/SurgicalCockpit/qml/Main.qml"));
        engine.load(qrcUrl);
    }

    if (engine.rootObjects().isEmpty()) {
        // Fallback to local source path if running directly in build tree
        QString localMain = QStringLiteral(SURGICAL_CORE_SOURCE_DIR "/src/cockpit/qml/Main.qml");
        engine.load(QUrl::fromLocalFile(localMain));
    }

    if (engine.rootObjects().isEmpty()) {
        std::cerr << "[GUI Error] Failed to load Main.qml from both QRC and local filesystem." << std::endl;
        return -1;
    }

    // Explicitly show, raise, and activate window on macOS
    for (auto* obj : engine.rootObjects()) {
        if (auto* win = qobject_cast<QQuickWindow*>(obj)) {
            win->show();
            win->raise();
            win->requestActivate();
            std::cout << "[GUI Window] Title: '" << win->title().toStdString() 
                      << "' isVisible: " << win->isVisible() 
                      << " geometry: " << win->x() << "," << win->y() << " " << win->width() << "x" << win->height() << std::endl;
        } else {
            std::cout << "[GUI Object] Root object is not QQuickWindow: " << obj->metaObject()->className() << std::endl;
        }
    }

    std::cout << "[GUI] SurgicalCore Cockpit GUI successfully launched on macOS with "
              << engine.rootObjects().size() << " root window(s)." << std::endl;

    // Optional plug-and-play Biomed Workstation registration, SCES cache & ECDSA packet sync
    std::string biomed_host = "127.0.0.1";
    uint16_t biomed_port = 8443;
    std::string cart_id = "CART-01";
    bool enable_biomed_sync = false;
    bool require_provisioning = false;
    bool clear_cache = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--biomed-url" && i + 1 < argc) {
            enable_biomed_sync = true;
            require_provisioning = true;
            std::string url = argv[++i];
            const size_t scheme = url.find("://");
            if (scheme != std::string::npos) url = url.substr(scheme + 3);
            const size_t colon = url.find(':');
            if (colon != std::string::npos) {
                biomed_host = url.substr(0, colon);
                biomed_port = static_cast<uint16_t>(std::stoi(url.substr(colon + 1)));
            } else if (!url.empty()) {
                biomed_host = url;
            }
        } else if (arg == "--cart-id" && i + 1 < argc) {
            cart_id = argv[++i];
        } else if (arg == "--require-provisioning") {
            require_provisioning = true;
        } else if (arg == "--clear-cache") {
            clear_cache = true;
        }
    }

    auto local_store = std::make_shared<SurgicalCore::AdminPortal::EncryptedLocalStore>();
    if (clear_cache) {
        local_store->clear_indication_packet(cart_id);
    }

    auto registered = std::make_shared<bool>(false);
    auto active_sha = std::make_shared<std::string>();

    auto verify_and_apply_packet = [&, sm, watchdog, active_sha](const std::string& pkt_raw, bool from_cache) -> bool {
        const auto pkt_doc = QJsonDocument::fromJson(QByteArray::fromStdString(pkt_raw));
        if (!pkt_doc.isObject()) return false;
        const auto obj = pkt_doc.object();

        SurgeonAuthorization auth{};
        auth.surgeon_id = obj.value("cart_id").toString().toStdString();
        auth.plan_hash_sha256 = obj.value("payload_sha256_hex").toString().toStdString();
        const QString ts_str = obj.value("issued_timestamp_ns_str").toString();
        if (!ts_str.isEmpty()) {
            auth.timestamp_ns = static_cast<uint64_t>(ts_str.toULongLong());
        } else {
            auth.timestamp_ns = static_cast<uint64_t>(obj.value("issued_timestamp_ns").toVariant().toULongLong());
        }
        auth.cryptographic_signature = hex_to_bytes(obj.value("signature_hex").toString().toStdString());
        const std::string pub_pem = obj.value("signer_public_key_pem").toString().toStdString();

        if (!IEC62304StateMachine::verify_authorization_signature(auth, pub_pem)) {
            std::cerr << "[CartSync] ECDSA signature verification FAILED — rejecting packet!\n";
            workflow_vm.updateBiomedProgress(true, true, true, QStringLiteral("PACKET REJECTED — ECDSA SIGNATURE MISMATCH"));
            return false;
        }

        const auto payload = obj.value("payload").toObject();
        const QString ind_id = payload.value("indication_id").toString();
        const QString title = payload.value("display_name").toString();
        const QString badge = payload.value("badge").toString();
        const auto safety_obj = payload.value("safety_ablation").toObject();
        const auto hw_obj = payload.value("hardware_interlocks").toObject();
        const auto clin_obj = payload.value("clinical_coding").toObject();

        const float trip_um = static_cast<float>(safety_obj.value("motion_watchdog_trip_um").toDouble(100.0));
        const float max_pulse_nj = static_cast<float>(safety_obj.value("max_pulse_energy_nj").toDouble(250.0));
        const float cushion_um = static_cast<float>(safety_obj.value("stromal_cushion_um").toDouble(150.0));
        const QString sku = hw_obj.value("handpiece_sku").toString(QStringLiteral("SC-MUX-UNIVERSAL-V1"));
        const QString body_part = clin_obj.value("dicom_body_part").toString(QStringLiteral("MULTIMODAL"));
        const QString snomed_proc = clin_obj.value("snomed_procedure").toString(QStringLiteral("387713003"));

        MotionLimits limits = watchdog->get_limits();
        limits.max_displacement_mm = trip_um * 1e-3f;
        const double capture_um = safety_obj.value("active_tracking_capture_um").toDouble(250.0);
        limits.enable_active_tracking_compensation = true;
        limits.active_tracking_capture_mm = static_cast<float>(capture_um * 1e-3);
        limits.tracking_slew_rate_mm_s = 1.20f;
        limits.tracking_servo_gain = 0.94f;
        watchdog->configure_limits(limits);

        *active_sha = auth.plan_hash_sha256;
        sm->set_provisioned(true);
        safety_vm.notifySafetyStateChanged();

        workflow_vm.setPacketMetadata(
            QString::fromStdString(auth.plan_hash_sha256),
            sku,
            max_pulse_nj,
            cushion_um,
            body_part,
            snomed_proc);

        (void)workflow_vm.applyProvisionedProfileJson(QString::fromStdString(pkt_raw));
        workflow_vm.applyIndicationProfile(
            ind_id,
            title.isEmpty() ? workflow_vm.indicationTitle() : title,
            badge.isEmpty() ? workflow_vm.indicationBadge() : badge,
            QStringLiteral("PROVISIONED: %1 (%2 | WATCHDOG %3 um)")
                .arg(ind_id.toUpper())
                .arg(from_cache ? "CACHED SCES" : "ECDSA VERIFIED")
                .arg(trip_um),
            !from_cache);
        if (from_cache) {
            workflow_vm.navigateTo(QStringLiteral("BOOT"));
        }
        std::cout << "[CartSync] Applied signed profile '" << ind_id.toStdString()
                  << "' (Watchdog=" << trip_um << " um, source="
                  << (from_cache ? "SCES cache" : "Biomed Workstation") << ")\n";
        return true;
    };

    if (require_provisioning) {
        sm->set_provisioned(false);
        workflow_vm.setCommissionedState(
            local_store->is_commissioned(cart_id),
            [local_store, cart_id]() {
                local_store->save_commissioned_state(cart_id, true);
            });
        workflow_vm.setRequireProvisioning(true);
        std::string cached_pkt;
        if (local_store->load_indication_packet(cart_id, cached_pkt)) {
            verify_and_apply_packet(cached_pkt, true);
        }
    }

    if (enable_biomed_sync) {
        auto* sync_timer = new QTimer(&app);
        QObject::connect(sync_timer, &QTimer::timeout, [&, fpga_bus, sm, local_store, registered, active_sha, verify_and_apply_packet, biomed_host, biomed_port, cart_id]() {
            const std::string state_str = surgical_state_to_string(sm->get_current_state());
            int status = 0;
            std::string resp;
            if (!*registered) {
                const uint32_t magic = fpga_bus->read_reg32(FPGARegisters::REG_FPGA_MAGIC_ID);
                const std::string magic_str = (magic == 0x53434F52u) ? "SCOR" : "UNKNOWN";
                std::ostringstream body;
                body << "{\"cart_id\":\"" << cart_id << "\","
                     << "\"room_name\":\"OR Suite 04 (Live Cart)\","
                     << "\"fpga_magic\":\"" << magic_str << "\","
                     << "\"firmware_version\":\"v1.0.0\","
                     << "\"surgical_state\":\"" << state_str << "\","
                     << "\"active_packet_sha256\":\"" << *active_sha << "\"}";
                if (http_request(biomed_host, biomed_port, "POST", "/api/v1/carts/register", body.str(), status, resp) && status == 200) {
                    *registered = true;
                    workflow_vm.updateBiomedProgress(true, false, false, QStringLiteral("REGISTERED — AWAITING BIOMED WIZARD"));
                    std::cout << "[CartSync] Registered " << cart_id << " with Biomed Workstation (FPGA=" << magic_str << ")\n";
                }
                return;
            }

            std::ostringstream hb_body;
            hb_body << "{\"cart_id\":\"" << cart_id << "\","
                    << "\"surgical_state\":\"" << state_str << "\","
                    << "\"active_packet_sha256\":\"" << *active_sha << "\"}";
            if (!http_request(biomed_host, biomed_port, "POST", "/api/v1/carts/heartbeat", hb_body.str(), status, resp) || status != 200) {
                if (status == 404) *registered = false;
                return;
            }
            const auto hb_doc = QJsonDocument::fromJson(QByteArray::fromStdString(resp));
            if (!hb_doc.isObject()) {
                return;
            }
            const auto hb_obj = hb_doc.object();
            const bool galvo_ok = hb_obj.value("galvo_calibrated").toBool();
            const bool power_ok = hb_obj.value("power_calibrated").toBool();
            const QString stage = hb_obj.value("provisioning_stage").toString();
            const QString pending_ind = hb_obj.value("pending_indication").toString();

            QString stage_label = stage;
            if (stage == "REGISTERED") stage_label = QStringLiteral("REGISTERED — AWAITING BIOMED LOGIN");
            else if (stage == "WIZARD_CONNECTED") stage_label = QStringLiteral("WIZARD STEP 1 — CART SELECTED");
            else if (stage == "CALIBRATION_ACTIVE") stage_label = QStringLiteral("WIZARD STEP 2 — CALIBRATION BENCH READY");
            else if (stage == "CALIBRATING_GALVO") stage_label = QStringLiteral("CALIBRATING XY2-100 GALVO...");
            else if (stage == "GALVO_CALIBRATED") stage_label = QStringLiteral("GALVO PASSED — RUN OPTICAL POWER");
            else if (stage == "CALIBRATING_POWER") stage_label = QStringLiteral("TESTING OPTICAL POWER...");
            else if (stage == "POWER_CALIBRATED") stage_label = QStringLiteral("CALIBRATION COMPLETE — SELECT INDICATION");
            else if (stage == "INDICATION_SELECTED") stage_label = QStringLiteral("STAGED PROFILE: %1").arg(pending_ind.toUpper());
            else if (stage == "SIGNING_READY") stage_label = QStringLiteral("AWAITING ECDSA P-256 SIGNATURE...");
            else if (stage == "PROVISIONED" || stage == "AUDIT_VERIFIED") {
                stage_label = workflow_vm.isProvisioned()
                    ? QStringLiteral("ECDSA VERIFIED & INITIALIZED")
                    : QStringLiteral("PULLING & VERIFYING ECDSA PACKET...");
            }

            workflow_vm.updateBiomedProgress(true, galvo_ok, power_ok, stage_label);

            if (!hb_obj.value("sync_required").toBool()) {
                return;
            }
            if (sm->get_current_state() != SurgicalState::STANDBY) {
                return;
            }

            std::string pkt_raw;
            if (!http_request(biomed_host, biomed_port, "GET", "/api/v1/carts/packet?cart_id=" + cart_id, "", status, pkt_raw) || status != 200) {
                return;
            }
            if (verify_and_apply_packet(pkt_raw, false)) {
                local_store->save_indication_packet(cart_id, pkt_raw);
                workflow_vm.updateBiomedProgress(true, galvo_ok, power_ok, QStringLiteral("ECDSA VERIFIED & INITIALIZED"));
            }
        });
        sync_timer->start(750);
    }

    return app.exec();
}
