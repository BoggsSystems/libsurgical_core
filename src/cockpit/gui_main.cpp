#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>
#include <QQuickWindow>
#include <QDir>
#include <iostream>

#include "cockpit_factory.hpp"
#include "safety_factory.hpp"
#include "virtual_fpga_bus.hpp"
#include "qml_ai_margin_viewmodel.hpp"
#include "qml_workflow_viewmodel.hpp"
#include "qml_safety_viewmodel.hpp"

using namespace SurgicalCore::Cockpit;
using namespace SurgicalCore::Safety;
using namespace SurgicalCore::HAL;

int main(int argc, char* argv[]) {
    // Configure high-DPI scaling for Retina and 4K surgical displays
    QGuiApplication::setOrganizationName("SurgicalCore");
    QGuiApplication::setOrganizationDomain("smartmohs.medical");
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
    watchdog->set_reference_pose(baseline);

    // 2. Instantiate Cockpit MVVM + Service Layer Bundle
    auto cockpit = CockpitFactory::create_cockpit(sm, watchdog);

    // 3. Instantiate Qt QML ViewModels
    QmlWorkflowViewModel workflow_vm(cockpit.workflow_service, cockpit.worklist_service, cockpit.auth_service);
    QmlSafetyViewModel safety_vm(cockpit.safety_service);
    QmlAIMarginViewModel ai_margin_vm(cockpit.ai_margin_service);

    // 4. Set up QQmlApplicationEngine
    QQmlApplicationEngine engine;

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
    return app.exec();
}
