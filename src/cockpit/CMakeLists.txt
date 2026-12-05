# CMakeLists.txt for Cockpit Module (MVVM + Frontend Service Layer)
project(SurgicalCockpit CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(surgical_cockpit STATIC
    services/viewport_sync_service.cpp
    services/margin_edit_service.cpp
    services/safety_monitor_service.cpp
    services/surgical_workflow_service.cpp
    services/auth_and_worklist_service.cpp
    services/ai_margin_service.cpp
    viewmodels/cockpit_viewmodels.cpp
)

target_include_directories(surgical_cockpit PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/services
    ${CMAKE_CURRENT_SOURCE_DIR}/viewmodels
    ${CMAKE_CURRENT_SOURCE_DIR}/../safety/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../engine/renderer/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../ai/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../ai/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../engine/oct_reconstruction/core
    ${CMAKE_CURRENT_SOURCE_DIR}/../hal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../clinical_core/include
)

target_link_libraries(surgical_cockpit PUBLIC
    surgical_safety
    surgical_renderer
    surgical_ai
    surgical_clinical
)

# Standalone Interactive Application Executable
add_executable(surgical_cockpit_cli main.cpp)
target_link_libraries(surgical_cockpit_cli PRIVATE
    surgical_cockpit
    surgical_safety
    surgical_renderer
    surgical_ai
    surgical_hal
)

# Native macOS Desktop GUI Application (Qt 6 / QML MVVM)
find_package(Qt6 COMPONENTS Core Gui Quick Qml QuickControls2 QUIET)
if(Qt6_FOUND)
    message(STATUS "Qt 6 found: ${Qt6_VERSION}. Enabling native macOS Cockpit GUI application.")
    set(CMAKE_AUTOMOC ON)
    set(CMAKE_AUTORCC ON)

    add_executable(surgical_cockpit_gui
        gui_main.cpp
        qml_viewmodels/qml_ai_margin_viewmodel.hpp
        qml_viewmodels/qml_ai_margin_viewmodel.cpp
        qml_viewmodels/qml_workflow_viewmodel.hpp
        qml_viewmodels/qml_workflow_viewmodel.cpp
        qml_viewmodels/qml_safety_viewmodel.hpp
        qml_viewmodels/qml_safety_viewmodel.cpp
    )

    target_compile_definitions(surgical_cockpit_gui PRIVATE
        SURGICAL_CORE_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    )

    target_include_directories(surgical_cockpit_gui PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/services
        ${CMAKE_CURRENT_SOURCE_DIR}/viewmodels
        ${CMAKE_CURRENT_SOURCE_DIR}/qml_viewmodels
        ${CMAKE_CURRENT_SOURCE_DIR}/../safety/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../hal/include
    )

    qt_add_qml_module(surgical_cockpit_gui
        URI SurgicalCockpit
        VERSION 1.0
        QML_FILES
            qml/Main.qml
            qml/BootScreen.qml
            qml/LoginScreen.qml
            qml/WorklistScreen.qml
            qml/PreflightScreen.qml
            qml/CockpitView.qml
            qml/AblationScreen.qml
            qml/SummaryScreen.qml
            qml/HeaderBar.qml
            qml/MPRQuadrantGrid.qml
            qml/MarginRadarClock.qml
            qml/ActionBar.qml
            qml/CockpitIcon.qml
    )

    target_link_libraries(surgical_cockpit_gui PRIVATE
        surgical_cockpit
        surgical_safety
        surgical_renderer
        surgical_ai
        surgical_hal
        Qt6::Core
        Qt6::Gui
        Qt6::Quick
        Qt6::Qml
        Qt6::QuickControls2
    )

    set_target_properties(surgical_cockpit_gui PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_BUNDLE_NAME "SurgicalCockpit"
        MACOSX_BUNDLE_GUI_IDENTIFIER "com.surgicalcore.cockpit"
        OUTPUT_NAME "SurgicalCockpit"
    )
else()
    message(WARNING "Qt 6 not found. Cockpit GUI target disabled.")
endif()

