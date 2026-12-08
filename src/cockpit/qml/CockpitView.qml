import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
    property var aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 12
        spacing: 12

        // Top Medical Header Bar
        HeaderBar {
            Layout.fillWidth: true
            workflowViewModel: root.workflowViewModel
            safetyViewModel: root.safetyViewModel
        }

        // Compact RUO Multi-Modal Profile & <2 us FPGA Fault-Injection Bar
        RuoControlBar {
            Layout.fillWidth: true
            workflowViewModel: root.workflowViewModel
            safetyViewModel: root.safetyViewModel
        }

        // Main Center Stage: 4-Quadrant MPR Viewports + 12-Sector Margin Radar Clock
        SplitView {
            id: mainSplitView
            Layout.fillWidth: true
            Layout.fillHeight: true
            orientation: Qt.Horizontal

            handle: Rectangle {
                implicitWidth: 8
                color: SplitHandle.pressed ? "#0284c7" : (SplitHandle.hovered ? "#38bdf8" : "#0f172a")
                Rectangle {
                    anchors.centerIn: parent
                    width: 2
                    height: 48
                    radius: 1
                    color: SplitHandle.pressed ? "#ffffff" : (SplitHandle.hovered ? "#e0f2fe" : "#334155")
                }
            }

            // Left / Center: 4-Quadrant Viewports (3D Mesh + En Face + XZ Deep + YZ Lateral)
            MPRQuadrantGrid {
                id: mprQuadrantGrid
                SplitView.fillWidth: true
                SplitView.fillHeight: true
                SplitView.preferredWidth: 980
                SplitView.minimumWidth: 520
                aiViewModel: root.aiMarginViewModel
                safetyViewModel: root.safetyViewModel
                workflowViewModel: root.workflowViewModel
            }

            // Right: 12-Sector Radial Margin Radar Clock & Real-time AI Margin Telemetry
            MarginRadarClock {
                id: radarClock
                SplitView.fillHeight: true
                SplitView.preferredWidth: 540
                SplitView.minimumWidth: 380
                aiViewModel: root.aiMarginViewModel
            }
        }

        // Bottom Action Bar
        ActionBar {
            Layout.fillWidth: true
            workflowViewModel: root.workflowViewModel
            safetyViewModel: root.safetyViewModel
            aiMarginViewModel: root.aiMarginViewModel
        }
    }
}
