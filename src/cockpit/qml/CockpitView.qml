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

        // Live TLS 1.3 mTLS :8443 & Apple M2 Hardware GPU Status Banner
        Rectangle {
            id: mtlsGpuBanner
            Layout.fillWidth: true
            height: 32
            radius: 6
            color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed)
                   ? "#052e2b"
                   : "#0b192c"
            border.color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed)
                          ? "#14b8a6"
                          : "#0284c7"
            border.width: 1

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 14
                anchors.rightMargin: 14
                spacing: 10

                Rectangle {
                    width: 8
                    height: 8
                    radius: 4
                    color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed)
                           ? "#2dd4bf"
                           : ((root.workflowViewModel && root.workflowViewModel.mtlsListening)
                              ? "#38bdf8"
                              : "#64748b")
                }

                Text {
                    Layout.fillWidth: true
                    elide: Text.ElideRight
                    text: root.workflowViewModel
                          ? root.workflowViewModel.mtlsGpuBannerText
                          : "TLS 1.3 mTLS :8443 | CN: Awaiting Workstation | OCT-FS | Safety Floor: 350 µm | STANDBY | Apple M2 GPU"
                    font.pixelSize: 11
                    font.bold: true
                    font.family: "Menlo"
                    color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed)
                           ? "#5eead4"
                           : "#7dd3fc"
                }

                Rectangle {
                    visible: root.workflowViewModel && root.workflowViewModel.onnxModelSha256.length >= 12
                    radius: 4
                    color: "#0f172a"
                    border.color: "#334155"
                    border.width: 1
                    implicitHeight: 20
                    implicitWidth: onnxBadgeText.implicitWidth + 12

                    Text {
                        id: onnxBadgeText
                        anchors.centerIn: parent
                        text: root.workflowViewModel
                              ? ("ONNX SHA-256: " + root.workflowViewModel.onnxModelSha256.slice(0, 12) + "…")
                              : ""
                        font.pixelSize: 10
                        font.family: "Menlo"
                        color: "#94a3b8"
                    }
                }
            }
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
