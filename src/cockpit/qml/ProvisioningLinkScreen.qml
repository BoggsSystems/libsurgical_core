import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    Component.onCompleted: {
        if (safetyViewModel) safetyViewModel.runHardwarePost();
    }

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 860)
        spacing: 24

        // Factory Unprovisioned Header
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 16
            Rectangle {
                width: 68; height: 56; radius: 12
                color: "#1e293b"
                border.color: "#f59e0b"
                border.width: 2
                Text {
                    anchors.centerIn: parent
                    text: workflowViewModel ? workflowViewModel.indicationBadge : "SC-OS"
                    font.pixelSize: 16
                    font.bold: true
                    color: "#f59e0b"
                }
            }
            Column {
                Text {
                    text: "SURGICALCORE OS™ — MULTI-MODAL PROVISIONING LINK MODE"
                    font.pixelSize: 20
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.5
                }
                Text {
                    text: "WORKSTATION UNINITIALIZED • CONNECT BIOMED WORKSTATION OR SELECT RUO PROFILE PACKET"
                    font.pixelSize: 11
                    font.bold: true
                    color: "#f59e0b"
                }
            }
        }

        // Minimal Hardware Identity Banner
        Rectangle {
            Layout.fillWidth: true
            height: 76
            color: "#0f172a"
            radius: 10
            border.color: "#334155"
            border.width: 1

            RowLayout {
                anchors.fill: parent
                anchors.margins: 20
                spacing: 20

                CockpitIcon {
                    name: (safetyViewModel && safetyViewModel.fpgaMagicVerified) ? "check" : "dot"
                    color: (safetyViewModel && safetyViewModel.fpgaMagicVerified) ? "#10b981" : "#f59e0b"
                    size: 18
                }
                Column {
                    Text {
                        text: "LOW-LEVEL BUS IDENTITY: " +
                              (safetyViewModel ? (safetyViewModel.fpgaMagicString + " | Firmware " + safetyViewModel.firmwareVersionString) : "PROBING...")
                        color: "#f8fafc"
                        font.bold: true
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                    Text {
                        text: "Safety Shutter: " + (safetyViewModel ? safetyViewModel.shutterStateText : "DROPPED_SAFE") +
                              " • Laser & Clinical Modules Locked Until ECDSA Provisioning Completes"
                        color: "#94a3b8"
                        font.pixelSize: 12
                    }
                }
            }
        }

        // Live Biomed Provisioning Progress Card
        Rectangle {
            Layout.fillWidth: true
            height: 260
            color: "#0f172a"
            radius: 12
            border.color: "#0284c7"
            border.width: 1

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 26
                spacing: 16

                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "LIVE BIOMED WORKSTATION PROVISIONING TELEMETRY"
                        font.pixelSize: 12
                        font.bold: true
                        color: "#38bdf8"
                        font.letterSpacing: 1.5
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: workflowViewModel ? workflowViewModel.biomedStageLabel : "SEARCHING..."
                        font.pixelSize: 12
                        font.bold: true
                        color: "#f59e0b"
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: (workflowViewModel && workflowViewModel.biomedConnected) ? "check" : "dot"
                        color: (workflowViewModel && workflowViewModel.biomedConnected) ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: (workflowViewModel && workflowViewModel.biomedConnected)
                              ? "1. Biomed Control-Plane Link: REGISTERED & HEARTBEAT ACTIVE"
                              : "1. Biomed Control-Plane Link: WAITING FOR WORKSTATION SERVER..."
                        color: (workflowViewModel && workflowViewModel.biomedConnected) ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: (workflowViewModel && workflowViewModel.biomedGalvoPassed) ? "check" : "dot"
                        color: (workflowViewModel && workflowViewModel.biomedGalvoPassed) ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: (workflowViewModel && workflowViewModel.biomedGalvoPassed)
                              ? "2. XY2-100 Galvo Step Calibration: PASSED (< 200 µs SETTLING)"
                              : "2. XY2-100 Galvo Step Calibration: AWAITING TECHNICIAN EXECUTION"
                        color: (workflowViewModel && workflowViewModel.biomedGalvoPassed) ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: (workflowViewModel && workflowViewModel.biomedPowerPassed) ? "check" : "dot"
                        color: (workflowViewModel && workflowViewModel.biomedPowerPassed) ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: (workflowViewModel && workflowViewModel.biomedPowerPassed)
                              ? "3. Sub-Cavitation Optical Power Test: PASSED (NOMINAL)"
                              : "3. Sub-Cavitation Optical Power Test: AWAITING TECHNICIAN EXECUTION"
                        color: (workflowViewModel && workflowViewModel.biomedPowerPassed) ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: "dot"
                        color: "#f59e0b"
                        size: 16
                    }
                    Text {
                        text: "4. Signed Indication Packet (ECDSA P-256): AWAITING BIOMED STEP 4 SIGN & PUSH"
                        color: "#94a3b8"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }
            }
        }

        Rectangle {
            Layout.alignment: Qt.AlignHCenter
            width: 520; height: 48; radius: 8
            color: "#1e293b"
            border.color: "#334155"
            Text {
                anchors.centerIn: parent
                text: "BOOT LOCKED — " + (workflowViewModel ? workflowViewModel.biomedStageLabel : "AWAITING PROVISIONING")
                color: "#f59e0b"
                font.bold: true
                font.pixelSize: 13
                font.letterSpacing: 1
            }
        }
    }
}
