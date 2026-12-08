import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    property bool fpgaOk: safetyViewModel ? safetyViewModel.fpgaMagicVerified : false
    property bool estopOk: safetyViewModel ? safetyViewModel.estopClosedOk : false
    property bool postChecksOk: fpgaOk && estopOk

    Component.onCompleted: {
        if (safetyViewModel) safetyViewModel.runHardwarePost();
        if (workflowViewModel) workflowViewModel.runHardwareSelfTest();
    }

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 840)
        spacing: 24

        // Brand Banner
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 16
            Rectangle {
                width: 56; height: 56; radius: 12
                gradient: Gradient {
                    GradientStop { position: 0.0; color: "#0284c7" }
                    GradientStop { position: 1.0; color: "#0369a1" }
                }
                Text {
                    anchors.centerIn: parent
                    text: workflowViewModel ? workflowViewModel.indicationBadge : "SC"
                    font.pixelSize: 24
                    font.bold: true
                    color: "white"
                }
            }
            Column {
                Text {
                    text: workflowViewModel ? workflowViewModel.indicationTitle : "SURGICAL CORE WORKSTATION"
                    font.pixelSize: 22
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 2
                }
                Text {
                    text: "IEC 62304 CLASS C EMBEDDED SYSTEM - COLD BOOT & POWER-ON SELF-TEST (POST)"
                    font.pixelSize: 11
                    font.bold: true
                    color: "#38bdf8"
                }
            }
        }

        // Diagnostic Checklist Card
        Rectangle {
            Layout.fillWidth: true
            height: 310
            color: "#0f172a"
            radius: 12
            border.color: "#1e293b"
            border.width: 1

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 22
                spacing: 12

                Text {
                    text: "HARDWARE SUBSYSTEM INITIALIZATION & BUS ARBITRATION"
                    font.pixelSize: 12
                    font.bold: true
                    color: "#94a3b8"
                    font.letterSpacing: 1.5
                }

                // Check 1: FPGA PCIe BAR0 Magic & Firmware
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: root.fpgaOk ? "check" : "dot"
                        color: root.fpgaOk ? "#10b981" : "#ef4444"
                        size: 16
                    }
                    Text {
                        text: "FPGA PCIe BAR0 Bus (REG_MAGIC_ID): " +
                              (safetyViewModel ? (safetyViewModel.fpgaMagicString + " | Firmware " + safetyViewModel.firmwareVersionString) : "UNVERIFIED")
                        color: root.fpgaOk ? "#f8fafc" : "#fca5a5"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 2: Hardware E-Stop Loop
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: root.estopOk ? "check" : "dot"
                        color: root.estopOk ? "#10b981" : "#ef4444"
                        size: 16
                    }
                    Text {
                        text: "Hardware E-Stop Safety Loop (REG_ESTOP_STATE): " +
                              (root.estopOk ? "CLOSED_OK (CONTINUITY VERIFIED)" : "OPEN_FAULT (LATCHED)")
                        color: root.estopOk ? "#f8fafc" : "#fca5a5"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 3: Galvo FIFO & Scanhead
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: root.fpgaOk ? "check" : "dot"
                        color: root.fpgaOk ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "XY2-100 Galvo Hardware Command FIFO: " +
                              (safetyViewModel ? safetyViewModel.galvoFifoDepth : 0) + " Queued | Scanhead Zeroed"
                        color: root.fpgaOk ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 4: Stereo Watchdog (Live Limit from MotionWatchdog)
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: root.fpgaOk ? "check" : "dot"
                        color: root.fpgaOk ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "Optical Stereo Motion Watchdog: ACTIVE (Configured Trip Limit: " +
                              (safetyViewModel ? safetyViewModel.watchdogLimitUm.toFixed(1) : "100.0") + " µm)"
                        color: root.fpgaOk ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 5: Live Shutter Register & IEC 62304 State
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: root.postChecksOk ? "check" : "dot"
                        color: root.postChecksOk ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "Safety Shutter (REG_SHUTTER_STATE): " +
                              (safetyViewModel ? safetyViewModel.shutterStateText : "DROPPED_SAFE") +
                              " | IEC 62304 State: " + (safetyViewModel ? safetyViewModel.stateText : "STANDBY")
                        color: root.postChecksOk ? "#38bdf8" : "#64748b"
                        font.bold: true
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                Item { Layout.fillHeight: true }

                // Progress Bar
                ProgressBar {
                    Layout.fillWidth: true
                    value: root.postChecksOk ? 1.0 : 0.0
                    background: Rectangle {
                        implicitHeight: 8
                        color: "#1e293b"
                        radius: 4
                    }
                    contentItem: Item {
                        Rectangle {
                            width: parent.parent.visualPosition * parent.parent.width
                            height: parent.parent.height
                            radius: 4
                            gradient: Gradient {
                                orientation: Gradient.Horizontal
                                GradientStop { position: 0.0; color: "#0284c7" }
                                GradientStop { position: 1.0; color: "#10b981" }
                            }
                        }
                    }
                }
            }
        }

        // Action Button (First-Time Commissioning Wizard vs Daily Surgeon Login)
        Button {
            id: proceedBtn
            Layout.alignment: Qt.AlignHCenter
            Layout.preferredWidth: 460
            Layout.preferredHeight: 54
            enabled: root.postChecksOk && (!workflowViewModel || !workflowViewModel.requireProvisioning || workflowViewModel.isProvisioned)
            contentItem: RowLayout {
                spacing: 10
                anchors.centerIn: parent
                Text {
                    text: (workflowViewModel && !workflowViewModel.isCommissioned)
                          ? "LAUNCH FIRST-TIME COMMISSIONING WIZARD"
                          : "PROCEED TO OPERATOR LOGIN"
                    color: proceedBtn.enabled ? "#ffffff" : "#64748b"
                    font.bold: true
                    font.pixelSize: 14
                    font.letterSpacing: 1
                }
                CockpitIcon {
                    name: "arrow_right"
                    color: proceedBtn.enabled ? "#38bdf8" : "#64748b"
                    size: 16
                }
            }
            background: Rectangle {
                color: proceedBtn.enabled ? (proceedBtn.down ? "#0369a1" : "#0284c7") : "#1e293b"
                radius: 8
            }
            onClicked: {
                if (workflowViewModel) {
                    if (!workflowViewModel.isCommissioned) {
                        workflowViewModel.navigateTo("FIRST_RUN");
                    } else {
                        workflowViewModel.navigateTo("LOGIN");
                    }
                }
            }
        }
    }
}
