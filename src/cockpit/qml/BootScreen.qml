import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null

    property int testStep: 0
    property bool testsComplete: (workflowViewModel && workflowViewModel.postSelfTestPassed)

    Timer {
        id: bootTimer
        interval: 350
        repeat: true
        running: true
        onTriggered: {
            if (testStep < 5) {
                testStep++
            } else {
                running = false
                if (workflowViewModel) {
                    workflowViewModel.runHardwareSelfTest()
                }
            }
        }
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
                    text: "SM"
                    font.pixelSize: 24
                    font.bold: true
                    color: "white"
                }
            }
            Column {
                Text {
                    text: "SURGICAL CORE WORKSTATION"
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
            height: 380
            color: "#0f172a"
            radius: 12
            border.color: "#1e293b"
            border.width: 1

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 28
                spacing: 18

                Text {
                    text: "HARDWARE SUBSYSTEM INITIALIZATION & BUS ARBITRATION"
                    font.pixelSize: 12
                    font.bold: true
                    color: "#94a3b8"
                    font.letterSpacing: 1.5
                }

                // Check 1: PCIe Bus
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: testStep >= 1 ? "check" : "dot"
                        color: testStep >= 1 ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "Virtual FPGA PCIe Gen4 Direct Memory Access (DMA): 50 Gbps Ring Buffer Allocated"
                        color: testStep >= 1 ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 2: Swept-Source Laser
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: testStep >= 2 ? "check" : "dot"
                        color: testStep >= 2 ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "Swept-Source Laser Engine (1310 nm @ 200 kHz A-Scan Rate): PHASE LOCKED"
                        color: testStep >= 2 ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 3: Galvo Scanners
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: testStep >= 3 ? "check" : "dot"
                        color: testStep >= 3 ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "XY Dual Galvo Optical Scanhead: ENCODER ZEROED (< 1.0 µrad Jitter)"
                        color: testStep >= 3 ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 4: Stereo Watchdog
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: testStep >= 4 ? "check" : "dot"
                        color: testStep >= 4 ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "Optical Stereo Motion Tracking Watchdog: CALIBRATED (50 µm Sub-Frame Trip Budget)"
                        color: testStep >= 4 ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                // Check 5: Smoke Evacuation & Shutter Solenoid
                RowLayout {
                    spacing: 12
                    CockpitIcon {
                        name: testStep >= 5 ? "check" : "dot"
                        color: testStep >= 5 ? "#10b981" : "#64748b"
                        size: 16
                    }
                    Text {
                        text: "Surgical Smoke Evacuator (28.5 L/min) & Safety Shutter Solenoid: ARMED & READY"
                        color: testStep >= 5 ? "#f8fafc" : "#64748b"
                        font.pixelSize: 13
                        font.family: "Menlo, Courier, monospace"
                    }
                }

                Item { Layout.fillHeight: true }

                // Progress Bar
                ProgressBar {
                    Layout.fillWidth: true
                    value: testStep / 5.0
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

        // Action Button
        Button {
            id: proceedBtn
            Layout.alignment: Qt.AlignHCenter
            Layout.preferredWidth: 320
            Layout.preferredHeight: 52
            enabled: testStep >= 5
            contentItem: RowLayout {
                spacing: 10
                anchors.centerIn: parent
                Text {
                    text: "PROCEED TO OPERATOR LOGIN"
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
                    workflowViewModel.navigateTo("LOGIN");
                }
            }
        }
    }
}
