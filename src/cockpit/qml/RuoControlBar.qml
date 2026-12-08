import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    height: 44
    radius: 8
    color: (safetyViewModel && safetyViewModel.isFpgaFaultLatched) ? "#3b0a12" : "#0b1329"
    border.color: (safetyViewModel && safetyViewModel.isFpgaFaultLatched) ? "#ef4444" : "#1e293b"
    border.width: 1

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    readonly property var ruoProfiles: [
        { id: "oct_laser_microablation",    label: "OCT + FsLaser" },
        { id: "ultrasound_hifu_ablation",   label: "3D-US + HIFU" },
        { id: "fluorescence_robot_resection", label: "5-ALA + Robot" },
        { id: "ivus_ecg_pulsed_field",      label: "IVUS + ECG-PFA" }
    ]

    readonly property var demoFaults: [
        { code: "SDF_FLOOR_BREACH",   label: "d_SDF Breach" },
        { code: "FRAME_PARITY_ERROR", label: "64b Parity" },
        { code: "ECG_WINDOW_VETO",    label: "ECG Veto" },
        { code: "MOTION_WATCHDOG",    label: "Motion Trip" }
    ]

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        spacing: 8

        // 1. Multi-Modal Profile Switcher
        Rectangle {
            radius: 4
            color: "#0369a1"
            implicitWidth: ruoTag.implicitWidth + 10
            implicitHeight: 22
            Text {
                id: ruoTag
                anchors.centerIn: parent
                text: "RUO PROFILE"
                font.pixelSize: 9
                font.bold: true
                color: "#ffffff"
                font.letterSpacing: 0.8
            }
        }

        Repeater {
            model: root.ruoProfiles
            delegate: Button {
                id: profBtn
                implicitHeight: 26
                implicitWidth: profLbl.implicitWidth + 16
                readonly property bool isActive: root.workflowViewModel && (root.workflowViewModel.indicationId === modelData.id)
                background: Rectangle {
                    radius: 5
                    color: profBtn.isActive ? "#0284c7" : (profBtn.hovered ? "#1e293b" : "#0f172a")
                    border.color: profBtn.isActive ? "#38bdf8" : "#334155"
                    border.width: 1
                }
                contentItem: Text {
                    id: profLbl
                    text: modelData.label
                    font.pixelSize: 10
                    font.bold: true
                    color: profBtn.isActive ? "#ffffff" : "#cbd5e1"
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
                onClicked: {
                    if (root.workflowViewModel) {
                        root.workflowViewModel.selectDemoProfile(modelData.id);
                    }
                }
            }
        }

        Rectangle { width: 1; height: 24; color: "#1e293b" }

        // 2. <2 us FPGA SAF-01 Fault Injection Triggers
        Text {
            text: "<2 µs FAULT:"
            font.pixelSize: 10
            font.bold: true
            color: "#f59e0b"
        }

        Repeater {
            model: root.demoFaults
            delegate: Button {
                id: faultBtn
                implicitHeight: 26
                implicitWidth: faultLbl.implicitWidth + 14
                background: Rectangle {
                    radius: 5
                    color: faultBtn.down ? "#991b1b" : (faultBtn.hovered ? "#7f1d1d" : "#1e1b2e")
                    border.color: faultBtn.hovered ? "#ef4444" : "#78350f"
                    border.width: 1
                }
                contentItem: Text {
                    id: faultLbl
                    text: modelData.label
                    font.pixelSize: 10
                    font.bold: true
                    color: "#fde68a"
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
                onClicked: {
                    if (root.safetyViewModel) {
                        root.safetyViewModel.injectDemoFault(modelData.code);
                    }
                }
            }
        }

        Button {
            id: resetLatchBtn
            visible: root.safetyViewModel ? root.safetyViewModel.isFpgaFaultLatched : false
            implicitHeight: 26
            implicitWidth: resetLbl.implicitWidth + 16
            background: Rectangle {
                radius: 5
                color: resetLatchBtn.hovered ? "#10b981" : "#059669"
                border.color: "#34d399"
                border.width: 1
            }
            contentItem: Text {
                id: resetLbl
                text: "Reset Latch"
                font.pixelSize: 10
                font.bold: true
                color: "#ffffff"
                horizontalAlignment: Text.AlignHCenter
                verticalAlignment: Text.AlignVCenter
            }
            onClicked: {
                if (root.safetyViewModel) {
                    root.safetyViewModel.resetFault();
                }
            }
        }

        Item { Layout.fillWidth: true }

        // 3. Live Latched Fault State & Delta-N_clk Telemetry Readout
        Rectangle {
            height: 28
            radius: 6
            color: (root.safetyViewModel && root.safetyViewModel.isFpgaFaultLatched) ? "#7f1d1d" : "#052e16"
            border.color: (root.safetyViewModel && root.safetyViewModel.isFpgaFaultLatched) ? "#ef4444" : "#10b981"
            border.width: 1
            implicitWidth: latchTelemetryText.implicitWidth + 18

            Text {
                id: latchTelemetryText
                anchors.centerIn: parent
                text: {
                    if (!root.safetyViewModel) {
                        return "SAF-01: NOMINAL • ΔN_clk = 0";
                    }
                    if (root.safetyViewModel.isFpgaFaultLatched) {
                        return "LATCHED: " + root.safetyViewModel.latchedFaultCauseText +
                               " • ΔN_clk = " + root.safetyViewModel.faultClkDelta +
                               " clk (" + root.safetyViewModel.faultCutoffLatencyUs.toFixed(2) + " µs < 2 µs)";
                    }
                    return "SAF-01: NOMINAL • d_SDF " + root.safetyViewModel.minSdfUm +
                           " / " + root.safetyViewModel.safetyFloorUm +
                           " µm • ΔN_clk = " + root.safetyViewModel.faultClkDelta;
                }
                font.pixelSize: 10
                font.bold: true
                font.family: "Menlo, Courier, monospace"
                color: (root.safetyViewModel && root.safetyViewModel.isFpgaFaultLatched) ? "#fecaca" : "#6ee7b7"
            }
        }
    }
}
