import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    height: 72
    color: "#0f172a"
    border.color: "#334155"
    border.width: 1
    radius: 8

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
    property var aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null

    RowLayout {
        anchors.fill: parent
        anchors.margins: 10
        spacing: 12

        // Surgeon / Badge Action
        Button {
            id: badgeBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 150
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "badge"
                    size: 18
                    color: badgeBtn.hovered ? "#38bdf8" : "#f8fafc"
                }
                Text {
                    text: (root.workflowViewModel && root.workflowViewModel.surgeonName !== "NOT_AUTHENTICATED") ? "Re-Badge" : "Badge In (RFID)"
                    color: "#f8fafc"
                    font.bold: true
                    font.pixelSize: 13
                }
            }
            background: Rectangle {
                color: badgeBtn.down ? "#1e293b" : "#334155"
                radius: 6
                border.color: badgeBtn.hovered ? "#38bdf8" : "#475569"
            }
            onClicked: {
                if (root.workflowViewModel) {
                    root.workflowViewModel.navigateTo("LOGIN");
                }
            }
        }

        // Patient Selection Action
        Button {
            id: patientBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 155
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "worklist"
                    size: 18
                    color: patientBtn.hovered ? "#ffffff" : "#f8fafc"
                }
                Text {
                    text: (root.workflowViewModel && root.workflowViewModel.patientMRN !== "UNLOADED") ? "Worklist (St. " + root.workflowViewModel.currentStage + ")" : "Select Patient"
                    color: "#f8fafc"
                    font.bold: true
                    font.pixelSize: 13
                }
            }
            background: Rectangle {
                color: patientBtn.down ? "#0c4a6e" : (patientBtn.hovered ? "#0284c7" : "#0369a1")
                radius: 6
                border.color: patientBtn.hovered ? "#38bdf8" : "transparent"
            }
            onClicked: {
                if (root.workflowViewModel) {
                    root.workflowViewModel.navigateTo("WORKLIST");
                }
            }
        }

        // Hardware Pre-Flight Check Action
        Button {
            id: preflightBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 150
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "check"
                    size: 18
                    color: "#34d399"
                    strokeWidth: 2.2
                }
                Text {
                    text: "Pre-Flight Checks"
                    color: "#f8fafc"
                    font.bold: true
                    font.pixelSize: 13
                }
            }
            background: Rectangle {
                color: preflightBtn.down ? "#064e3b" : (preflightBtn.hovered ? "#059669" : "#047857")
                radius: 6
                border.color: preflightBtn.hovered ? "#34d399" : "transparent"
            }
            onClicked: {
                if (root.workflowViewModel) {
                    root.workflowViewModel.navigateTo("PREFLIGHT");
                }
            }
        }

        // Arm & Fire Ablation Laser Action
        Button {
            id: ablateBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 155
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "laser"
                    size: 20
                    color: "#ffffff"
                    strokeWidth: 2.2
                }
                Text {
                    text: "Arm Laser"
                    color: "#ffffff"
                    font.bold: true
                    font.pixelSize: 13
                }
            }
            background: Rectangle {
                color: ablateBtn.down ? "#9a3412" : (ablateBtn.hovered ? "#f97316" : "#ea580c")
                radius: 6
                border.color: ablateBtn.hovered ? "#fed7aa" : "transparent"
            }
            onClicked: {
                if (root.workflowViewModel) {
                    root.workflowViewModel.startAblation();
                }
            }
        }

        // Live AI Optical Sweep Trigger
        Button {
            id: sweepBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 170
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "ai_sweep"
                    size: 19
                    color: "#ffffff"
                }
                Text {
                    text: (root.aiMarginViewModel && root.aiMarginViewModel.isStreamingActive) ? "Sweeping Live..." : "Trigger AI Sweep"
                    color: "#ffffff"
                    font.bold: true
                    font.pixelSize: 13
                }
            }
            background: Rectangle {
                color: (root.aiMarginViewModel && root.aiMarginViewModel.isStreamingActive) ? "#d97706" : (sweepBtn.down ? "#4f46e5" : (sweepBtn.hovered ? "#6366f1" : "#4f46e5"))
                radius: 6
                border.color: sweepBtn.hovered ? "#c7d2fe" : "transparent"
            }
            onClicked: {
                if (root.aiMarginViewModel) {
                    root.aiMarginViewModel.triggerOpticalSweep(64);
                }
            }
        }

        // Audio Alert Cue Toggle
        Button {
            id: audioBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 130
            contentItem: RowLayout {
                spacing: 6
                anchors.centerIn: parent
                CockpitIcon {
                    name: "audio"
                    size: 18
                    color: (root.aiMarginViewModel && root.aiMarginViewModel.audioAlertEnabled) ? "#38bdf8" : "#94a3b8"
                }
                Text {
                    text: (root.aiMarginViewModel && root.aiMarginViewModel.audioAlertEnabled) ? "Audio ON" : "Audio Mute"
                    color: (root.aiMarginViewModel && root.aiMarginViewModel.audioAlertEnabled) ? "#38bdf8" : "#94a3b8"
                    font.bold: true
                    font.pixelSize: 12
                }
            }
            background: Rectangle {
                color: audioBtn.down ? "#1e293b" : "#1e293b"
                border.color: (root.aiMarginViewModel && root.aiMarginViewModel.audioAlertEnabled) ? "#38bdf8" : "#475569"
                border.width: 1
                radius: 6
            }
            onClicked: {
                if (root.aiMarginViewModel) {
                    root.aiMarginViewModel.toggleAudioAlert();
                }
            }
        }

        // Coaxial 635 nm Guided Punch-Biopsy Aiming Reticle Toggle
        Button {
            id: reticleBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 165
            contentItem: RowLayout {
                spacing: 6
                anchors.centerIn: parent
                Rectangle {
                    width: 10; height: 10; radius: 5
                    color: (root.safetyViewModel && root.safetyViewModel.aimingReticleActive) ? "#ef4444" : "#64748b"
                }
                Text {
                    text: (root.safetyViewModel && root.safetyViewModel.aimingReticleActive)
                          ? "635nm Reticle ON"
                          : "635nm Biopsy Aim"
                    color: (root.safetyViewModel && root.safetyViewModel.aimingReticleActive) ? "#fca5a5" : "#cbd5e1"
                    font.bold: true
                    font.pixelSize: 12
                }
            }
            background: Rectangle {
                color: (root.safetyViewModel && root.safetyViewModel.aimingReticleActive) ? "#450a0a" : "#1e293b"
                border.color: (root.safetyViewModel && root.safetyViewModel.aimingReticleActive) ? "#ef4444" : "#475569"
                border.width: 1
                radius: 6
            }
            onClicked: {
                if (root.safetyViewModel) {
                    root.safetyViewModel.toggleAimingReticle();
                }
            }
        }

        Item {
            Layout.fillWidth: true
        }

        // Reset Interlocks / Clear Fault
        Button {
            id: resetBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 130
            visible: root.safetyViewModel
                     ? (root.safetyViewModel.isMotionTripped ||
                        root.safetyViewModel.stateText === "INTERLOCK_TRIPPED" ||
                        root.safetyViewModel.stateText === "ESTOP_FAULT")
                     : false
            contentItem: Text {
                text: "Reset Fault"
                color: "#f8fafc"
                font.bold: true
                font.pixelSize: 13
                horizontalAlignment: Text.AlignHCenter
                verticalAlignment: Text.AlignVCenter
            }
            background: Rectangle {
                color: resetBtn.down ? "#991b1b" : "#dc2626"
                radius: 6
            }
            onClicked: {
                if (root.safetyViewModel) {
                    root.safetyViewModel.resetFault();
                }
            }
        }

        // Hardware Foot Pedal Mock Toggle (for desktop simulation)
        Button {
            id: pedalBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 140
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "pedal"
                    size: 18
                    color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#f59e0b" : "#94a3b8"
                }
                Text {
                    text: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "Pedal DOWN" : "Pedal UP"
                    color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#f59e0b" : "#94a3b8"
                    font.bold: true
                    font.pixelSize: 12
                }
            }
            background: Rectangle {
                color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#451a03" : "#1e293b"
                border.color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#f59e0b" : "#475569"
                radius: 6
            }
            onClicked: {
                if (root.safetyViewModel) {
                    root.safetyViewModel.setFootPedal(!root.safetyViewModel.isFootPedalPressed);
                }
            }
        }

        // E-STOP Giant Button
        Button {
            id: estopBtn
            Layout.preferredHeight: 50
            Layout.preferredWidth: 140
            contentItem: RowLayout {
                spacing: 8
                anchors.centerIn: parent
                CockpitIcon {
                    name: "estop"
                    size: 20
                    color: "#ffffff"
                    strokeWidth: 2.2
                }
                Text {
                    text: "E-STOP"
                    color: "#ffffff"
                    font.bold: true
                    font.pixelSize: 15
                }
            }
            background: Rectangle {
                color: estopBtn.down ? "#7f1d1d" : "#ef4444"
                radius: 6
                border.color: "#ffffff"
                border.width: (root.safetyViewModel && root.safetyViewModel.stateText === "ESTOP_TRIGGERED") ? 2 : 0
            }
            onClicked: {
                if (root.safetyViewModel) {
                    root.safetyViewModel.triggerEstop("TOUCH_SURFACE_ESTOP");
                }
            }
        }
    }
}
