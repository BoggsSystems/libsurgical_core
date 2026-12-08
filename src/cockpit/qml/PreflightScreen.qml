import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    // Human WHO Surgical Time-Out Attestations (3 manual checks)
    property bool check1: false
    property bool check2: false
    property bool check3: false

    // Automated C++ Hardware & Sensor Interlocks
    property bool faultActive: safetyViewModel ? (safetyViewModel.alertLevel === "RED_TRIPPED" || safetyViewModel.isMotionTripped) : false
    property bool watchdogReady: safetyViewModel ? safetyViewModel.isWatchdogZeroed : false
    property bool smokeReady: safetyViewModel ? safetyViewModel.isSmokeEvacVerified : false
    property int watchdogProgress: safetyViewModel ? safetyViewModel.watchdogZeroProgress : 0
    property int smokeProgress: safetyViewModel ? safetyViewModel.smokeVerifyProgress : 0

    property int humanCount: (check1 ? 1 : 0) + (check2 ? 1 : 0) + (check3 ? 1 : 0)
    property int autoCount: (watchdogReady ? 1 : 0) + (smokeReady ? 1 : 0)
    property bool allPassed: check1 && check2 && check3 && watchdogReady && smokeReady && !faultActive

    function startWatchdogZeroing() {
        if (!root.safetyViewModel) return;
        watchdogTimer.stop();
        root.safetyViewModel.beginWatchdogAutoZero();
        watchdogTimer.start();
    }

    function startSmokeVerification() {
        if (!root.safetyViewModel) return;
        smokeTimer.stop();
        root.safetyViewModel.beginSmokeEvacCheck();
        smokeTimer.start();
    }

    function startAutoVerification() {
        root.check1 = false;
        root.check2 = false;
        root.check3 = false;
        startWatchdogZeroing();
        startSmokeVerification();
    }

    onVisibleChanged: {
        if (visible) {
            startAutoVerification();
        } else {
            watchdogTimer.stop();
            smokeTimer.stop();
        }
    }

    Component.onCompleted: {
        if (visible) {
            startAutoVerification();
        }
    }

    Timer {
        id: watchdogTimer
        interval: 180
        repeat: true
        onTriggered: {
            if (!root.safetyViewModel) {
                stop();
                return;
            }
            const done = root.safetyViewModel.stepWatchdogAutoZero();
            if (done || root.safetyViewModel.watchdogZeroProgress === 0 || root.safetyViewModel.watchdogZeroProgress >= 100) {
                stop();
            }
        }
    }

    Timer {
        id: smokeTimer
        interval: 220
        repeat: true
        onTriggered: {
            if (!root.safetyViewModel) {
                stop();
                return;
            }
            const done = root.safetyViewModel.stepSmokeEvacCheck();
            if (done || root.safetyViewModel.smokeVerifyProgress === 0 || root.safetyViewModel.smokeVerifyProgress >= 100) {
                stop();
            }
        }
    }

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 900)
        spacing: 20

        // Title Banner
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 16
            Rectangle {
                width: 48; height: 48; radius: 10
                color: "#047857"
                CockpitIcon {
                    anchors.centerIn: parent
                    name: "check"
                    size: 24
                    color: "white"
                }
            }
            Column {
                spacing: 2
                Text {
                    text: "IEC 62304 SURGICAL PRE-FLIGHT & TIME-OUT PROTOCOL"
                    font.pixelSize: 18
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.2
                }
                Text {
                    text: root.workflowViewModel
                        ? ("Patient: " + root.workflowViewModel.patientName + " (" + root.workflowViewModel.patientMRN + ") | Attending: " + root.workflowViewModel.surgeonName)
                        : ""
                    font.pixelSize: 12
                    color: "#34d399"
                }
            }
        }

        // Main Pre-Flight Protocol Card
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: cardCol.implicitHeight + 52
            color: "#0f172a"
            radius: 12
            border.color: root.faultActive ? "#ef4444" : "#1e293b"
            border.width: root.faultActive ? 2 : 1

            ColumnLayout {
                id: cardCol
                anchors.fill: parent
                anchors.margins: 26
                spacing: 16

                // Section 1: Human WHO Surgical Time-Out Attestations
                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "1. WHO CLINICAL TIME-OUT ATTESTATIONS (OR TEAM VERIFICATION)"
                        color: "#94a3b8"
                        font.bold: true
                        font.pixelSize: 12
                        font.letterSpacing: 1.1
                    }
                    Item { Layout.fillWidth: true }
                    Button {
                        id: confirmHumanBtn
                        text: "Confirm Clinical Time-Out"
                        contentItem: Text {
                            text: confirmHumanBtn.text
                            color: "#e2e8f0"
                            font.pixelSize: 12
                            font.bold: true
                            horizontalAlignment: Text.AlignHCenter
                            verticalAlignment: Text.AlignVCenter
                            leftPadding: 10
                            rightPadding: 10
                        }
                        background: Rectangle {
                            implicitHeight: 30
                            radius: 6
                            color: confirmHumanBtn.down ? "#334155" : "#1e293b"
                            border.color: "#475569"
                        }
                        onClicked: {
                            root.check1 = true;
                            root.check2 = true;
                            root.check3 = true;
                        }
                    }
                }

                CheckBox {
                    id: cb1
                    checked: root.check1
                    onToggled: root.check1 = checked
                    text: "Patient Identity, Consent & Prior Biopsy Correlation (" +
                          (root.workflowViewModel ? root.workflowViewModel.priorBiopsyAccession : "BX-2026-8841") + ")"
                    contentItem: Text {
                        text: cb1.text
                        font.pixelSize: 14
                        color: cb1.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb1.indicator.width + 10
                        verticalAlignment: Text.AlignVCenter
                    }
                }

                CheckBox {
                    id: cb2
                    checked: root.check2
                    onToggled: root.check2 = checked
                    text: "Surgical Lesion Site Verified: " + (root.workflowViewModel ? root.workflowViewModel.anatomicalLocation : "") + " (3–5% Acetic-Acid Mucolytic Prep)"
                    contentItem: Text {
                        text: cb2.text
                        font.pixelSize: 14
                        color: cb2.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb2.indicator.width + 10
                        verticalAlignment: Text.AlignVCenter
                    }
                }

                CheckBox {
                    id: cb3
                    checked: root.check3
                    onToggled: root.check3 = checked
                    text: "OD 6+ Laser Eyewear, Matte Non-Reflective Speculum (R < 0.5%) & Locking Stabilizer Arm Engaged"
                    contentItem: Text {
                        text: cb3.text
                        font.pixelSize: 14
                        color: cb3.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb3.indicator.width + 10
                        verticalAlignment: Text.AlignVCenter
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    height: 1
                    color: "#1e293b"
                }

                // Section 2: Automated C++ Hardware & Sensor Interlocks
                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "2. AUTOMATED HARDWARE & SENSOR INTERLOCKS (LIVE C++ TELEMETRY)"
                        color: "#38bdf8"
                        font.bold: true
                        font.pixelSize: 12
                        font.letterSpacing: 1.1
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: (root.watchdogReady && root.smokeReady && !root.faultActive)
                            ? "ALL SENSORS NOMINAL"
                            : (root.faultActive ? "INTERLOCK TRIPPED" : "ACQUIRING BASELINE...")
                        color: root.faultActive ? "#ef4444" : ((root.watchdogReady && root.smokeReady) ? "#10b981" : "#38bdf8")
                        font.pixelSize: 11
                        font.bold: true
                        font.letterSpacing: 0.8
                    }
                }

                // Auto-Gate Row A: 120 Hz Stereo Optical Motion Watchdog
                Rectangle {
                    Layout.fillWidth: true
                    implicitHeight: wdRow.implicitHeight + 24
                    radius: 8
                    color: root.faultActive ? "#1f1218" : (root.watchdogReady ? "#071f1b" : "#0b192c")
                    border.color: root.faultActive ? "#dc2626" : (root.watchdogReady ? "#059669" : "#0284c7")

                    RowLayout {
                        id: wdRow
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 14

                        Rectangle {
                            width: 28; height: 28; radius: 6
                            color: root.faultActive ? "#991b1b" : (root.watchdogReady ? "#059669" : "#0369a1")
                            CockpitIcon {
                                anchors.centerIn: parent
                                name: root.faultActive ? "warning" : "check"
                                size: 15
                                color: "#ffffff"
                                visible: root.watchdogReady || root.faultActive
                            }
                            Text {
                                anchors.centerIn: parent
                                text: "•••"
                                color: "#e0f2fe"
                                font.pixelSize: 10
                                font.bold: true
                                visible: !root.watchdogReady && !root.faultActive
                            }
                        }

                        ColumnLayout {
                            Layout.fillWidth: true
                            spacing: 5

                            Text {
                                text: "4-Port Silicone Cervix Skirt & 120 Hz Galvo Servo (" +
                                      (root.safetyViewModel ? root.safetyViewModel.skirtSealSummary : "4/4 Skirt [26, 25, 25, 26 mmHg]") + " · " +
                                      (root.safetyViewModel ? root.safetyViewModel.watchdogLimitUm.toFixed(1) : "20.0") + " µm Residual Limit)"
                                color: "#f8fafc"
                                font.pixelSize: 14
                                font.bold: true
                            }

                            Text {
                                text: root.faultActive
                                    ? ("FAULT: Uncompensated slip " + (root.safetyViewModel ? root.safetyViewModel.displacementUm.toFixed(1) : "25.0") +
                                       " µm exceeded " + (root.safetyViewModel ? root.safetyViewModel.watchdogLimitUm.toFixed(1) : "20.0") + " µm residual ceiling — click Re-Zero")
                                    : (root.watchdogReady
                                        ? ((root.safetyViewModel && root.safetyViewModel.rawPatientMotionUm > 5.0)
                                            ? ("Breath/pulse tracked: Raw " + root.safetyViewModel.rawPatientMotionUm.toFixed(1) +
                                               " µm − Galvo " + root.safetyViewModel.galvoCompensationUm.toFixed(1) +
                                               " µm = Residual " + root.safetyViewModel.displacementUm.toFixed(1) +
                                               " µm (< " + root.safetyViewModel.watchdogLimitUm.toFixed(1) + " µm)")
                                            : ("Baseline locked @ Z=" +
                                               (root.safetyViewModel ? root.safetyViewModel.watchdogBaselineZMm.toFixed(1) : "150.0") +
                                               " mm · Resting RMS jitter: " +
                                               (root.safetyViewModel ? root.safetyViewModel.watchdogRmsJitterUm.toFixed(2) : "1.45") +
                                               " µm (Breath/pulse auto-tracked)"))
                                        : ("Sampling 120 Hz stereo optical fiducial frames... (" + root.watchdogProgress + "%)"))
                                color: root.faultActive ? "#fca5a5" : (root.watchdogReady ? "#6ee7b7" : "#7dd3fc")
                                font.pixelSize: 12
                                font.family: "Menlo"
                            }

                            Rectangle {
                                Layout.fillWidth: true
                                height: 4
                                radius: 2
                                color: "#1e293b"
                                Rectangle {
                                    width: parent.width * Math.max(0, Math.min(1, root.watchdogProgress / 100.0))
                                    height: parent.height
                                    radius: 2
                                    color: root.faultActive ? "#ef4444" : (root.watchdogReady ? "#10b981" : "#38bdf8")
                                }
                            }
                        }

                        Rectangle {
                            implicitWidth: wdBadgeText.implicitWidth + 18
                            implicitHeight: 26
                            radius: 13
                            color: root.faultActive ? "#7f1d1d" : (root.watchdogReady ? "#065f46" : "#0c4a6e")
                            border.color: root.faultActive ? "#ef4444" : (root.watchdogReady ? "#10b981" : "#38bdf8")
                            Text {
                                id: wdBadgeText
                                anchors.centerIn: parent
                                text: root.faultActive ? "TRIPPED" : (root.watchdogReady ? "AUTO-ZEROED" : "ACQUIRING")
                                color: "#f8fafc"
                                font.pixelSize: 11
                                font.bold: true
                                font.letterSpacing: 0.6
                            }
                        }

                        Button {
                            id: testCleftBtn
                            property bool cleftSim: false
                            text: cleftSim ? "Restore 4/4" : "1-Port Cleft"
                            visible: root.watchdogReady && !root.faultActive
                            contentItem: Text {
                                text: testCleftBtn.text
                                color: "#93c5fd"
                                font.pixelSize: 11
                                horizontalAlignment: Text.AlignHCenter
                                verticalAlignment: Text.AlignVCenter
                                leftPadding: 8; rightPadding: 8
                            }
                            background: Rectangle {
                                implicitHeight: 26
                                radius: 5
                                color: testCleftBtn.down ? "#1e3a8a" : "#172554"
                                border.color: "#2563eb"
                            }
                            onClicked: {
                                cleftSim = !cleftSim;
                                if (root.safetyViewModel) {
                                    root.safetyViewModel.simulateSingleQuadrantCleft(cleftSim);
                                }
                            }
                        }

                        Button {
                            id: testBreathBtn
                            text: "Test Breath (75 µm)"
                            visible: root.watchdogReady && !root.faultActive
                            contentItem: Text {
                                text: testBreathBtn.text
                                color: "#6ee7b7"
                                font.pixelSize: 11
                                horizontalAlignment: Text.AlignHCenter
                                verticalAlignment: Text.AlignVCenter
                                leftPadding: 8; rightPadding: 8
                            }
                            background: Rectangle {
                                implicitHeight: 26
                                radius: 5
                                color: testBreathBtn.down ? "#064e3b" : "#022c22"
                                border.color: "#059669"
                            }
                            onClicked: {
                                if (root.safetyViewModel) {
                                    root.safetyViewModel.simulatePhysiologicalBreathPulse(75.0);
                                }
                            }
                        }

                        Button {
                            id: testDriftBtn
                            text: "Test Cough"
                            visible: root.watchdogReady && !root.faultActive
                            contentItem: Text {
                                text: testDriftBtn.text
                                color: "#cbd5e1"
                                font.pixelSize: 11
                                horizontalAlignment: Text.AlignHCenter
                                verticalAlignment: Text.AlignVCenter
                                leftPadding: 8; rightPadding: 8
                            }
                            background: Rectangle {
                                implicitHeight: 26
                                radius: 5
                                color: testDriftBtn.down ? "#334155" : "#1e293b"
                                border.color: "#475569"
                            }
                            onClicked: {
                                if (root.safetyViewModel) {
                                    const tripUm = root.safetyViewModel.watchdogLimitUm + 5.0;
                                    root.safetyViewModel.injectPatientMotion(tripUm);
                                }
                            }
                        }

                        Button {
                            id: rezeroBtn
                            text: "Re-Zero"
                            contentItem: Text {
                                text: rezeroBtn.text
                                color: root.faultActive ? "#ffffff" : "#e2e8f0"
                                font.pixelSize: 11
                                font.bold: root.faultActive
                                horizontalAlignment: Text.AlignHCenter
                                verticalAlignment: Text.AlignVCenter
                                leftPadding: 8; rightPadding: 8
                            }
                            background: Rectangle {
                                implicitHeight: 26
                                radius: 5
                                color: root.faultActive
                                    ? (rezeroBtn.down ? "#b91c1c" : "#dc2626")
                                    : (rezeroBtn.down ? "#334155" : "#1e293b")
                                border.color: root.faultActive ? "#f87171" : "#475569"
                            }
                            onClicked: root.startWatchdogZeroing()
                        }
                    }
                }

                // Auto-Gate Row B: Surgical Plume Evacuator & ULPA Vacuum Sensor
                Rectangle {
                    Layout.fillWidth: true
                    implicitHeight: smokeRow.implicitHeight + 24
                    radius: 8
                    color: root.smokeReady ? "#071f1b" : "#0b192c"
                    border.color: root.smokeReady ? "#059669" : "#0284c7"

                    RowLayout {
                        id: smokeRow
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 14

                        Rectangle {
                            width: 28; height: 28; radius: 6
                            color: root.smokeReady ? "#059669" : "#0369a1"
                            CockpitIcon {
                                anchors.centerIn: parent
                                name: "check"
                                size: 15
                                color: "#ffffff"
                                visible: root.smokeReady
                            }
                            Text {
                                anchors.centerIn: parent
                                text: "•••"
                                color: "#e0f2fe"
                                font.pixelSize: 10
                                font.bold: true
                                visible: !root.smokeReady
                            }
                        }

                        ColumnLayout {
                            Layout.fillWidth: true
                            spacing: 5

                            Text {
                                text: "Coaxial Dry CO₂ Purge (≥ 1.0 L/min), ULPA Plume (≥ " +
                                      (root.safetyViewModel ? root.safetyViewModel.smokeFlowFloorLMin.toFixed(1) : "25.0") + " L/min) & Dual-Band 800/1310 nm OCT"
                                color: "#f8fafc"
                                font.pixelSize: 14
                                font.bold: true
                            }

                            Text {
                                property real flowVal: root.safetyViewModel ? root.safetyViewModel.smokeFlowRate : 28.5
                                property real purgeVal: root.safetyViewModel ? root.safetyViewModel.dryGasPurgeLMin : 1.4
                                text: root.smokeReady
                                    ? ("Dry CO₂ Purge: " + purgeVal.toFixed(1) + " L/min · ULPA Plume: " + flowVal.toFixed(1) +
                                       " L/min · AOM: " + (root.safetyViewModel ? root.safetyViewModel.aomStateText : "BLANKED (<1µs)") +
                                       " · Blade: " + (root.safetyViewModel ? root.safetyViewModel.shutterStateText : "DROPPED_SAFE"))
                                    : ("Polling dry CO₂ window purge, inline ULPA mass-flow & dual-stage shutter... (" + root.smokeProgress + "%)")
                                color: root.smokeReady ? "#6ee7b7" : "#7dd3fc"
                                font.pixelSize: 12
                                font.family: "Menlo"
                            }

                            Rectangle {
                                Layout.fillWidth: true
                                height: 4
                                radius: 2
                                color: "#1e293b"
                                Rectangle {
                                    width: parent.width * Math.max(0, Math.min(1, root.smokeProgress / 100.0))
                                    height: parent.height
                                    radius: 2
                                    color: root.smokeReady ? "#10b981" : "#38bdf8"
                                }
                            }
                        }

                        Rectangle {
                            implicitWidth: smokeBadgeText.implicitWidth + 18
                            implicitHeight: 26
                            radius: 13
                            color: root.smokeReady ? "#065f46" : "#0c4a6e"
                            border.color: root.smokeReady ? "#10b981" : "#38bdf8"
                            Text {
                                id: smokeBadgeText
                                anchors.centerIn: parent
                                text: root.smokeReady ? "AUTO-VERIFIED" : "SAMPLING"
                                color: "#f8fafc"
                                font.pixelSize: 11
                                font.bold: true
                                font.letterSpacing: 0.6
                            }
                        }

                        Button {
                            id: resampleBtn
                            text: "Re-Sample"
                            contentItem: Text {
                                text: resampleBtn.text
                                color: "#e2e8f0"
                                font.pixelSize: 11
                                horizontalAlignment: Text.AlignHCenter
                                verticalAlignment: Text.AlignVCenter
                                leftPadding: 8; rightPadding: 8
                            }
                            background: Rectangle {
                                implicitHeight: 26
                                radius: 5
                                color: resampleBtn.down ? "#334155" : "#1e293b"
                                border.color: "#475569"
                            }
                            onClicked: root.startSmokeVerification()
                        }
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    height: 1
                    color: "#1e293b"
                }

                // Footer Status Bar
                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "IEC 62304 State: " + (root.safetyViewModel ? root.safetyViewModel.stateText : "STANDBY") +
                              " | Shutter: " + (root.safetyViewModel ? root.safetyViewModel.shutterStateText : "DROPPED_SAFE")
                        color: root.faultActive ? "#ef4444" : "#10b981"
                        font.bold: true
                        font.pixelSize: 12
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: "Time-Out: " + root.humanCount + "/3 · Auto Sensors: " + root.autoCount + "/2 · Watchdog: " +
                              (root.safetyViewModel ? root.safetyViewModel.displacementUm.toFixed(1) : "0.0") +
                              " / " + (root.safetyViewModel ? root.safetyViewModel.watchdogLimitUm.toFixed(1) : "100.0") + " µm"
                        color: "#38bdf8"
                        font.family: "Menlo"
                        font.pixelSize: 12
                    }
                }
            }
        }

        // Action Buttons
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 20

            Button {
                Layout.preferredWidth: 160
                Layout.preferredHeight: 50
                text: "← Back to Worklist"
                onClicked: {
                    if (root.workflowViewModel) root.workflowViewModel.navigateTo("WORKLIST");
                }
            }

            Button {
                id: armBtn
                Layout.preferredWidth: 380
                Layout.preferredHeight: 50
                enabled: root.allPassed
                contentItem: RowLayout {
                    spacing: 10
                    anchors.centerIn: parent
                    Text {
                        text: "COMPLETE TIME-OUT & ENTER PLANNING"
                        color: armBtn.enabled ? "#ffffff" : "#64748b"
                        font.bold: true
                        font.pixelSize: 14
                        font.letterSpacing: 1
                    }
                    CockpitIcon {
                        name: "arrow_right"
                        size: 16
                        color: armBtn.enabled ? "#34d399" : "#64748b"
                    }
                }
                background: Rectangle {
                    color: armBtn.enabled ? (armBtn.down ? "#065f46" : "#059669") : "#1e293b"
                    radius: 8
                }
                onClicked: {
                    if (root.safetyViewModel) root.safetyViewModel.resetFault();
                    if (root.workflowViewModel) root.workflowViewModel.confirmTimeOut();
                }
            }
        }
    }
}
