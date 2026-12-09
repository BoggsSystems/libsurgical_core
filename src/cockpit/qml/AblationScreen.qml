import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
    property var aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null

    Timer {
        id: ablationTimer
        interval: 100
        repeat: true
        running: root.safetyViewModel && root.safetyViewModel.isAblating && root.safetyViewModel.isFootPedalPressed && !root.safetyViewModel.isMotionTripped
        onTriggered: {
            if (root.safetyViewModel) root.safetyViewModel.advanceAblationTick();
        }
    }

    Timer {
        id: plumeFlushTimer
        interval: 250
        repeat: true
        running: root.safetyViewModel && root.safetyViewModel.isPlumeFlushActive
        onTriggered: {
            if (root.safetyViewModel) root.safetyViewModel.stepPostAblationPlumeFlush();
        }
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 24
        spacing: 16

        // Top Header
        RowLayout {
            Layout.fillWidth: true
            spacing: 16

            Rectangle {
                width: 38; height: 38; radius: 8
                color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : ((root.safetyViewModel && root.safetyViewModel.isLaserFiring) ? "#dc2626" : "#f59e0b")
                CockpitIcon {
                    anchors.centerIn: parent
                    name: "laser"
                    size: 22
                    color: "#ffffff"
                    strokeWidth: 2.2
                }
            }

            Column {
                Text {
                    text: root.workflowViewModel
                          ? (root.workflowViewModel.indicationBadge + " • " + root.workflowViewModel.actuatorPhyLabel.toUpperCase())
                          : "MULTI-PHY FPGA ACTUATION & <2 µs SAF-01 INTERLOCK EXECUTION"
                    font.pixelSize: 16
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.1
                }
                Text {
                    text: root.workflowViewModel ? ("Target: " + root.workflowViewModel.anatomicalLocation + " | Case: " + root.workflowViewModel.patientName + " (" + root.workflowViewModel.patientMRN + ")") : ""
                    font.pixelSize: 12
                    color: "#38bdf8"
                }
            }

            Item { Layout.fillWidth: true }

            Rectangle {
                width: 140; height: 36; radius: 6
                color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#7f1d1d" : ((root.safetyViewModel && root.safetyViewModel.isLaserFiring) ? "#7f1d1d" : "#1e293b")
                border.color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : ((root.safetyViewModel && root.safetyViewModel.isLaserFiring) ? "#ef4444" : "#475569")
                RowLayout {
                    anchors.centerIn: parent
                    spacing: 8
                    Rectangle {
                        width: 8; height: 8; radius: 4
                        color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : ((root.safetyViewModel && root.safetyViewModel.isLaserFiring) ? "#ef4444" : "#f59e0b")
                        SequentialAnimation on opacity {
                            running: root.safetyViewModel && root.safetyViewModel.isLaserFiring
                            loops: Animation.Infinite
                            PropertyAnimation { to: 0.2; duration: 250 }
                            PropertyAnimation { to: 1.0; duration: 250 }
                        }
                    }
                    Text {
                        text: (root.safetyViewModel && root.safetyViewModel.isVetoLocked)
                              ? "SAFETY VETO"
                              : ((root.safetyViewModel && (root.safetyViewModel.isMotionTripped || root.safetyViewModel.isFpgaFaultLatched))
                                 ? "SAF-01 TRIP"
                                 : ((root.safetyViewModel && root.safetyViewModel.isLaserFiring)
                                    ? "EMITTING ACTIVE"
                                    : ((root.safetyViewModel && root.safetyViewModel.isLaserArmed) ? "GATE ARMED" : "SAF-01 SAFE")))
                        color: "#f8fafc"; font.bold: true; font.pixelSize: 11
                    }
                }
            }

            Button {
                text: "← Return to Cockpit"
                enabled: !root.safetyViewModel || !root.safetyViewModel.isLaserFiring
                onClicked: {
                    if (root.workflowViewModel) root.workflowViewModel.navigateTo("COCKPIT");
                }
            }
        }

        // Live TLS 1.3 mTLS :8443 & Apple M2 Hardware GPU Status Banner
        Rectangle {
            Layout.fillWidth: true
            height: 30
            radius: 6
            color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed) ? "#052e2b" : "#0b192c"
            border.color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed) ? "#14b8a6" : "#0284c7"
            border.width: 1

            Text {
                anchors.fill: parent
                anchors.leftMargin: 14
                anchors.rightMargin: 14
                verticalAlignment: Text.AlignVCenter
                elide: Text.ElideRight
                text: root.workflowViewModel ? root.workflowViewModel.mtlsGpuBannerText : ""
                font.pixelSize: 11
                font.bold: true
                font.family: "Menlo"
                color: (root.workflowViewModel && root.workflowViewModel.mtlsRemoteArmed) ? "#5eead4" : "#7dd3fc"
            }
        }

        // Compact RUO Multi-Modal Profile & <2 us FPGA Fault-Injection Bar
        RuoControlBar {
            Layout.fillWidth: true
            workflowViewModel: root.workflowViewModel
            safetyViewModel: root.safetyViewModel
        }

        // Main Center Area: Simulated Galvo Scanning Visualizer + Telemetry
        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 16

            // Left: Tissue Resection Viewport
            Rectangle {
                Layout.fillHeight: true
                Layout.fillWidth: true
                color: "#0f172a"
                radius: 12
                border.color: "#1e293b"
                clip: true

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 16
                    spacing: 12

                    RowLayout {
                        Layout.fillWidth: true
                        Text {
                            text: "4×4 PIEZO MOSAIC (5.5 mm TILES · 500 µm OVERLAP) & CAVITATION FEEDBACK"
                            color: "#94a3b8"; font.bold: true; font.pixelSize: 11
                        }
                        Item { Layout.fillWidth: true }
                        Text {
                            text: root.workflowViewModel ? root.workflowViewModel.tzClassificationText : ""
                            color: (root.workflowViewModel && root.workflowViewModel.tzClassificationText.indexOf("VETO") !== -1) ? "#f87171" : "#34d399"
                            font.bold: true
                            font.pixelSize: 11
                        }
                    }

                    // Resection Canvas
                    Canvas {
                        id: ablationCanvas
                        Layout.fillWidth: true
                        Layout.fillHeight: true

                        Connections {
                            target: root.safetyViewModel
                            function onAblationUpdated() { ablationCanvas.requestPaint() }
                            function onSafetyUpdated() { ablationCanvas.requestPaint() }
                        }

                        onPaint: {
                            var ctx = getContext("2d");
                            ctx.clearRect(0, 0, width, height);

                            var cx = width / 2;
                            var cy = height / 2;

                            // Outer surgical tissue bed background
                            ctx.fillStyle = "#1e293b";
                            ctx.beginPath();
                            ctx.arc(cx, cy, Math.min(cx, cy) * 0.8, 0, Math.PI * 2);
                            ctx.fill();

                            // Planned excision boundary (cyan dotted)
                            ctx.strokeStyle = "#38bdf8";
                            ctx.setLineDash([4, 4]);
                            ctx.lineWidth = 2;
                            ctx.beginPath();
                            ctx.arc(cx, cy, Math.min(cx, cy) * 0.55, 0, Math.PI * 2);
                            ctx.stroke();
                            ctx.setLineDash([]);

                            var prog = (root.safetyViewModel ? root.safetyViewModel.ablationProgress : 0);
                            var isFiring = (root.safetyViewModel && root.safetyViewModel.isLaserFiring);
                            var isTripped = (root.safetyViewModel && root.safetyViewModel.isMotionTripped);
                            var activeTile = (root.safetyViewModel ? root.safetyViewModel.activeTileIndex : 0);

                            // Internal 2-Axis Piezo 4x4 Mosaic Sub-Field Grid Overlay (stationary 28mm skirt)
                            var gridSpan = Math.min(cx, cy) * 1.10;
                            var cell = gridSpan / 4.0;
                            var gx0 = cx - gridSpan / 2.0;
                            var gy0 = cy - gridSpan / 2.0;
                            for (var rIdx = 0; rIdx < 4; ++rIdx) {
                                for (var cIdx = 0; cIdx < 4; ++cIdx) {
                                    var boustroCol = (rIdx % 2 === 0) ? cIdx : (3 - cIdx);
                                    var seqNum = rIdx * 4 + cIdx + 1;
                                    var tx = gx0 + boustroCol * cell;
                                    var ty = gy0 + rIdx * cell;
                                    if (seqNum < activeTile || prog >= 100.0) {
                                        ctx.fillStyle = "rgba(16, 185, 129, 0.16)";
                                        ctx.fillRect(tx, ty, cell, cell);
                                    } else if (seqNum === activeTile && activeTile > 0) {
                                        ctx.fillStyle = "rgba(56, 189, 248, 0.22)";
                                        ctx.fillRect(tx, ty, cell, cell);
                                    }
                                    ctx.strokeStyle = "rgba(148, 163, 184, 0.28)";
                                    ctx.lineWidth = 1;
                                    ctx.strokeRect(tx, ty, cell, cell);
                                }
                            }

                            // 635 nm Biopsy Aiming Reticle (if active or MRN_CG_BIOPSY defer hold)
                            if ((root.safetyViewModel && root.safetyViewModel.aimingReticleActive) ||
                                (root.workflowViewModel && root.workflowViewModel.patientMRN === "MRN_CG_BIOPSY")) {
                                var rx = cx + cell * 0.65;
                                var ry = cy - cell * 0.55;
                                ctx.strokeStyle = "#ef4444";
                                ctx.lineWidth = 2;
                                ctx.beginPath();
                                ctx.arc(rx, ry, 14, 0, Math.PI * 2);
                                ctx.moveTo(rx - 20, ry); ctx.lineTo(rx + 20, ry);
                                ctx.moveTo(rx, ry - 20); ctx.lineTo(rx, ry + 20);
                                ctx.stroke();
                            }

                            // Ablation Crater formation
                            var craterRadius = (Math.min(cx, cy) * 0.55) * (prog / 100.0);
                            if (craterRadius > 0) {
                                var grad = ctx.createRadialGradient(cx, cy, 2, cx, cy, craterRadius);
                                grad.addColorStop(0, isFiring ? "#fef08a" : "#713f12");
                                grad.addColorStop(0.7, isFiring ? "#f97316" : "#451a03");
                                grad.addColorStop(1.0, "#0f172a");
                                ctx.fillStyle = grad;
                                ctx.beginPath();
                                ctx.arc(cx, cy, craterRadius, 0, Math.PI * 2);
                                ctx.fill();
                            }

                            // 20 kHz Galvo scanning spot (red pulse)
                            if (isFiring) {
                                var angle = (Date.now() / 60.0) % (Math.PI * 2);
                                var r = craterRadius * 0.85;
                                var spotX = cx + Math.cos(angle) * r;
                                var spotY = cy + Math.sin(angle) * r;

                                ctx.fillStyle = "#ffffff";
                                ctx.beginPath();
                                ctx.arc(spotX, spotY, 5, 0, Math.PI * 2);
                                ctx.fill();

                                ctx.strokeStyle = "#ef4444";
                                ctx.lineWidth = 2;
                                ctx.beginPath();
                                ctx.arc(spotX, spotY, 12, 0, Math.PI * 2);
                                ctx.stroke();
                            }

                            // If motion trip occurred, draw big red warning cross
                            if (isTripped) {
                                ctx.strokeStyle = "#ef4444";
                                ctx.lineWidth = 4;
                                ctx.beginPath();
                                ctx.moveTo(cx - 50, cy - 50);
                                ctx.lineTo(cx + 50, cy + 50);
                                ctx.moveTo(cx + 50, cy - 50);
                                ctx.lineTo(cx - 50, cy + 50);
                                ctx.stroke();
                            }
                        }
                    }
                }
            }

            // Right: Interlock Telemetry & Controls
            Rectangle {
                Layout.fillHeight: true
                Layout.preferredWidth: 440
                color: "#0f172a"
                radius: 12
                border.color: "#1e293b"

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 24
                    spacing: 16

                    Text {
                        text: "IEC 62304 CLASS C INTERLOCK STATUS"
                        color: "#94a3b8"; font.bold: true; font.pixelSize: 11
                    }

                    // Progress & Two-Gear Adaptive Metrics Card
                    Rectangle {
                        Layout.fillWidth: true
                        implicitHeight: progCol.implicitHeight + 24
                        color: "#020617"
                        radius: 8
                        border.color: (root.safetyViewModel && root.safetyViewModel.isFeatheringGear) ? "#059669" : "#1e293b"

                        ColumnLayout {
                            id: progCol
                            anchors.fill: parent
                            anchors.margins: 12
                            spacing: 7

                            RowLayout {
                                Layout.fillWidth: true
                                Text { text: "Stage Ablation Progress:"; color: "#94a3b8"; font.pixelSize: 12 }
                                Item { Layout.fillWidth: true }
                                Text {
                                    text: (root.safetyViewModel ? root.safetyViewModel.ablationProgress.toFixed(1) : "0.0") + " %  (~" +
                                          (root.safetyViewModel ? root.safetyViewModel.remainingChairMinutes.toFixed(1) : "4.1") + " min rem)"
                                    color: "#38bdf8"; font.bold: true; font.pixelSize: 13
                                }
                            }

                            ProgressBar {
                                Layout.fillWidth: true
                                value: root.safetyViewModel ? (root.safetyViewModel.ablationProgress / 100.0) : 0
                                background: Rectangle { color: "#1e293b"; radius: 4 }
                                contentItem: Item {
                                    Rectangle {
                                        width: parent.parent.visualPosition * parent.parent.width
                                        height: parent.parent.height
                                        radius: 4
                                        color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped)
                                            ? "#ef4444"
                                            : ((root.safetyViewModel && root.safetyViewModel.isFeatheringGear) ? "#10b981" : "#0284c7")
                                    }
                                }
                            }

                            RowLayout {
                                Layout.fillWidth: true
                                Text { text: "Crater Floor (1310nm Refocus):"; color: "#94a3b8"; font.pixelSize: 12 }
                                Item { Layout.fillWidth: true }
                                Text {
                                    text: (root.safetyViewModel ? root.safetyViewModel.craterDepthMm.toFixed(3) : "0.000") +
                                          " mm · Tile " + (root.safetyViewModel ? root.safetyViewModel.activeTileIndex : 0) + "/16"
                                    color: "#10b981"; font.bold: true; font.pixelSize: 12
                                }
                            }

                            Rectangle {
                                Layout.fillWidth: true
                                implicitHeight: gearText.implicitHeight + 10
                                radius: 5
                                color: (root.safetyViewModel && root.safetyViewModel.isFeatheringGear) ? "#064e3b" : "#0c4a6e"
                                border.color: (root.safetyViewModel && root.safetyViewModel.isFeatheringGear) ? "#10b981" : "#0284c7"
                                Text {
                                    id: gearText
                                    anchors.centerIn: parent
                                    text: root.safetyViewModel
                                        ? root.safetyViewModel.ablationGearText
                                        : "GEAR 1: 1.0 MHz BULK CLEARANCE (2.5 µJ)"
                                    color: "#f8fafc"
                                    font.pixelSize: 10
                                    font.bold: true
                                    font.family: "Menlo"
                                }
                            }

                            Text {
                                Layout.fillWidth: true
                                text: "AOM: " + (root.safetyViewModel ? root.safetyViewModel.aomStateText : "BLANKED (<1µs)") +
                                      " | Blade: " + (root.safetyViewModel ? root.safetyViewModel.shutterStateText : "DROPPED_SAFE") +
                                      " | Purge: " + (root.safetyViewModel ? root.safetyViewModel.dryGasPurgeLMin.toFixed(1) : "1.4") + " L/min"
                                color: "#94a3b8"
                                font.family: "Menlo"
                                font.pixelSize: 10
                            }
                        }
                    }

                    // Foot Pedal Dead-Man Control
                    Rectangle {
                        Layout.fillWidth: true
                        height: 80
                        color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#451a03" : "#020617"
                        radius: 8
                        border.color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#f59e0b" : "#1e293b"

                        RowLayout {
                            anchors.fill: parent
                            anchors.margins: 14
                            spacing: 12

                            CockpitIcon {
                                name: "pedal"
                                size: 30
                                color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#f59e0b" : "#38bdf8"
                            }

                            Column {
                                Layout.fillWidth: true
                                Text {
                                    text: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "FOOT PEDAL DEPRESSED" : "FOOT PEDAL RELEASED"
                                    color: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "#f59e0b" : "#94a3b8"
                                    font.bold: true
                                    font.pixelSize: 12
                                }
                                Text {
                                    text: "Dead-man switch arms 20 kHz emission"
                                    color: "#64748b"
                                    font.pixelSize: 11
                                }
                            }

                            Button {
                                text: (root.safetyViewModel && root.safetyViewModel.isVetoLocked)
                                      ? "Veto Locked"
                                      : ((root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "Release" : "Press Pedal")
                                enabled: root.safetyViewModel && !root.safetyViewModel.isVetoLocked && !root.safetyViewModel.isMotionTripped
                                onClicked: {
                                    if (root.safetyViewModel) {
                                        root.safetyViewModel.setFootPedal(!root.safetyViewModel.isFootPedalPressed);
                                        if (!root.safetyViewModel.isFootPedalPressed) {
                                            root.safetyViewModel.stopSimulatedAblation();
                                        } else {
                                            root.safetyViewModel.startSimulatedAblation();
                                        }
                                    }
                                }
                            }
                        }
                    }

                    // Active Motion Stabilization & Residual Watchdog
                    Rectangle {
                        Layout.fillWidth: true
                        implicitHeight: motionCol.implicitHeight + 24
                        color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#7f1d1d" : "#020617"
                        radius: 8
                        border.color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#334155"

                        ColumnLayout {
                            id: motionCol
                            anchors.fill: parent
                            anchors.margins: 12
                            spacing: 6

                            RowLayout {
                                Layout.fillWidth: true
                                spacing: 6
                                CockpitIcon {
                                    name: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "warning" : "check"
                                    size: 16
                                    color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#10b981"
                                }
                                Text {
                                    text: "Docked Servo Stabilization (Residual Limit " + (root.safetyViewModel ? root.safetyViewModel.watchdogLimitUm.toFixed(0) : "20") + " µm):"
                                    color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#fca5a5" : "#94a3b8"
                                    font.bold: true
                                    font.pixelSize: 11
                                }
                                Item { Layout.fillWidth: true }
                                Text {
                                    text: (root.safetyViewModel ? root.safetyViewModel.displacementUm.toFixed(1) : "0.0") + " µm"
                                    color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#10b981"
                                    font.bold: true
                                    font.pixelSize: 12
                                }
                            }

                            Text {
                                Layout.fillWidth: true
                                text: (root.safetyViewModel ? root.safetyViewModel.skirtSealSummary : "4/4 Skirt [26, 25, 25, 26 mmHg]") +
                                      " | Breath/Pulse: " + (root.safetyViewModel ? root.safetyViewModel.rawPatientMotionUm.toFixed(1) : "0.0") +
                                      " µm − Galvo " + (root.safetyViewModel ? root.safetyViewModel.galvoCompensationUm.toFixed(1) : "0.0") + " µm"
                                color: "#38bdf8"
                                font.family: "Menlo"
                                font.pixelSize: 10
                            }

                            RowLayout {
                                Layout.fillWidth: true
                                spacing: 8

                                Button {
                                    Layout.fillWidth: true
                                    text: "Breath/Pulse (75 µm)"
                                    onClicked: {
                                        if (root.safetyViewModel) root.safetyViewModel.simulatePhysiologicalBreathPulse(75.0);
                                    }
                                }

                                Button {
                                    Layout.fillWidth: true
                                    text: "Cough/Slip (+25 µm)"
                                    onClicked: {
                                        if (root.safetyViewModel) root.safetyViewModel.injectPatientMotion(25.0);
                                    }
                                }

                                Button {
                                    Layout.preferredWidth: 90
                                    visible: root.safetyViewModel && root.safetyViewModel.isMotionTripped
                                    text: "Reset Trip"
                                    onClicked: {
                                        if (root.safetyViewModel) root.safetyViewModel.resetFault();
                                    }
                                }
                            }
                        }
                    }

                    Item { Layout.fillHeight: true }

                    // Sealed 5.0s Post-Actuation ULPA Aerosol Purge Interlock Banner
                    Rectangle {
                        Layout.fillWidth: true
                        visible: root.safetyViewModel ? (root.safetyViewModel.ablationProgress >= 100.0) : false
                        implicitHeight: flushCol.implicitHeight + 18
                        radius: 8
                        color: (root.safetyViewModel && root.safetyViewModel.isSafeToUndock) ? "#064e3b" : "#451a03"
                        border.color: (root.safetyViewModel && root.safetyViewModel.isSafeToUndock) ? "#10b981" : "#f59e0b"

                        ColumnLayout {
                            id: flushCol
                            anchors.fill: parent
                            anchors.margins: 9
                            spacing: 4
                            Text {
                                Layout.fillWidth: true
                                text: (root.safetyViewModel && root.safetyViewModel.isSafeToUndock)
                                    ? ("ULPA AEROSOL PURGE COMPLETE (" + root.safetyViewModel.plumeTurnovers.toFixed(1) + "× Turnovers) — MANIFOLD VENT UNLOCKED")
                                    : ("PURGING AEROSOL PLUME (" +
                                       (root.safetyViewModel ? root.safetyViewModel.plumeFlushSecondsLeft.toFixed(1) : "5.0") +
                                       "s · " + (root.safetyViewModel ? root.safetyViewModel.plumeTurnovers.toFixed(1) : "0.0") +
                                       "× / 12×) — MANIFOLD VENT LOCKED")
                                color: "#f8fafc"
                                font.bold: true
                                font.pixelSize: 10
                                font.family: "Menlo"
                            }
                        }
                    }

                    // Complete & Verify Button (gated by 5.0s ULPA Purge, or Forensic Export on Veto)
                    Button {
                        id: finishBtn
                        Layout.fillWidth: true
                        Layout.preferredHeight: 52
                        enabled: root.safetyViewModel &&
                                 (root.safetyViewModel.isVetoLocked ||
                                  (root.safetyViewModel.ablationProgress >= 100.0 &&
                                   root.safetyViewModel.isSafeToUndock &&
                                   !root.safetyViewModel.isMotionTripped))
                        contentItem: RowLayout {
                            spacing: 10
                            anchors.centerIn: parent
                            Text {
                                text: (root.safetyViewModel && root.safetyViewModel.isVetoLocked)
                                      ? (root.workflowViewModel ? root.workflowViewModel.vetoReasonBadge : "BRIGHT-LINE SAFETY VETO LOCKED — EXPORT 524B LEDGER")
                                      : ((root.safetyViewModel && root.safetyViewModel.isPlumeFlushActive)
                                         ? "PURGING SEALED MANIFOLD BEFORE UNDOCK..."
                                         : "SAFE TO UNDOCK — ARCHIVE 3D DIGITAL RECORD")
                                color: finishBtn.enabled ? "#ffffff" : "#64748b"
                                font.bold: true
                                font.pixelSize: 12
                                font.letterSpacing: 0.8
                            }
                            CockpitIcon {
                                name: "arrow_right"
                                size: 16
                                color: finishBtn.enabled ? "#10b981" : "#64748b"
                            }
                        }
                        background: Rectangle {
                            color: finishBtn.enabled ? (finishBtn.down ? "#065f46" : "#059669") : "#1e293b"
                            radius: 8
                        }
                        onClicked: {
                            if (root.workflowViewModel) root.workflowViewModel.concludeProcedure();
                        }
                    }
                }
            }
        }
    }
}
