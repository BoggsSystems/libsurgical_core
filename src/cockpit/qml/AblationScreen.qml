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
                    text: "SURGICAL LASER ABLATION EXECUTION - 20 kHz HIGH-REPETITION RESECTION"
                    font.pixelSize: 16
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.2
                }
                Text {
                    text: root.workflowViewModel ? ("Target: " + root.workflowViewModel.anatomicalLocation + " | Patient: " + root.workflowViewModel.patientName + " (" + root.workflowViewModel.patientMRN + ")") : ""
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
                        text: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "SAFETY TRIP" : ((root.safetyViewModel && root.safetyViewModel.isLaserFiring) ? "EMITTING ACTIVE" : "LASER ARMED")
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

                    Text {
                        text: "COAXIAL LASER DELIVERY & REAL-TIME CAVITATION FEEDBACK"
                        color: "#94a3b8"; font.bold: true; font.pixelSize: 11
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

                            // Outer skin tissue background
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

                    // Progress Metrics Card
                    Rectangle {
                        Layout.fillWidth: true
                        height: 120
                        color: "#020617"
                        radius: 8
                        border.color: "#1e293b"

                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 14
                            spacing: 8

                            RowLayout {
                                Text { text: "Stage Ablation Progress:"; color: "#94a3b8"; font.pixelSize: 12 }
                                Item { Layout.fillWidth: true }
                                Text { text: (root.safetyViewModel ? root.safetyViewModel.ablationProgress.toFixed(1) : "0.0") + " %"; color: "#38bdf8"; font.bold: true; font.pixelSize: 14 }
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
                                        color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#0284c7"
                                    }
                                }
                            }

                            RowLayout {
                                Text { text: "Cavitation Depth (Z):"; color: "#94a3b8"; font.pixelSize: 12 }
                                Item { Layout.fillWidth: true }
                                Text { text: (root.safetyViewModel ? root.safetyViewModel.craterDepthMm.toFixed(3) : "0.000") + " mm"; color: "#10b981"; font.bold: true; font.pixelSize: 13 }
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
                                text: (root.safetyViewModel && root.safetyViewModel.isFootPedalPressed) ? "Release" : "Press Pedal"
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

                    // HIL Motion Injection Test
                    Rectangle {
                        Layout.fillWidth: true
                        height: 90
                        color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#7f1d1d" : "#020617"
                        radius: 8
                        border.color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#334155"

                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 12
                            spacing: 6

                            RowLayout {
                                spacing: 6
                                CockpitIcon {
                                    name: "warning"
                                    size: 16
                                    color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#f59e0b"
                                }
                                Text {
                                    text: "Motion Watchdog Test (Sub-50 µs Trip):"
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

                            RowLayout {
                                Layout.fillWidth: true
                                spacing: 8

                                Button {
                                    Layout.fillWidth: true
                                    text: "Inject Motion (250 µm)"
                                    onClicked: {
                                        if (root.safetyViewModel) root.safetyViewModel.injectPatientMotion(250.0);
                                    }
                                }

                                Button {
                                    Layout.preferredWidth: 100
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

                    // Complete & Verify Button
                    Button {
                        id: finishBtn
                        Layout.fillWidth: true
                        Layout.preferredHeight: 52
                        enabled: root.safetyViewModel && root.safetyViewModel.ablationProgress >= 100.0 && !root.safetyViewModel.isMotionTripped
                        contentItem: RowLayout {
                            spacing: 10
                            anchors.centerIn: parent
                            Text {
                                text: "TRIGGER RESCAN & VERIFY CLEARANCE"
                                color: finishBtn.enabled ? "#ffffff" : "#64748b"
                                font.bold: true
                                font.pixelSize: 13
                                font.letterSpacing: 1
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
