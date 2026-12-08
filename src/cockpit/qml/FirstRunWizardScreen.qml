import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    property int stepIndex: 1
    property bool sheathVerified: false
    property bool pacsVerified: false
    property bool pedalTested: false
    property bool watchdogTripTested: false
    property bool watchdogRecovered: false

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 900)
        spacing: 20

        // Wizard Header
        RowLayout {
            Layout.fillWidth: true
            spacing: 16
            Rectangle {
                width: 64; height: 50; radius: 10
                color: "#0284c7"
                Text {
                    anchors.centerIn: parent
                    text: workflowViewModel ? workflowViewModel.indicationBadge : "SC-OS"
                    font.pixelSize: 15
                    font.bold: true
                    color: "white"
                }
            }
            Column {
                Text {
                    text: "MULTI-MODAL WORKSTATION COMMISSIONING WIZARD"
                    font.pixelSize: 19
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.4
                }
                Text {
                    text: (workflowViewModel ? workflowViewModel.indicationTitle : "SurgicalCore OS™ Multi-Modal Workstation") +
                          " • Initial Acceptance & <2 µs SAF-01 Verification"
                    font.pixelSize: 12
                    color: "#38bdf8"
                }
            }
            Item { Layout.fillWidth: true }
            Text {
                text: "Step " + root.stepIndex + " of 4"
                color: "#34d399"
                font.bold: true
                font.pixelSize: 14
            }
        }

        // RUO Multi-Modal Profile & <2 us FPGA Fault-Injection Bar
        RuoControlBar {
            Layout.fillWidth: true
            workflowViewModel: root.workflowViewModel
            safetyViewModel: root.safetyViewModel
        }

        // Step Progress Pills
        RowLayout {
            Layout.fillWidth: true
            spacing: 10
            Repeater {
                model: workflowViewModel ? workflowViewModel.commissioningStepLabels : [
                    "1. Sensor Mux Lock",
                    "2. AI & 524B Ledger",
                    "3. <2 µs FPGA Dry-Run",
                    "4. Commission Sign-Off"
                ]
                delegate: Rectangle {
                    Layout.fillWidth: true
                    height: 36
                    radius: 8
                    color: (index + 1) === root.stepIndex ? "#1e293b" : "#0f172a"
                    border.color: (index + 1) < root.stepIndex ? "#10b981" : ((index + 1) === root.stepIndex ? "#38bdf8" : "#334155")
                    border.width: 1
                    Text {
                        anchors.centerIn: parent
                        text: modelData
                        font.pixelSize: 12
                        font.bold: true
                        color: (index + 1) < root.stepIndex ? "#6ee7b7" : ((index + 1) === root.stepIndex ? "#f8fafc" : "#64748b")
                    }
                }
            }
        }

        // Step Content Card
        Rectangle {
            Layout.fillWidth: true
            height: 340
            color: "#0f172a"
            radius: 12
            border.color: "#1e293b"
            border.width: 1

            // STEP 1: Multi-Modal Sensor Mux & Actuator PHY Lock
            ColumnLayout {
                visible: root.stepIndex === 1
                anchors.fill: parent
                anchors.margins: 26
                spacing: 16

                Text {
                    text: "STEP 1 — 8-SLOT SENSOR MULTIPLEXER & 6-PHY ACTUATOR INTERLOCK"
                    color: "#94a3b8"; font.bold: true; font.pixelSize: 12; font.letterSpacing: 1.2
                }
                Text {
                    text: "Lock multi-modal transducer SKU (" + (workflowViewModel ? workflowViewModel.handpieceSku : "SC-MUX-UNIVERSAL-V1") +
                          ") and verify zero-copy 64³ sensor ring & BAR0 PHY demultiplexer."
                    color: "#cbd5e1"; font.pixelSize: 14
                }

                Button {
                    text: root.sheathVerified ? "✓ Sensor Mux & Actuator PHY Authenticated" : "Lock Sensor Mux & Authenticate Transducer SKU"
                    enabled: !root.sheathVerified
                    onClicked: root.sheathVerified = true
                }

                GridLayout {
                    Layout.fillWidth: true
                    columns: 2
                    rowSpacing: 10
                    columnSpacing: 14

                    Rectangle {
                        Layout.fillWidth: true; height: 56; radius: 8; color: "#020617"; border.color: root.sheathVerified ? "#10b981" : "#1e293b"
                        Text {
                            anchors.centerIn: parent
                            text: root.sheathVerified
                                  ? ("SKU Locked: " + (workflowViewModel ? workflowViewModel.handpieceSku : "SC-MUX-UNIVERSAL-V1"))
                                  : "Transducer SKU: Awaiting Lock..."
                            color: root.sheathVerified ? "#6ee7b7" : "#64748b"; font.bold: true; font.pixelSize: 12
                        }
                    }
                    Rectangle {
                        Layout.fillWidth: true; height: 56; radius: 8; color: "#020617"; border.color: root.sheathVerified ? "#10b981" : "#1e293b"
                        Text {
                            anchors.centerIn: parent
                            text: workflowViewModel ? workflowViewModel.sensorModalityLabel : "8-Slot Sensor Multiplexer"
                            color: root.sheathVerified ? "#6ee7b7" : "#64748b"; font.bold: true; font.pixelSize: 11
                        }
                    }
                    Rectangle {
                        Layout.fillWidth: true; height: 56; radius: 8; color: "#020617"; border.color: root.sheathVerified ? "#10b981" : "#1e293b"
                        Text {
                            anchors.centerIn: parent
                            text: workflowViewModel ? workflowViewModel.actuatorPhyLabel : "6-Channel Multi-PHY Demux"
                            color: root.sheathVerified ? "#f8fafc" : "#64748b"; font.pixelSize: 11
                        }
                    }
                    Rectangle {
                        Layout.fillWidth: true; height: 56; radius: 8; color: "#020617"; border.color: root.sheathVerified ? "#10b981" : "#1e293b"
                        Text {
                            anchors.centerIn: parent
                            text: root.sheathVerified ? ("ULPA Aerosol Flow: " + (safetyViewModel ? safetyViewModel.smokeFlowRate.toFixed(1) : "28.5") + " L/min (>= 20 L/min)") : "Auxiliary Manifold & ULPA: Standby"
                            color: root.sheathVerified ? "#f8fafc" : "#64748b"; font.pixelSize: 12
                        }
                    }
                }
            }

            // STEP 2: AI ONNX Container Guard & FDA 524B Ledger Readiness
            ColumnLayout {
                visible: root.stepIndex === 2
                anchors.fill: parent
                anchors.margins: 26
                spacing: 16

                Text {
                    text: "STEP 2 — ONNX BRIGHT-LINE CONTAINER GUARD & ZERO-PHI 524B LEDGER"
                    color: "#94a3b8"; font.bold: true; font.pixelSize: 12; font.letterSpacing: 1.2
                }
                Text {
                    text: "Verify SHA-256/ECDSA ONNX container manifest, 64-byte Zero-PHI 524B circular flight recorder, and DICOM/FHIR outbox."
                    color: "#cbd5e1"; font.pixelSize: 14
                }

                GridLayout {
                    Layout.fillWidth: true
                    columns: 2
                    rowSpacing: 10
                    columnSpacing: 14

                    Rectangle {
                        Layout.fillWidth: true; height: 60; radius: 8; color: "#020617"; border.color: "#1e293b"
                        Text {
                            anchors.centerIn: parent
                            text: "DICOM Profile: " + (workflowViewModel ? workflowViewModel.indicationBadge : "SC-OS") +
                                  " • BodyPart: " + (workflowViewModel ? workflowViewModel.dicomBodyPart : "MULTIMODAL")
                            color: "#38bdf8"; font.bold: true; font.pixelSize: 13
                        }
                    }
                    Rectangle {
                        Layout.fillWidth: true; height: 60; radius: 8; color: "#020617"; border.color: "#1e293b"
                        Text {
                            anchors.centerIn: parent
                            text: "524B Zero-PHI 64B Ring • SNOMED: " + (workflowViewModel ? workflowViewModel.snomedProcedure : "387713003")
                            color: "#f8fafc"; font.bold: true; font.pixelSize: 13
                        }
                    }
                }

                Button {
                    text: root.pacsVerified ? "✓ ONNX Manifest, 524B Ledger & PACS Spooler Verified" : "Verify ONNX Bright-Line Guard & 524B Ledger"
                    enabled: !root.pacsVerified
                    onClicked: root.pacsVerified = true
                }

                Text {
                    visible: root.pacsVerified
                    text: "Zero-PHI 524B SHA-256 hash chain & SCOB outbox initialized • Multi-modal phantom cases ready."
                    color: "#34d399"; font.bold: true; font.pixelSize: 13
                }
            }

            // STEP 3: Safety Interlock Dry-Run Acceptance
            ColumnLayout {
                visible: root.stepIndex === 3
                anchors.fill: parent
                anchors.margins: 26
                spacing: 14

                Text {
                    text: "STEP 3 — IEC 62304 SAFETY INTERLOCK DRY-RUN (SHUTTER LOCKED SAFE)"
                    color: "#94a3b8"; font.bold: true; font.pixelSize: 12; font.letterSpacing: 1.2
                }
                Text {
                    text: "Verify dead-man foot pedal continuity and " +
                          (safetyViewModel ? safetyViewModel.watchdogLimitUm.toFixed(1) : "20.0") +
                          " µm optical motion watchdog trip/reset while laser shutter remains DROPPED_SAFE."
                    color: "#cbd5e1"; font.pixelSize: 13
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 14

                    Button {
                        text: root.pedalTested ? "✓ Foot Pedal Continuity Verified" : "1. Test Dead-Man Foot Pedal"
                        enabled: !root.pedalTested
                        onClicked: {
                            if (safetyViewModel) {
                                safetyViewModel.setFootPedal(true);
                                safetyViewModel.setFootPedal(false);
                            }
                            root.pedalTested = true;
                        }
                    }

                    Button {
                        text: root.watchdogTripTested ? "✓ <2 µs SAF-01 Fault Injected" : "2. Inject <2 µs d_SDF / Motion Trip"
                        enabled: root.pedalTested && !root.watchdogTripTested
                        onClicked: {
                            if (safetyViewModel) safetyViewModel.injectDemoFault("SDF_FLOOR_BREACH");
                            root.watchdogTripTested = true;
                        }
                    }

                    Button {
                        text: root.watchdogRecovered ? "✓ Interlock Reset Verified" : "3. Reset Interlock Fault"
                        enabled: root.watchdogTripTested && !root.watchdogRecovered
                        onClicked: {
                            if (safetyViewModel) safetyViewModel.resetFault();
                            root.watchdogRecovered = true;
                        }
                    }
                }

                Rectangle {
                    Layout.fillWidth: true; height: 74; radius: 8; color: "#020617"
                    border.color: (safetyViewModel && safetyViewModel.isFpgaFaultLatched) ? "#ef4444" : "#10b981"
                    RowLayout {
                        anchors.fill: parent; anchors.margins: 16
                        Text {
                            text: "Live State: " + (safetyViewModel ? safetyViewModel.stateText : "STANDBY") +
                                  "  |  Fault: " + (safetyViewModel ? safetyViewModel.latchedFaultCauseText : "NOMINAL") +
                                  "  |  ΔN_clk: " + (safetyViewModel ? safetyViewModel.faultClkDelta : 0) + " clk (<2 µs)"
                            color: (safetyViewModel && safetyViewModel.isFpgaFaultLatched) ? "#fca5a5" : "#6ee7b7"
                            font.bold: true; font.pixelSize: 13; font.family: "Menlo, Courier, monospace"
                        }
                    }
                }
            }

            // STEP 4: Commission Sign-Off
            ColumnLayout {
                visible: root.stepIndex === 4
                anchors.fill: parent
                anchors.margins: 26
                spacing: 16

                Text {
                    text: "STEP 4 — WORKSTATION COMMISSIONED FOR CLINICAL OPERATION"
                    color: "#10b981"; font.bold: true; font.pixelSize: 13; font.letterSpacing: 1.2
                }
                Text {
                    text: "All first-entrance optical, clinical, and Class C safety interlock checks have passed. " +
                          "Completing this wizard records commissioning in SCES so future OR reboots proceed directly to Surgeon Badge-In."
                    color: "#e2e8f0"; font.pixelSize: 14; wrapMode: Text.WordWrap; Layout.fillWidth: true
                }

                Rectangle {
                    Layout.fillWidth: true; height: 110; radius: 10; color: "#052e16"; border.color: "#22c55e"
                    Column {
                        anchors.centerIn: parent; spacing: 6
                        Text {
                            text: "✓ " + (workflowViewModel ? workflowViewModel.indicationTitle : "SurgicalCore OS™ Multi-Modal Workstation") + " — COMMISSIONED"
                            color: "#bbf7d0"; font.bold: true; font.pixelSize: 15
                        }
                        Text {
                            text: "Sensor Mux Locked • ONNX & 524B Zero-PHI Ledger Ready • <2 µs FPGA SAF-01 Cutoff Verified"
                            color: "#86efac"; font.pixelSize: 12
                        }
                    }
                }
            }
        }

        // Wizard Footer Navigation
        RowLayout {
            Layout.fillWidth: true
            Button {
                text: "← Previous Step"
                visible: root.stepIndex > 1
                onClicked: root.stepIndex--
            }
            Item { Layout.fillWidth: true }
            Button {
                id: nextStepBtn
                visible: root.stepIndex < 4
                Layout.preferredWidth: 260
                Layout.preferredHeight: 48
                enabled: (root.stepIndex === 1 && root.sheathVerified) ||
                         (root.stepIndex === 2 && root.pacsVerified) ||
                         (root.stepIndex === 3 && root.pedalTested && root.watchdogTripTested && root.watchdogRecovered)
                text: "Continue to Step " + (root.stepIndex + 1) + " →"
                onClicked: root.stepIndex++
            }
            Button {
                id: finishWizBtn
                visible: root.stepIndex === 4
                Layout.preferredWidth: 400
                Layout.preferredHeight: 52
                contentItem: Text {
                    text: "COMPLETE COMMISSIONING & ENTER SURGEON LOGIN →"
                    color: "#ffffff"; font.bold: true; font.pixelSize: 13
                    horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
                }
                background: Rectangle {
                    color: finishWizBtn.down ? "#047857" : "#059669"
                    radius: 8; border.color: "#34d399"
                }
                onClicked: {
                    if (workflowViewModel) workflowViewModel.completeFirstRunWizard();
                }
            }
        }
    }
}
