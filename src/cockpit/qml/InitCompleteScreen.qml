import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 860)
        spacing: 24

        // Emerald Initialization Complete Banner
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 18
            Rectangle {
                width: 72; height: 64; radius: 14
                color: "#064e3b"
                border.color: "#10b981"
                border.width: 2
                Text {
                    anchors.centerIn: parent
                    text: workflowViewModel ? workflowViewModel.indicationBadge : "SC-OS"
                    font.pixelSize: 18
                    font.bold: true
                    color: "#34d399"
                }
            }
            Column {
                spacing: 4
                Text {
                    text: "WORKSTATION INITIALIZATION COMPLETE"
                    font.pixelSize: 22
                    font.bold: true
                    color: "#10b981"
                    font.letterSpacing: 1.8
                }
                Text {
                    text: "ECDSA P-256 INDICATION PROFILE VERIFIED & PERSISTED TO ENCRYPTED LOCAL STORE (SCES)"
                    font.pixelSize: 11
                    font.bold: true
                    color: "#6ee7b7"
                }
            }
        }

        // Bound Specialty & Guardrail Summary Card
        Rectangle {
            Layout.fillWidth: true
            height: 290
            color: "#0f172a"
            radius: 12
            border.color: "#10b981"
            border.width: 1

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 26
                spacing: 16

                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: workflowViewModel ? workflowViewModel.indicationTitle : "Provisioned Specialty"
                        font.pixelSize: 18
                        font.bold: true
                        color: "#f8fafc"
                    }
                    Item { Layout.fillWidth: true }
                    Rectangle {
                        radius: 12
                        color: "#052e16"
                        border.color: "#22c55e"
                        implicitWidth: verText.implicitWidth + 20
                        implicitHeight: 26
                        Text {
                            id: verText
                            anchors.centerIn: parent
                            text: "ECDSA SIGNATURE VERIFIED"
                            color: "#bbf7d0"
                            font.bold: true
                            font.pixelSize: 11
                        }
                    }
                }

                GridLayout {
                    Layout.fillWidth: true
                    columns: 2
                    rowSpacing: 12
                    columnSpacing: 16

                    Rectangle {
                        Layout.fillWidth: true; height: 64; radius: 8; color: "#020617"; border.color: "#1e293b"
                        Column {
                            anchors.verticalCenter: parent.verticalCenter; anchors.left: parent.left; anchors.leftMargin: 14; spacing: 2
                            Text { text: "PROVISIONED SENSOR & ACTUATOR SKU"; color: "#94a3b8"; font.pixelSize: 10; font.bold: true }
                            Text { text: workflowViewModel ? workflowViewModel.handpieceSku : "SC-MUX-UNIVERSAL-V1"; color: "#38bdf8"; font.pixelSize: 15; font.bold: true }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 64; radius: 8; color: "#020617"; border.color: "#1e293b"
                        Column {
                            anchors.verticalCenter: parent.verticalCenter; anchors.left: parent.left; anchors.leftMargin: 14; spacing: 2
                            Text { text: "ENFORCED MOTION WATCHDOG LIMIT"; color: "#94a3b8"; font.pixelSize: 10; font.bold: true }
                            Text { text: (safetyViewModel ? safetyViewModel.watchdogLimitUm.toFixed(1) : "20.0") + " µm (120 Hz Sub-Frame Trip)"; color: "#34d399"; font.pixelSize: 15; font.bold: true }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 64; radius: 8; color: "#020617"; border.color: "#1e293b"
                        Column {
                            anchors.verticalCenter: parent.verticalCenter; anchors.left: parent.left; anchors.leftMargin: 14; spacing: 2
                            Text { text: "PULSE CEILING & STROMAL CUSHION"; color: "#94a3b8"; font.pixelSize: 10; font.bold: true }
                            Text {
                                text: "< " + (workflowViewModel ? workflowViewModel.maxPulseEnergyNj.toFixed(0) : "250") + " nJ • " +
                                      (workflowViewModel ? workflowViewModel.stromalCushionUm.toFixed(0) : "75") + " µm Cushion"
                                color: "#f8fafc"; font.pixelSize: 15; font.bold: true
                            }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 64; radius: 8; color: "#020617"; border.color: "#1e293b"
                        Column {
                            anchors.verticalCenter: parent.verticalCenter; anchors.left: parent.left; anchors.leftMargin: 14; spacing: 2
                            Text { text: "DICOM & SNOMED RESEARCH PROFILE"; color: "#94a3b8"; font.pixelSize: 10; font.bold: true }
                            Text {
                                text: (workflowViewModel ? workflowViewModel.dicomBodyPart : "MULTIMODAL") +
                                      " • SNOMED " + (workflowViewModel ? workflowViewModel.snomedProcedure : "387713003")
                                color: "#f8fafc"; font.pixelSize: 15; font.bold: true
                            }
                        }
                    }
                }

                Text {
                    text: "Packet SHA-256: " + (workflowViewModel ? workflowViewModel.packetSha256 : "")
                    color: "#64748b"
                    font.pixelSize: 11
                    font.family: "Menlo, Courier, monospace"
                    elide: Text.ElideMiddle
                    Layout.fillWidth: true
                }
            }
        }

        // Proceed to First-Time Workstation Boot Button
        Button {
            id: bootBtn
            Layout.alignment: Qt.AlignHCenter
            Layout.preferredWidth: 480
            Layout.preferredHeight: 56
            contentItem: RowLayout {
                spacing: 12
                anchors.centerIn: parent
                Text {
                    text: "BOOT " + (workflowViewModel ? workflowViewModel.indicationTitle.toUpperCase() : "WORKSTATION") + " FOR FIRST TIME"
                    color: "#ffffff"
                    font.bold: true
                    font.pixelSize: 14
                    font.letterSpacing: 1
                }
                CockpitIcon {
                    name: "arrow_right"
                    color: "#bbf7d0"
                    size: 18
                }
            }
            background: Rectangle {
                color: bootBtn.down ? "#047857" : (bootBtn.hovered ? "#10b981" : "#059669")
                radius: 10
                border.color: "#34d399"
                border.width: 1
            }
            onClicked: {
                if (workflowViewModel) {
                    workflowViewModel.bootProvisionedWorkstation();
                }
            }
        }
    }
}
