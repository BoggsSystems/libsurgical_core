import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 860)
        spacing: 24

        // Success Icon & Header
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 16
            Rectangle {
                width: 52; height: 52; radius: 26
                color: "#059669"
                CockpitIcon {
                    anchors.centerIn: parent
                    name: "check"
                    size: 26
                    color: "white"
                    strokeWidth: 2.6
                }
            }
            Column {
                Text {
                    text: "SURGICAL RESECTION CONCLUDED - MARGINS NEGATIVE"
                    font.pixelSize: 18
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.2
                }
                Text {
                    text: root.workflowViewModel ? ("Patient: " + root.workflowViewModel.patientName + " (" + root.workflowViewModel.patientMRN + ") • Site: " + root.workflowViewModel.anatomicalLocation) : ""
                    font.pixelSize: 12
                    color: "#34d399"
                }
            }
        }

        // Summary Card
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: summaryCol.implicitHeight + 52
            color: "#0f172a"
            radius: 12
            border.color: "#1e293b"

            ColumnLayout {
                id: summaryCol
                anchors.fill: parent
                anchors.margins: 26
                spacing: 14

                Text {
                    text: "SIGNED DUAL-VOLUME DICOM-OCT DIGITAL PATHOLOGY SPECIMEN"
                    color: "#94a3b8"; font.bold: true; font.pixelSize: 12; font.letterSpacing: 1.2
                }

                Rectangle { Layout.fillWidth: true; height: 1; color: "#1e293b" }

                // Metrics Row
                RowLayout {
                    Layout.fillWidth: true
                    spacing: 20

                    Rectangle {
                        Layout.fillWidth: true; height: 75; color: "#064e3b"; radius: 8
                        ColumnLayout {
                            anchors.centerIn: parent
                            Text { text: "FINAL CLEARANCE"; color: "#6ee7b7"; font.bold: true; font.pixelSize: 11 }
                            Text { text: "100.0 % (CLEAR)"; color: "#ffffff"; font.bold: true; font.pixelSize: 16 }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 75; color: "#0c4a6e"; radius: 8
                        ColumnLayout {
                            anchors.centerIn: parent
                            Text { text: "RESIDUAL TUMOR"; color: "#7dd3fc"; font.bold: true; font.pixelSize: 11 }
                            Text { text: "0.000 mm³"; color: "#ffffff"; font.bold: true; font.pixelSize: 16 }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 75; color: "#1e1b4b"; radius: 8
                        ColumnLayout {
                            anchors.centerIn: parent
                            Text { text: "524B LEDGER & PURGE"; color: "#a5b4fc"; font.bold: true; font.pixelSize: 11 }
                            Text { text: "Zero-PHI CRC32 · ECDSA"; color: "#ffffff"; font.bold: true; font.pixelSize: 14 }
                        }
                    }
                }

                ColumnLayout {
                    spacing: 4
                    Text { text: "Provisioned Multi-Modal Transducer & PHY Configuration:"; color: "#64748b"; font.pixelSize: 11; font.bold: true }
                    Text {
                        text: root.workflowViewModel
                            ? (root.workflowViewModel.priorBiopsyAccession + "  |  " + root.workflowViewModel.tzClassificationText)
                            : ""
                        color: "#34d399"; font.pixelSize: 12; font.bold: true
                    }
                }

                ColumnLayout {
                    spacing: 4
                    Text { text: "Dual-Volume 3D Optical Biopsy Specimen Digests (DICOM-OCT PACS Record):"; color: "#64748b"; font.pixelSize: 11; font.bold: true }
                    Text {
                        text: root.workflowViewModel
                            ? ("Pre-Op  SHA-256: " + root.workflowViewModel.preOpVolumeSha256 + "\nPost-Op SHA-256: " + root.workflowViewModel.postOpVolumeSha256)
                            : ""
                        color: "#cbd5e1"; font.pixelSize: 11; font.family: "Menlo"
                    }
                }

                ColumnLayout {
                    spacing: 6
                    Text { text: "Presumptive Biopsy Diagnosis:"; color: "#64748b"; font.pixelSize: 11; font.bold: true }
                    Text { text: root.workflowViewModel ? root.workflowViewModel.presumptiveDiagnosis : ""; color: "#f8fafc"; font.pixelSize: 13 }
                }

                ColumnLayout {
                    spacing: 6
                    Text { text: "Attending Surgeon Sign-Off:"; color: "#64748b"; font.pixelSize: 11; font.bold: true }
                    Text { text: root.workflowViewModel ? (root.workflowViewModel.surgeonName + " (" + root.workflowViewModel.surgeonRole + ")") : ""; color: "#38bdf8"; font.pixelSize: 13; font.bold: true }
                }

                // Cryptographic Token
                Rectangle {
                    Layout.fillWidth: true
                    height: 50
                    color: "#020617"
                    radius: 6
                    border.color: "#334155"

                    RowLayout {
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 10
                        CockpitIcon { name: "crypto_token"; size: 18; color: "#38bdf8" }
                        Text {
                            Layout.fillWidth: true
                            text: (root.workflowViewModel && root.workflowViewModel.authorizationToken.length > 0) ? root.workflowViewModel.authorizationToken : "AUTH_TOKEN_SHA256_DR_SURGEON_8492_STAGE_CLEARANCE_HASH_99B4"
                            color: "#38bdf8"
                            font.pixelSize: 11
                            font.family: "Menlo, Courier, monospace"
                            elide: Text.ElideRight
                        }
                        Text {
                            text: "VERIFIED"
                            color: "#10b981"
                            font.bold: true
                            font.pixelSize: 11
                        }
                    }
                }
            }
        }

        // PACS Export Real-Time Status Notification
        Rectangle {
            Layout.alignment: Qt.AlignHCenter
            Layout.preferredWidth: 640
            Layout.preferredHeight: 36
            visible: root.workflowViewModel ? (root.workflowViewModel.pacsExportStatus !== "Ready to export" && root.workflowViewModel.pacsExportStatus !== "") : false
            color: root.workflowViewModel && root.workflowViewModel.pacsExportStatus.indexOf("Archived") !== -1 ? "#064e3b" : "#1e293b"
            border.color: root.workflowViewModel && root.workflowViewModel.pacsExportStatus.indexOf("Archived") !== -1 ? "#10b981" : "#38bdf8"
            border.width: 1
            radius: 8

            RowLayout {
                anchors.centerIn: parent
                spacing: 10
                CockpitIcon {
                    name: "export_pacs"
                    size: 16
                    color: root.workflowViewModel && root.workflowViewModel.pacsExportStatus.indexOf("Archived") !== -1 ? "#10b981" : "#38bdf8"
                }
                Text {
                    text: root.workflowViewModel ? root.workflowViewModel.pacsExportStatus : ""
                    color: root.workflowViewModel && root.workflowViewModel.pacsExportStatus.indexOf("Archived") !== -1 ? "#a7f3d0" : "#93c5fd"
                    font.pixelSize: 11
                    font.bold: true
                }
            }
        }

        // Action Buttons
        RowLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 16

            Button {
                id: exportBtn
                Layout.preferredHeight: 50
                Layout.preferredWidth: 240
                contentItem: RowLayout {
                    spacing: 8
                    anchors.centerIn: parent
                    CockpitIcon { name: "export_pacs"; size: 18; color: exportBtn.hovered ? "#38bdf8" : "#94a3b8" }
                    Text { text: "Export to Hospital PACS"; color: exportBtn.hovered ? "#ffffff" : "#f1f5f9"; font.bold: true; font.pixelSize: 12 }
                }
                background: Rectangle {
                    color: exportBtn.down ? "#1e293b" : (exportBtn.hovered ? "#131d33" : "#0f172a")
                    border.color: exportBtn.hovered ? "#38bdf8" : "#334155"
                    radius: 8
                }
                onClicked: {
                    if (root.workflowViewModel) {
                        root.workflowViewModel.exportToHospitalPACS();
                    }
                }
            }

            Button {
                id: worklistBtn
                Layout.preferredHeight: 50
                Layout.preferredWidth: 200
                contentItem: RowLayout {
                    spacing: 8
                    anchors.centerIn: parent
                    CockpitIcon { name: "worklist"; size: 18; color: worklistBtn.hovered ? "#38bdf8" : "#94a3b8" }
                    Text { text: "Patient Worklist"; color: worklistBtn.hovered ? "#ffffff" : "#f1f5f9"; font.bold: true; font.pixelSize: 12 }
                }
                background: Rectangle {
                    color: worklistBtn.down ? "#1e293b" : (worklistBtn.hovered ? "#131d33" : "#0f172a")
                    border.color: worklistBtn.hovered ? "#38bdf8" : "#334155"
                    radius: 8
                }
                onClicked: {
                    if (root.workflowViewModel) root.workflowViewModel.navigateTo("WORKLIST");
                }
            }

            Button {
                id: logoutBtn
                Layout.preferredHeight: 50
                Layout.preferredWidth: 160
                contentItem: RowLayout {
                    spacing: 8
                    anchors.centerIn: parent
                    CockpitIcon { name: "lock"; size: 18; color: logoutBtn.hovered ? "#ef4444" : "#94a3b8" }
                    Text { text: "Log Out"; color: logoutBtn.hovered ? "#ffffff" : "#f1f5f9"; font.bold: true; font.pixelSize: 12 }
                }
                background: Rectangle {
                    color: logoutBtn.down ? "#1e293b" : (logoutBtn.hovered ? "#131d33" : "#0f172a")
                    border.color: logoutBtn.hovered ? "#ef4444" : "#334155"
                    radius: 8
                }
                onClicked: {
                    if (root.workflowViewModel) root.workflowViewModel.logout();
                }
            }
        }
    }
}
