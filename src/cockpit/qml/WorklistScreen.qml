import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null

    property int selectedIndex: 0

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 36
        spacing: 24

        // Top Navigation Bar
        RowLayout {
            Layout.fillWidth: true
            spacing: 16

            Rectangle {
                width: 36; height: 36; radius: 8
                color: "#0284c7"
                CockpitIcon {
                    anchors.centerIn: parent
                    name: "worklist"
                    size: 20
                    color: "#ffffff"
                }
            }

            Column {
                Text {
                    text: "HOSPITAL PACS / DICOM SURGICAL WORKLIST"
                    font.pixelSize: 18
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.2
                }
                Text {
                    text: root.workflowViewModel ? ("Operator: " + root.workflowViewModel.surgeonName + " (" + root.workflowViewModel.surgeonRole + ")") : ""
                    font.pixelSize: 12
                    color: "#38bdf8"
                }
            }

            Item { Layout.fillWidth: true }

            Button {
                id: logoutBtn
                contentItem: RowLayout {
                    spacing: 6
                    anchors.centerIn: parent
                    CockpitIcon { name: "lock"; size: 14; color: logoutBtn.hovered ? "#ef4444" : "#94a3b8" }
                    Text { text: "Log Out"; color: logoutBtn.hovered ? "#ffffff" : "#f1f5f9"; font.bold: true; font.pixelSize: 12 }
                }
                background: Rectangle {
                    color: logoutBtn.down ? "#1e293b" : "#0f172a"
                    border.color: logoutBtn.hovered ? "#ef4444" : "#334155"
                    radius: 6
                }
                onClicked: {
                    if (root.workflowViewModel) root.workflowViewModel.logout();
                }
            }
        }

        // Main Content: Left = Worklist Table, Right = Selected Patient Case Card
        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 20

            // Worklist List
            Rectangle {
                Layout.fillHeight: true
                Layout.preferredWidth: parent.width * 0.55
                color: "#0f172a"
                radius: 12
                border.color: "#1e293b"

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 20
                    spacing: 14

                    Text {
                        text: "SCHEDULED SURGICAL CASES (TODAY)"
                        color: "#94a3b8"
                        font.bold: true
                        font.pixelSize: 12
                        font.letterSpacing: 1.2
                    }

                    ListView {
                        id: caseList
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        clip: true
                        spacing: 10
                        model: root.workflowViewModel ? root.workflowViewModel.patientWorklist : []

                        delegate: Rectangle {
                            width: caseList.width
                            height: 80
                            color: (root.selectedIndex === index) ? "#1e293b" : (ma.containsMouse ? "#131d33" : "#0b1329")
                            radius: 8
                            border.color: (root.selectedIndex === index) ? "#38bdf8" : "#1e293b"
                            border.width: (root.selectedIndex === index) ? 2 : 1

                            MouseArea {
                                id: ma
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: root.selectedIndex = index
                            }

                            RowLayout {
                                anchors.fill: parent
                                anchors.margins: 14
                                spacing: 14

                                Rectangle {
                                    width: 44; height: 44; radius: 6
                                    color: (root.selectedIndex === index) ? "#0284c7" : "#334155"
                                    Text {
                                        anchors.centerIn: parent
                                        text: "CASE " + (index + 1)
                                        color: "white"
                                        font.bold: true
                                        font.pixelSize: 10
                                    }
                                }

                                Column {
                                    Layout.fillWidth: true
                                    Text {
                                        text: modelData.name + " (" + modelData.mrn + ")"
                                        color: "#f8fafc"
                                        font.bold: true
                                        font.pixelSize: 14
                                    }
                                    Text {
                                        text: modelData.location + " • " + modelData.diagnosis
                                        color: "#94a3b8"
                                        font.pixelSize: 12
                                    }
                                }

                                Rectangle {
                                    width: 80; height: 26; radius: 13
                                    color: "#064e3b"
                                    Text {
                                        anchors.centerIn: parent
                                        text: "Stage " + modelData.scheduledStages
                                        color: "#34d399"
                                        font.bold: true
                                        font.pixelSize: 11
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Right Detail Card
            Rectangle {
                Layout.fillHeight: true
                Layout.fillWidth: true
                color: "#0f172a"
                radius: 12
                border.color: "#1e293b"

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 28
                    spacing: 18

                    Text {
                        text: "PRE-OPERATIVE CLINICAL DOSSIER"
                        color: "#94a3b8"
                        font.bold: true
                        font.pixelSize: 12
                        font.letterSpacing: 1.2
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 1; color: "#1e293b"
                    }

                    // Patient Details
                    RowLayout {
                        spacing: 16
                        Rectangle {
                            width: 60; height: 60; radius: 30
                            color: "#0369a1"
                            Text {
                                anchors.centerIn: parent
                                text: (root.workflowViewModel && root.workflowViewModel.patientWorklist.length > root.selectedIndex) ?
                                      root.workflowViewModel.patientWorklist[root.selectedIndex].name.charAt(0) : "P"
                                color: "white"
                                font.bold: true
                                font.pixelSize: 24
                            }
                        }
                        Column {
                            Text {
                                text: (root.workflowViewModel && root.workflowViewModel.patientWorklist.length > root.selectedIndex) ?
                                      root.workflowViewModel.patientWorklist[root.selectedIndex].name : ""
                                color: "#f8fafc"
                                font.bold: true
                                font.pixelSize: 18
                            }
                            Text {
                                text: (root.workflowViewModel && root.workflowViewModel.patientWorklist.length > root.selectedIndex) ?
                                      "MRN: " + root.workflowViewModel.patientWorklist[root.selectedIndex].mrn + " | Age: 62 | Female" : ""
                                color: "#38bdf8"
                                font.pixelSize: 12
                            }
                        }
                    }

                    ColumnLayout {
                        spacing: 8
                        Text {
                            text: "Anatomical Target:"
                            color: "#64748b"; font.pixelSize: 11; font.bold: true
                        }
                        Text {
                            text: (root.workflowViewModel && root.workflowViewModel.patientWorklist.length > root.selectedIndex) ?
                                  root.workflowViewModel.patientWorklist[root.selectedIndex].location : ""
                            color: "#f8fafc"; font.pixelSize: 14; font.bold: true
                        }
                    }

                    ColumnLayout {
                        spacing: 8
                        Text {
                            text: "Biopsy Pathology Diagnosis:"
                            color: "#64748b"; font.pixelSize: 11; font.bold: true
                        }
                        Text {
                            text: (root.workflowViewModel && root.workflowViewModel.patientWorklist.length > root.selectedIndex) ?
                                  root.workflowViewModel.patientWorklist[root.selectedIndex].diagnosis : ""
                            color: "#f59e0b"; font.pixelSize: 13; font.bold: true
                        }
                    }

                    ColumnLayout {
                        spacing: 8
                        Text {
                            text: "Surgical Plan Protocol:"
                            color: "#64748b"; font.pixelSize: 11; font.bold: true
                        }
                        Text {
                            text: "SurgicalCore OCT-Guided 20 kHz Laser Ablation with 500 µm Margin Cuff"
                            color: "#cbd5e1"; font.pixelSize: 12
                        }
                    }

                    Item { Layout.fillHeight: true }

                    Button {
                        id: selectCaseBtn
                        Layout.fillWidth: true
                        Layout.preferredHeight: 52
                        contentItem: RowLayout {
                            spacing: 10
                            anchors.centerIn: parent
                            Text {
                                text: "SELECT CASE & PROCEED TO TIME-OUT"
                                color: "#ffffff"
                                font.bold: true
                                font.pixelSize: 14
                                font.letterSpacing: 1
                            }
                            CockpitIcon {
                                name: "arrow_right"
                                size: 16
                                color: "#38bdf8"
                            }
                        }
                        background: Rectangle {
                            color: selectCaseBtn.down ? "#0369a1" : "#0284c7"
                            radius: 8
                        }
                        onClicked: {
                            if (root.workflowViewModel) {
                                root.workflowViewModel.selectPatientByIndex(root.selectedIndex);
                            }
                        }
                    }
                }
            }
        }
    }
}
