import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    height: 72
    color: "#0b1329"
    border.color: "#1e293b"
    border.width: 1

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 20
        anchors.rightMargin: 20
        spacing: 24

        // Brand / Logo
        RowLayout {
            spacing: 10
            Rectangle {
                width: 38; height: 38; radius: 8
                gradient: Gradient {
                    GradientStop { position: 0.0; color: "#0284c7" }
                    GradientStop { position: 1.0; color: "#0369a1" }
                }
                Text {
                    anchors.centerIn: parent
                    text: "SM"
                    font.pixelSize: 16
                    font.bold: true
                    color: "white"
                }
            }
            Column {
                Text {
                    text: "SURGICAL CORE"
                    font.pixelSize: 15
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.2
                }
                Text {
                    text: "4K SURGEON COCKPIT RUNTIME"
                    font.pixelSize: 10
                    font.bold: true
                    color: "#38bdf8"
                }
            }
        }

        Rectangle { width: 1; height: 36; color: "#1e293b" }

        // Surgeon Identification Chip
        RowLayout {
            spacing: 12
            Rectangle {
                width: 36; height: 36; radius: 18
                color: "#1e293b"
                border.color: "#38bdf8"
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    text: "SL"
                    font.pixelSize: 13
                    font.bold: true
                    color: "#38bdf8"
                }
            }
            Column {
                Text {
                    text: workflowViewModel ? workflowViewModel.surgeonName : "Dr. Sarah Lin, MD"
                    font.pixelSize: 13
                    font.bold: true
                    color: "#f1f5f9"
                }
                Text {
                    text: workflowViewModel ? workflowViewModel.surgeonRole : "Attending Surgeon"
                    font.pixelSize: 11
                    color: "#94a3b8"
                }
            }
        }

        Rectangle { width: 1; height: 36; color: "#1e293b" }

        // Patient Case Card
        Column {
            RowLayout {
                spacing: 8
                Text {
                    text: workflowViewModel ? workflowViewModel.patientName : "Jane Doe"
                    font.pixelSize: 13
                    font.bold: true
                    color: "#f8fafc"
                }
                Rectangle {
                    radius: 4
                    color: "#1e293b"
                    implicitWidth: patientMrnText.implicitWidth + 8
                    implicitHeight: 18
                    Text {
                        id: patientMrnText
                        anchors.centerIn: parent
                        text: workflowViewModel ? workflowViewModel.patientMRN : "MRN_839201"
                        font.pixelSize: 10
                        font.bold: true
                        color: "#94a3b8"
                    }
                }
            }
            Text {
                text: (workflowViewModel ? workflowViewModel.anatomicalLocation : "Right Nasal Ala") +
                      " • " + (workflowViewModel ? workflowViewModel.presumptiveDiagnosis : "Target Pathology")
                font.pixelSize: 11
                color: "#64748b"
            }
        }

        Item { Layout.fillWidth: true }

        // Safety Status Indicator Pill
        Rectangle {
            height: 34
            radius: 17
            color: (safetyViewModel && safetyViewModel.alertLevel === "RED_TRIPPED") ? "#7f1d1d" : "#064e3b"
            border.color: (safetyViewModel && safetyViewModel.alertLevel === "RED_TRIPPED") ? "#ef4444" : "#10b981"
            border.width: 1
            implicitWidth: safetyRow.implicitWidth + 24

            RowLayout {
                id: safetyRow
                anchors.centerIn: parent
                spacing: 8
                Rectangle {
                    width: 8; height: 8; radius: 4
                    color: (safetyViewModel && safetyViewModel.alertLevel === "RED_TRIPPED") ? "#ef4444" : "#34d399"
                }
                Text {
                    text: (safetyViewModel && safetyViewModel.alertLevel === "RED_TRIPPED") ? "E-STOP FAULT" : "SYSTEM SAFE"
                    font.pixelSize: 11
                    font.bold: true
                    color: (safetyViewModel && safetyViewModel.alertLevel === "RED_TRIPPED") ? "#fca5a5" : "#6ee7b7"
                }
            }
        }

        // Emergency Stop Button
        Button {
            id: estopButton
            height: 38
            background: Rectangle {
                radius: 8
                color: estopButton.down ? "#991b1b" : "#dc2626"
                border.color: "#ef4444"
                border.width: 1
            }
            contentItem: RowLayout {
                spacing: 6
                anchors.centerIn: parent
                CockpitIcon {
                    name: "estop"
                    size: 16
                    color: "white"
                }
                Text {
                    text: "E-STOP"
                    font.pixelSize: 12
                    font.bold: true
                    color: "white"
                }
            }
            onClicked: {
                if (safetyViewModel) safetyViewModel.triggerEstop("TOUCH_HEADER_ESTOP")
            }
        }
    }
}
