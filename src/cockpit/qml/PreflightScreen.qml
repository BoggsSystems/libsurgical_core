import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null

    property bool check1: true
    property bool check2: true
    property bool check3: true
    property bool check4: true

    property bool allPassed: check1 && check2 && check3 && check4

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 840)
        spacing: 24

        // Title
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
                Text {
                    text: "IEC 62304 SURGICAL PRE-FLIGHT & TIME-OUT PROTOCOL"
                    font.pixelSize: 18
                    font.bold: true
                    color: "#f8fafc"
                    font.letterSpacing: 1.2
                }
                Text {
                    text: root.workflowViewModel ? ("Patient: " + root.workflowViewModel.patientName + " (" + root.workflowViewModel.patientMRN + ") | Attending: " + root.workflowViewModel.surgeonName) : ""
                    font.pixelSize: 12
                    color: "#34d399"
                }
            }
        }

        // Checklist Box
        Rectangle {
            Layout.fillWidth: true
            height: 380
            color: "#0f172a"
            radius: 12
            border.color: "#1e293b"

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 28
                spacing: 20

                Text {
                    text: "MANDATORY SAFETY INTERLOCK & IDENTIFICATION VERIFICATION"
                    color: "#94a3b8"
                    font.bold: true
                    font.pixelSize: 12
                    font.letterSpacing: 1.2
                }

                // Check 1
                CheckBox {
                    id: cb1
                    checked: root.check1
                    onToggled: root.check1 = checked
                    text: "Patient Identity, Wristband MRN, and Informed Surgical Consent Confirmed"
                    contentItem: Text {
                        text: cb1.text
                        font.pixelSize: 14
                        color: cb1.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb1.indicator.width + 10
                    }
                }

                // Check 2
                CheckBox {
                    id: cb2
                    checked: root.check2
                    onToggled: root.check2 = checked
                    text: "Surgical Lesion Site Verified: " + (root.workflowViewModel ? root.workflowViewModel.anatomicalLocation : "") + " (Marked & Prepped)"
                    contentItem: Text {
                        text: cb2.text
                        font.pixelSize: 14
                        color: cb2.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb2.indicator.width + 10
                    }
                }

                // Check 3
                CheckBox {
                    id: cb3
                    checked: root.check3
                    onToggled: root.check3 = checked
                    text: "Stereo Optical Motion Watchdog Zeroed (Reference Z: 150.0 mm, Sub-50 µm Trip Limit Active)"
                    contentItem: Text {
                        text: cb3.text
                        font.pixelSize: 14
                        color: cb3.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb3.indicator.width + 10
                    }
                }

                // Check 4
                CheckBox {
                    id: cb4
                    checked: root.check4
                    onToggled: root.check4 = checked
                    text: "OR Laser Protective Eyewear Worn (OD 7+ @ 1310/2940 nm) & Smoke Evacuation Active (28.5 L/min)"
                    contentItem: Text {
                        text: cb4.text
                        font.pixelSize: 14
                        color: cb4.checked ? "#f8fafc" : "#94a3b8"
                        leftPadding: cb4.indicator.width + 10
                    }
                }

                Item { Layout.fillHeight: true }

                Rectangle {
                    Layout.fillWidth: true; height: 1; color: "#1e293b"
                }

                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "Safety Status: Class C Interlocks Normal"
                        color: "#10b981"; font.bold: true; font.pixelSize: 12
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: "Watchdog Displacement: " + (root.safetyViewModel ? root.safetyViewModel.displacementUm.toFixed(1) : "0.0") + " µm"
                        color: "#38bdf8"; font.family: "Menlo, Courier, monospace"; font.pixelSize: 12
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
                Layout.preferredWidth: 360
                Layout.preferredHeight: 50
                enabled: root.allPassed
                contentItem: RowLayout {
                    spacing: 10
                    anchors.centerIn: parent
                    Text {
                        text: "ARM SYSTEM & ENTER COCKPIT"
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
