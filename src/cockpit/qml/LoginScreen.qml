import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null

    ColumnLayout {
        anchors.centerIn: parent
        width: Math.min(parent.width - 80, 920)
        spacing: 28

        // Header Title
        ColumnLayout {
            Layout.alignment: Qt.AlignHCenter
            spacing: 8
            Text {
                text: "OPERATOR AUTHENTICATION REQUIRED"
                font.pixelSize: 22
                font.bold: true
                color: "#f8fafc"
                font.letterSpacing: 1.5
                Layout.alignment: Qt.AlignHCenter
            }
            Text {
                text: "Tap an authorized NFC/RFID badge or authenticate via clinical PIN"
                font.pixelSize: 13
                color: "#94a3b8"
                Layout.alignment: Qt.AlignHCenter
            }
        }

        // Two Badge Cards side by side
        RowLayout {
            Layout.fillWidth: true
            spacing: 20

            // Badge 1: Dr. Sarah Lin (Attending Surgeon)
            Rectangle {
                id: card1
                Layout.fillWidth: true
                height: 230
                color: ma1.containsMouse ? "#1e293b" : "#0f172a"
                radius: 12
                border.color: ma1.containsMouse ? "#38bdf8" : "#334155"
                border.width: 1

                MouseArea {
                    id: ma1
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.workflowViewModel) root.workflowViewModel.badgeIn("RFID_TAG_98721A");
                    }
                }

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 22
                    spacing: 12

                    RowLayout {
                        spacing: 12
                        Rectangle {
                            width: 44; height: 44; radius: 22
                            color: "#0284c7"
                            Text {
                                anchors.centerIn: parent
                                text: "SL"
                                color: "white"
                                font.bold: true
                                font.pixelSize: 16
                            }
                        }
                        Column {
                            Text {
                                text: "Dr. Sarah Lin, MD, FACMS"
                                color: "#f8fafc"
                                font.bold: true
                                font.pixelSize: 15
                            }
                            Text {
                                text: "Attending Surgeon"
                                color: "#38bdf8"
                                font.pixelSize: 12
                            }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 1; color: "#1e293b"
                    }

                    Text {
                        text: "RFID Badge ID: 98721A (Active)"
                        color: "#94a3b8"
                        font.pixelSize: 11
                        font.family: "Menlo, Courier, monospace"
                    }
                    Text {
                        text: "Privileges: Full Laser Ablation & Sign-Off"
                        color: "#10b981"
                        font.pixelSize: 11
                        font.bold: true
                    }

                    Item { Layout.fillHeight: true }

                    Button {
                        id: tapBtn1
                        Layout.fillWidth: true
                        Layout.preferredHeight: 40
                        contentItem: RowLayout {
                            spacing: 8
                            anchors.centerIn: parent
                            CockpitIcon { name: "badge"; size: 16; color: tapBtn1.hovered ? "#38bdf8" : "#ffffff" }
                            Text { text: "Tap RFID Badge"; color: "#ffffff"; font.bold: true; font.pixelSize: 12 }
                        }
                        background: Rectangle {
                            color: tapBtn1.down ? "#0369a1" : (tapBtn1.hovered ? "#0284c7" : "#0369a1")
                            radius: 6
                        }
                        onClicked: {
                            if (root.workflowViewModel) root.workflowViewModel.badgeIn("RFID_TAG_98721A");
                        }
                    }
                }
            }

            // Badge 2: Dr. Marcus Vance (Fellow)
            Rectangle {
                id: card2
                Layout.fillWidth: true
                height: 230
                color: ma2.containsMouse ? "#1e293b" : "#0f172a"
                radius: 12
                border.color: ma2.containsMouse ? "#38bdf8" : "#334155"
                border.width: 1

                MouseArea {
                    id: ma2
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: {
                        if (root.workflowViewModel) root.workflowViewModel.badgeIn("RFID_TAG_44219B");
                    }
                }

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 22
                    spacing: 12

                    RowLayout {
                        spacing: 12
                        Rectangle {
                            width: 44; height: 44; radius: 22
                            color: "#0d9488"
                            Text {
                                anchors.centerIn: parent
                                text: "MV"
                                color: "white"
                                font.bold: true
                                font.pixelSize: 16
                            }
                        }
                        Column {
                            Text {
                                text: "Dr. Marcus Vance, MD"
                                color: "#f8fafc"
                                font.bold: true
                                font.pixelSize: 15
                            }
                            Text {
                                text: "Surgical Oncology Fellow"
                                color: "#2dd4bf"
                                font.pixelSize: 12
                            }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true; height: 1; color: "#1e293b"
                    }

                    Text {
                        text: "RFID Badge ID: 44219B (Active)"
                        color: "#94a3b8"
                        font.pixelSize: 11
                        font.family: "Menlo, Courier, monospace"
                    }
                    Text {
                        text: "Privileges: Supervised Laser Ablation"
                        color: "#f59e0b"
                        font.pixelSize: 11
                        font.bold: true
                    }

                    Item { Layout.fillHeight: true }

                    Button {
                        id: tapBtn2
                        Layout.fillWidth: true
                        Layout.preferredHeight: 40
                        contentItem: RowLayout {
                            spacing: 8
                            anchors.centerIn: parent
                            CockpitIcon { name: "badge"; size: 16; color: tapBtn2.hovered ? "#f59e0b" : "#ffffff" }
                            Text { text: "Tap RFID Badge"; color: "#ffffff"; font.bold: true; font.pixelSize: 12 }
                        }
                        background: Rectangle {
                            color: tapBtn2.down ? "#b45309" : (tapBtn2.hovered ? "#d97706" : "#b45309")
                            radius: 6
                        }
                        onClicked: {
                            if (root.workflowViewModel) root.workflowViewModel.badgeIn("RFID_TAG_44219B");
                        }
                    }
                }
            }
        }

        // Quick PIN Override
        Rectangle {
            Layout.fillWidth: true
            height: 90
            color: "#0f172a"
            radius: 12
            border.color: "#1e293b"

            RowLayout {
                anchors.fill: parent
                anchors.margins: 20
                spacing: 16

                RowLayout {
                    spacing: 8
                    CockpitIcon { name: "lock"; size: 18; color: "#38bdf8" }
                    Text {
                        text: "Manual PIN Override:"
                        color: "#f8fafc"
                        font.bold: true
                        font.pixelSize: 13
                    }
                }

                TextField {
                    id: pinField
                    Layout.preferredWidth: 160
                    Layout.preferredHeight: 40
                    placeholderText: "Enter 4-digit PIN"
                    echoMode: TextInput.Password
                    text: "8492"
                    color: "white"
                    background: Rectangle {
                        color: "#1e293b"
                        radius: 6
                        border.color: "#475569"
                    }
                }

                Button {
                    Layout.preferredHeight: 40
                    Layout.preferredWidth: 140
                    text: "Verify PIN"
                    onClicked: {
                        if (root.workflowViewModel) root.workflowViewModel.badgeInWithPin(pinField.text);
                    }
                }

                Item { Layout.fillWidth: true }

                Text {
                    text: "Demo PIN: 8492 or 1234"
                    color: "#64748b"
                    font.pixelSize: 11
                    font.family: "Menlo, Courier, monospace"
                }
            }
        }
    }
}
