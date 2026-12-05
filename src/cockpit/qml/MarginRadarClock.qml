import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#0f172a"
    radius: 12
    border.color: "#1e293b"
    border.width: 1

    property var aiViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 16
        spacing: 12

        // Header
        RowLayout {
            Layout.fillWidth: true
            Text {
                text: "12-SECTOR SURGICAL MARGIN RADAR"
                font.pixelSize: 13
                font.bold: true
                color: "#94a3b8"
                font.letterSpacing: 1.2
            }
            Item { Layout.fillWidth: true }
            Rectangle {
                width: 10; height: 10; radius: 5
                color: (aiViewModel && aiViewModel.isStreamingActive) ? "#10b981" : "#64748b"
                SequentialAnimation on opacity {
                    running: aiViewModel && aiViewModel.isStreamingActive
                    loops: Animation.Infinite
                    PropertyAnimation { to: 0.3; duration: 600 }
                    PropertyAnimation { to: 1.0; duration: 600 }
                }
            }
            Text {
                text: (aiViewModel && aiViewModel.isStreamingActive) ? "STREAMING" : "STANDBY"
                font.pixelSize: 11
                font.bold: true
                color: (aiViewModel && aiViewModel.isStreamingActive) ? "#10b981" : "#64748b"
            }
        }

        // Radar Clock Canvas
        Item {
            id: radarCanvas
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.minimumHeight: 220

            Canvas {
                id: dialCanvas
                anchors.fill: parent
                onPaint: {
                    var ctx = getContext("2d");
                    ctx.reset();
                    var cx = width / 2;
                    var cy = height / 2;
                    var r = Math.min(cx, cy) - 28;

                    // Concentric rings
                    ctx.strokeStyle = "#1e293b";
                    ctx.lineWidth = 1;
                    ctx.beginPath();
                    ctx.arc(cx, cy, r * 0.4, 0, 2 * Math.PI); // 20 um limit
                    ctx.stroke();

                    ctx.strokeStyle = "#334155";
                    ctx.beginPath();
                    ctx.arc(cx, cy, r * 0.8, 0, 2 * Math.PI); // 40 um ring
                    ctx.stroke();

                    // Crosshair axes
                    ctx.beginPath();
                    ctx.moveTo(cx - r, cy); ctx.lineTo(cx + r, cy);
                    ctx.moveTo(cx, cy - r); ctx.lineTo(cx, cy + r);
                    ctx.stroke();
                }
            }

            // 12 Sectors positioned around the circle
            Repeater {
                model: [
                    { hour: 12, label: "12:00 Sup", angle: 0 },
                    { hour: 1,  label: "1:00",       angle: 30 },
                    { hour: 2,  label: "2:00",       angle: 60 },
                    { hour: 3,  label: "3:00 Lat",   angle: 90 },
                    { hour: 4,  label: "4:00",       angle: 120 },
                    { hour: 5,  label: "5:00",       angle: 150 },
                    { hour: 6,  label: "6:00 Inf",   angle: 180 },
                    { hour: 7,  label: "7:00",       angle: 210 },
                    { hour: 8,  label: "8:00",       angle: 240 },
                    { hour: 9,  label: "9:00 Med",   angle: 270 },
                    { hour: 10, label: "10:00",      angle: 300 },
                    { hour: 11, label: "11:00",      angle: 330 }
                ]

                delegate: Item {
                    id: sectorNode
                    property real rad: (modelData.angle - 90) * Math.PI / 180
                    property real radiusDist: Math.min(radarCanvas.width, radarCanvas.height) / 2 - 24
                    x: radarCanvas.width / 2 + radiusDist * Math.cos(rad) - width / 2
                    y: radarCanvas.height / 2 + radiusDist * Math.sin(rad) - height / 2
                    width: 58; height: 32

                    property bool isAmber: aiViewModel ? aiViewModel.isSectorAmber(modelData.hour) : false
                    property real clearance: aiViewModel ? aiViewModel.getSectorClearance(modelData.hour) : 50.0

                    Rectangle {
                        anchors.fill: parent
                        radius: 6
                        color: sectorNode.isAmber ? "#451a03" : "#064e3b"
                        border.color: sectorNode.isAmber ? "#f59e0b" : "#10b981"
                        border.width: sectorNode.isAmber ? 2 : 1

                        SequentialAnimation on border.color {
                            running: sectorNode.isAmber
                            loops: Animation.Infinite
                            ColorAnimation { to: "#ef4444"; duration: 400 }
                            ColorAnimation { to: "#f59e0b"; duration: 400 }
                        }

                        Column {
                            anchors.centerIn: parent
                            spacing: 1
                            Text {
                                anchors.horizontalCenter: parent.horizontalCenter
                                text: modelData.hour + ":00"
                                font.pixelSize: 10
                                font.bold: true
                                color: sectorNode.isAmber ? "#fbbf24" : "#a7f3d0"
                            }
                            Text {
                                anchors.horizontalCenter: parent.horizontalCenter
                                text: Math.round(sectorNode.clearance) + "µm"
                                font.pixelSize: 9
                                color: sectorNode.isAmber ? "#fde68a" : "#6ee7b7"
                            }
                        }
                    }
                }
            }
        }

        // Live Alert Banner Card
        Rectangle {
            Layout.fillWidth: true
            height: 48
            radius: 8
            color: (aiViewModel && aiViewModel.hasAmberAlert) ? "#78350f" : "#064e3b"
            border.color: (aiViewModel && aiViewModel.hasAmberAlert) ? "#f59e0b" : "#10b981"
            border.width: 1

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 12
                anchors.rightMargin: 12
                spacing: 8

                CockpitIcon {
                    name: (aiViewModel && aiViewModel.hasAmberAlert) ? "warning" : "check"
                    size: 18
                    color: (aiViewModel && aiViewModel.hasAmberAlert) ? "#fbbf24" : "#34d399"
                }
                Text {
                    Layout.fillWidth: true
                    text: aiViewModel ? aiViewModel.alertSummary : "ALL 12 SECTORS CLEARED (> 20.0 µm)"
                    font.pixelSize: 12
                    font.bold: true
                    color: (aiViewModel && aiViewModel.hasAmberAlert) ? "#fde68a" : "#d1fae5"
                    elide: Text.ElideRight
                }
            }
        }

        // AI Mesh Telemetry Row
        RowLayout {
            Layout.fillWidth: true
            spacing: 16

            Text {
                text: "Mesh: " + (aiViewModel ? aiViewModel.meshVertexCount : 0) + " vtx (" + (aiViewModel ? aiViewModel.meshTriangleCount : 0) + " tri)"
                font.pixelSize: 10
                color: "#64748b"
            }
            Item { Layout.fillWidth: true }
            Text {
                text: "Inference: " + (aiViewModel ? Number(aiViewModel.aiLatencyMs).toFixed(2) : "0.00") + " ms"
                font.pixelSize: 10
                color: "#64748b"
            }
        }
    }
}
