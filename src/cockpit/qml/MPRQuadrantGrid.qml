import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    color: "#020617"

    property var aiViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null
    property var safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
    property var workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
    property int soloQuadrant: 0 // 0 = 2x2 grid, 1 = 3D Mesh, 2 = En Face, 3 = Deep Bed XZ, 4 = Lateral YZ
    property int q2ViewMode: 1 // 0 = HD Video, 1 = 3D Axial En Face Slice, 2 = AR Fusion (Video + 3D MPR Overlay)
    property real simTime: 0.0
    property int mprManualRev: 1
    property int mprRevision: mprManualRev +
                              (workflowViewModel ? workflowViewModel.liveGpuFrameTick : 0) +
                              (workflowViewModel ? workflowViewModel.profileRevision * 10000 : 0)
    property int activeFloorUm: workflowViewModel ? Math.round(workflowViewModel.stromalCushionUm) : 350
    property real axialSliceNorm: 0.35
    property real coronalSliceNorm: 0.50
    property real sagittalSliceNorm: 0.55
    property bool hasMarginAlert: ((aiViewModel && aiViewModel.hasAmberAlert) ||
                                   (safetyViewModel && (safetyViewModel.isMotionTripped || safetyViewModel.isFpgaFaultLatched))) ? true : false

    Timer {
        id: simTimer
        interval: 16 // 60 FPS live Apple M2 GPU 3D volume + d_SDF safety-shell refresh
        running: root.visible
        repeat: true
        onTriggered: {
            root.simTime += 0.016;
        }
    }

    SplitView {
        id: vSplit
        anchors.fill: parent
        orientation: Qt.Vertical

        handle: Rectangle {
            implicitHeight: 8
            visible: root.soloQuadrant === 0
            color: SplitHandle.pressed ? "#0284c7" : (SplitHandle.hovered ? "#38bdf8" : "#0f172a")
            Rectangle {
                anchors.centerIn: parent
                width: 48
                height: 2
                radius: 1
                color: SplitHandle.pressed ? "#ffffff" : (SplitHandle.hovered ? "#e0f2fe" : "#334155")
            }
        }

        // Top Row: Quadrants 1 & 2
        SplitView {
            id: topSplit
            SplitView.fillWidth: true
            SplitView.fillHeight: true
            SplitView.preferredHeight: parent.height / 2
            SplitView.minimumHeight: (root.soloQuadrant === 3 || root.soloQuadrant === 4) ? 0 : 120
            visible: root.soloQuadrant === 0 || root.soloQuadrant === 1 || root.soloQuadrant === 2
            orientation: Qt.Horizontal

            handle: Rectangle {
                implicitWidth: 8
                visible: root.soloQuadrant === 0
                color: SplitHandle.pressed ? "#0284c7" : (SplitHandle.hovered ? "#38bdf8" : "#0f172a")
                Rectangle {
                    anchors.centerIn: parent
                    width: 2
                    height: 36
                    radius: 1
                    color: SplitHandle.pressed ? "#ffffff" : (SplitHandle.hovered ? "#e0f2fe" : "#334155")
                }
            }

            // Quadrant 1: 3D Raymarched SVO / Marching Cubes Iso-Surface
            Rectangle {
                id: q1Box
                SplitView.fillWidth: true
                SplitView.fillHeight: true
                SplitView.preferredWidth: parent.width / 2
                SplitView.minimumWidth: root.soloQuadrant === 2 ? 0 : 160
                visible: root.soloQuadrant === 0 || root.soloQuadrant === 1
                color: "#0f172a"
                radius: 8
                border.color: root.soloQuadrant === 1 ? "#0284c7" : "#1e293b"
                border.width: root.soloQuadrant === 1 ? 2 : 1

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 10
                    spacing: 6

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 8

                        Text {
                            text: "1. 3D ISO-SURFACE VIEWPORT (PERSPECTIVE)"
                            font.pixelSize: 11; font.bold: true; color: "#38bdf8"
                            MouseArea {
                                anchors.fill: parent
                                cursorShape: Qt.PointingHandCursor
                                onDoubleClicked: root.soloQuadrant = (root.soloQuadrant === 1 ? 0 : 1)
                            }
                        }

                        Rectangle {
                            visible: root.soloQuadrant === 1
                            radius: 4; color: "#0369a1"
                            implicitWidth: 78; implicitHeight: 20
                            Text {
                                anchors.centerIn: parent
                                text: "SOLO VIEW"
                                font.pixelSize: 9; font.bold: true; color: "#ffffff"
                            }
                        }

                        Item { Layout.fillWidth: true }

                        Rectangle {
                            radius: 4; color: "#1e293b"
                            implicitWidth: stainBadgeText.implicitWidth + 14; implicitHeight: 20
                            Text {
                                id: stainBadgeText
                                anchors.centerIn: parent
                                text: root.workflowViewModel ? (root.workflowViewModel.indicationBadge + " 64³ MPR") : "64³ MPR: LIVE"
                                font.pixelSize: 9; font.bold: true; color: "#38bdf8"
                            }
                        }

                        Button {
                            id: expandBtn1
                            implicitWidth: 26; implicitHeight: 20
                            background: Rectangle {
                                color: expandBtn1.hovered ? "#0284c7" : "#1e293b"
                                radius: 4
                                border.color: expandBtn1.hovered ? "#38bdf8" : "#334155"
                            }
                            contentItem: Item {
                                CockpitIcon {
                                    anchors.centerIn: parent
                                    name: root.soloQuadrant === 1 ? "restore" : "expand"
                                    size: 13
                                    color: expandBtn1.hovered ? "#ffffff" : "#94a3b8"
                                }
                            }
                            ToolTip.visible: expandBtn1.hovered
                            ToolTip.text: root.soloQuadrant === 1 ? "Restore 2x2 Grid View" : "Maximize 3D Viewport"
                            onClicked: root.soloQuadrant = (root.soloQuadrant === 1 ? 0 : 1)
                        }
                    }

                // Interactive 3D Wireframe Canvas
                Item {
                    id: mesh3dArea
                    Layout.fillWidth: true
                    Layout.fillHeight: true

                    property real rotX: 25.0
                    property real rotY: -35.0

                    MouseArea {
                        anchors.fill: parent
                        property real lastX: 0
                        property real lastY: 0
                        onPressed: (mouse) => { lastX = mouse.x; lastY = mouse.y }
                        onPositionChanged: (mouse) => {
                            var dx = mouse.x - lastX
                            var dy = mouse.y - lastY
                            mesh3dArea.rotY += dx * 0.5
                            mesh3dArea.rotX = Math.max(-80.0, Math.min(80.0, mesh3dArea.rotX - dy * 0.5))
                            lastX = mouse.x; lastY = mouse.y
                            meshCanvas.requestPaint()
                        }
                    }

                    Image {
                        id: projectionMprImage
                        anchors.fill: parent
                        fillMode: Image.PreserveAspectFit
                        cache: false
                        asynchronous: false
                        smooth: true
                        sourceSize: Qt.size(root.soloQuadrant === 1 ? 1920 : 1280,
                                            root.soloQuadrant === 1 ? 1080 : 720)
                        source: "image://mpr/volume3d?rev=" + root.mprRevision +
                                "&rx=" + Math.round(mesh3dArea.rotX) +
                                "&ry=" + Math.round(mesh3dArea.rotY) +
                                "&floor_um=" + root.activeFloorUm +
                                "&alert=" + (root.hasMarginAlert ? "1" : "0")
                        visible: status === Image.Ready
                    }

                    Canvas {
                        id: meshCanvas
                        anchors.fill: parent
                        visible: projectionMprImage.status !== Image.Ready
                        onWidthChanged: requestPaint()
                        onHeightChanged: requestPaint()
                        onPaint: {
                            var ctx = getContext("2d");
                            ctx.reset();
                            var cx = width / 2;
                            var cy = height / 2;
                            var r = Math.min(cx, cy) * 0.55;

                            // Draw 3D wireframe sphere representing tumor margin
                            ctx.strokeStyle = (aiViewModel && aiViewModel.hasAmberAlert) ? "#f59e0b" : "#38bdf8";
                            ctx.lineWidth = 1.5;

                            var radY = mesh3dArea.rotY * Math.PI / 180;
                            var radX = mesh3dArea.rotX * Math.PI / 180;

                            function projectPoint(x3, yy, z3) {
                                var x_rot = x3 * Math.cos(radY) + z3 * Math.sin(radY);
                                var z_rot = -x3 * Math.sin(radY) + z3 * Math.cos(radY);
                                var y_rot = yy * Math.cos(radX) - z_rot * Math.sin(radX);
                                return { px: cx + x_rot, py: cy + y_rot };
                            }

                            // 1. Latitude parallels
                            for (var lat = -60; lat <= 60; lat += 30) {
                                var phi = lat * Math.PI / 180;
                                var rr = r * Math.cos(phi);
                                var yy = r * Math.sin(phi);

                                ctx.beginPath();
                                for (var lon = 0; lon <= 360; lon += 15) {
                                    var theta = lon * Math.PI / 180;
                                    var pt = projectPoint(rr * Math.sin(theta), yy, rr * Math.cos(theta));
                                    if (lon === 0) ctx.moveTo(pt.px, pt.py);
                                    else ctx.lineTo(pt.px, pt.py);
                                }
                                ctx.stroke();
                            }

                            // 2. Meridian lines (North to South pole) - provides distinct optical flow during Y-axis rotation
                            for (var mlon = 0; mlon < 180; mlon += 30) {
                                var mTheta = mlon * Math.PI / 180;
                                ctx.beginPath();
                                for (var mLat = -90; mLat <= 90; mLat += 10) {
                                    var mPhi = mLat * Math.PI / 180;
                                    var mR = r * Math.cos(mPhi);
                                    var mY = r * Math.sin(mPhi);
                                    var mpt = projectPoint(mR * Math.sin(mTheta), mY, mR * Math.cos(mTheta));
                                    if (mLat === -90) ctx.moveTo(mpt.px, mpt.py);
                                    else ctx.lineTo(mpt.px, mpt.py);
                                }
                                ctx.stroke();
                            }

                            // 3. Polar surgical orientation axis
                            ctx.save();
                            ctx.strokeStyle = "#10b981";
                            ctx.setLineDash([4, 4]);
                            ctx.lineWidth = 1.2;
                            var topP = projectPoint(0, -r * 1.25, 0);
                            var botP = projectPoint(0, r * 1.25, 0);
                            ctx.beginPath();
                            ctx.moveTo(topP.px, topP.py);
                            ctx.lineTo(botP.px, botP.py);
                            ctx.stroke();
                            ctx.restore();
                        }
                    }

                    Text {
                        anchors.bottom: parent.bottom
                        anchors.horizontalCenter: parent.horizontalCenter
                        text: "Drag mouse to rotate 3D tumor margin"
                        font.pixelSize: 10; color: "#475569"
                    }
                }
            }
        }

            // Quadrant 2: En-Face Optical Cut (XY)
            Rectangle {
                id: q2Box
                SplitView.fillWidth: true
                SplitView.fillHeight: true
                SplitView.preferredWidth: parent.width / 2
                SplitView.minimumWidth: root.soloQuadrant === 1 ? 0 : 160
                visible: root.soloQuadrant === 0 || root.soloQuadrant === 2
                color: "#0f172a"
                radius: 8
                border.color: root.soloQuadrant === 2 ? "#0284c7" : "#1e293b"
                border.width: root.soloQuadrant === 2 ? 2 : 1

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 10
                    spacing: 6

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 8

                        Text {
                            text: root.q2ViewMode === 0 ? "2. SURGICAL FIELD VIDEO (1080p RGB)" :
                                  (root.q2ViewMode === 1 ? "2. EN FACE OPTICAL SECTION (OCT)" : "2. MULTI-MODAL AR SURGICAL FUSION")
                            font.pixelSize: 11; font.bold: true; color: "#38bdf8"
                            MouseArea {
                                anchors.fill: parent
                                cursorShape: Qt.PointingHandCursor
                                onDoubleClicked: root.soloQuadrant = (root.soloQuadrant === 2 ? 0 : 2)
                            }
                        }

                        Rectangle {
                            visible: root.soloQuadrant === 2
                            radius: 4; color: "#0369a1"
                            implicitWidth: 78; implicitHeight: 20
                            Text {
                                anchors.centerIn: parent
                                text: "SOLO VIEW"
                                font.pixelSize: 9; font.bold: true; color: "#ffffff"
                            }
                        }

                        Item { Layout.fillWidth: true }

                        // Mode Selector: Camera (HD Video) | En-Face Optical | AR Fusion
                        RowLayout {
                            spacing: 4

                            Button {
                                id: camModeBtn
                                implicitWidth: 30; implicitHeight: 20
                                background: Rectangle {
                                    color: root.q2ViewMode === 0 ? "#0284c7" : (camModeBtn.hovered ? "#334155" : "#1e293b")
                                    radius: 4
                                    border.color: root.q2ViewMode === 0 ? "#38bdf8" : "#475569"
                                }
                                contentItem: Item {
                                    CockpitIcon {
                                        anchors.centerIn: parent
                                        name: "camera"
                                        size: 13
                                        color: root.q2ViewMode === 0 ? "#ffffff" : "#94a3b8"
                                    }
                                }
                                ToolTip.visible: camModeBtn.hovered
                                ToolTip.text: "Live Surgical Field HD Video"
                                onClicked: root.q2ViewMode = 0
                            }

                            Button {
                                id: octModeBtn
                                implicitWidth: 30; implicitHeight: 20
                                background: Rectangle {
                                    color: root.q2ViewMode === 1 ? "#0284c7" : (octModeBtn.hovered ? "#334155" : "#1e293b")
                                    radius: 4
                                    border.color: root.q2ViewMode === 1 ? "#38bdf8" : "#475569"
                                }
                                contentItem: Item {
                                    CockpitIcon {
                                        anchors.centerIn: parent
                                        name: "oct_slice"
                                        size: 13
                                        color: root.q2ViewMode === 1 ? "#ffffff" : "#94a3b8"
                                    }
                                }
                                ToolTip.visible: octModeBtn.hovered
                                ToolTip.text: "OCT En-Face Optical Slice"
                                onClicked: root.q2ViewMode = 1
                            }

                            Button {
                                id: arModeBtn
                                implicitWidth: 30; implicitHeight: 20
                                background: Rectangle {
                                    color: root.q2ViewMode === 2 ? "#059669" : (arModeBtn.hovered ? "#334155" : "#1e293b")
                                    radius: 4
                                    border.color: root.q2ViewMode === 2 ? "#34d399" : "#475569"
                                }
                                contentItem: Item {
                                    CockpitIcon {
                                        anchors.centerIn: parent
                                        name: "ar_fusion"
                                        size: 13
                                        color: root.q2ViewMode === 2 ? "#ffffff" : "#94a3b8"
                                    }
                                }
                                ToolTip.visible: arModeBtn.hovered
                                ToolTip.text: "Multi-Modal AR Surgical Fusion (Video + AI Overlay)"
                                onClicked: root.q2ViewMode = 2
                            }
                        }

                        Text {
                            text: root.q2ViewMode === 1 ? ("Z-Slice: " + root.axialSliceNorm.toFixed(2) + " mm") : "Zoom: 4.5x"
                            font.pixelSize: 10; color: "#94a3b8"
                        }

                        Button {
                            id: expandBtn2
                            implicitWidth: 26; implicitHeight: 20
                            background: Rectangle {
                                color: expandBtn2.hovered ? "#0284c7" : "#1e293b"
                                radius: 4
                                border.color: expandBtn2.hovered ? "#38bdf8" : "#334155"
                            }
                            contentItem: Item {
                                CockpitIcon {
                                    anchors.centerIn: parent
                                    name: root.soloQuadrant === 2 ? "restore" : "expand"
                                    size: 13
                                    color: expandBtn2.hovered ? "#ffffff" : "#94a3b8"
                                }
                            }
                            ToolTip.visible: expandBtn2.hovered
                            ToolTip.text: root.soloQuadrant === 2 ? "Restore 2x2 Grid View" : "Maximize Viewport"
                            onClicked: root.soloQuadrant = (root.soloQuadrant === 2 ? 0 : 2)
                        }
                    }

                    // Live 3D Axial Cross-Section + Surgical Field Camera / AR Video Canvas
                    Item {
                        Layout.fillWidth: true
                        Layout.fillHeight: true

                        Canvas {
                            id: q2Canvas
                            anchors.fill: parent
                            visible: (root.q2ViewMode !== 1) || (axialMprImage.status !== Image.Ready)
                            onWidthChanged: requestPaint()
                            onHeightChanged: requestPaint()

                            Connections {
                                target: root
                                function onSimTimeChanged() { q2Canvas.requestPaint(); }
                            }

                            onPaint: {
                                var ctx = getContext("2d");
                                ctx.reset();
                                var cx = width / 2;
                                var cy = height / 2;
                                var s = Math.min(cx, cy);

                                // 1. Calculate physiological micro-motion (breathing / pulse)
                                var breathX = Math.sin(root.simTime * 2.0 * Math.PI * 0.22) * (s * 0.012);
                                var breathY = Math.cos(root.simTime * 2.0 * Math.PI * 0.22) * (s * 0.006);

                                // Add sudden motion jitter if patient motion is tripped
                                if (root.safetyViewModel && root.safetyViewModel.isMotionTripped) {
                                    breathX += (Math.random() - 0.5) * (s * 0.05);
                                    breathY += (Math.random() - 0.5) * (s * 0.05);
                                }

                                var fcx = cx + breathX;
                                var fcy = cy + breathY;

                                if (root.q2ViewMode === 1) {
                                    // --- MODE 1: PURE OCT OPTICAL SECTION (HISTOLOGICAL SLICE) ---
                                    var octGrad = ctx.createRadialGradient(cx, cy, 10, cx, cy, s);
                                    octGrad.addColorStop(0, "#331524"); // Cellular tumor core (purple H&E)
                                    octGrad.addColorStop(0.5, "#4c1d38");
                                    octGrad.addColorStop(1, "#1e293b"); // Normal stroma / parenchyma (pink/slate)
                                    ctx.fillStyle = octGrad;
                                    ctx.fillRect(0, 0, width, height);

                                    // OCT Speckle
                                    ctx.fillStyle = "rgba(255, 255, 255, 0.04)";
                                    for (var sp = 0; sp < 60; ++sp) {
                                        var sx = cx + (Math.sin(sp * 31.7) * 0.5) * s * 1.5;
                                        var sy = cy + (Math.cos(sp * 19.3) * 0.5) * s * 1.5;
                                        ctx.fillRect(sx, sy, 2, 2);
                                    }

                                    // Subsurface tumor contour
                                    ctx.strokeStyle = (root.aiViewModel && root.aiViewModel.hasAmberAlert) ? "#f59e0b" : "#10b981";
                                    ctx.lineWidth = 2;
                                    ctx.beginPath();
                                    ctx.arc(cx, cy, s * 0.45, 0, 2 * Math.PI);
                                    ctx.stroke();

                                    // Crosshair
                                    ctx.strokeStyle = "#38bdf8";
                                    ctx.lineWidth = 1;
                                    ctx.beginPath();
                                    ctx.moveTo(cx - 15, cy); ctx.lineTo(cx + 15, cy);
                                    ctx.moveTo(cx, cy - 15); ctx.lineTo(cx, cy + 15);
                                    ctx.stroke();

                                } else {
                                    // --- MODES 0 & 2: LIVE SURGICAL FIELD VIDEO (CAMERA / AR FUSION) ---
                                    // Photorealistic surgical tissue bed with coaxial optical LED illumination
                                    var tissueGrad = ctx.createRadialGradient(fcx, fcy, s * 0.1, fcx, fcy, s * 1.3);
                                    tissueGrad.addColorStop(0.0, "#d8a48f"); // Coaxial illumination center
                                    tissueGrad.addColorStop(0.35, "#c58c74");
                                    tissueGrad.addColorStop(0.75, "#a86d55");
                                    tissueGrad.addColorStop(1.0, "#5a3424"); // Surgical field vignette
                                    ctx.fillStyle = tissueGrad;
                                    ctx.fillRect(0, 0, width, height);

                                    // Superficial tissue micro-texture / stromal stippling
                                    ctx.fillStyle = "rgba(78, 38, 20, 0.25)";
                                    for (var p = 0; p < 80; ++p) {
                                        var px = fcx + (Math.sin(p * 12.9898) * 0.5) * s * 1.7;
                                        var py = fcy + (Math.cos(p * 78.233) * 0.5) * s * 1.7;
                                        ctx.fillRect(px, py, 1.5, 1.5);
                                    }

                                    // Peritumoral microvascular perfusion blush
                                    var blushGrad = ctx.createRadialGradient(fcx, fcy, s * 0.15, fcx, fcy, s * 0.65);
                                    blushGrad.addColorStop(0.0, "rgba(225, 29, 72, 0.42)");
                                    blushGrad.addColorStop(0.65, "rgba(244, 63, 94, 0.14)");
                                    blushGrad.addColorStop(1.0, "rgba(244, 63, 94, 0.0)");
                                    ctx.fillStyle = blushGrad;
                                    ctx.beginPath();
                                    ctx.arc(fcx, fcy, s * 0.65, 0, Math.PI * 2);
                                    ctx.fill();

                                    // Visible focal neoplastic target lesion / central resection bed
                                    var lesionGrad = ctx.createRadialGradient(fcx - s * 0.03, fcy - s * 0.03, s * 0.02, fcx, fcy, s * 0.28);
                                    lesionGrad.addColorStop(0.0, "#9f1239"); // dense neoplastic core
                                    lesionGrad.addColorStop(0.55, "#881337");
                                    lesionGrad.addColorStop(1.0, "#4c0519");
                                    ctx.fillStyle = lesionGrad;
                                    ctx.beginPath();
                                    ctx.ellipse(fcx, fcy, s * 0.28, s * 0.23, Math.PI * 0.12, 0, Math.PI * 2);
                                    ctx.fill();

                                    // Surgical Fiducial Ink Marking (Pre-Op Planned Margin Boundary)
                                    ctx.strokeStyle = "rgba(124, 58, 237, 0.85)";
                                    ctx.lineWidth = 2.4;
                                    ctx.lineCap = "round";
                                    ctx.beginPath();
                                    for (var a = 0; a <= 360; a += 15) {
                                        var rad = a * Math.PI / 180;
                                        var rMarker = s * 0.52 + Math.sin(rad * 3) * (s * 0.015);
                                        var mx = fcx + rMarker * Math.cos(rad);
                                        var my = fcy + (rMarker * 0.88) * Math.sin(rad);
                                        if (a === 0) ctx.moveTo(mx, my);
                                        else ctx.lineTo(mx, my);
                                    }
                                    ctx.closePath();
                                    ctx.stroke();

                                    // Scale Bar in corner (5.0 mm Calibrated)
                                    ctx.strokeStyle = "rgba(255, 255, 255, 0.85)";
                                    ctx.lineWidth = 1.8;
                                    var barX = 14, barY = height - 26, barW = s * 0.25;
                                    ctx.beginPath();
                                    ctx.moveTo(barX, barY - 4); ctx.lineTo(barX, barY); ctx.lineTo(barX + barW, barY); ctx.lineTo(barX + barW, barY - 4);
                                    ctx.stroke();
                                    ctx.fillStyle = "rgba(255, 255, 255, 0.9)";
                                    ctx.font = "9px monospace";
                                    ctx.fillText("5.0 mm", barX + 4, barY - 6);

                                    // Real-Time Ablation Cavitation Crater (if ablation started)
                                    if (root.safetyViewModel && root.safetyViewModel.ablationProgress > 0) {
                                        var craterR = s * 0.38 * (root.safetyViewModel.ablationProgress / 100.0);
                                        if (craterR > 4) {
                                            var craterGrad = ctx.createRadialGradient(fcx, fcy, 2, fcx, fcy, craterR);
                                            craterGrad.addColorStop(0.0, "rgba(15, 23, 42, 0.92)"); // ablated tissue cavity
                                            craterGrad.addColorStop(0.65, "rgba(45, 10, 20, 0.80)");
                                            craterGrad.addColorStop(1.0, "rgba(244, 63, 94, 0.3)");
                                            ctx.fillStyle = craterGrad;
                                            ctx.beginPath();
                                            ctx.arc(fcx, fcy, craterR, 0, Math.PI * 2);
                                            ctx.fill();
                                        }
                                    }

                                    // --- AR FUSION OVERLAYS (Mode 2) ---
                                    if (root.q2ViewMode === 2) {
                                        // 1. Translucent Glowing AI Subsurface Resection Boundary
                                        ctx.save();
                                        ctx.shadowColor = (root.aiViewModel && root.aiViewModel.hasAmberAlert) ? "rgba(245, 158, 11, 0.85)" : "rgba(16, 185, 129, 0.85)";
                                        ctx.shadowBlur = 8;
                                        ctx.strokeStyle = (root.aiViewModel && root.aiViewModel.hasAmberAlert) ? "#fbbf24" : "#34d399";
                                        ctx.lineWidth = 2.4;
                                        ctx.beginPath();
                                        for (var ang = 0; ang <= 360; ang += 10) {
                                            var arRad = ang * Math.PI / 180;
                                            var rBoundary = s * 0.44 + Math.sin(arRad * 4) * (s * 0.012);
                                            var bx = fcx + rBoundary * Math.cos(arRad);
                                            var by = fcy + (rBoundary * 0.92) * Math.sin(arRad);
                                            if (ang === 0) ctx.moveTo(bx, by);
                                            else ctx.lineTo(bx, by);
                                        }
                                        ctx.closePath();
                                        ctx.stroke();
                                        ctx.restore();

                                        // 2. Clock Sector Ray Projections
                                        ctx.save();
                                        ctx.strokeStyle = "rgba(56, 189, 248, 0.40)";
                                        ctx.setLineDash([3, 3]);
                                        ctx.lineWidth = 1;
                                        for (var h = 0; h < 12; ++h) {
                                            var hrAngle = (h * 30 - 90) * Math.PI / 180;
                                            var innerR = s * 0.44;
                                            var outerR = s * 0.62;
                                            ctx.beginPath();
                                            ctx.moveTo(fcx + innerR * Math.cos(hrAngle), fcy + (innerR * 0.92) * Math.sin(hrAngle));
                                            ctx.lineTo(fcx + outerR * Math.cos(hrAngle), fcy + (outerR * 0.92) * Math.sin(hrAngle));
                                            ctx.stroke();
                                        }
                                        ctx.restore();
                                    }

                                    // Laser Aiming Beam / Active Galvo Spot
                                    if (root.safetyViewModel && (root.safetyViewModel.isLaserArmed || root.safetyViewModel.isLaserFiring)) {
                                        var spotSpeed = root.safetyViewModel.isLaserFiring ? 8.0 : 2.5;
                                        var spotAngle = root.simTime * spotSpeed;
                                        var spotR = s * 0.44;
                                        var spotX = fcx + spotR * Math.cos(spotAngle);
                                        var spotY = fcy + (spotR * 0.92) * Math.sin(spotAngle);

                                        // Pulsing laser spot
                                        ctx.save();
                                        ctx.fillStyle = root.safetyViewModel.isLaserFiring ? "#ef4444" : "#10b981";
                                        ctx.shadowColor = root.safetyViewModel.isLaserFiring ? "#ef4444" : "#10b981";
                                        ctx.shadowBlur = 10;
                                        ctx.beginPath();
                                        ctx.arc(spotX, spotY, root.safetyViewModel.isLaserFiring ? 4.5 : 3.0, 0, Math.PI * 2);
                                        ctx.fill();
                                        ctx.restore();
                                    }

                                    // Coaxial Surgical Crosshair
                                    ctx.strokeStyle = "rgba(56, 189, 248, 0.75)";
                                    ctx.lineWidth = 1;
                                    ctx.beginPath();
                                    ctx.moveTo(fcx - 14, fcy); ctx.lineTo(fcx + 14, fcy);
                                    ctx.moveTo(fcx, fcy - 14); ctx.lineTo(fcx + 14, fcy);
                                    ctx.stroke();
                                }
                            }
                        }

                        Image {
                            id: axialMprImage
                            anchors.fill: parent
                            fillMode: Image.PreserveAspectFit
                            cache: false
                            asynchronous: false
                            smooth: true
                            sourceSize: Qt.size(root.soloQuadrant === 2 ? 1920 : 960,
                                                root.soloQuadrant === 2 ? 1080 : 540)
                            source: "image://mpr/axial?rev=" + root.mprRevision +
                                    "&z=" + root.axialSliceNorm.toFixed(2) +
                                    "&floor_um=" + root.activeFloorUm +
                                    "&alert=" + (root.hasMarginAlert ? "1" : "0")
                            opacity: root.q2ViewMode === 2 ? 0.38 : 1.0
                            visible: (root.q2ViewMode === 1 || root.q2ViewMode === 2) && (status === Image.Ready)
                        }

                        WheelHandler {
                            onWheel: (event) => {
                                var delta = (event.angleDelta.y > 0) ? 0.03 : -0.03;
                                root.axialSliceNorm = Math.max(0.10, Math.min(0.90, root.axialSliceNorm + delta));
                            }
                        }

                        // Live Telemetry Pill Inset (Bottom-Right)
                        Rectangle {
                            anchors.bottom: parent.bottom
                            anchors.right: parent.right
                            anchors.margins: 8
                            height: 22
                            width: telemetryRow.width + 16
                            radius: 4
                            color: "#d90f172a"
                            border.color: "#334155"
                            border.width: 1

                            RowLayout {
                                id: telemetryRow
                                anchors.centerIn: parent
                                spacing: 6

                                Rectangle {
                                    width: 7; height: 7; radius: 3.5
                                    color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#10b981"
                                    SequentialAnimation on opacity {
                                        loops: Animation.Infinite
                                        running: true
                                        PropertyAnimation { to: 0.3; duration: 600 }
                                        PropertyAnimation { to: 1.0; duration: 600 }
                                    }
                                }

                                Text {
                                    text: root.q2ViewMode === 1 ? "OCT EN FACE (0.50 mm)" :
                                          ((root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "MOTION FAULT (TRIPPED)" : "LIVE 1080p60 | OPTICS 4.5X")
                                    font.pixelSize: 9
                                    font.bold: true
                                    color: (root.safetyViewModel && root.safetyViewModel.isMotionTripped) ? "#ef4444" : "#e2e8f0"
                                }
                            }
                        }
                    }
                }
            }
        }

        // Bottom Row: Quadrants 3 & 4
        SplitView {
            id: bottomSplit
            SplitView.fillWidth: true
            SplitView.fillHeight: true
            SplitView.preferredHeight: parent.height / 2
            SplitView.minimumHeight: (root.soloQuadrant === 1 || root.soloQuadrant === 2) ? 0 : 120
            visible: root.soloQuadrant === 0 || root.soloQuadrant === 3 || root.soloQuadrant === 4
            orientation: Qt.Horizontal

            handle: Rectangle {
                implicitWidth: 8
                visible: root.soloQuadrant === 0
                color: SplitHandle.pressed ? "#0284c7" : (SplitHandle.hovered ? "#38bdf8" : "#0f172a")
                Rectangle {
                    anchors.centerIn: parent
                    width: 2
                    height: 36
                    radius: 1
                    color: SplitHandle.pressed ? "#ffffff" : (SplitHandle.hovered ? "#e0f2fe" : "#334155")
                }
            }

            // Quadrant 3: Cross-Section B-Scan (XZ)
            Rectangle {
                id: q3Box
                SplitView.fillWidth: true
                SplitView.fillHeight: true
                SplitView.preferredWidth: parent.width / 2
                SplitView.minimumWidth: root.soloQuadrant === 4 ? 0 : 160
                visible: root.soloQuadrant === 0 || root.soloQuadrant === 3
                color: "#0f172a"
                radius: 8
                border.color: root.soloQuadrant === 3 ? "#0284c7" : "#1e293b"
                border.width: root.soloQuadrant === 3 ? 2 : 1

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 10
                    spacing: 6

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 8

                        Text {
                            text: "3. CROSS-SECTION B-SCAN (XZ - DEEP BED)"
                            font.pixelSize: 11; font.bold: true; color: "#38bdf8"
                            MouseArea {
                                anchors.fill: parent
                                cursorShape: Qt.PointingHandCursor
                                onDoubleClicked: root.soloQuadrant = (root.soloQuadrant === 3 ? 0 : 3)
                            }
                        }

                        Rectangle {
                            visible: root.soloQuadrant === 3
                            radius: 4; color: "#0369a1"
                            implicitWidth: 78; implicitHeight: 20
                            Text {
                                anchors.centerIn: parent
                                text: "SOLO VIEW"
                                font.pixelSize: 9; font.bold: true; color: "#ffffff"
                            }
                        }

                        Item { Layout.fillWidth: true }

                        Rectangle {
                            radius: 4; color: "#064e3b"
                            implicitWidth: 105; implicitHeight: 18
                            Text {
                                anchors.centerIn: parent
                                text: "FLOOR: PROTECTED"
                                font.pixelSize: 9; font.bold: true; color: "#34d399"
                            }
                        }

                        Button {
                            id: expandBtn3
                            implicitWidth: 26; implicitHeight: 20
                            background: Rectangle {
                                color: expandBtn3.hovered ? "#0284c7" : "#1e293b"
                                radius: 4
                                border.color: expandBtn3.hovered ? "#38bdf8" : "#334155"
                            }
                            contentItem: Item {
                                CockpitIcon {
                                    anchors.centerIn: parent
                                    name: root.soloQuadrant === 3 ? "restore" : "expand"
                                    size: 13
                                    color: expandBtn3.hovered ? "#ffffff" : "#94a3b8"
                                }
                            }
                            ToolTip.visible: expandBtn3.hovered
                            ToolTip.text: root.soloQuadrant === 3 ? "Restore 2x2 Grid View" : "Maximize Deep Bed Viewport"
                            onClicked: root.soloQuadrant = (root.soloQuadrant === 3 ? 0 : 3)
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        color: "#020617"
                        radius: 4

                        Image {
                            id: coronalMprImage
                            anchors.fill: parent
                            anchors.margins: 2
                            fillMode: Image.PreserveAspectFit
                            cache: false
                            asynchronous: false
                            smooth: true
                            sourceSize: Qt.size(root.soloQuadrant === 3 ? 1920 : 960,
                                                root.soloQuadrant === 3 ? 1080 : 540)
                            source: "image://mpr/coronal?rev=" + root.mprRevision +
                                    "&y=" + root.coronalSliceNorm.toFixed(2) +
                                    "&floor_um=" + root.activeFloorUm +
                                    "&alert=" + (root.hasMarginAlert ? "1" : "0")
                            visible: status === Image.Ready
                        }

                        WheelHandler {
                            onWheel: (event) => {
                                var delta = (event.angleDelta.y > 0) ? 0.03 : -0.03;
                                root.coronalSliceNorm = Math.max(0.10, Math.min(0.90, root.coronalSliceNorm + delta));
                            }
                        }

                        Canvas {
                            anchors.fill: parent
                            visible: coronalMprImage.status !== Image.Ready
                            onWidthChanged: requestPaint()
                            onHeightChanged: requestPaint()
                            onPaint: {
                                var ctx = getContext("2d");
                                ctx.reset();
                                var cx = width / 2;
                                var cy = height * 0.4;

                                // Superficial tissue surface boundary
                                ctx.strokeStyle = "#cbd5e1";
                                ctx.lineWidth = 2;
                                ctx.beginPath();
                                ctx.moveTo(0, 20); ctx.lineTo(width, 20);
                                ctx.stroke();

                                // Tumor nodule
                                ctx.fillStyle = "#831843";
                                ctx.beginPath();
                                ctx.ellipse(cx, cy, width * 0.22, height * 0.28, 0, 0, 2 * Math.PI);
                                ctx.fill();

                                // Deep margin boundary line
                                ctx.strokeStyle = "#10b981";
                                ctx.setLineDash([4, 4]);
                                ctx.beginPath();
                                ctx.moveTo(0, height - 25); ctx.lineTo(width, height - 25);
                                ctx.stroke();
                            }
                        }
                    }
                }
            }

            // Quadrant 4: Cross-Section B-Scan (YZ)
            Rectangle {
                id: q4Box
                SplitView.fillWidth: true
                SplitView.fillHeight: true
                SplitView.preferredWidth: parent.width / 2
                SplitView.minimumWidth: root.soloQuadrant === 3 ? 0 : 160
                visible: root.soloQuadrant === 0 || root.soloQuadrant === 4
                color: "#0f172a"
                radius: 8
                border.color: root.soloQuadrant === 4 ? "#0284c7" : "#1e293b"
                border.width: root.soloQuadrant === 4 ? 2 : 1

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 10
                    spacing: 6

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 8

                        Text {
                            text: "4. CROSS-SECTION B-SCAN (YZ - LATERAL)"
                            font.pixelSize: 11; font.bold: true; color: "#38bdf8"
                            MouseArea {
                                anchors.fill: parent
                                cursorShape: Qt.PointingHandCursor
                                onDoubleClicked: root.soloQuadrant = (root.soloQuadrant === 4 ? 0 : 4)
                            }
                        }

                        Rectangle {
                            visible: root.soloQuadrant === 4
                            radius: 4; color: "#0369a1"
                            implicitWidth: 78; implicitHeight: 20
                            Text {
                                anchors.centerIn: parent
                                text: "SOLO VIEW"
                                font.pixelSize: 9; font.bold: true; color: "#ffffff"
                            }
                        }

                        Item { Layout.fillWidth: true }

                        Text {
                            text: "En-Face Optical: ACTIVE"
                            font.pixelSize: 10; color: "#94a3b8"
                        }

                        Button {
                            id: expandBtn4
                            implicitWidth: 26; implicitHeight: 20
                            background: Rectangle {
                                color: expandBtn4.hovered ? "#0284c7" : "#1e293b"
                                radius: 4
                                border.color: expandBtn4.hovered ? "#38bdf8" : "#334155"
                            }
                            contentItem: Item {
                                CockpitIcon {
                                    anchors.centerIn: parent
                                    name: root.soloQuadrant === 4 ? "restore" : "expand"
                                    size: 13
                                    color: expandBtn4.hovered ? "#ffffff" : "#94a3b8"
                                }
                            }
                            ToolTip.visible: expandBtn4.hovered
                            ToolTip.text: root.soloQuadrant === 4 ? "Restore 2x2 Grid View" : "Maximize Lateral Viewport"
                            onClicked: root.soloQuadrant = (root.soloQuadrant === 4 ? 0 : 4)
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        color: "#020617"
                        radius: 4

                        Image {
                            id: sagittalMprImage
                            anchors.fill: parent
                            anchors.margins: 2
                            fillMode: Image.PreserveAspectFit
                            cache: false
                            asynchronous: false
                            smooth: true
                            sourceSize: Qt.size(root.soloQuadrant === 4 ? 1920 : 960,
                                                root.soloQuadrant === 4 ? 1080 : 540)
                            source: "image://mpr/sagittal?rev=" + root.mprRevision +
                                    "&x=" + root.sagittalSliceNorm.toFixed(2) +
                                    "&floor_um=" + root.activeFloorUm +
                                    "&alert=" + (root.hasMarginAlert ? "1" : "0")
                            visible: status === Image.Ready
                        }

                        WheelHandler {
                            onWheel: (event) => {
                                var delta = (event.angleDelta.y > 0) ? 0.03 : -0.03;
                                root.sagittalSliceNorm = Math.max(0.10, Math.min(0.90, root.sagittalSliceNorm + delta));
                            }
                        }

                        Canvas {
                            anchors.fill: parent
                            visible: sagittalMprImage.status !== Image.Ready
                            onWidthChanged: requestPaint()
                            onHeightChanged: requestPaint()
                            onPaint: {
                                var ctx = getContext("2d");
                                ctx.reset();
                                var cx = width / 2;
                                var cy = height * 0.45;

                                // Tissue structure
                                ctx.strokeStyle = "#cbd5e1";
                                ctx.lineWidth = 2;
                                ctx.beginPath();
                                ctx.moveTo(0, 20); ctx.lineTo(width, 20);
                                ctx.stroke();

                                ctx.fillStyle = "#831843";
                                ctx.beginPath();
                                ctx.ellipse(cx, cy, width * 0.20, height * 0.25, 0, 0, 2 * Math.PI);
                                ctx.fill();
                            }
                        }
                    }
                }
            }
        }
    }

    // Floating Quick-Restore Button if any Quadrant is in Solo View
    Rectangle {
        anchors.top: parent.top
        anchors.right: parent.right
        anchors.margins: 12
        visible: root.soloQuadrant !== 0
        implicitWidth: 154
        implicitHeight: 28
        radius: 6
        color: "#0284c7"
        border.color: "#38bdf8"
        border.width: 1

        RowLayout {
            anchors.centerIn: parent
            spacing: 6
            Text { text: "⊞"; color: "white"; font.pixelSize: 12 }
            Text { text: "RESTORE 2x2 GRID"; color: "white"; font.bold: true; font.pixelSize: 10 }
        }

        MouseArea {
            anchors.fill: parent
            cursorShape: Qt.PointingHandCursor
            onClicked: root.soloQuadrant = 0
        }
    }
}
