import QtQuick

Item {
    id: root
    property string name: "laser"
    property color color: "#38bdf8"
    property real size: 18
    property real strokeWidth: 1.8

    implicitWidth: size
    implicitHeight: size

    Canvas {
        id: canvas
        anchors.fill: parent

        onPaint: {
            var ctx = getContext("2d");
            ctx.reset();
            ctx.clearRect(0, 0, width, height);
            ctx.strokeStyle = root.color;
            ctx.fillStyle = root.color;
            ctx.lineWidth = root.strokeWidth;
            ctx.lineCap = "round";
            ctx.lineJoin = "round";

            var s = Math.min(width, height);
            var pad = s * 0.12;
            var w = s - 2 * pad;
            var ox = (width - s) / 2 + pad;
            var oy = (height - s) / 2 + pad;

            function X(normX) { return ox + normX * w; }
            function Y(normY) { return oy + normY * w; }

            function drawRoundRect(rx, ry, rw, rh, r) {
                if (ctx.roundRect) {
                    ctx.roundRect(rx, ry, rw, rh, [r]);
                    return;
                }
                ctx.moveTo(rx + r, ry);
                ctx.lineTo(rx + rw - r, ry);
                ctx.arcTo(rx + rw, ry, rx + rw, ry + r, r);
                ctx.lineTo(rx + rw, ry + rh - r);
                ctx.arcTo(rx + rw, ry + rh, rx + rw - r, ry + rh, r);
                ctx.lineTo(rx + r, ry + rh);
                ctx.arcTo(rx, ry + rh, rx, ry + rh - r, r);
                ctx.lineTo(rx, ry + r);
                ctx.arcTo(rx, ry, rx + r, ry, r);
                ctx.closePath();
            }

            switch (root.name) {
                case "laser":
                    // Precision optical laser aperture with focused beam & pulses
                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.5), w * 0.38, 0, Math.PI * 2);
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.5), Y(0.04)); ctx.lineTo(X(0.5), Y(0.96));
                    ctx.moveTo(X(0.04), Y(0.5)); ctx.lineTo(X(0.96), Y(0.5));
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.5), w * 0.12, 0, Math.PI * 2);
                    ctx.fill();
                    break;

                case "pedal":
                    // Surgical ergonomic dual-stage foot pedal
                    ctx.beginPath();
                    ctx.moveTo(X(0.08), Y(0.85));
                    ctx.lineTo(X(0.92), Y(0.85));
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.18), Y(0.82));
                    ctx.lineTo(X(0.25), Y(0.28));
                    ctx.lineTo(X(0.75), Y(0.28));
                    ctx.lineTo(X(0.82), Y(0.82));
                    ctx.closePath();
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.32), Y(0.45)); ctx.lineTo(X(0.68), Y(0.45));
                    ctx.moveTo(X(0.30), Y(0.58)); ctx.lineTo(X(0.70), Y(0.58));
                    ctx.moveTo(X(0.28), Y(0.71)); ctx.lineTo(X(0.72), Y(0.71));
                    ctx.stroke();
                    break;

                case "worklist":
                case "clipboard":
                    // Medical DICOM/PACS surgical chart
                    ctx.beginPath();
                    drawRoundRect(X(0.18), Y(0.15), w * 0.64, w * 0.78, 3);
                    ctx.stroke();

                    ctx.beginPath();
                    drawRoundRect(X(0.35), Y(0.07), w * 0.30, w * 0.14, 2);
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.30), Y(0.38)); ctx.lineTo(X(0.70), Y(0.38));
                    ctx.moveTo(X(0.30), Y(0.54)); ctx.lineTo(X(0.70), Y(0.54));
                    ctx.moveTo(X(0.30), Y(0.70)); ctx.lineTo(X(0.56), Y(0.70));
                    ctx.stroke();
                    break;

                case "lock":
                    // High-security session padlock
                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.35), w * 0.22, Math.PI, 0, false);
                    ctx.lineTo(X(0.72), Y(0.48));
                    ctx.moveTo(X(0.28), Y(0.35));
                    ctx.lineTo(X(0.28), Y(0.48));
                    ctx.stroke();

                    ctx.beginPath();
                    drawRoundRect(X(0.18), Y(0.48), w * 0.64, w * 0.44, 3);
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.66), w * 0.07, 0, Math.PI * 2);
                    ctx.fill();
                    ctx.beginPath();
                    ctx.moveTo(X(0.5), Y(0.68)); ctx.lineTo(X(0.5), Y(0.78));
                    ctx.stroke();
                    break;

                case "crypto_token":
                case "token":
                case "shield_check":
                    // Cryptographic immutable SHA-256 integrity seal
                    ctx.beginPath();
                    ctx.moveTo(X(0.5), Y(0.08));
                    ctx.lineTo(X(0.85), Y(0.24));
                    ctx.lineTo(X(0.85), Y(0.56));
                    ctx.bezierCurveTo(X(0.85), Y(0.78), X(0.65), Y(0.90), X(0.5), Y(0.96));
                    ctx.bezierCurveTo(X(0.35), Y(0.90), X(0.15), Y(0.78), X(0.15), Y(0.56));
                    ctx.lineTo(X(0.15), Y(0.24));
                    ctx.closePath();
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.32), Y(0.52));
                    ctx.lineTo(X(0.44), Y(0.64));
                    ctx.lineTo(X(0.68), Y(0.38));
                    ctx.stroke();
                    break;

                case "badge":
                case "rfid":
                    // Contactless RFID Surgeon Smartcard with NFC waves
                    ctx.beginPath();
                    drawRoundRect(X(0.12), Y(0.22), w * 0.76, w * 0.56, 4);
                    ctx.stroke();

                    ctx.beginPath();
                    drawRoundRect(X(0.22), Y(0.36), w * 0.22, w * 0.26, 2);
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.arc(X(0.58), Y(0.49), w * 0.12, -Math.PI * 0.35, Math.PI * 0.35);
                    ctx.stroke();
                    ctx.beginPath();
                    ctx.arc(X(0.58), Y(0.49), w * 0.22, -Math.PI * 0.35, Math.PI * 0.35);
                    ctx.stroke();
                    break;

                case "export_pacs":
                case "export":
                    // Hospital PACS export tray with upload vector
                    ctx.beginPath();
                    ctx.moveTo(X(0.15), Y(0.58));
                    ctx.lineTo(X(0.15), Y(0.86));
                    ctx.lineTo(X(0.85), Y(0.86));
                    ctx.lineTo(X(0.85), Y(0.58));
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.5), Y(0.68));
                    ctx.lineTo(X(0.5), Y(0.14));
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.32), Y(0.32));
                    ctx.lineTo(X(0.5), Y(0.14));
                    ctx.lineTo(X(0.68), Y(0.32));
                    ctx.stroke();
                    break;

                case "check":
                case "check_circle":
                    // Medical verification checkmark in circle
                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.5), w * 0.42, 0, Math.PI * 2);
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.32), Y(0.52));
                    ctx.lineTo(X(0.44), Y(0.64));
                    ctx.lineTo(X(0.68), Y(0.38));
                    ctx.stroke();
                    break;

                case "warning":
                    // IEC 62304 equilateral warning triangle with exclamation
                    ctx.beginPath();
                    ctx.moveTo(X(0.5), Y(0.10));
                    ctx.lineTo(X(0.92), Y(0.86));
                    ctx.lineTo(X(0.08), Y(0.86));
                    ctx.closePath();
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.5), Y(0.36));
                    ctx.lineTo(X(0.5), Y(0.60));
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.72), w * 0.05, 0, Math.PI * 2);
                    ctx.fill();
                    break;

                case "audio":
                case "speaker":
                    // Acoustic surgical margin guidance speaker
                    ctx.beginPath();
                    ctx.moveTo(X(0.15), Y(0.38));
                    ctx.lineTo(X(0.32), Y(0.38));
                    ctx.lineTo(X(0.52), Y(0.20));
                    ctx.lineTo(X(0.52), Y(0.80));
                    ctx.lineTo(X(0.32), Y(0.62));
                    ctx.lineTo(X(0.15), Y(0.62));
                    ctx.closePath();
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.arc(X(0.52), Y(0.50), w * 0.20, -Math.PI * 0.3, Math.PI * 0.3);
                    ctx.stroke();
                    ctx.beginPath();
                    ctx.arc(X(0.52), Y(0.50), w * 0.34, -Math.PI * 0.3, Math.PI * 0.3);
                    ctx.stroke();
                    break;

                case "estop":
                    // Octagonal Emergency Stop (E-Stop)
                    var r8 = w * 0.44;
                    ctx.beginPath();
                    for (var i = 0; i < 8; ++i) {
                        var angle = (i * Math.PI / 4) + (Math.PI / 8);
                        var ex = X(0.5) + r8 * Math.cos(angle);
                        var ey = Y(0.5) + r8 * Math.sin(angle);
                        if (i === 0) ctx.moveTo(ex, ey);
                        else ctx.lineTo(ex, ey);
                    }
                    ctx.closePath();
                    ctx.stroke();

                    ctx.beginPath();
                    drawRoundRect(X(0.34), Y(0.34), w * 0.32, w * 0.32, 2);
                    ctx.fill();
                    break;

                case "ai_sweep":
                    // AI multi-beam coherence sweep aperture
                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.28), w * 0.16, 0, Math.PI * 2);
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.moveTo(X(0.42), Y(0.46)); ctx.lineTo(X(0.18), Y(0.88));
                    ctx.moveTo(X(0.50), Y(0.46)); ctx.lineTo(X(0.50), Y(0.88));
                    ctx.moveTo(X(0.58), Y(0.46)); ctx.lineTo(X(0.82), Y(0.88));
                    ctx.stroke();

                    ctx.beginPath();
                    ctx.setLineDash([3, 3]);
                    ctx.moveTo(X(0.12), Y(0.88)); ctx.lineTo(X(0.88), Y(0.88));
                    ctx.stroke();
                    ctx.setLineDash([]);
                    break;

                case "arrow_right":
                    ctx.beginPath();
                    ctx.moveTo(X(0.20), Y(0.50)); ctx.lineTo(X(0.72), Y(0.50));
                    ctx.moveTo(X(0.48), Y(0.24)); ctx.lineTo(X(0.74), Y(0.50)); ctx.lineTo(X(0.48), Y(0.76));
                    ctx.stroke();
                    break;

                case "expand":
                    ctx.beginPath();
                    ctx.moveTo(X(0.18), Y(0.40)); ctx.lineTo(X(0.18), Y(0.18)); ctx.lineTo(X(0.40), Y(0.18));
                    ctx.moveTo(X(0.60), Y(0.18)); ctx.lineTo(X(0.82), Y(0.18)); ctx.lineTo(X(0.82), Y(0.40));
                    ctx.moveTo(X(0.82), Y(0.60)); ctx.lineTo(X(0.82), Y(0.82)); ctx.lineTo(X(0.60), Y(0.82));
                    ctx.moveTo(X(0.40), Y(0.82)); ctx.lineTo(X(0.18), Y(0.82)); ctx.lineTo(X(0.18), Y(0.60));
                    ctx.stroke();
                    break;

                case "restore":
                    ctx.beginPath();
                    var sz = w * 0.30;
                    ctx.strokeRect(X(0.16), Y(0.16), sz, sz);
                    ctx.strokeRect(X(0.54), Y(0.16), sz, sz);
                    ctx.strokeRect(X(0.16), Y(0.54), sz, sz);
                    ctx.strokeRect(X(0.54), Y(0.54), sz, sz);
                    break;
                case "camera":
                    ctx.beginPath();
                    drawRoundRect(X(0.14), Y(0.32), w * 0.72, w * 0.52, 3);
                    ctx.stroke();
                    ctx.beginPath();
                    ctx.moveTo(X(0.36), Y(0.32)); ctx.lineTo(X(0.42), Y(0.20)); ctx.lineTo(X(0.58), Y(0.20)); ctx.lineTo(X(0.64), Y(0.32));
                    ctx.stroke();
                    ctx.beginPath();
                    ctx.arc(X(0.50), Y(0.58), w * 0.17, 0, Math.PI * 2);
                    ctx.stroke();
                    break;

                case "ar_fusion":
                    ctx.beginPath();
                    drawRoundRect(X(0.14), Y(0.32), w * 0.50, w * 0.50, 2);
                    ctx.stroke();
                    ctx.beginPath();
                    ctx.setLineDash([2.5, 2]);
                    drawRoundRect(X(0.36), Y(0.16), w * 0.50, w * 0.50, 2);
                    ctx.stroke();
                    ctx.setLineDash([]);
                    break;

                case "oct_slice":
                    ctx.beginPath();
                    drawRoundRect(X(0.14), Y(0.22), w * 0.72, w * 0.56, 2);
                    ctx.moveTo(X(0.14), Y(0.50)); ctx.lineTo(X(0.86), Y(0.50));
                    ctx.stroke();
                    break;
                case "dot":
                    ctx.beginPath();
                    ctx.arc(X(0.50), Y(0.50), w * 0.22, 0, Math.PI * 2);
                    ctx.fill();
                    break;

                default:
                    ctx.beginPath();
                    ctx.arc(X(0.5), Y(0.5), w * 0.3, 0, Math.PI * 2);
                    ctx.stroke();
                    break;
            }
        }

        onWidthChanged: requestPaint()
        onHeightChanged: requestPaint()
    }

    onColorChanged: canvas.requestPaint()
    onNameChanged: canvas.requestPaint()
}
