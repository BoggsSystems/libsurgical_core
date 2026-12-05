import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ApplicationWindow {
    id: appWindow
    visible: true
    width: 1600
    height: 960
    minimumWidth: 1280
    minimumHeight: 800
    title: qsTr("SurgicalCore Cockpit - Live AI Optical Guidance & Laser Margin Control")
    color: "#020617"

    StackLayout {
        id: screenStack
        anchors.fill: parent

        currentIndex: {
            var cur = (typeof workflowVM !== "undefined") ? workflowVM.currentScreen : "BOOT";
            switch (cur) {
                case "BOOT": return 0;
                case "LOGIN": return 1;
                case "WORKLIST": return 2;
                case "PREFLIGHT": return 3;
                case "COCKPIT": return 4;
                case "ABLATION": return 5;
                case "SUMMARY": return 6;
                default: return 0;
            }
        }

        // Screen 0: Hardware Boot & POST
        BootScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }

        // Screen 1: Surgeon Authentication & RFID Login
        LoginScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }

        // Screen 2: Patient Worklist & DICOM Case Loader
        WorklistScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }

        // Screen 3: Surgical Pre-Flight & Time-Out Protocol
        PreflightScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
        }

        // Screen 4: 4K Surgical Cockpit HUD
        CockpitView {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
            aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null
        }

        // Screen 5: 20 kHz Laser Ablation & Interlock Execution
        AblationScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
            aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null
        }

        // Screen 6: Margin Clearance Summary & Cryptographic Sign-Off
        SummaryScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }
    }
}
