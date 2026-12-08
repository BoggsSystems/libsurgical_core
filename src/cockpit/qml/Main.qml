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
                case "UNPROVISIONED": return 0;
                case "INIT_COMPLETE": return 1;
                case "BOOT": return 2;
                case "FIRST_RUN": return 3;
                case "LOGIN": return 4;
                case "WORKLIST": return 5;
                case "PREFLIGHT": return 6;
                case "COCKPIT": return 7;
                case "ABLATION": return 8;
                case "SUMMARY": return 9;
                default: return 2;
            }
        }

        // Screen 0: Factory Unprovisioned Biomed Link Mode
        ProvisioningLinkScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
        }

        // Screen 1: Initialization & ECDSA Provisioning Complete Handoff
        InitCompleteScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
        }

        // Screen 2: Hardware Cold Boot & POST
        BootScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
        }

        // Screen 3: First-Time Clinical Commissioning Wizard
        FirstRunWizardScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
        }

        // Screen 4: Surgeon Authentication & RFID Login
        LoginScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }

        // Screen 5: Patient Worklist & DICOM Case Loader
        WorklistScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }

        // Screen 6: Surgical Pre-Flight & Time-Out Protocol
        PreflightScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
        }

        // Screen 7: 4K Surgical Cockpit HUD
        CockpitView {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
            aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null
        }

        // Screen 8: 20 kHz Laser Ablation & Interlock Execution
        AblationScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
            safetyViewModel: (typeof safetyVM !== "undefined") ? safetyVM : null
            aiMarginViewModel: (typeof aiMarginVM !== "undefined") ? aiMarginVM : null
        }

        // Screen 9: Margin Clearance Summary & Cryptographic Sign-Off
        SummaryScreen {
            workflowViewModel: (typeof workflowVM !== "undefined") ? workflowVM : null
        }
    }
}
