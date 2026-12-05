# Surgeon Cockpit UI & Touchscreen Application

**Frameworks**: Native C++23 / Slint / Vulkan Graphics Pipeline

### Submodules:
* **`ui/`**: 4K hardware-accelerated touchscreen presentation layer, custom shader widgets, and active stylus annotation handlers.
* **`workflow/`**: Multi-stage surgical session state controller, margin review gateway, and ablation confirmation dialogs.
* **`pacs_integration/`**: DICOM-WSI (Supplement 145) client and HL7 FHIR `DiagnosticReport` synchronization.
