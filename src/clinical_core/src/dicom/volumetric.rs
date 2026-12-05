/// Standard DICOM Part 10 volumetric packaging for 3D OCT scans with AI segmentation and surgical metadata.

pub struct VolumetricMetadata {
    pub patient_id: String,
    pub patient_name: String,
    pub study_uid: String,
    pub series_uid: String,
    pub sop_instance_uid: String,
    pub stage_index: u32,
    pub margin_clearance_pct: f32,
    pub laser_energy_joules: f32,
    pub ablation_depth_mm: f32,
    pub dim_x: u32,
    pub dim_y: u32,
    pub dim_z: u32,
}

pub struct DicomVolumetricBuilder {
    metadata: VolumetricMetadata,
}

impl DicomVolumetricBuilder {
    pub fn new(metadata: VolumetricMetadata) -> Self {
        Self { metadata }
    }

    /// Assembles a valid DICOM Part 10 byte stream incorporating metadata and raw 3D voxel bytes.
    pub fn build(&self, raw_voxels: &[u8]) -> Vec<u8> {
        let mut buffer = Vec::with_capacity(1024 + raw_voxels.len());

        // 1. 128-byte preamble + "DICM" prefix
        buffer.extend_from_slice(&[0u8; 128]);
        buffer.extend_from_slice(b"DICM");

        // 2. Meta Information Group (0002,xxxx)
        // Media Storage SOP Class: Multi-Frame True Color / Secondary Capture (1.2.840.10008.5.1.4.1.1.7.4)
        let sop_class = "1.2.840.10008.5.1.4.1.1.7.4";
        let transfer_syntax = "1.2.840.10008.1.2.1"; // Explicit VR Little Endian

        self.write_element(&mut buffer, 0x0002, 0x0001, b"OB", &[0x00, 0x01]);
        self.write_string_element(&mut buffer, 0x0002, 0x0002, b"UI", sop_class);
        self.write_string_element(&mut buffer, 0x0002, 0x0003, b"UI", &self.metadata.sop_instance_uid);
        self.write_string_element(&mut buffer, 0x0002, 0x0010, b"UI", transfer_syntax);

        // 3. Patient & Study Attributes
        self.write_string_element(&mut buffer, 0x0008, 0x0016, b"UI", sop_class);
        self.write_string_element(&mut buffer, 0x0008, 0x0018, b"UI", &self.metadata.sop_instance_uid);
        self.write_string_element(&mut buffer, 0x0008, 0x0060, b"CS", "OT"); // Optical Tomography
        self.write_string_element(&mut buffer, 0x0008, 0x1030, b"LO", "SurgicalCore Real-Time Guided Excision");
        
        self.write_string_element(&mut buffer, 0x0010, 0x0010, b"PN", &self.metadata.patient_name);
        self.write_string_element(&mut buffer, 0x0010, 0x0020, b"LO", &self.metadata.patient_id);
        
        self.write_string_element(&mut buffer, 0x0020, 0x000D, b"UI", &self.metadata.study_uid);
        self.write_string_element(&mut buffer, 0x0020, 0x000E, b"UI", &self.metadata.series_uid);

        // 4. Volumetric Frame Dimensions
        let frames_str = format!("{}", self.metadata.dim_z);
        self.write_string_element(&mut buffer, 0x0028, 0x0008, b"IS", &frames_str); // Number of Frames
        self.write_u16_element(&mut buffer, 0x0028, 0x0010, self.metadata.dim_y as u16); // Rows
        self.write_u16_element(&mut buffer, 0x0028, 0x0011, self.metadata.dim_x as u16); // Columns
        self.write_u16_element(&mut buffer, 0x0028, 0x0100, 16); // Bits Allocated
        self.write_u16_element(&mut buffer, 0x0028, 0x0101, 16); // Bits Stored
        self.write_u16_element(&mut buffer, 0x0028, 0x0102, 15); // High Bit
        self.write_u16_element(&mut buffer, 0x0028, 0x0103, 0);  // Pixel Representation: Unsigned
        self.write_string_element(&mut buffer, 0x0028, 0x0030, b"DS", "0.020\\0.020"); // Pixel Spacing mm
        self.write_string_element(&mut buffer, 0x0018, 0x0088, b"DS", "0.010"); // Spacing Between Slices mm

        // 5. Private SurgicalCore Metadata
        let stage_str = format!("{}", self.metadata.stage_index);
        let margin_str = format!("{:.2}", self.metadata.margin_clearance_pct);
        let energy_str = format!("{:.2}", self.metadata.laser_energy_joules);
        let depth_str = format!("{:.3}", self.metadata.ablation_depth_mm);
        
        self.write_string_element(&mut buffer, 0x0009, 0x1001, b"IS", &stage_str);
        self.write_string_element(&mut buffer, 0x0009, 0x1002, b"DS", &margin_str);
        self.write_string_element(&mut buffer, 0x0009, 0x1003, b"DS", &energy_str);
        self.write_string_element(&mut buffer, 0x0009, 0x1004, b"DS", &depth_str);

        // 6. Encapsulated Pixel Data (7FE0, 0010)
        let pixel_len = raw_voxels.len() as u32;
        buffer.extend_from_slice(&0x7FE0u16.to_le_bytes());
        buffer.extend_from_slice(&0x0010u16.to_le_bytes());
        buffer.extend_from_slice(b"OW");
        buffer.extend_from_slice(&[0x00, 0x00]); // Reserved
        buffer.extend_from_slice(&pixel_len.to_le_bytes());
        buffer.extend_from_slice(raw_voxels);

        // Padding to even byte length if needed
        if buffer.len() % 2 != 0 {
            buffer.push(0x00);
        }

        buffer
    }

    fn write_string_element(&self, buf: &mut Vec<u8>, group: u16, element: u16, vr: &[u8; 2], val: &str) {
        let mut bytes = val.as_bytes().to_vec();
        if bytes.len() % 2 != 0 {
            bytes.push(b' '); // Space pad for text VRs
        }
        self.write_element(buf, group, element, vr, &bytes);
    }

    fn write_u16_element(&self, buf: &mut Vec<u8>, group: u16, element: u16, val: u16) {
        let bytes = val.to_le_bytes();
        self.write_element(buf, group, element, b"US", &bytes);
    }

    fn write_element(&self, buf: &mut Vec<u8>, group: u16, element: u16, vr: &[u8; 2], data: &[u8]) {
        buf.extend_from_slice(&group.to_le_bytes());
        buf.extend_from_slice(&element.to_le_bytes());
        buf.extend_from_slice(vr);
        
        let length = data.len() as u16;
        buf.extend_from_slice(&length.to_le_bytes());
        buf.extend_from_slice(data);
    }
}
