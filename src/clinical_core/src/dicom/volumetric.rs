/// Standard DICOM Part 10 (PS3.10 / PS3.5 Explicit VR Little Endian) volumetric writer & reader
/// for 3D multi-frame surgical imaging volumes with AI segmentation and surgical metadata.

use std::fs;
use std::path::Path;

pub const DICOM_TRANSFER_SYNTAX_EXPLICIT_VR_LE: &str = "1.2.840.10008.1.2.1";
pub const DICOM_SOP_CLASS_MULTIFRAME_GRAYSCALE_BYTE_SC: &str = "1.2.840.10008.5.1.4.1.1.7.2";
pub const DICOM_SOP_CLASS_MULTIFRAME_GRAYSCALE_WORD_SC: &str = "1.2.840.10008.5.1.4.1.1.7.3";

#[derive(Debug, Clone)]
pub struct VolumetricMetadata {
    pub patient_id: String,
    pub patient_name: String,
    pub study_uid: String,
    pub series_uid: String,
    pub sop_instance_uid: String,
    pub modality: String,
    pub stage_index: u32,
    pub margin_clearance_pct: f32,
    pub laser_energy_joules: f32,
    pub ablation_depth_mm: f32,
    pub dim_x: u32,
    pub dim_y: u32,
    pub dim_z: u32,
}

#[derive(Debug, Clone)]
pub struct DicomPart10Volume {
    pub transfer_syntax_uid: String,
    pub media_storage_sop_class_uid: String,
    pub modality: String,
    pub patient_id: String,
    pub photometric_interpretation: String,
    pub samples_per_pixel: u16,
    pub dim_x: u32,
    pub dim_y: u32,
    pub dim_z: u32,
    pub bits_allocated: u16,
    pub bits_stored: u16,
    pub high_bit: u16,
    pub pixel_representation: u16,
    pub voxels: Vec<u8>,
}

fn is_long_length_vr(vr: &[u8; 2]) -> bool {
    matches!(
        vr,
        b"OB" | b"OD" | b"OF" | b"OL" | b"OV" | b"OW"
            | b"SQ" | b"SV" | b"UC" | b"UN" | b"UR" | b"UT" | b"UV"
    )
}

pub struct DicomVolumetricBuilder {
    metadata: VolumetricMetadata,
}

impl DicomVolumetricBuilder {
    pub fn new(metadata: VolumetricMetadata) -> Self {
        Self { metadata }
    }

    /// Assembles a compliant DICOM Part 10 Explicit VR Little Endian byte stream in a single
    /// pre-allocated contiguous allocation (`Vec::with_capacity(header_cap + voxel_len)`).
    pub fn build(&self, raw_voxels: &[u8]) -> Vec<u8> {
        let padded_pixel_len = raw_voxels.len() + (raw_voxels.len() & 1);
        let mut buffer = Vec::with_capacity(2048 + padded_pixel_len);

        // 1. 128-byte 0x00 preamble + "DICM" 4-byte magic
        buffer.extend_from_slice(&[0u8; 128]);
        buffer.extend_from_slice(b"DICM");

        // 2. Group 0002 File Meta Information (Explicit VR Little Endian)
        let voxel_count = (self.metadata.dim_x as usize)
            .saturating_mul(self.metadata.dim_y as usize)
            .saturating_mul(self.metadata.dim_z.max(1) as usize);
        let is_16bit = voxel_count > 0 && raw_voxels.len() == voxel_count * 2;
        let sop_class = if is_16bit {
            DICOM_SOP_CLASS_MULTIFRAME_GRAYSCALE_WORD_SC
        } else {
            DICOM_SOP_CLASS_MULTIFRAME_GRAYSCALE_BYTE_SC
        };
        let transfer_syntax = DICOM_TRANSFER_SYNTAX_EXPLICIT_VR_LE;

        let mut meta_group = Vec::with_capacity(256);
        Self::write_long_vr_element(&mut meta_group, 0x0002, 0x0001, b"OB", &[0x00, 0x01]);
        Self::write_ui_element(&mut meta_group, 0x0002, 0x0002, sop_class);
        Self::write_ui_element(&mut meta_group, 0x0002, 0x0003, &self.metadata.sop_instance_uid);
        Self::write_ui_element(&mut meta_group, 0x0002, 0x0010, transfer_syntax);
        Self::write_ui_element(&mut meta_group, 0x0002, 0x0012, "1.2.826.0.1.3680043.9.7128.1");

        // (0002,0000) FileMetaInformationGroupLength (UL, 4 bytes)
        Self::write_u32_element(&mut buffer, 0x0002, 0x0000, meta_group.len() as u32);
        buffer.extend_from_slice(&meta_group);

        // 3. Group 0008 General Study / Series / SOP Common
        let modality = if self.metadata.modality.trim().is_empty() {
            "OT"
        } else {
            self.metadata.modality.trim()
        };
        let acc_num = format!("ACC_{}", self.metadata.patient_id);
        Self::write_ui_element(&mut buffer, 0x0008, 0x0016, sop_class);
        Self::write_ui_element(&mut buffer, 0x0008, 0x0018, &self.metadata.sop_instance_uid);
        Self::write_text_element(&mut buffer, 0x0008, 0x0020, b"DA", "20261211");
        Self::write_text_element(&mut buffer, 0x0008, 0x0030, b"TM", "120000");
        Self::write_text_element(&mut buffer, 0x0008, 0x0050, b"SH", &acc_num);
        Self::write_text_element(&mut buffer, 0x0008, 0x0060, b"CS", modality);
        Self::write_text_element(
            &mut buffer,
            0x0008,
            0x1030,
            b"LO",
            "SurgicalCore Real-Time Guided Procedure",
        );

        // 4. Group 0009 Private SurgicalCore Telemetry Block (strictly ascending tag order)
        let stage_str = format!("{}", self.metadata.stage_index);
        let margin_str = format!("{:.2}", self.metadata.margin_clearance_pct);
        let energy_str = format!("{:.2}", self.metadata.laser_energy_joules);
        let depth_str = format!("{:.3}", self.metadata.ablation_depth_mm);

        Self::write_text_element(&mut buffer, 0x0009, 0x0010, b"LO", "SURGICALCORE_1.0");
        Self::write_text_element(&mut buffer, 0x0009, 0x1001, b"IS", &stage_str);
        Self::write_text_element(&mut buffer, 0x0009, 0x1002, b"DS", &margin_str);
        Self::write_text_element(&mut buffer, 0x0009, 0x1003, b"DS", &energy_str);
        Self::write_text_element(&mut buffer, 0x0009, 0x1004, b"DS", &depth_str);

        // 5. Group 0010 Patient Module
        Self::write_text_element(&mut buffer, 0x0010, 0x0010, b"PN", &self.metadata.patient_name);
        Self::write_text_element(&mut buffer, 0x0010, 0x0020, b"LO", &self.metadata.patient_id);

        // 6. Group 0018 Acquisition Geometry
        Self::write_text_element(&mut buffer, 0x0018, 0x0088, b"DS", "0.015625");

        // 7. Group 0020 Study & Series Instance UIDs
        let series_num = format!("{}", self.metadata.stage_index.max(1));
        Self::write_ui_element(&mut buffer, 0x0020, 0x000D, &self.metadata.study_uid);
        Self::write_ui_element(&mut buffer, 0x0020, 0x000E, &self.metadata.series_uid);
        Self::write_text_element(&mut buffer, 0x0020, 0x0011, b"IS", &series_num);
        Self::write_text_element(&mut buffer, 0x0020, 0x0013, b"IS", "1");

        // 8. Group 0028 Image Pixel & Multi-Frame Module
        let frames_str = format!("{}", self.metadata.dim_z.max(1));
        let bits: u16 = if is_16bit { 16 } else { 8 };
        let high_bit: u16 = if is_16bit { 15 } else { 7 };
        Self::write_u16_element(&mut buffer, 0x0028, 0x0002, 1); // SamplesPerPixel = 1
        Self::write_text_element(&mut buffer, 0x0028, 0x0004, b"CS", "MONOCHROME2");
        Self::write_text_element(&mut buffer, 0x0028, 0x0008, b"IS", &frames_str); // NumberOfFrames
        Self::write_u16_element(&mut buffer, 0x0028, 0x0010, self.metadata.dim_y as u16); // Rows
        Self::write_u16_element(&mut buffer, 0x0028, 0x0011, self.metadata.dim_x as u16); // Columns
        Self::write_text_element(&mut buffer, 0x0028, 0x0030, b"DS", "0.015625\\0.015625");
        Self::write_u16_element(&mut buffer, 0x0028, 0x0100, bits);
        Self::write_u16_element(&mut buffer, 0x0028, 0x0101, bits);
        Self::write_u16_element(&mut buffer, 0x0028, 0x0102, high_bit);
        Self::write_u16_element(&mut buffer, 0x0028, 0x0103, 0); // PixelRepresentation = 0 (unsigned)

        // 9. Group 7FE0 Pixel Data: (7FE0,0010) VR = OW (16-bit) or OB (8-bit)
        buffer.extend_from_slice(&0x7FE0u16.to_le_bytes());
        buffer.extend_from_slice(&0x0010u16.to_le_bytes());
        buffer.extend_from_slice(if is_16bit { b"OW" } else { b"OB" });
        buffer.extend_from_slice(&[0x00, 0x00]); // Reserved 2 bytes for OW/OB Explicit VR
        buffer.extend_from_slice(&(padded_pixel_len as u32).to_le_bytes());
        buffer.extend_from_slice(raw_voxels);
        if raw_voxels.len() & 1 != 0 {
            buffer.push(0x00);
        }

        buffer
    }

    #[inline]
    fn write_ui_element(buf: &mut Vec<u8>, group: u16, element: u16, uid: &str) {
        let bytes = uid.as_bytes();
        let pad = bytes.len() & 1;
        let total_len = (bytes.len() + pad) as u16;
        buf.extend_from_slice(&group.to_le_bytes());
        buf.extend_from_slice(&element.to_le_bytes());
        buf.extend_from_slice(b"UI");
        buf.extend_from_slice(&total_len.to_le_bytes());
        buf.extend_from_slice(bytes);
        if pad != 0 {
            buf.push(0x00); // DICOM PS3.5: UI VR pads odd lengths with 0x00 NUL
        }
    }

    #[inline]
    fn write_text_element(buf: &mut Vec<u8>, group: u16, element: u16, vr: &[u8; 2], val: &str) {
        let bytes = val.as_bytes();
        let pad = bytes.len() & 1;
        let total_len = (bytes.len() + pad) as u16;
        buf.extend_from_slice(&group.to_le_bytes());
        buf.extend_from_slice(&element.to_le_bytes());
        buf.extend_from_slice(vr);
        buf.extend_from_slice(&total_len.to_le_bytes());
        buf.extend_from_slice(bytes);
        if pad != 0 {
            buf.push(b' '); // DICOM PS3.5: Text VRs pad odd lengths with space (0x20)
        }
    }

    #[inline]
    fn write_u16_element(buf: &mut Vec<u8>, group: u16, element: u16, val: u16) {
        Self::write_short_vr_element(buf, group, element, b"US", &val.to_le_bytes());
    }

    #[inline]
    fn write_u32_element(buf: &mut Vec<u8>, group: u16, element: u16, val: u32) {
        Self::write_short_vr_element(buf, group, element, b"UL", &val.to_le_bytes());
    }

    #[inline]
    fn write_short_vr_element(
        buf: &mut Vec<u8>,
        group: u16,
        element: u16,
        vr: &[u8; 2],
        data: &[u8],
    ) {
        buf.extend_from_slice(&group.to_le_bytes());
        buf.extend_from_slice(&element.to_le_bytes());
        buf.extend_from_slice(vr);
        buf.extend_from_slice(&(data.len() as u16).to_le_bytes());
        buf.extend_from_slice(data);
    }

    #[inline]
    fn write_long_vr_element(
        buf: &mut Vec<u8>,
        group: u16,
        element: u16,
        vr: &[u8; 2],
        data: &[u8],
    ) {
        let pad = data.len() & 1;
        let padded_len = (data.len() + pad) as u32;
        buf.extend_from_slice(&group.to_le_bytes());
        buf.extend_from_slice(&element.to_le_bytes());
        buf.extend_from_slice(vr);
        buf.extend_from_slice(&[0x00, 0x00]);
        buf.extend_from_slice(&padded_len.to_le_bytes());
        buf.extend_from_slice(data);
        if pad != 0 {
            buf.push(0x00);
        }
    }
}

pub struct DicomPart10Reader;

impl DicomPart10Reader {
    pub fn read_file(path: &Path) -> Result<DicomPart10Volume, String> {
        let bytes = fs::read(path)
            .map_err(|e| format!("Failed to read DICOM Part 10 file '{}': {}", path.display(), e))?;
        Self::read_bytes(&bytes)
    }

    pub fn read_bytes(data: &[u8]) -> Result<DicomPart10Volume, String> {
        if data.len() < 132 {
            return Err("DICOM Part 10 buffer shorter than 132-byte preamble + DICM magic".to_string());
        }
        if &data[128..132] != b"DICM" {
            return Err("Invalid DICOM Part 10 magic: missing 'DICM' at byte offset 128".to_string());
        }

        let mut offset: usize = 132;
        let mut meta_group_end: Option<usize> = None;
        let mut transfer_syntax_uid = String::new();
        let mut media_storage_sop_class_uid = String::new();
        let mut modality = String::new();
        let mut patient_id = String::new();
        let mut photometric_interpretation = String::new();
        let mut samples_per_pixel: u16 = 1;
        let mut rows: Option<u32> = None;
        let mut cols: Option<u32> = None;
        let mut num_frames: u32 = 1;
        let mut bits_allocated: Option<u16> = None;
        let mut bits_stored: u16 = 8;
        let mut high_bit: u16 = 7;
        let mut pixel_representation: u16 = 0;
        let mut pixel_slice: Option<&[u8]> = None;

        while offset + 8 <= data.len() {
            let group = u16::from_le_bytes([data[offset], data[offset + 1]]);
            let element = u16::from_le_bytes([data[offset + 2], data[offset + 3]]);
            if group == 0xFFFE {
                // Skip item / sequence delimiter tags (FFFE,E000 / E00D / E0DD)
                let item_len = u32::from_le_bytes([
                    data[offset + 4],
                    data[offset + 5],
                    data[offset + 6],
                    data[offset + 7],
                ]);
                offset += 8;
                if element == 0xE000 && item_len != 0xFFFF_FFFF {
                    offset = offset.saturating_add(item_len as usize).min(data.len());
                }
                continue;
            }
            let vr = [data[offset + 4], data[offset + 5]];

            let val_len: usize;
            if is_long_length_vr(&vr) {
                if offset + 12 > data.len() {
                    return Err(format!(
                        "Truncated 32-bit Explicit VR header at tag ({:04X},{:04X})",
                        group, element
                    ));
                }
                let raw_len = u32::from_le_bytes([
                    data[offset + 8],
                    data[offset + 9],
                    data[offset + 10],
                    data[offset + 11],
                ]);
                if raw_len == 0xFFFF_FFFF {
                    if &vr == b"SQ" {
                        offset += 12;
                        let delim = [0xFEu8, 0xFF, 0xDD, 0xE0, 0x00, 0x00, 0x00, 0x00];
                        if let Some(rel) = data[offset..].windows(8).position(|w| w == delim) {
                            offset += rel + 8;
                            continue;
                        }
                        return Err("Unterminated undefined-length SQ sequence".to_string());
                    }
                    return Err(format!(
                        "Encapsulated/undefined-length tag ({:04X},{:04X}) unsupported in uncompressed Explicit VR LE reader",
                        group, element
                    ));
                }
                offset += 12;
                val_len = raw_len as usize;
            } else {
                let raw_len = u16::from_le_bytes([data[offset + 6], data[offset + 7]]);
                offset += 8;
                val_len = raw_len as usize;
            }

            if offset + val_len > data.len() {
                return Err(format!(
                    "Tag ({:04X},{:04X}) value length {} exceeds buffer size {}",
                    group,
                    element,
                    val_len,
                    data.len()
                ));
            }

            let val_bytes = &data[offset..offset + val_len];
            offset += val_len;

            match (group, element) {
                (0x0002, 0x0000) => {
                    if val_bytes.len() == 4 {
                        let gl = u32::from_le_bytes([
                            val_bytes[0],
                            val_bytes[1],
                            val_bytes[2],
                            val_bytes[3],
                        ]) as usize;
                        meta_group_end = Some(offset + gl);
                    }
                }
                (0x0002, 0x0002) => {
                    media_storage_sop_class_uid = Self::decode_dicom_str(val_bytes);
                }
                (0x0002, 0x0010) => {
                    transfer_syntax_uid = Self::decode_dicom_str(val_bytes);
                }
                (0x0008, 0x0060) => {
                    modality = Self::decode_dicom_str(val_bytes);
                }
                (0x0010, 0x0020) => {
                    patient_id = Self::decode_dicom_str(val_bytes);
                }
                (0x0028, 0x0002) => {
                    if val_bytes.len() >= 2 {
                        samples_per_pixel = u16::from_le_bytes([val_bytes[0], val_bytes[1]]);
                    }
                }
                (0x0028, 0x0004) => {
                    photometric_interpretation = Self::decode_dicom_str(val_bytes);
                }
                (0x0028, 0x0008) => {
                    let s = Self::decode_dicom_str(val_bytes);
                    num_frames = s
                        .parse::<u32>()
                        .map_err(|_| format!("Invalid (0028,0008) NumberOfFrames '{}'", s))?;
                }
                (0x0028, 0x0010) => {
                    if val_bytes.len() < 2 {
                        return Err("Invalid (0028,0010) Rows length".to_string());
                    }
                    rows = Some(u16::from_le_bytes([val_bytes[0], val_bytes[1]]) as u32);
                }
                (0x0028, 0x0011) => {
                    if val_bytes.len() < 2 {
                        return Err("Invalid (0028,0011) Columns length".to_string());
                    }
                    cols = Some(u16::from_le_bytes([val_bytes[0], val_bytes[1]]) as u32);
                }
                (0x0028, 0x0100) => {
                    if val_bytes.len() < 2 {
                        return Err("Invalid (0028,0100) BitsAllocated length".to_string());
                    }
                    bits_allocated = Some(u16::from_le_bytes([val_bytes[0], val_bytes[1]]));
                }
                (0x0028, 0x0101) => {
                    if val_bytes.len() >= 2 {
                        bits_stored = u16::from_le_bytes([val_bytes[0], val_bytes[1]]);
                    }
                }
                (0x0028, 0x0102) => {
                    if val_bytes.len() >= 2 {
                        high_bit = u16::from_le_bytes([val_bytes[0], val_bytes[1]]);
                    }
                }
                (0x0028, 0x0103) => {
                    if val_bytes.len() >= 2 {
                        pixel_representation = u16::from_le_bytes([val_bytes[0], val_bytes[1]]);
                    }
                }
                (0x7FE0, 0x0010) => {
                    pixel_slice = Some(val_bytes);
                    break;
                }
                _ => {}
            }

            if group > 0x0002 {
                if let Some(expected_end) = meta_group_end {
                    if expected_end > offset {
                        return Err("Corrupt Group 0002 FileMetaInformationGroupLength".to_string());
                    }
                    meta_group_end = None;
                }
            }
        }

        if transfer_syntax_uid != DICOM_TRANSFER_SYNTAX_EXPLICIT_VR_LE {
            return Err(format!(
                "Unsupported or missing TransferSyntaxUID '{}' (expected Explicit VR LE '{}')",
                transfer_syntax_uid, DICOM_TRANSFER_SYNTAX_EXPLICIT_VR_LE
            ));
        }

        let dim_x = cols.ok_or_else(|| "Missing mandatory (0028,0011) Columns tag".to_string())?;
        let dim_y = rows.ok_or_else(|| "Missing mandatory (0028,0010) Rows tag".to_string())?;
        let dim_z = num_frames;
        if dim_x == 0 || dim_y == 0 || dim_z == 0 {
            return Err(format!(
                "Invalid zero volume dimensions: {}x{}x{}",
                dim_x, dim_y, dim_z
            ));
        }

        let bits = bits_allocated
            .ok_or_else(|| "Missing mandatory (0028,0100) BitsAllocated tag".to_string())?;
        if bits != 8 && bits != 16 {
            return Err(format!(
                "Unsupported BitsAllocated={} (expected 8 or 16)",
                bits
            ));
        }
        if samples_per_pixel == 0 {
            return Err("Invalid SamplesPerPixel=0".to_string());
        }

        let bytes_per_sample = (bits as usize) / 8;
        let expected_voxel_bytes = (dim_x as usize)
            .checked_mul(dim_y as usize)
            .and_then(|xy| xy.checked_mul(dim_z as usize))
            .and_then(|xyz| xyz.checked_mul(samples_per_pixel as usize))
            .and_then(|xyzs| xyzs.checked_mul(bytes_per_sample))
            .ok_or_else(|| "3D volume dimensions overflow usize".to_string())?;

        let raw_pixels =
            pixel_slice.ok_or_else(|| "Missing mandatory (7FE0,0010) PixelData tag".to_string())?;
        if raw_pixels.len() < expected_voxel_bytes {
            return Err(format!(
                "Truncated PixelData: got {} bytes, expected at least {} bytes for {}x{}x{} ({}-bit)",
                raw_pixels.len(),
                expected_voxel_bytes,
                dim_x,
                dim_y,
                dim_z,
                bits
            ));
        }

        let mut voxels = Vec::with_capacity(expected_voxel_bytes);
        voxels.extend_from_slice(&raw_pixels[..expected_voxel_bytes]);

        Ok(DicomPart10Volume {
            transfer_syntax_uid,
            media_storage_sop_class_uid,
            modality,
            patient_id,
            photometric_interpretation,
            samples_per_pixel,
            dim_x,
            dim_y,
            dim_z,
            bits_allocated: bits,
            bits_stored,
            high_bit,
            pixel_representation,
            voxels,
        })
    }

    #[inline]
    fn decode_dicom_str(bytes: &[u8]) -> String {
        let trimmed = bytes
            .iter()
            .copied()
            .take_while(|&b| b != 0x00)
            .collect::<Vec<u8>>();
        String::from_utf8_lossy(&trimmed).trim().to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_dicom_part10_3d_volume() {
        let dim_x = 32u32;
        let dim_y = 24u32;
        let dim_z = 16u32;
        let total = (dim_x * dim_y * dim_z) as usize;
        let mut voxels = Vec::with_capacity(total);
        for i in 0..total {
            voxels.push(((i * 37 + 13) & 0xFF) as u8);
        }

        let builder = DicomVolumetricBuilder::new(VolumetricMetadata {
            patient_id: "MRN_998877".to_string(),
            patient_name: "Test^Patient".to_string(),
            study_uid: "1.2.826.0.1.3680043.9.7128.998877".to_string(),
            series_uid: "1.2.826.0.1.3680043.9.7128.998877.1".to_string(),
            sop_instance_uid: "1.2.826.0.1.3680043.9.7128.998877.1.1".to_string(),
            modality: "OT".to_string(),
            stage_index: 2,
            margin_clearance_pct: 99.4,
            laser_energy_joules: 12.5,
            ablation_depth_mm: 0.38,
            dim_x,
            dim_y,
            dim_z,
        });

        let dicom_bytes = builder.build(&voxels);
        assert_eq!(&dicom_bytes[128..132], b"DICM");

        let parsed = DicomPart10Reader::read_bytes(&dicom_bytes).expect("parse DICOM Part 10");
        assert_eq!(parsed.transfer_syntax_uid, DICOM_TRANSFER_SYNTAX_EXPLICIT_VR_LE);
        assert_eq!(parsed.modality, "OT");
        assert_eq!(parsed.patient_id, "MRN_998877");
        assert_eq!(parsed.photometric_interpretation, "MONOCHROME2");
        assert_eq!(parsed.samples_per_pixel, 1);
        assert_eq!(parsed.dim_x, dim_x);
        assert_eq!(parsed.dim_y, dim_y);
        assert_eq!(parsed.dim_z, dim_z);
        assert_eq!(parsed.bits_allocated, 8);
        assert_eq!(parsed.bits_stored, 8);
        assert_eq!(parsed.high_bit, 7);
        assert_eq!(parsed.pixel_representation, 0);
        assert_eq!(parsed.voxels, voxels);
    }
}
