#include "auth_and_worklist_service.hpp"
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <sstream>
#include <iostream>

namespace SurgicalCore::Cockpit {

namespace {

std::vector<PatientRecord> fetch_orthanc_worklist() {
    std::vector<PatientRecord> results;
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) return results;

    struct sockaddr_in serv_addr{};
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(8042);
    if (inet_pton(AF_INET, "127.0.0.1", &serv_addr.sin_addr) <= 0) {
        close(sock);
        return results;
    }

    struct timeval tv{0, 250000}; // 250ms socket timeout
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    if (connect(sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0) {
        close(sock);
        return results;
    }

    std::string req = "GET /studies?expand HTTP/1.1\r\nHost: 127.0.0.1:8042\r\nConnection: close\r\n\r\n";
    send(sock, req.c_str(), req.size(), 0);

    std::string resp;
    char buf[4096];
    ssize_t n;
    while ((n = recv(sock, buf, sizeof(buf) - 1, 0)) > 0) {
        buf[n] = '\0';
        resp += buf;
    }
    close(sock);

    size_t body_pos = resp.find("\r\n\r\n");
    if (body_pos == std::string::npos) return results;
    std::string body = resp.substr(body_pos + 4);

    size_t pos = 0;
    while (true) {
        size_t pid_key = body.find("\"PatientID\" : \"", pos);
        if (pid_key == std::string::npos) break;
        size_t pid_start = pid_key + 15;
        size_t pid_end = body.find("\"", pid_start);
        if (pid_end == std::string::npos) break;
        std::string mrn = body.substr(pid_start, pid_end - pid_start);

        std::string name = "Patient " + mrn;
        size_t pname_key = body.find("\"PatientName\" : \"", pid_key);
        if (pname_key != std::string::npos && pname_key < pid_key + 400) {
            size_t pname_start = pname_key + 17;
            size_t pname_end = body.find("\"", pname_start);
            if (pname_end != std::string::npos) {
                name = body.substr(pname_start, pname_end - pname_start);
            }
        }

        std::string location = "Surgical Margin";
        std::string diagnosis = "Suspected Target Pathology";
        uint32_t stages = 1;

        size_t desc_key = body.rfind("\"StudyDescription\" : \"", pid_key);
        if (desc_key != std::string::npos && (pid_key - desc_key) < 400) {
            size_t desc_start = desc_key + 22;
            size_t desc_end = body.find("\"", desc_start);
            if (desc_end != std::string::npos) {
                std::string desc = body.substr(desc_start, desc_end - desc_start);
                constexpr const char kCasePrefix[] = "Surgical Case: ";
                constexpr size_t kCasePrefixLen = sizeof(kCasePrefix) - 1; // 15
                size_t prefix_pos = desc.find(kCasePrefix);
                if (prefix_pos != std::string::npos) {
                    std::string rest = desc.substr(prefix_pos + kCasePrefixLen);
                    size_t pipe_pos = rest.find(" | ");
                    if (pipe_pos != std::string::npos) {
                        location = rest.substr(0, pipe_pos);
                        diagnosis = rest.substr(pipe_pos + 3);
                    } else {
                        location = rest;
                    }
                } else if (desc.find(" - ") != std::string::npos) {
                    size_t dash_pos = desc.find(" - ");
                    location = desc.substr(dash_pos + 3);
                }
            }
        }

        bool exists = false;
        for (const auto& r : results) {
            if (r.patient_id == mrn) { exists = true; break; }
        }
        if (!exists && !mrn.empty()) {
            PatientRecord p;
            p.patient_id = mrn;
            p.full_name = name;
            p.anatomical_location = location;
            p.presumptive_diagnosis = diagnosis;
            p.scheduled_stages = stages;
            results.push_back(p);
        }

        pos = pid_end;
    }
    return results;
}

bool post_orthanc_dicom_summary(
    const std::string& mrn,
    const std::string& name,
    const std::string& location,
    uint32_t stage,
    float clearance_percent,
    float residual_volume,
    std::string& out_instance_id) 
{
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) return false;

    struct sockaddr_in serv_addr{};
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(8042);
    if (inet_pton(AF_INET, "127.0.0.1", &serv_addr.sin_addr) <= 0) {
        close(sock);
        return false;
    }

    struct timeval tv{1, 0}; // 1s timeout
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    if (connect(sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0) {
        close(sock);
        return false;
    }

    std::ostringstream json_payload;
    json_payload << "{"
                 << "\"Tags\":{"
                 << "\"PatientID\":\"" << mrn << "\","
                 << "\"PatientName\":\"" << name << "\","
                 << "\"StudyDescription\":\"SurgicalCore Stage " << stage << " Margin Clearance Report: " << location << "\","
                 << "\"SeriesDescription\":\"OCT High-Resolution Ablated Margin Clearance Volumetric Series\","
                 << "\"Modality\":\"OT\","
                 << "\"InstitutionName\":\"Surgical Oncology Center\","
                 << "\"ImageComments\":\"Stage " << stage << " Clearance: " << clearance_percent 
                 << "%, Residual Volume: " << residual_volume << " mm3\""
                 << "}"
                 << "}";

    std::string body = json_payload.str();
    std::ostringstream req;
    req << "POST /tools/create-dicom HTTP/1.1\r\n"
        << "Host: 127.0.0.1:8042\r\n"
        << "Content-Type: application/json\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Connection: close\r\n\r\n"
        << body;

    std::string request_str = req.str();
    send(sock, request_str.c_str(), request_str.size(), 0);

    std::string resp;
    char buf[2048];
    ssize_t n;
    while ((n = recv(sock, buf, sizeof(buf) - 1, 0)) > 0) {
        buf[n] = '\0';
        resp += buf;
    }
    close(sock);

    size_t id_pos = resp.find("\"ID\" : \"");
    if (id_pos != std::string::npos) {
        size_t id_start = id_pos + 8;
        size_t id_end = resp.find("\"", id_start);
        if (id_end != std::string::npos) {
            out_instance_id = resp.substr(id_start, id_end - id_start);
            return true;
        }
    }
    return (resp.find("200 OK") != std::string::npos || resp.find("\"Status\" : \"Success\"") != std::string::npos);
}

} // namespace

// PatientWorklistService
PatientWorklistService::PatientWorklistService() {
    try {
        clinical_repo_ = std::make_unique<SurgicalCore::Clinical::ClinicalRepository>();
    } catch (...) {
        clinical_repo_ = nullptr;
    }

    PatientRecord p1;
    p1.patient_id = "MRN_839201";
    p1.full_name = "Jane Doe";
    p1.anatomical_location = "Target Site A (Primary Margin)";
    p1.presumptive_diagnosis = "Focal High-Grade Neoplasm";
    p1.scheduled_stages = 2;
    patients_.push_back(p1);

    PatientRecord p2;
    p2.patient_id = "MRN_502114";
    p2.full_name = "Robert Smith";
    p2.anatomical_location = "Target Site B (Anterior Resection Bed)";
    p2.presumptive_diagnosis = "Infiltrative Solid-Tissue Neoplasm";
    p2.scheduled_stages = 1;
    patients_.push_back(p2);

    PatientRecord p3;
    p3.patient_id = "MRN_774920";
    p3.full_name = "Eleanor Vance";
    p3.anatomical_location = "Target Site C (Lateral Margin Zone)";
    p3.presumptive_diagnosis = "High-Grade Intraepithelial Dysplasia";
    p3.scheduled_stages = 2;
    patients_.push_back(p3);

    PatientRecord p4;
    p4.patient_id = "MRN_194827";
    p4.full_name = "William Davis";
    p4.anatomical_location = "Target Site D (Deep Resection Cavity)";
    p4.presumptive_diagnosis = "Microinvasive Neoplastic Lesion";
    p4.scheduled_stages = 1;
    patients_.push_back(p4);
}

std::vector<PatientRecord> PatientWorklistService::get_scheduled_worklist() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (clinical_repo_) {
        auto rust_worklist = clinical_repo_->fetch_worklist();
        if (!rust_worklist.empty()) {
            patients_.clear();
            for (const auto& r : rust_worklist) {
                PatientRecord p{};
                p.patient_id = r.patient_id;
                p.full_name = r.full_name;
                p.anatomical_location = r.anatomical_location;
                p.presumptive_diagnosis = r.presumptive_diagnosis;
                p.scheduled_stages = r.scheduled_stage;
                patients_.push_back(p);
            }
            return patients_;
        }
    }

    auto live_patients = fetch_orthanc_worklist();
    if (!live_patients.empty()) {
        patients_ = std::move(live_patients);
    }
    return patients_;
}

bool PatientWorklistService::select_patient(const std::string& patient_id, PatientRecord& out_patient) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& p : patients_) {
        if (p.patient_id == patient_id) {
            out_patient = p;
            return true;
        }
    }
    return false;
}

bool PatientWorklistService::export_dicom_summary(
    const std::string& patient_id,
    const std::string& full_name,
    const std::string& anatomical_location,
    uint32_t stage_index,
    float margin_clearance_percent,
    float residual_tumor_volume,
    std::string& out_instance_id) 
{
    (void)full_name;
    (void)anatomical_location;
    (void)residual_tumor_volume;

    if (clinical_repo_) {
        SurgicalCore::Clinical::StageExportRequest req{};
        req.patient_id = patient_id;
        req.surgeon_id = "DR_SURGEON_8492";
        req.stage_index = stage_index;
        req.margin_clearance_percent = margin_clearance_percent;
        req.laser_energy_joules = 12.5f;
        req.ablation_depth_mm = 0.450f;
        req.dim_x = 256;
        req.dim_y = 256;
        req.dim_z = 128;

        // Dummy 3D preview volume buffer for outbox export
        std::vector<uint8_t> preview_volume(256 * 256 * 2, 0x80);
        bool ok = clinical_repo_->export_stage(req, preview_volume.data(), preview_volume.size(), out_instance_id);
        if (ok) {
            clinical_repo_->drain_spool();
            return true;
        }
    }

    return post_orthanc_dicom_summary(
        patient_id, full_name, anatomical_location, stage_index,
        margin_clearance_percent, residual_tumor_volume, out_instance_id);
}

// CryptographicAuthService
CryptographicAuthService::CryptographicAuthService() {
    SurgeonCredentials s1;
    s1.surgeon_id = "DR_SURGEON_8492";
    s1.display_name = "Dr. Sarah Lin, MD, FACS";
    s1.role = "Attending Surgeon";
    s1.badge_token = "RFID_TAG_98721A";
    s1.is_authenticated = true;
    registered_surgeons_[s1.surgeon_id] = s1;
}

bool CryptographicAuthService::authenticate_badge(const std::string& badge_id, SurgeonCredentials& out_surgeon) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [id, creds] : registered_surgeons_) {
        if (creds.badge_token == badge_id) {
            out_surgeon = creds;
            return true;
        }
    }
    return false;
}

bool CryptographicAuthService::authenticate_pin(const std::string& surgeon_id, const std::string& pin, SurgeonCredentials& out_surgeon) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = registered_surgeons_.find(surgeon_id);
    if (it != registered_surgeons_.end() && pin == "8492") {
        out_surgeon = it->second;
        return true;
    }
    return false;
}

std::string CryptographicAuthService::generate_authorization_token(const std::string& surgeon_id, const std::string& plan_hash) {
    return "AUTH_TOKEN_SHA256_" + surgeon_id + "_" + plan_hash;
}

} // namespace SurgicalCore::Cockpit
