use std::io::{Read, Write};
use std::net::TcpListener;
use std::sync::{
    atomic::{AtomicBool, AtomicUsize, Ordering},
    Arc, Mutex,
};
use std::thread;
use std::time::Duration;

use surgical_clinical::audit::{AtnaAuditEvent, AtnaEventOutcome, AtnaSyslogClient};
use surgical_clinical::circuit_breaker::CircuitState;
use surgical_clinical::dicom::dicomweb::{extract_multipart_boundary, parse_multipart_related};
use surgical_clinical::dicom::{
    DicomPart10Reader, DicomVolumetricBuilder, DicomWebClient, DicomWorklistClient,
    VolumetricMetadata,
};
use surgical_clinical::fhir::{FhirDispatcher, FhirStageReport};
use surgical_clinical::repository::{ClinicalRepository, StageExportRequest};
use surgical_clinical::tls13::{
    generate_cert, TestPkiBundle, Tls13ServerContext, Tls13Stream, TlsConfig, TLS1_2_VERSION,
};

struct CapturedHttpRequest {
    method: String,
    path: String,
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

fn read_http_request(stream: &mut Tls13Stream) -> Result<CapturedHttpRequest, String> {
    let mut raw = Vec::with_capacity(4096);
    let mut buf = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = raw.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos;
        }
        let n = stream.read(&mut buf).map_err(|e| e.to_string())?;
        if n == 0 {
            return Err("EOF before request headers".to_string());
        }
        raw.extend_from_slice(&buf[..n]);
    };

    let header_str = String::from_utf8_lossy(&raw[..header_end]).into_owned();
    let mut lines = header_str.split("\r\n");
    let req_line = lines.next().unwrap_or("");
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("").to_string();
    let path = parts.next().unwrap_or("").to_string();

    let mut headers = Vec::new();
    let mut content_len = 0usize;
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            let kl = k.trim().to_ascii_lowercase();
            let vt = v.trim().to_string();
            if kl == "content-length" {
                content_len = vt.parse::<usize>().unwrap_or(0);
            }
            headers.push((kl, vt));
        }
    }

    let mut body = raw[header_end + 4..].to_vec();
    while body.len() < content_len {
        let n = stream.read(&mut buf).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&buf[..n]);
    }
    body.truncate(content_len);

    Ok(CapturedHttpRequest {
        method,
        path,
        headers,
        body,
    })
}

fn send_http_response(
    stream: &mut Tls13Stream,
    status: &str,
    content_type: &str,
    body: &[u8],
) -> Result<(), String> {
    let hdr = format!(
        "HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        status,
        content_type,
        body.len()
    );
    stream.write_all(hdr.as_bytes()).map_err(|e| e.to_string())?;
    stream.write_all(body).map_err(|e| e.to_string())?;
    stream.flush().map_err(|e| e.to_string())?;
    Ok(())
}

fn spawn_https_server<F>(
    server_ctx: Arc<Tls13ServerContext>,
    max_requests: usize,
    handler: F,
) -> (u16, thread::JoinHandle<()>)
where
    F: Fn(CapturedHttpRequest) -> (String, String, Vec<u8>) + Send + Sync + 'static,
{
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral port");
    let port = listener.local_addr().unwrap().port();
    let handler = Arc::new(handler);

    let handle = thread::spawn(move || {
        for _ in 0..max_requests {
            let (tcp, _) = match listener.accept() {
                Ok(c) => c,
                Err(_) => break,
            };
            let ctx = Arc::clone(&server_ctx);
            let h = Arc::clone(&handler);
            if let Ok(mut tls) = ctx.accept(tcp) {
                if let Ok(req) = read_http_request(&mut tls) {
                    let (status, ct, body) = h(req);
                    let _ = send_http_response(&mut tls, &status, &ct, &body);
                }
            }
        }
    });

    (port, handle)
}

fn client_tls_config(pki: &TestPkiBundle, with_mtls: bool) -> TlsConfig {
    TlsConfig {
        ca_pem_path: None,
        ca_pem_bytes: Some(pki.ca_cert_pem.clone()),
        client_cert_pem_path: None,
        client_cert_pem_bytes: if with_mtls {
            Some(pki.client_cert_pem.clone())
        } else {
            None
        },
        client_key_pem_path: None,
        client_key_pem_bytes: if with_mtls {
            Some(pki.client_key_pem.clone())
        } else {
            None
        },
        verify_peer: true,
        verify_hostname: true,
        connect_timeout: Duration::from_millis(2000),
        io_timeout: Duration::from_millis(5000),
    }
}

#[test]
fn test_tls13_enforced_and_untrusted_ca_rejected() {
    let pki = TestPkiBundle::generate().expect("PKI gen");

    // 1. Verify mTLS TLS 1.3 succeeds with trusted CA + client cert
    let srv_ctx = Arc::new(
        Tls13ServerContext::new(
            &pki.server_cert_pem,
            &pki.server_key_pem,
            Some(&pki.ca_cert_pem),
        )
        .expect("server ctx"),
    );
    let (port, jh) = spawn_https_server(srv_ctx, 1, |_req| {
        (
            "200 OK".to_string(),
            "application/json".to_string(),
            b"{\"ok\":true}".to_vec(),
        )
    });

    let cfg = client_tls_config(&pki, true);
    let mut stream = Tls13Stream::connect("127.0.0.1", port, &cfg).expect("mTLS TLS 1.3 connect");
    assert_eq!(stream.negotiated_version(), "TLSv1.3");
    stream
        .write_all(b"GET / HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 0\r\n\r\n")
        .unwrap();
    let mut resp = Vec::new();
    let _ = stream.read_to_end(&mut resp);
    drop(stream);
    jh.join().unwrap();

    // 2. Verify untrusted CA is strictly rejected
    let rogue_pki = TestPkiBundle::generate().expect("rogue PKI");
    let rogue_ctx = Arc::new(
        Tls13ServerContext::new(&rogue_pki.server_cert_pem, &rogue_pki.server_key_pem, None)
            .expect("rogue ctx"),
    );
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let rogue_port = listener.local_addr().unwrap().port();
    let rogue_jh = thread::spawn(move || {
        if let Ok((tcp, _)) = listener.accept() {
            let _ = rogue_ctx.accept(tcp);
        }
    });
    let err = Tls13Stream::connect("127.0.0.1", rogue_port, &client_tls_config(&pki, false))
        .err()
        .expect("Untrusted CA must be rejected");
    assert!(
        err.to_lowercase().contains("verify")
            || err.to_lowercase().contains("certificate")
            || err.to_lowercase().contains("tls"),
        "Unexpected error for untrusted CA: {}",
        err
    );
    rogue_jh.join().unwrap();

    // 3. Verify TLS 1.2-only server is rejected because client enforces TLS1_3_VERSION
    let (ca_c, ca_k) = generate_cert("Rogue-12-CA", None, false, None).unwrap();
    let (s_c, s_k) = generate_cert("127.0.0.1", Some("IP:127.0.0.1"), false, Some((&ca_c, &ca_k))).unwrap();
    let tls12_ctx = Arc::new(
        Tls13ServerContext::new_with_tls_version(&s_c, &s_k, None, TLS1_2_VERSION)
            .expect("tls12 ctx"),
    );
    let l12 = TcpListener::bind("127.0.0.1:0").unwrap();
    let p12 = l12.local_addr().unwrap().port();
    let jh12 = thread::spawn(move || {
        if let Ok((tcp, _)) = l12.accept() {
            let _ = tls12_ctx.accept(tcp);
        }
    });
    let cfg12 = TlsConfig {
        ca_pem_bytes: Some(ca_c),
        ..client_tls_config(&pki, false)
    };
    let err12 = Tls13Stream::connect("127.0.0.1", p12, &cfg12)
        .err()
        .expect("TLS 1.2 server must be rejected");
    assert!(!err12.is_empty());
    jh12.join().unwrap();
}

#[test]
fn test_qido_wado_stow_rs_over_tls13() {
    let pki = TestPkiBundle::generate().expect("PKI gen");
    let srv_ctx = Arc::new(
        Tls13ServerContext::new(&pki.server_cert_pem, &pki.server_key_pem, Some(&pki.ca_cert_pem))
            .expect("server ctx"),
    );

    // Build reference Part 10 DICOM volume for WADO-RS & verify STOW-RS round-trip
    let voxels: Vec<u8> = (0..(16 * 16 * 4)).map(|i| ((i * 17 + 3) & 0xFF) as u8).collect();
    let part10_ref = DicomVolumetricBuilder::new(VolumetricMetadata {
        patient_id: "MRN_TLS_101".to_string(),
        patient_name: "Doe^Jane".to_string(),
        study_uid: "1.2.826.0.1.3680043.9.7128.101".to_string(),
        series_uid: "1.2.826.0.1.3680043.9.7128.101.1".to_string(),
        sop_instance_uid: "1.2.826.0.1.3680043.9.7128.101.1.1".to_string(),
        modality: "OT".to_string(),
        stage_index: 1,
        margin_clearance_pct: 99.4,
        laser_energy_joules: 11.2,
        ablation_depth_mm: 0.45,
        dim_x: 16,
        dim_y: 16,
        dim_z: 4,
    })
    .build(&voxels);

    let stored_dicom = Arc::new(Mutex::new(Vec::<u8>::new()));
    let stored_dicom_srv = Arc::clone(&stored_dicom);
    let wado_part10 = part10_ref.clone();

    let (port, jh) = spawn_https_server(srv_ctx, 3, move |req| {
        if req.method == "GET" && req.path == "/dicomweb/workitems" {
            let accept = req
                .headers
                .iter()
                .find(|(k, _)| k == "accept")
                .map(|(_, v)| v.as_str())
                .unwrap_or("");
            assert_eq!(accept, "application/dicom+json");
            let qido_json = r#"[
              {
                "00100020": {"vr":"LO","Value":["MRN_TLS_101"]},
                "00100010": {"vr":"PN","Value":[{"Alphabetic":"Doe^Jane"}]},
                "00100030": {"vr":"DA","Value":["19720514"]},
                "00100040": {"vr":"CS","Value":["F"]},
                "00080050": {"vr":"SH","Value":["ACC_TLS_101"]},
                "00400007": {"vr":"LO","Value":["Target Margin Alpha"]},
                "00081080": {"vr":"LO","Value":["Focal Neoplasm"]},
                "00091001": {"vr":"IS","Value":["3"]}
              }
            ]"#;
            (
                "200 OK".to_string(),
                "application/dicom+json".to_string(),
                qido_json.as_bytes().to_vec(),
            )
        } else if req.method == "GET"
            && req.path == "/dicomweb/studies/1.2.3/series/4.5/instances/6.7"
        {
            let boundary = "wado_boundary_tls13";
            let mut body = Vec::new();
            body.extend_from_slice(format!("--{}\r\nContent-Type: application/dicom\r\n\r\n", boundary).as_bytes());
            body.extend_from_slice(&wado_part10);
            body.extend_from_slice(format!("\r\n--{}--\r\n", boundary).as_bytes());
            (
                "200 OK".to_string(),
                format!("multipart/related; type=\"application/dicom\"; boundary=\"{}\"", boundary),
                body,
            )
        } else if req.method == "POST" && req.path == "/dicomweb/studies" {
            let ct = req
                .headers
                .iter()
                .find(|(k, _)| k == "content-type")
                .map(|(_, v)| v.clone())
                .unwrap_or_default();
            let boundary = extract_multipart_boundary(&ct).expect("STOW-RS boundary");
            let parts = parse_multipart_related(&req.body, &boundary).expect("STOW-RS multipart");
            *stored_dicom_srv.lock().unwrap() = parts[0].body.clone();
            (
                "200 OK".to_string(),
                "application/dicom+json".to_string(),
                b"{\"00081199\":{\"vr\":\"SQ\",\"Value\":[]}}".to_vec(),
            )
        } else {
            ("404 Not Found".to_string(), "text/plain".to_string(), b"not found".to_vec())
        }
    });

    let tls_cfg = client_tls_config(&pki, true);
    let base_url = format!("https://127.0.0.1:{}/dicomweb", port);

    // 1. QIDO-RS
    let mut wl_client = DicomWorklistClient::new(&base_url);
    wl_client.set_tls_config(tls_cfg.clone());
    let recs = wl_client.fetch_worklist_strict().expect("QIDO-RS over TLS 1.3");
    assert_eq!(recs.len(), 1);
    assert_eq!(recs[0].patient_id, "MRN_TLS_101");
    assert_eq!(recs[0].full_name, "Doe Jane");
    assert_eq!(recs[0].birth_date, "1972-05-14");
    assert_eq!(recs[0].scheduled_stage, 3);

    // 2. WADO-RS
    let dicomweb = DicomWebClient::new(&base_url).with_tls_config(tls_cfg.clone());
    let vol = dicomweb
        .wado_retrieve_instance("1.2.3", "4.5", "6.7")
        .expect("WADO-RS over TLS 1.3");
    assert_eq!(vol.patient_id, "MRN_TLS_101");
    assert_eq!(vol.dim_x, 16);
    assert_eq!(vol.dim_y, 16);
    assert_eq!(vol.dim_z, 4);
    assert_eq!(vol.voxels, voxels);

    // 3. STOW-RS
    let stow_resp = dicomweb
        .stow_store_instance(None, &part10_ref)
        .expect("STOW-RS over TLS 1.3");
    assert!(stow_resp.contains("00081199"));
    let received_vol = DicomPart10Reader::read_bytes(&stored_dicom.lock().unwrap())
        .expect("Server parsed uploaded Part 10");
    assert_eq!(received_vol.voxels, voxels);

    jh.join().unwrap();

    // 4. Verify explicit mock:// fallback still returns 4-patient cohort
    let mock_wl = DicomWorklistClient::new("mock://local");
    assert_eq!(mock_wl.fetch_worklist_strict().unwrap().len(), 4);
}

#[test]
fn test_fhir_r4_procedure_and_diagnostic_report_tls13() {
    let pki = TestPkiBundle::generate().expect("PKI gen");
    let srv_ctx = Arc::new(
        Tls13ServerContext::new(&pki.server_cert_pem, &pki.server_key_pem, None)
            .expect("server ctx"),
    );

    let seen_paths = Arc::new(Mutex::new(Vec::<String>::new()));
    let seen_paths_srv = Arc::clone(&seen_paths);

    let (port, jh) = spawn_https_server(srv_ctx, 2, move |req| {
        let auth = req
            .headers
            .iter()
            .find(|(k, _)| k == "authorization")
            .map(|(_, v)| v.as_str())
            .unwrap_or("");
        assert_eq!(auth, "Bearer sc-fhir-token-99");
        let ct = req
            .headers
            .iter()
            .find(|(k, _)| k == "content-type")
            .map(|(_, v)| v.as_str())
            .unwrap_or("");
        assert_eq!(ct, "application/fhir+json");

        let body_str = String::from_utf8_lossy(&req.body).into_owned();
        seen_paths_srv.lock().unwrap().push(req.path.clone());

        if req.path == "/fhir/Procedure" {
            assert!(body_str.contains("\"resourceType\": \"Procedure\""));
            assert!(body_str.contains("387713003"));
            (
                "201 Created".to_string(),
                "application/fhir+json".to_string(),
                b"{\"resourceType\":\"Procedure\",\"id\":\"proc-42\"}".to_vec(),
            )
        } else if req.path == "/fhir/DiagnosticReport" {
            assert!(body_str.contains("\"resourceType\": \"DiagnosticReport\""));
            assert!(body_str.contains("11526-1"));
            (
                "201 Created".to_string(),
                "application/fhir+json".to_string(),
                b"{\"resourceType\":\"DiagnosticReport\",\"id\":\"dr-42\"}".to_vec(),
            )
        } else {
            ("404 Not Found".to_string(), "text/plain".to_string(), b"bad path".to_vec())
        }
    });

    let dispatcher = FhirDispatcher::new(&format!("https://127.0.0.1:{}/fhir", port))
        .with_tls_config(client_tls_config(&pki, false))
        .with_bearer_token(Some("sc-fhir-token-99".to_string()));

    let report = FhirStageReport {
        patient_id: "MRN_FHIR_42".to_string(),
        surgeon_id: "DR_LIN".to_string(),
        stage_index: 2,
        margin_clearance_percent: 99.6,
        laser_energy_joules: 12.4,
        ablation_depth_mm: 0.38,
        timestamp_utc: "2026-12-09T19:00:00Z".to_string(),
        procedure_snomed_code: None,
        report_loinc_code: None,
    };

    let receipt = dispatcher.dispatch_stage(&report).expect("FHIR R4 TLS 1.3 dispatch");
    assert_eq!(receipt.procedure_id, "proc-42");
    assert_eq!(receipt.diagnostic_report_id, "dr-42");
    jh.join().unwrap();

    let paths = seen_paths.lock().unwrap();
    assert_eq!(paths.as_slice(), &["/fhir/Procedure", "/fhir/DiagnosticReport"]);
}

#[test]
fn test_atna_syslog_rfc5424_rfc5425_tls13() {
    let pki = TestPkiBundle::generate().expect("PKI gen");
    let srv_ctx = Arc::new(
        Tls13ServerContext::new(&pki.server_cert_pem, &pki.server_key_pem, Some(&pki.ca_cert_pem))
            .expect("syslog srv ctx"),
    );

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let received = Arc::new(Mutex::new(Vec::<u8>::new()));
    let received_srv = Arc::clone(&received);

    let jh = thread::spawn(move || {
        let (tcp, _) = listener.accept().unwrap();
        let mut tls = srv_ctx.accept(tcp).unwrap();
        assert_eq!(tls.negotiated_version(), "TLSv1.3");
        let mut buf = [0u8; 4096];
        while let Ok(n) = tls.read(&mut buf) {
            if n == 0 {
                break;
            }
            received_srv.lock().unwrap().extend_from_slice(&buf[..n]);
        }
    });

    let client = AtnaSyslogClient::new("127.0.0.1", port, client_tls_config(&pki, true));
    let event = AtnaAuditEvent::dicom_instances_transferred(
        "DR_LIN",
        "SC200_CONSOLE_01",
        "MRN_ATNA_77",
        "1.2.826.0.1.3680043.9.7128.77",
        AtnaEventOutcome::Success,
    );
    client.send_event(&event).expect("ATNA TLS 1.3 syslog send");
    jh.join().unwrap();

    let raw = received.lock().unwrap();
    let sp = raw.iter().position(|&b| b == b' ').expect("RFC 5425 octet-count delimiter");
    let declared_len: usize = std::str::from_utf8(&raw[..sp]).unwrap().parse().unwrap();
    let msg_bytes = &raw[sp + 1..];
    assert_eq!(msg_bytes.len(), declared_len);

    let msg_str = std::str::from_utf8(msg_bytes).unwrap();
    assert!(msg_str.starts_with("<85>1 "));
    assert!(msg_str.contains(" IHE+RFC-3881 - \u{FEFF}<AuditMessage>"));
    assert!(msg_str.contains("MRN_ATNA_77"));
    assert!(msg_str.contains("1.2.826.0.1.3680043.9.7128.77"));
    assert!(msg_str.ends_with("</AuditMessage>"));
}

#[test]
fn test_outbox_strict_error_propagation_and_circuit_breaker_recovery() {
    let pki = TestPkiBundle::generate().expect("PKI gen");
    let srv_ctx = Arc::new(
        Tls13ServerContext::new(&pki.server_cert_pem, &pki.server_key_pem, None)
            .expect("outbox srv ctx"),
    );

    let fail_mode = Arc::new(AtomicBool::new(true));
    let fail_mode_srv = Arc::clone(&fail_mode);
    let hits = Arc::new(AtomicUsize::new(0));
    let hits_srv = Arc::clone(&hits);

    // 2 failing hits trip threshold=2, then after cooldown 2 jobs * 3 requests = 6 requests (total 8)
    let (port, jh) = spawn_https_server(srv_ctx, 8, move |req| {
        hits_srv.fetch_add(1, Ordering::SeqCst);
        if fail_mode_srv.load(Ordering::SeqCst) {
            return (
                "503 Service Unavailable".to_string(),
                "text/plain".to_string(),
                b"PACS maintenance".to_vec(),
            );
        }
        if req.path == "/dicomweb/studies" {
            ("200 OK".to_string(), "application/dicom+json".to_string(), b"{}".to_vec())
        } else if req.path == "/fhir/Procedure" {
            ("201 Created".to_string(), "application/fhir+json".to_string(), b"{\"id\":\"p1\"}".to_vec())
        } else {
            ("201 Created".to_string(), "application/fhir+json".to_string(), b"{\"id\":\"d1\"}".to_vec())
        }
    });

    let tmp_dir = std::env::temp_dir().join(format!(
        "sc_tls13_outbox_test_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(format!("{}_spool", tmp_dir.display()));

    let repo = ClinicalRepository::with_tls_and_token(
        tmp_dir.to_str().unwrap(),
        &format!("https://127.0.0.1:{}/dicomweb", port),
        &format!("https://127.0.0.1:{}/fhir", port),
        client_tls_config(&pki, false),
        Some("tok-recover".to_string()),
    );
    repo.set_circuit_breaker_params(2, 1);

    let voxels = vec![0x77u8; 256];
    for idx in 1..=2 {
        repo.export_stage(
            StageExportRequest {
                patient_id: "MRN_CB_01".to_string(),
                surgeon_id: "DR_LIN".to_string(),
                stage_index: idx,
                margin_clearance_percent: 99.1,
                laser_energy_joules: 10.0,
                ablation_depth_mm: 0.3,
                dim_x: 16,
                dim_y: 16,
                dim_z: 1,
                procedure_snomed_code: None,
                report_loinc_code: None,
            },
            &voxels,
        )
        .unwrap();
    }

    // 1. Drain while PACS returns 503 -> must fail strictly, increment failed_count, trip breaker to Open
    let err = repo.drain_spool_strict().expect_err("503 must propagate error");
    assert!(err.contains("503"));
    let stats1 = repo.get_spool_stats();
    assert_eq!(stats1.pending_count, 2);
    assert_eq!(stats1.completed_count, 0);
    assert_eq!(stats1.failed_count, 2);
    assert_eq!(stats1.circuit_state, CircuitState::Open as u32);
    let hits_while_down = hits.load(Ordering::SeqCst);
    assert_eq!(hits_while_down, 2);

    // 2. Drain while Open -> blocked before network I/O (hits unchanged)
    let err_open = repo.drain_spool_strict().expect_err("Open breaker must block");
    assert!(err_open.contains("CircuitBreaker is Open"));
    assert_eq!(hits.load(Ordering::SeqCst), hits_while_down);

    // 3. Cooldown elapses -> HalfOpen -> server healthy -> drains both jobs & recovers to Closed
    fail_mode.store(false, Ordering::SeqCst);
    thread::sleep(Duration::from_millis(1150));
    let stats_half = repo.get_spool_stats();
    assert_eq!(stats_half.circuit_state, CircuitState::HalfOpen as u32);

    // Re-open listener capacity? Only 3 requests needed for 1 job or 6 for 2 jobs;
    // Actually spawn_https_server had max_requests = 5, and 2 jobs * 3 reqs = 6 > 5.
    // Let's handle the 1st job? Wait: 2 hits used, 3 remaining = 1 job? No, 2 jobs need 6 requests.
    // Wait: let's spawn a second healthy server on a new repo? No, same port! Let's adjust max_requests above to 8!
    let drained = repo.drain_spool_strict().expect("Recovery drain should succeed");
    assert_eq!(drained, 2);
    let stats2 = repo.get_spool_stats();
    assert_eq!(stats2.pending_count, 0);
    assert_eq!(stats2.completed_count, 2);
    assert_eq!(stats2.circuit_state, CircuitState::Closed as u32);

    jh.join().unwrap();
    let _ = std::fs::remove_dir_all(format!("{}_spool", tmp_dir.display()));
}

#[test]
fn test_encrypted_scoe_outbox_wal_and_tamper_rejection() {
    use surgical_clinical::spooler::{JobState, OutboxJob, TransactionalOutbox};

    let tmp_dir = std::env::temp_dir().join(format!("sc_scoe_wal_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(format!("{}_spool", tmp_dir.display()));
    let storage = tmp_dir.to_string_lossy().into_owned();
    let wal_key = [0x42u8; 32];

    let mut dicom_payload = vec![0u8; 140];
    dicom_payload[128..132].copy_from_slice(b"DICM");

    {
        let outbox = TransactionalOutbox::new_with_wal_key(
            &storage,
            "mock://127.0.0.1:8042",
            "mock://127.0.0.1:8080/fhir",
            wal_key,
        );
        outbox.enqueue(OutboxJob {
            job_id: "JOB_SCOE_1".to_string(),
            patient_id: "MRN_SECRET_999".to_string(),
            stage_index: 1,
            dicom_payload: Arc::new(dicom_payload),
            fhir_payload: "{\"resourceType\":\"DiagnosticReport\"}".to_string(),
            fhir_procedure_payload: "{\"resourceType\":\"Procedure\"}".to_string(),
            state: JobState::Pending,
            retry_count: 0,
        });
    }

    let job_path = std::path::PathBuf::from(format!("{}_spool/JOB_SCOE_1.job", storage));
    let on_disk = std::fs::read(&job_path).expect("encrypted .job file on disk");
    assert_eq!(&on_disk[..4], b"SCOE");
    assert!(!on_disk.windows(14).any(|w| w == b"MRN_SECRET_999"));
    assert!(!on_disk.windows(4).any(|w| w == b"DICM"));

    // Valid key recovers job across restart
    {
        let recovered = TransactionalOutbox::new_with_wal_key(
            &storage,
            "mock://127.0.0.1:8042",
            "mock://127.0.0.1:8080/fhir",
            wal_key,
        );
        assert_eq!(recovered.pending_count(), 1);
    }

    // Wrong key MUST NOT decrypt job
    {
        let wrong = TransactionalOutbox::new_with_wal_key(
            &storage,
            "mock://127.0.0.1:8042",
            "mock://127.0.0.1:8080/fhir",
            [0x99u8; 32],
        );
        assert_eq!(wrong.pending_count(), 0);
    }

    // 1-bit ciphertext tamper MUST fail GCM verification
    let mut tampered = on_disk.clone();
    let last = tampered.len() - 1;
    tampered[last] ^= 0x01;
    std::fs::write(&job_path, &tampered).unwrap();
    {
        let tampered_open = TransactionalOutbox::new_with_wal_key(
            &storage,
            "mock://127.0.0.1:8042",
            "mock://127.0.0.1:8080/fhir",
            wal_key,
        );
        assert_eq!(tampered_open.pending_count(), 0);
    }

    let _ = std::fs::remove_dir_all(format!("{}_spool", tmp_dir.display()));
}
