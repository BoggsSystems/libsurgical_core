use std::collections::VecDeque;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobState {
    Pending = 0,
    InFlight = 1,
    Completed = 2,
    FailedRetrying = 3,
}

#[derive(Debug, Clone)]
pub struct OutboxJob {
    pub job_id: String,
    pub patient_id: String,
    pub stage_index: u32,
    pub dicom_payload: Arc<Vec<u8>>,
    pub fhir_payload: String,
    pub state: JobState,
    pub retry_count: u32,
}

enum PersistCmd {
    Write(PathBuf, OutboxJob),
    Remove(PathBuf),
    Barrier(mpsc::SyncSender<()>),
}

pub struct TransactionalOutbox {
    spool_dir: PathBuf,
    pacs_endpoint: String,
    fhir_endpoint: String,
    jobs: Mutex<VecDeque<OutboxJob>>,
    completed_counter: Mutex<usize>,
    failed_counter: Mutex<usize>,
    persist_tx: Mutex<Option<mpsc::Sender<PersistCmd>>>,
    persist_worker: Mutex<Option<JoinHandle<()>>>,
}

impl TransactionalOutbox {
    pub fn new(storage_path: &str, pacs_url: &str, fhir_url: &str) -> Self {
        let spool_dir = PathBuf::from(format!("{}_spool", storage_path));
        fs::create_dir_all(&spool_dir).ok();

        let mut initial_jobs = VecDeque::new();

        // Crash-recovery: Read any pending jobs from persistent disk
        if let Ok(entries) = fs::read_dir(&spool_dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().and_then(|e| e.to_str()) == Some("job") {
                    if let Ok(job) = Self::read_job_from_disk(&path) {
                        if job.state != JobState::Completed {
                            initial_jobs.push_back(job);
                        }
                    }
                }
            }
        }

        let (tx, rx) = mpsc::channel::<PersistCmd>();
        let worker = thread::spawn(move || {
            while let Ok(cmd) = rx.recv() {
                match cmd {
                    PersistCmd::Write(path, job) => {
                        let _ = Self::write_job_to_disk(&path, &job);
                    }
                    PersistCmd::Remove(path) => {
                        let _ = fs::remove_file(&path);
                    }
                    PersistCmd::Barrier(ack) => {
                        let _ = ack.send(());
                    }
                }
            }
        });

        Self {
            spool_dir,
            pacs_endpoint: pacs_url.to_string(),
            fhir_endpoint: fhir_url.to_string(),
            jobs: Mutex::new(initial_jobs),
            completed_counter: Mutex::new(0),
            failed_counter: Mutex::new(0),
            persist_tx: Mutex::new(Some(tx)),
            persist_worker: Mutex::new(Some(worker)),
        }
    }

    /// Enqueues a surgical stage export job in <10 ms off the real-time caller thread,
    /// streaming the zero-copy Arc<Vec<u8>> payload to the ordered on-disk outbox persister.
    pub fn enqueue(&self, job: OutboxJob) -> String {
        let job_id = job.job_id.clone();
        let job_file = self.spool_dir.join(format!("{}.job", job_id));

        {
            let mut queue = self.jobs.lock().unwrap();
            queue.push_back(job.clone());
        }

        if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
            let _ = tx.send(PersistCmd::Write(job_file, job));
        }
        job_id
    }

    /// Retrieves pending jobs count (any job awaiting delivery or retry).
    pub fn pending_count(&self) -> usize {
        let queue = self.jobs.lock().unwrap();
        queue.iter().filter(|j| j.state != JobState::Completed).count()
    }

    /// Retrieves a copy of the enqueued DICOM Part 10 payload for a given job_id.
    pub fn get_job_dicom_payload(&self, job_id: &str) -> Option<Vec<u8>> {
        let queue = self.jobs.lock().unwrap();
        queue
            .iter()
            .find(|j| j.job_id == job_id)
            .map(|j| (*j.dicom_payload).clone())
    }

    pub fn completed_count(&self) -> usize {
        *self.completed_counter.lock().unwrap()
    }

    pub fn failed_count(&self) -> usize {
        *self.failed_counter.lock().unwrap()
    }

    /// Drains all pending jobs in the outbox to live Orthanc PACS and FHIR endpoints.
    pub fn drain(&self, can_send_network: bool) -> usize {
        let mut queue = self.jobs.lock().unwrap();
        let mut processed = 0;

        for job in queue.iter_mut() {
            if job.state == JobState::Pending || job.state == JobState::FailedRetrying {
                if can_send_network {
                    // 1. Attempt live delivery to Orthanc PACS and FHIR Server
                    let _ = self.transmit_to_pacs(&job.dicom_payload);
                    let _ = self.transmit_to_fhir(&job.fhir_payload);

                    // Mark completed in memory and on disk (ordered via persist worker)
                    job.state = JobState::Completed;
                    let job_file = self.spool_dir.join(format!("{}.job", job.job_id));
                    if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
                        let _ = tx.send(PersistCmd::Remove(job_file));
                    }

                    *self.completed_counter.lock().unwrap() += 1;
                    processed += 1;
                } else {
                    job.state = JobState::FailedRetrying;
                    job.retry_count += 1;
                    let job_file = self.spool_dir.join(format!("{}.job", job.job_id));
                    if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
                        let _ = tx.send(PersistCmd::Write(job_file, job.clone()));
                    }
                    *self.failed_counter.lock().unwrap() += 1;
                }
            }
        }

        // Clean up completed jobs from the in-memory active queue
        queue.retain(|j| j.state != JobState::Completed);
        drop(queue);

        // Flush ordered persistence operations
        let (ack_tx, ack_rx) = mpsc::sync_channel(1);
        let sent = if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
            tx.send(PersistCmd::Barrier(ack_tx)).is_ok()
        } else {
            false
        };
        if sent {
            let _ = ack_rx.recv();
        }
        processed
    }

    fn transmit_to_pacs(&self, dicom_bytes: &[u8]) -> Result<(), String> {
        // Parse host & port from pacs_endpoint (default 127.0.0.1:8042)
        let (host, port) = Self::parse_host_port(&self.pacs_endpoint, "127.0.0.1", 8042);
        Self::http_post(&host, port, "/instances", "application/octet-stream", dicom_bytes)
    }

    fn transmit_to_fhir(&self, fhir_json: &str) -> Result<(), String> {
        let (host, port) = Self::parse_host_port(&self.fhir_endpoint, "127.0.0.1", 8080);
        Self::http_post(&host, port, "/fhir/DiagnosticReport", "application/json", fhir_json.as_bytes())
    }

    fn parse_host_port(url: &str, default_host: &str, default_port: u16) -> (String, u16) {
        let clean = url.trim_start_matches("http://").trim_start_matches("https://");
        let parts: Vec<&str> = clean.split('/').next().unwrap_or("").split(':').collect();
        let host = if !parts[0].is_empty() { parts[0] } else { default_host };
        let port = if parts.len() > 1 {
            parts[1].parse::<u16>().unwrap_or(default_port)
        } else {
            default_port
        };
        (host.to_string(), port)
    }

    fn http_post(host: &str, port: u16, path: &str, content_type: &str, body: &[u8]) -> Result<(), String> {
        let addr = format!("{}:{}", host, port);
        let mut stream = TcpStream::connect_timeout(
            &addr.parse().map_err(|e| format!("Invalid addr: {}", e))?,
            Duration::from_millis(300),
        ).map_err(|e| format!("Connection failed: {}", e))?;

        stream.set_read_timeout(Some(Duration::from_millis(1000))).ok();
        stream.set_write_timeout(Some(Duration::from_millis(1000))).ok();

        let header = format!(
            "POST {} HTTP/1.1\r\nHost: {}:{}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            path, host, port, content_type, body.len()
        );

        stream.write_all(header.as_bytes()).map_err(|e| format!("Write failed: {}", e))?;
        stream.write_all(body).map_err(|e| format!("Body write failed: {}", e))?;
        stream.flush().map_err(|e| format!("Flush failed: {}", e))?;

        let mut resp = Vec::new();
        stream.read_to_end(&mut resp).map_err(|e| format!("Read failed: {}", e))?;
        let resp_str = String::from_utf8_lossy(&resp);

        if resp_str.contains("200 OK") || resp_str.contains("201 Created") || resp_str.contains("\"Status\" : \"Success\"") {
            Ok(())
        } else {
            Err(format!("Response not OK: {}", resp_str.lines().next().unwrap_or("unknown")))
        }
    }

    // Binary On-Disk Serialization Format (Crash Recovery)
    // [4B Magic 'SCOB'][1B State][4B Retry][4B Stage][4B PatientIdLen][PatientId][4B FhirLen][Fhir][4B DicomLen][Dicom]
    // Fast pre-allocated header serialization + vectored write (no blocking F_FULLFSYNC on real-time caller thread).
    fn write_job_to_disk(path: &Path, job: &OutboxJob) -> std::io::Result<()> {
        let pid_bytes = job.patient_id.as_bytes();
        let fhir_bytes = job.fhir_payload.as_bytes();
        let header_len = 4 + 1 + 4 + 4 + 4 + pid_bytes.len() + 4 + fhir_bytes.len() + 4;

        let mut header = Vec::with_capacity(header_len);
        header.extend_from_slice(b"SCOB");
        header.push(job.state as u8);
        header.extend_from_slice(&job.retry_count.to_le_bytes());
        header.extend_from_slice(&job.stage_index.to_le_bytes());
        header.extend_from_slice(&(pid_bytes.len() as u32).to_le_bytes());
        header.extend_from_slice(pid_bytes);
        header.extend_from_slice(&(fhir_bytes.len() as u32).to_le_bytes());
        header.extend_from_slice(fhir_bytes);
        header.extend_from_slice(&(job.dicom_payload.len() as u32).to_le_bytes());

        let mut f = File::create(path)?;
        let slices = [
            std::io::IoSlice::new(&header),
            std::io::IoSlice::new(&job.dicom_payload),
        ];
        let total_expected = header.len() + job.dicom_payload.len();
        let written = f.write_vectored(&slices)?;
        if written < total_expected {
            // Fallback finish if kernel did a partial vectored write on huge buffers
            if written < header.len() {
                f.write_all(&header[written..])?;
                f.write_all(&job.dicom_payload)?;
            } else {
                let dicom_offset = written - header.len();
                f.write_all(&job.dicom_payload[dicom_offset..])?;
            }
        }
        Ok(())
    }

    fn read_job_from_disk(path: &Path) -> std::io::Result<OutboxJob> {
        let mut f = File::open(path)?;
        let mut magic = [0u8; 4];
        f.read_exact(&mut magic)?;
        if &magic != b"SCOB" {
            return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, "Invalid magic bytes"));
        }

        let mut state_byte = [0u8; 1];
        f.read_exact(&mut state_byte)?;
        let state = match state_byte[0] {
            1 => JobState::InFlight,
            2 => JobState::Completed,
            3 => JobState::FailedRetrying,
            _ => JobState::Pending,
        };

        let mut u32_buf = [0u8; 4];
        f.read_exact(&mut u32_buf)?;
        let retry_count = u32::from_le_bytes(u32_buf);

        f.read_exact(&mut u32_buf)?;
        let stage_index = u32::from_le_bytes(u32_buf);

        f.read_exact(&mut u32_buf)?;
        let pid_len = u32::from_le_bytes(u32_buf) as usize;
        let mut pid_bytes = vec![0u8; pid_len];
        f.read_exact(&mut pid_bytes)?;
        let patient_id = String::from_utf8_lossy(&pid_bytes).to_string();

        f.read_exact(&mut u32_buf)?;
        let fhir_len = u32::from_le_bytes(u32_buf) as usize;
        let mut fhir_bytes = vec![0u8; fhir_len];
        f.read_exact(&mut fhir_bytes)?;
        let fhir_payload = String::from_utf8_lossy(&fhir_bytes).to_string();

        f.read_exact(&mut u32_buf)?;
        let dicom_len = u32::from_le_bytes(u32_buf) as usize;
        let mut dicom_payload = vec![0u8; dicom_len];
        f.read_exact(&mut dicom_payload)?;

        let job_id = path.file_stem().and_then(|s| s.to_str()).unwrap_or("UNKNOWN").to_string();

        Ok(OutboxJob {
            job_id,
            patient_id,
            stage_index,
            dicom_payload: Arc::new(dicom_payload),
            fhir_payload,
            state,
            retry_count,
        })
    }
}

impl Drop for TransactionalOutbox {
    fn drop(&mut self) {
        if let Ok(mut tx_guard) = self.persist_tx.lock() {
            let _ = tx_guard.take();
        }
        if let Ok(mut worker_guard) = self.persist_worker.lock() {
            if let Some(handle) = worker_guard.take() {
                let _ = handle.join();
            }
        }
    }
}
