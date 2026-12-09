use crate::circuit_breaker::CircuitBreaker;
use crate::dicom::DicomWebClient;
use crate::fhir::FhirDispatcher;
use crate::tls13::TlsConfig;
use std::collections::VecDeque;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::{mpsc, Arc, Mutex, RwLock};
use std::thread::{self, JoinHandle};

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
    pub fhir_procedure_payload: String,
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
    tls_config: Mutex<TlsConfig>,
    bearer_token: Mutex<Option<String>>,
    last_error: Mutex<Option<String>>,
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

        let bearer_token = std::env::var("SURGICAL_CLINICAL_BEARER_TOKEN")
            .ok()
            .filter(|s| !s.is_empty());

        Self {
            spool_dir,
            pacs_endpoint: pacs_url.to_string(),
            fhir_endpoint: fhir_url.to_string(),
            tls_config: Mutex::new(TlsConfig::default()),
            bearer_token: Mutex::new(bearer_token),
            last_error: Mutex::new(None),
            jobs: Mutex::new(initial_jobs),
            completed_counter: Mutex::new(0),
            failed_counter: Mutex::new(0),
            persist_tx: Mutex::new(Some(tx)),
            persist_worker: Mutex::new(Some(worker)),
        }
    }

    pub fn set_tls_config(&self, config: TlsConfig) {
        *self.tls_config.lock().unwrap() = config;
    }

    pub fn set_bearer_token(&self, token: Option<String>) {
        *self.bearer_token.lock().unwrap() = token;
    }

    pub fn last_error(&self) -> Option<String> {
        self.last_error.lock().unwrap().clone()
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

    /// Drains all pending jobs in the outbox via TLS 1.3 STOW-RS and HL7 FHIR R4,
    /// tracking circuit breaker successes/failures with strict error propagation.
    pub fn drain_with_breaker(&self, circuit_breaker: &RwLock<CircuitBreaker>) -> Result<usize, String> {
        let tls_cfg = self.tls_config.lock().unwrap().clone();
        let token = self.bearer_token.lock().unwrap().clone();

        let dicomweb = DicomWebClient::new(&self.pacs_endpoint)
            .with_tls_config(tls_cfg.clone())
            .with_bearer_token(token.clone());
        let fhir = FhirDispatcher::new(&self.fhir_endpoint)
            .with_tls_config(tls_cfg)
            .with_bearer_token(token);

        let mut queue = self.jobs.lock().unwrap();
        let mut processed = 0usize;
        let mut first_err: Option<String> = None;

        for job in queue.iter_mut() {
            if job.state != JobState::Pending && job.state != JobState::FailedRetrying {
                continue;
            }

            let allowed = {
                let cb = circuit_breaker.read().unwrap();
                cb.allow_request()
            };

            if !allowed {
                job.state = JobState::FailedRetrying;
                job.retry_count += 1;
                let job_file = self.spool_dir.join(format!("{}.job", job.job_id));
                if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
                    let _ = tx.send(PersistCmd::Write(job_file, job.clone()));
                }
                *self.failed_counter.lock().unwrap() += 1;
                if first_err.is_none() {
                    first_err = Some("CircuitBreaker is Open: transmission blocked".to_string());
                }
                continue;
            }

            let stow_res = dicomweb.stow_store_instance(None, &job.dicom_payload);
            let proc_json = if job.fhir_procedure_payload.is_empty() {
                Self::fallback_procedure_json(job)
            } else {
                job.fhir_procedure_payload.clone()
            };
            let fhir_res = match stow_res {
                Ok(_) => fhir.dispatch_resources(&proc_json, &job.fhir_payload),
                Err(e) => Err(e),
            };

            match fhir_res {
                Ok(_) => {
                    {
                        let cb = circuit_breaker.read().unwrap();
                        cb.record_success();
                    }
                    job.state = JobState::Completed;
                    let job_file = self.spool_dir.join(format!("{}.job", job.job_id));
                    if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
                        let _ = tx.send(PersistCmd::Remove(job_file));
                    }
                    *self.completed_counter.lock().unwrap() += 1;
                    processed += 1;
                }
                Err(err) => {
                    {
                        let cb = circuit_breaker.read().unwrap();
                        cb.record_failure();
                    }
                    job.state = JobState::FailedRetrying;
                    job.retry_count += 1;
                    let job_file = self.spool_dir.join(format!("{}.job", job.job_id));
                    if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
                        let _ = tx.send(PersistCmd::Write(job_file, job.clone()));
                    }
                    *self.failed_counter.lock().unwrap() += 1;
                    if first_err.is_none() {
                        first_err = Some(err);
                    }
                }
            }
        }

        queue.retain(|j| j.state != JobState::Completed);
        drop(queue);

        let (ack_tx, ack_rx) = mpsc::sync_channel(1);
        let sent = if let Some(tx) = self.persist_tx.lock().unwrap().as_ref() {
            tx.send(PersistCmd::Barrier(ack_tx)).is_ok()
        } else {
            false
        };
        if sent {
            let _ = ack_rx.recv();
        }

        *self.last_error.lock().unwrap() = first_err.clone();
        if let Some(err) = first_err {
            if processed == 0 {
                return Err(err);
            }
        }
        Ok(processed)
    }

    /// Legacy convenience wrapper when caller provides a boolean gate instead of a CircuitBreaker.
    pub fn drain(&self, can_send_network: bool) -> usize {
        let cb = RwLock::new(CircuitBreaker::new(3, 30));
        if !can_send_network {
            let mut guard = cb.write().unwrap();
            guard.force_state(Some(crate::circuit_breaker::CircuitState::Open));
        }
        self.drain_with_breaker(&cb).unwrap_or(0)
    }

    fn fallback_procedure_json(job: &OutboxJob) -> String {
        format!(
            "{{\n  \"resourceType\": \"Procedure\",\n  \"id\": \"ablation-procedure-{}\",\n  \"status\": \"completed\",\n  \"subject\": {{ \"reference\": \"Patient/{}\" }}\n}}",
            job.stage_index, job.patient_id
        )
    }

    // Binary On-Disk Serialization Format (Crash Recovery)
    // 'SCO2': [4B Magic][1B State][4B Retry][4B Stage][4B PidLen][Pid][4B FhirLen][Fhir][4B ProcLen][Proc][4B DicomLen][Dicom]
    // Also supports reading legacy 'SCOB' files without ProcLen/Proc.
    fn write_job_to_disk(path: &Path, job: &OutboxJob) -> std::io::Result<()> {
        let pid_bytes = job.patient_id.as_bytes();
        let fhir_bytes = job.fhir_payload.as_bytes();
        let proc_bytes = job.fhir_procedure_payload.as_bytes();
        let header_len = 4
            + 1
            + 4
            + 4
            + 4
            + pid_bytes.len()
            + 4
            + fhir_bytes.len()
            + 4
            + proc_bytes.len()
            + 4;

        let mut header = Vec::with_capacity(header_len);
        header.extend_from_slice(b"SCO2");
        header.push(job.state as u8);
        header.extend_from_slice(&job.retry_count.to_le_bytes());
        header.extend_from_slice(&job.stage_index.to_le_bytes());
        header.extend_from_slice(&(pid_bytes.len() as u32).to_le_bytes());
        header.extend_from_slice(pid_bytes);
        header.extend_from_slice(&(fhir_bytes.len() as u32).to_le_bytes());
        header.extend_from_slice(fhir_bytes);
        header.extend_from_slice(&(proc_bytes.len() as u32).to_le_bytes());
        header.extend_from_slice(proc_bytes);
        header.extend_from_slice(&(job.dicom_payload.len() as u32).to_le_bytes());

        let mut f = File::create(path)?;
        let slices = [
            std::io::IoSlice::new(&header),
            std::io::IoSlice::new(&job.dicom_payload),
        ];
        let total_expected = header.len() + job.dicom_payload.len();
        let written = f.write_vectored(&slices)?;
        if written < total_expected {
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
        let has_proc = match &magic {
            b"SCO2" => true,
            b"SCOB" => false,
            _ => {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "Invalid magic bytes",
                ))
            }
        };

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

        let fhir_procedure_payload = if has_proc {
            f.read_exact(&mut u32_buf)?;
            let proc_len = u32::from_le_bytes(u32_buf) as usize;
            let mut proc_bytes = vec![0u8; proc_len];
            f.read_exact(&mut proc_bytes)?;
            String::from_utf8_lossy(&proc_bytes).to_string()
        } else {
            String::new()
        };

        f.read_exact(&mut u32_buf)?;
        let dicom_len = u32::from_le_bytes(u32_buf) as usize;
        let mut dicom_payload = vec![0u8; dicom_len];
        f.read_exact(&mut dicom_payload)?;

        let job_id = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("UNKNOWN")
            .to_string();

        Ok(OutboxJob {
            job_id,
            patient_id,
            stage_index,
            dicom_payload: Arc::new(dicom_payload),
            fhir_payload,
            fhir_procedure_payload,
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
