use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub enum CircuitState {
    Closed = 0,    // Normal: network traffic permitted
    Open = 1,      // Tripped: fail fast without network attempts
    HalfOpen = 2,  // Testing: single probe allowed to check recovery
}

pub struct CircuitBreaker {
    failure_threshold: u32,
    cooldown_seconds: u64,
    consecutive_failures: AtomicU32,
    last_failure_timestamp: AtomicU64,
    forced_state: Option<CircuitState>,
}

impl CircuitBreaker {
    pub fn new(failure_threshold: u32, cooldown_seconds: u64) -> Self {
        Self {
            failure_threshold,
            cooldown_seconds,
            consecutive_failures: AtomicU32::new(0),
            last_failure_timestamp: AtomicU64::new(0),
            forced_state: None,
        }
    }

    pub fn state(&self) -> CircuitState {
        if let Some(state) = self.forced_state {
            return state;
        }

        let failures = self.consecutive_failures.load(Ordering::Acquire);
        if failures < self.failure_threshold {
            return CircuitState::Closed;
        }

        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        let last_failure = self.last_failure_timestamp.load(Ordering::Acquire);

        if now >= last_failure + self.cooldown_seconds {
            CircuitState::HalfOpen
        } else {
            CircuitState::Open
        }
    }

    pub fn allow_request(&self) -> bool {
        match self.state() {
            CircuitState::Closed => true,
            CircuitState::HalfOpen => true,
            CircuitState::Open => false,
        }
    }

    pub fn record_success(&self) {
        self.consecutive_failures.store(0, Ordering::Release);
    }

    pub fn record_failure(&self) {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        self.last_failure_timestamp.store(now, Ordering::Release);
        self.consecutive_failures.fetch_add(1, Ordering::AcqRel);
    }

    pub fn force_state(&mut self, state: Option<CircuitState>) {
        match state {
            Some(CircuitState::Closed) => {
                self.consecutive_failures.store(0, Ordering::Release);
                self.forced_state = None;
            }
            other => {
                self.forced_state = other;
            }
        }
    }
}
