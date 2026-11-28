//! Thread-safe multi-source scalar time-series ring buffer (`SignalBus`).
//!
//! Stores up to [`MAX_SIGNALS`] (256) named scalar channels, each retaining up to
//! [`MAX_SAMPLES_PER_SIGNAL`] (1,000) `(t_s, value)` pairs for live telemetry plotting,
//! ROS 1 / ROS 2 DDS custom signals, and Python SDK push metrics.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex};

use serde::{Deserialize, Serialize};

pub const MAX_SIGNALS: usize = 256;
pub const MAX_SAMPLES_PER_SIGNAL: usize = 1000;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SignalSnapshot {
    pub signals: BTreeMap<String, Vec<[f64; 2]>>,
    pub signal_names: Vec<String>,
    pub sample_count: usize,
}

#[derive(Debug, Default)]
struct SignalBusInner {
    channels: BTreeMap<String, VecDeque<(f64, f64)>>,
}

/// Thread-safe, cheaply cloneable scalar signal ring buffer.
#[derive(Debug, Clone, Default)]
pub struct SignalBus {
    inner: Arc<Mutex<SignalBusInner>>,
}

impl SignalBus {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(SignalBusInner::default())),
        }
    }

    /// Appends one `(t_s, value)` sample to `name`.
    /// Ignores non-finite values and refuses new channels once [`MAX_SIGNALS`] is reached.
    pub fn push(&self, name: &str, t_s: f64, value: f64) -> bool {
        let clean = name.trim();
        if clean.is_empty() || !t_s.is_finite() || !value.is_finite() {
            return false;
        }
        let mut guard = self.inner.lock().unwrap();
        if !guard.channels.contains_key(clean) && guard.channels.len() >= MAX_SIGNALS {
            return false;
        }
        let ring = guard
            .channels
            .entry(clean.to_string())
            .or_insert_with(|| VecDeque::with_capacity(64));
        if ring.len() >= MAX_SAMPLES_PER_SIGNAL {
            ring.pop_front();
        }
        ring.push_back((t_s, value));
        true
    }

    /// Appends a batch of `(name, value)` samples at timestamp `t_s`, returning how many were stored.
    pub fn push_batch<I, S>(&self, t_s: f64, items: I) -> usize
    where
        I: IntoIterator<Item = (S, f64)>,
        S: AsRef<str>,
    {
        if !t_s.is_finite() {
            return 0;
        }
        let mut guard = self.inner.lock().unwrap();
        let mut ingested = 0usize;
        for (name, val) in items {
            let clean = name.as_ref().trim();
            if clean.is_empty() || !val.is_finite() {
                continue;
            }
            if !guard.channels.contains_key(clean) && guard.channels.len() >= MAX_SIGNALS {
                continue;
            }
            let ring = guard
                .channels
                .entry(clean.to_string())
                .or_insert_with(|| VecDeque::with_capacity(64));
            if ring.len() >= MAX_SAMPLES_PER_SIGNAL {
                ring.pop_front();
            }
            ring.push_back((t_s, val));
            ingested += 1;
        }
        ingested
    }

    /// Returns a snapshot containing at most `limit` most-recent samples per channel.
    pub fn snapshot(&self, limit: usize) -> SignalSnapshot {
        let cap = limit.clamp(1, MAX_SAMPLES_PER_SIGNAL);
        let guard = self.inner.lock().unwrap();
        let mut signals = BTreeMap::new();
        let mut signal_names = Vec::with_capacity(guard.channels.len());
        let mut sample_count = 0usize;

        for (name, ring) in &guard.channels {
            let skip = ring.len().saturating_sub(cap);
            let pts: Vec<[f64; 2]> = ring.iter().skip(skip).map(|&(t, v)| [t, v]).collect();
            sample_count += pts.len();
            signal_names.push(name.clone());
            signals.insert(name.clone(), pts);
        }

        SignalSnapshot {
            signals,
            signal_names,
            sample_count,
        }
    }

    pub fn signal_count(&self) -> usize {
        self.inner.lock().unwrap().channels.len()
    }

    pub fn clear(&self) {
        self.inner.lock().unwrap().channels.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enforces_ring_and_channel_caps_and_filters_nan() {
        let bus = SignalBus::new();
        assert!(!bus.push("bad/nan", 1.0, f64::NAN));
        assert!(!bus.push("", 1.0, 1.0));

        for i in 0..1205 {
            assert!(bus.push("sdk/policy_loss", i as f64 * 0.01, 1.0 / (i as f64 + 1.0)));
        }
        let snap = bus.snapshot(400);
        assert_eq!(snap.signal_names, vec!["sdk/policy_loss".to_string()]);
        assert_eq!(snap.signals["sdk/policy_loss"].len(), 400);
        let full = bus.snapshot(2000);
        assert_eq!(full.signals["sdk/policy_loss"].len(), MAX_SAMPLES_PER_SIGNAL);
        assert!((full.signals["sdk/policy_loss"][0][0] - 2.05).abs() < 1e-6);

        // Fill up to MAX_SIGNALS and verify 257th channel is bounded
        for idx in 1..MAX_SIGNALS {
            assert!(bus.push(&format!("sig/{idx:03}"), 1.0, idx as f64));
        }
        assert_eq!(bus.signal_count(), MAX_SIGNALS);
        assert!(!bus.push("sig/overflow", 1.0, 42.0));
        // Existing channel still accepts updates
        assert!(bus.push("sdk/policy_loss", 99.0, 0.001));
    }
}
