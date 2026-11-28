//! Pure-std RFC 6455 binary WebSocket connection hub for `/ws/bin`.
//!
//! - Completes RFC 6455 handshake upgrades and immediately hydrates every newly
//!   connected client with `RSB1` snapshot frames via `build_snapshot_frames`.
//! - Uses bounded write timeouts so slow/stalled clients are pruned cleanly.
//! - Zero allocation overhead when `client_count() == 0`.

use std::collections::HashMap;
use std::io::Write;
use std::net::{Shutdown, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use rs_core::store::StudioStore;
use rs_core::ws_codec::{
    compute_websocket_accept, read_ws_frame, write_ws_frame, WS_OP_BINARY, WS_OP_CLOSE,
    WS_OP_PING, WS_OP_PONG,
};

const WS_WRITE_TIMEOUT: Duration = Duration::from_millis(1500);
const WS_READ_TIMEOUT: Duration = Duration::from_millis(150);
const MAX_INCOMING_WS_BYTES: usize = 256 * 1024;
pub const SNAPSHOT_VOXEL_CHUNK_SIZE: usize = 16_384;

#[derive(Debug)]
struct HubInner {
    clients: Mutex<HashMap<u64, Arc<Mutex<TcpStream>>>>,
    client_count: AtomicUsize,
    next_id: AtomicU64,
    frames_broadcast: AtomicU64,
    shutdown: AtomicBool,
}

#[derive(Clone, Debug)]
pub struct WsBinHub {
    inner: Arc<HubInner>,
}

/// Alias matching the layered hub naming convention.
pub type WsHub = WsBinHub;

/// Builds the ordered `RSB1` binary hydration frames for a newly connected or rehydrating client.
pub fn build_snapshot_frames(store: &mut StudioStore) -> Vec<Vec<u8>> {
    store.build_initial_snapshot_frames(SNAPSHOT_VOXEL_CHUNK_SIZE)
}

impl Default for WsBinHub {
    fn default() -> Self {
        Self::new()
    }
}

impl WsBinHub {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(HubInner {
                clients: Mutex::new(HashMap::new()),
                client_count: AtomicUsize::new(0),
                next_id: AtomicU64::new(1),
                frames_broadcast: AtomicU64::new(0),
                shutdown: AtomicBool::new(false),
            }),
        }
    }

    #[inline]
    pub fn client_count(&self) -> usize {
        self.inner.client_count.load(Ordering::Acquire)
    }

    #[inline]
    pub fn frames_broadcast(&self) -> u64 {
        self.inner.frames_broadcast.load(Ordering::Relaxed)
    }

    pub fn shutdown(&self) {
        self.inner.shutdown.store(true, Ordering::SeqCst);
        let mut guard = self.inner.clients.lock().unwrap();
        for (_, writer) in guard.drain() {
            if let Ok(mut w) = writer.lock() {
                let _ = write_ws_frame(&mut *w, WS_OP_CLOSE, &[]);
            }
        }
        self.inner.client_count.store(0, Ordering::Release);
    }

    /// Completes the RFC 6455 upgrade handshake on `stream`, sends `initial_frames` to hydrate
    /// the client immediately, registers it for fanout, and spawns a lightweight control pump.
    pub fn accept_upgraded_client(
        &self,
        mut read_stream: TcpStream,
        sec_websocket_key: &str,
        initial_frames: Vec<Vec<u8>>,
    ) {
        let accept = compute_websocket_accept(sec_websocket_key);
        let resp = format!(
            "HTTP/1.1 101 Switching Protocols\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Accept: {accept}\r\n\r\n"
        );
        let _ = read_stream.set_nodelay(true);
        let _ = read_stream.set_write_timeout(Some(Duration::from_secs(2)));
        if read_stream.write_all(resp.as_bytes()).is_err() || read_stream.flush().is_err() {
            return;
        }

        let write_stream = match read_stream.try_clone() {
            Ok(s) => s,
            Err(_) => return,
        };
        let _ = read_stream.set_read_timeout(Some(WS_READ_TIMEOUT));
        let _ = write_stream.set_write_timeout(Some(Duration::from_secs(2)));
        let writer_arc = Arc::new(Mutex::new(write_stream));

        {
            let mut w = writer_arc.lock().unwrap();
            for frame in &initial_frames {
                if write_ws_frame(&mut *w, WS_OP_BINARY, frame).is_err() {
                    return;
                }
            }
            let _ = w.set_write_timeout(Some(WS_WRITE_TIMEOUT));
        }

        let client_id = self.inner.next_id.fetch_add(1, Ordering::Relaxed);
        {
            let mut guard = self.inner.clients.lock().unwrap();
            guard.insert(client_id, Arc::clone(&writer_arc));
            self.inner
                .client_count
                .store(guard.len(), Ordering::Release);
        }

        let hub = self.clone();
        let _ = thread::Builder::new()
            .name(format!("rs-ws-client-{client_id}"))
            .spawn(move || {
                while !hub.inner.shutdown.load(Ordering::Acquire) {
                    match read_ws_frame(&mut read_stream, MAX_INCOMING_WS_BYTES) {
                        Ok(None) => continue,
                        Ok(Some(frame)) => match frame.opcode {
                            WS_OP_PING => {
                                let mut w = writer_arc.lock().unwrap();
                                if write_ws_frame(&mut *w, WS_OP_PONG, &frame.payload).is_err() {
                                    break;
                                }
                            }
                            WS_OP_CLOSE => {
                                let mut w = writer_arc.lock().unwrap();
                                let _ = write_ws_frame(&mut *w, WS_OP_CLOSE, &[]);
                                break;
                            }
                            _ => {}
                        },
                        Err(_) => break,
                    }
                }
                hub.remove_client(client_id);
            });
    }

    fn remove_client(&self, client_id: u64) {
        let mut guard = self.inner.clients.lock().unwrap();
        if guard.remove(&client_id).is_some() {
            self.inner
                .client_count
                .store(guard.len(), Ordering::Release);
        }
    }

    /// Broadcasts a single `RSB1` binary payload to all connected `/ws/bin` clients.
    pub fn broadcast_binary(&self, payload: &[u8]) -> usize {
        if self.client_count() == 0 {
            return 0;
        }
        let targets: Vec<(u64, Arc<Mutex<TcpStream>>)> = {
            let guard = self.inner.clients.lock().unwrap();
            guard
                .iter()
                .map(|(&id, w)| (id, Arc::clone(w)))
                .collect()
        };
        if targets.is_empty() {
            return 0;
        }

        let mut sent = 0usize;
        let mut dead = Vec::new();
        for (id, writer) in targets {
            let ok = {
                let mut w = writer.lock().unwrap();
                let res = write_ws_frame(&mut *w, WS_OP_BINARY, payload);
                if res.is_err() {
                    let _ = w.shutdown(Shutdown::Both);
                }
                res.is_ok()
            };
            if ok {
                sent += 1;
            } else {
                dead.push(id);
            }
        }
        if sent > 0 {
            self.inner
                .frames_broadcast
                .fetch_add(sent as u64, Ordering::Relaxed);
        }
        if !dead.is_empty() {
            let mut guard = self.inner.clients.lock().unwrap();
            for id in dead {
                guard.remove(&id);
            }
            self.inner
                .client_count
                .store(guard.len(), Ordering::Release);
        }
        sent
    }
}
