//! `rs-server`: Zero-bloat HTTP/1.1 + RFC 6455 binary WebSocket (`/ws/bin`) server for RoboStudio.

pub mod api;
pub mod engine;
pub mod http;
pub mod routes;
pub mod ws_bin;
pub mod ws_hub;
