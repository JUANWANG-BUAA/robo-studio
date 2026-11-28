# RoboStudio

**High-Performance, Cross-Platform, Plugin-First Full-Stack Robotics Studio for SLAM, ROS 1 & ROS 2, and VLA/VLM.**

Built in **Rust + WebGL2 (Three.js + Web Workers + WebCodecs) + Vue 3 + TypeScript** — compiled into a **single ~3.8 MB zero-dependency binary** (plus an optional Tauri 2.0 desktop wrapper) that runs identically on **macOS, Ubuntu/Jetson, WSL2, and Windows**. Designed from the ground up to surpass RViz/RViz2 & PlotJuggler with 120 FPS GPU visualization, native ROS 1 + ROS 2 dual-stack interop, real-time multi-signal plotting, VLA/3DGS debugging, and hot-reloadable DIY plugins.

---

## Core Capabilities

- **120 FPS WebGL2 3D Viewport**
  - Two-Pass **Eye-Dome Lighting (EDL)** depth shading over a **2,000,000-point GPU VBO**
  - **3-Level Spatial Octree LOD Pyramid** (`0.60m / 0.25m / 0.08m`; 2M points ingested in `~0.14s`)
  - **500K-Splat 3D Gaussian Splatting (`3DGS`)** instanced WebGL2 renderer with **Web Worker 16-bit counting/radix depth sorting** and **Degree-1 Spherical Harmonics (SH)** view-dependent lighting
  - **Articulated URDF Model Layer** with real 3D CAD mesh loading (**STL / OBJ / DAE / GLB** + `package://` resolver + 9 built-in procedural Binary STL meshes for `SO-101 Pro` & `SimpleCar` + custom mesh upload)
  - Interactive **3D `TransformControls` Gizmo** (live sensor extrinsics & end-effector targets) + **2D Nav Goal**
- **Native ROS 2 & ROS 1 Dual-Stack Interoperability (Zero C / Zero ROS Install Needed)**
  - **ROS 2 Offline**: Pure-Rust **MCAP v0** reader & writer with **`zstd` / `lz4` chunk decompression**, IEEE 802.3 CRC-32 verification, fast-path 3D CDR decoders, and **Dynamic ROS 2 `.msg` Schema Reflection CDR Codec** for arbitrary custom message types
  - **ROS 2 Live**: Pure-std **OMG RTPS 2.3 / DDS UDP Multicast Discovery** (FastDDS / CycloneDDS, zero bridge required) + **Zenoh REST/SSE Bridge**
  - **ROS 1 Offline & Live**: Pure-Rust **ROS 1 `.bag` v2.0** reader (uncompressed & `lz4` chunks + dynamic ROS 1 `.msg` decode) + **ROS 1 Master XML-RPC & TCPROS** bridge
  - **Open Datasets**: Zero-copy local opener & drag-and-drop for **PCD v0.7** (`ascii` / `binary` / LZF `binary_compressed`), **PLY** (point clouds & 3DGS), **KITTI `.bin` + SE(3)**, and **TUM 6-DoF** (with Horn SE(3) alignment & ATE/RPE metrics)
- **VLA / VLM, Hardware Video & Episode Data Loop**
  - **Dual-Codec 2×2 Multi-Camera Mosaic**: pure-Rust Baseline JPEG (`createImageBitmap`) **and** pure-Rust ITU-T **H.264 Baseline Profile Annex-B (`avc1.42001e`)** decoded natively via browser **`WebCodecs VideoDecoder`** hardware acceleration
  - 16-step **VLA Action Chunk** trajectory + VLM 2D/3D detections & language instruction overlays
  - Interactive Timeline **`[In .. Out]` Episode Slicer** exporting verified **MCAP v0** and **LeRobot JSONL**
- **PlotJuggler-Class Signal Workbench & Mainstream Dev Workflows**
  - **Real-Time Multi-Signal Plotter**: high-DPI multi-curve canvas, hover crosshair, safe live math expression channels (`abs(a - b)`, `sqrt(a*a + b*b)`, `diff(a)`), rolling windows, and 1-click CSV export
  - **Zero-Dependency Python SDK** ([`sdk/python/robostudio_sdk.py`](sdk/python/robostudio_sdk.py)) for PyTorch, LeRobot, Isaac Lab, and MuJoCo (`rs.log_scalars`, `rs.log_points`, `rs.log_joints`, `rs.log_vla_overlay`)
  - **DIY Plugin Workbench**: persistent plugins in `~/.robostudio/plugins/`, 4 one-click starter templates, Docking presets, and `Cmd+K` command palette

---

## Quick Start (macOS / Ubuntu / WSL2 / Windows)

```bash
# 1. Build embedded frontend
cd studio-web && npm ci && npm run build && cd ..

# 2. Build & launch single binary (~3.8 MB)
cargo build --release --bin robostudio
./target/release/robostudio serve --bind 127.0.0.1:9000 --source slam_demo
```

Open `http://127.0.0.1:9000` in any modern browser. For WSL2 networking, Jetson LAN deployment, ROS 1/2 setup, and Python SDK examples, see [docs/CROSS_PLATFORM_AND_WORKFLOWS.md](docs/CROSS_PLATFORM_AND_WORKFLOWS.md).

### Verification
```bash
RUSTFLAGS="-D warnings" cargo test --release
cd studio-web && npm run type-check
```

---

## Workspace Layout

```
robo-studio/
├── crates/
│   ├── rs-core/       # RSB1 wire, Octree LOD, CDR + dynamic .msg reflection, JPEG, H.264 Annex-B,
│   │                  # MCAP v0 r/w, ROS 1 .bag v2.0, Binary STL meshes, SignalBus, datasets
│   ├── rs-adapters/   # SLAM/VLA demo, MCAP replay, Native RTPS/DDS, Zenoh, ROS 1 XML-RPC/TCPROS, Foxglove
│   └── rs-server/     # Embedded SPA HTTP/WS server, REST/Ingest APIs, Episode Slicer, Asset & Plugin stores
├── studio-web/        # Vue 3 + TS + Three.js WebGL2 engine, 3DGS Sort Worker, WebCodecs, Docking Shell, 11+ plugins
├── sdk/python/        # Zero-dependency Python push SDK (`robostudio_sdk.py`)
├── src-tauri/         # Optional Tauri 2.0 native desktop wrapper (.mcap/.bag/.pcd/.ply/.urdf)
└── .github/workflows/ # Cross-platform CI matrix (Ubuntu + macOS + Windows)
```

## License

MIT — see [LICENSE](./LICENSE).
