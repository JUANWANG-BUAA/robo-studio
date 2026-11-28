# RoboStudio

**High-Performance, Plugin-First Full-Stack Robotics Studio for SLAM, ROS 2, and VLA/VLM.**

Built in **Rust + WebGL2 (Three.js) + Vue 3 + TypeScript** — compiled into a **single ~3 MB zero-dependency binary** (plus an optional Tauri 2.0 desktop wrapper) designed to replace legacy RViz/RViz2 workflows with 120 FPS GPU visualization, native ROS 2 & open-dataset playback, VLA/3DGS debugging, and hot-reloadable DIY plugins.

---

## Core Capabilities

- **120 FPS WebGL2 3D Viewport**
  - Two-Pass **Eye-Dome Lighting (EDL)** depth shading over a **2,000,000-point GPU VBO**
  - **3-Level Spatial Octree LOD Pyramid** (`0.60m / 0.25m / 0.08m`; 2M points ingested in `~0.14s`)
  - **3D Gaussian Splatting (`3DGS`)** instanced WebGL2 shader layer + `.ply` loader
  - **Articulated URDF Model Layer** (`SO-101 6-DoF`, `SimpleCar`, custom `.urdf` + real 3D meshes)
  - Interactive **3D `TransformControls` Gizmo** (live sensor extrinsics & end-effector targets) + **2D Nav Goal**
- **Native ROS 2 & Open-Dataset Interoperability**
  - Pure-Rust **MCAP v0** reader & writer with **`zstd` / `lz4` chunk decompression**, IEEE 802.3 CRC-32 verification, and **OMG CDR** binary decoding
  - **Zenoh ROS 2 REST/SSE Bridge** & live Foxglove WebSocket ingestion
  - Zero-copy local opener & drag-and-drop for **PCD v0.7** (`ascii` / `binary` / LZF `binary_compressed`), **PLY**, **KITTI `.bin` + SE(3)**, and **TUM 6-DoF** (with Horn SE(3) alignment & ATE/RPE metrics)
- **VLA / VLM & Episode Data Loop**
  - Pure-Rust Baseline JPEG / WebCodecs **2×2 Multi-Camera Mosaic** (`front_wide`, `wrist_left`, `wrist_right`, `overhead_bev`)
  - 16-step **VLA Action Chunk** trajectory + VLM attention/language instruction overlays
  - Interactive Timeline **`[In .. Out]` Episode Slicer** exporting verified **MCAP v0** and **LeRobot JSONL**
- **Plugin-First & DIY Workbench**
  - Docking workspace with `Cmd+K` command palette & layout import/export
  - Persistent user DIY plugins stored in `~/.robostudio/plugins/` with live hot-mount

---

## Quick Start

### 1. Build Frontend
```bash
cd studio-web
npm ci
npm run build
```

### 2. Build & Run Single-Binary Server
```bash
cargo build --release
./target/release/robostudio serve --bind 127.0.0.1:9000 --source slam_demo
```

Open `http://127.0.0.1:9000` in any modern Chromium/Safari/Firefox browser.

### 3. Run Verification Suite
```bash
cargo test --release
cd studio-web && npm run type-check
```

---

## Workspace Layout

```
robo-studio/
├── crates/
│   ├── rs-core/       # RSB1 binary wire protocol, Octree LOD, CDR, JPEG, MCAP r/w, datasets
│   ├── rs-adapters/   # SLAM/VLA demo, MCAP source, Zenoh bridge, Foxglove bridge, DDS/RTPS
│   └── rs-server/     # Embedded SPA HTTP/WS server, REST APIs, Episode Slicer, Plugin store
├── studio-web/        # Vue 3 + TS + Three.js WebGL2 engine, Docking Shell, 10+ plugins
└── src-tauri/         # Optional Tauri 2.0 native desktop wrapper (.mcap/.pcd/.ply/.urdf)
```

## License

MIT — see [LICENSE](./LICENSE).
