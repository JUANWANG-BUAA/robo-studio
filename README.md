# RoboStudio

**High-Performance, Cross-Platform, Plugin-First Full-Stack Robotics Studio for SLAM, ROS 1 & ROS 2, and VLA/VLM.**

Built in **Rust + WebGL2 (Three.js + Web Workers + WebCodecs) + Vue 3 + TypeScript** — compiled into a **single ~3.8 MB zero-dependency binary** (plus an optional Tauri 2.0 desktop wrapper and `pip`-installable zero-dep Python SDK) that runs identically on **macOS, Ubuntu/Jetson, WSL2, and Windows**.

---

## Core Capabilities (v0.6)

- **120 FPS WebGL2 3D Viewport & Interactive Robotics Tools**
  - Two-Pass **Eye-Dome Lighting (EDL)** depth shading over a **2,000,000-point GPU VBO**
  - **3-Level Spatial Octree LOD Pyramid** (`0.60m / 0.25m / 0.08m`; 2M points ingested in `~0.14s`)
  - **500K-Splat 3D Gaussian Splatting (`3DGS`)** instanced WebGL2 renderer with **Web Worker 16-bit counting/radix depth sorting** (`~0.3 ms` for 25K splats) and **Degree-1 Spherical Harmonics (SH)** view-dependent lighting
  - **Articulated URDF Model Layer + MoveIt2-Style Live 6-DoF DLS Inverse Kinematics (`IK`)**: real 3D CAD meshes (**STL / OBJ / DAE / GLB** + `package://` resolver + 9 procedural Binary STL meshes) + analytical Jacobian Levenberg–Marquardt DLS solver (`POST /api/robot/ik`) bound directly to 3D `TransformControls` EE Gizmo drag (`< 2 mm` convergence, Yoshikawa manipulability readout)
  - **3D Space Measurement Ruler (`Δd / Δxy / Δz / θ`) & Interactive 3D Box Annotation Layer** (`car` / `pedestrian` / `obstacle` / `grasp_target` with 1-click **JSON / KITTI** dataset export) + **2D Nav Goal**
- **Production-Grade ROS 2 & ROS 1 Dual-Stack Interoperability (Zero C / Zero ROS Install Needed)**
  - **Out-of-Core Streaming MCAP Disk Indexer + Bounded LRU Chunk Cache**: `O(1)` tail-footer/summary indexing & `O(log N)` timestamp seek over multi-GB `zstd` / `lz4` compressed MCAP bags with bounded RAM (`max_cached_chunks = 8`), plus **Dynamic ROS 2 `.msg` Schema Reflection CDR Codec**
  - **Industrial Native RTPS 2.3 / DDS UDP Listener**: FastDDS / CycloneDDS discovery (`239.255.0.1:7400 + 250*domain_id`), **`DATA_FRAG (0x16)` >64KB out-of-order multi-fragment reassembly**, and **`HEARTBEAT (0x07)` / `ACKNACK (0x06)`** reliability — plus **Zenoh REST/SSE Bridge**
  - **ROS 1 Offline & Live**: Pure-Rust **ROS 1 `.bag` v2.0** reader (uncompressed & `lz4` chunks + dynamic ROS 1 `.msg` decode) + **ROS 1 Master XML-RPC & Live TCPROS Topic Streaming Subscriber** (`requestTopic` + continuous TCP frame decode into 3D & SignalBus)
  - **Open Datasets**: Zero-copy local opener & drag-and-drop for **PCD v0.7** (`ascii` / `binary` / LZF `binary_compressed`), **PLY** (point clouds & 3DGS), **KITTI `.bin` + SE(3)**, and **TUM 6-DoF** (with Horn SE(3) alignment & ATE/RPE metrics)
- **Zero-Transcode Hardware Video, VLA/VLM & Episode Data Loop**
  - **Dual-Codec 2×2 Multi-Camera Mosaic**: Baseline JPEG (`createImageBitmap`) **and** **WebCodecs `VideoDecoder` Hardware H.264/H.265** supporting both **IDR (`key`) and P/B (`delta`)** frames with automatic SPS/PPS caching, late-joiner keyframe sync, and zero-transcode `POST /api/ingest/video` passthrough
  - 16-step **VLA Action Chunk** trajectory + VLM 2D/3D detections & language instruction overlays
  - Interactive Timeline **`[In .. Out]` Episode Slicer** exporting verified **MCAP v0 (IEEE CRC-32)** and **LeRobot JSONL**
- **PlotJuggler-Class Signal Workbench & Mainstream Dev Workflows**
  - **Real-Time Multi-Signal Oscilloscope (`PLT`)**: high-DPI multi-curve canvas, hover crosshair, safe recursive-descent math expressions (`abs(a - b)`, `sqrt(a*a + b*b)`, `diff(a)`), rolling windows, and CSV export
  - **Installable Zero-Dependency Python SDK** (`pip install ./sdk/python`): `rs.log_scalars`, `rs.log_points`, `rs.log_joints`, `rs.log_vla_overlay`, `rs.log_h264_nal`
  - **DIY Plugin Workbench**: persistent plugins in `~/.robostudio/plugins/`, 4 one-click starter templates, Docking presets, and `Cmd+K` command palette

---

## Quick Start (macOS / Ubuntu / WSL2 / Windows)

```bash
# 1. Build embedded frontend
cd studio-web && npm ci && npm run build && cd ..

# 2. Build & launch single binary (~3.8 MB)
cargo build --release --bin robostudio
./target/release/robostudio serve --bind 127.0.0.1:9000 --source slam_demo

# 3. Optional: install zero-dep Python SDK
pip install ./sdk/python
```

Open `http://127.0.0.1:9000` in any modern browser. For WSL2 networking, Jetson LAN deployment, ROS 1/2 setup, and Python SDK workflows, see [docs/CROSS_PLATFORM_AND_WORKFLOWS.md](docs/CROSS_PLATFORM_AND_WORKFLOWS.md).

### Verification
```bash
RUSTFLAGS="-D warnings" cargo test --release
cd studio-web && npm run type-check
```

---

## Clean Modular Architecture

```
robo-studio/
├── crates/
│   ├── rs-core/       # RSB1 wire, Octree LOD, CDR + dynamic .msg reflection, JPEG, H.264 + NAL passthrough,
│   │                  # MCAP v0 r/w + out-of-core LRU stream indexer, ROS 1 .bag v2.0, Binary STL, SignalBus
│   ├── rs-adapters/   # SLAM/VLA demo, MCAP replay, Native RTPS/DDS (+ dds_frag DATA_FRAG/HB/ACKNACK),
│   │                  # Zenoh bridge, ROS 1 XML-RPC/TCPROS, Foxglove WS, open datasets
│   └── rs-server/     # Layered server: http.rs, ws_hub.rs, engine.rs, routes/{core,datasets,ros,robot,workbench}.rs
├── studio-web/        # Layered Vue 3 + TS + WebGL2 SPA:
│   │                  # sdk/{wireDecoder,apiClient,binaryClient}, renderer/{urdf/,workers/,layers/},
│   │                  # plugins/{diy/,plot/,Viewport3D,MultiCamVideo,UrdfControl,SourceManager,DevInspector}
├── sdk/python/        # Installable zero-dep Python SDK (`pyproject.toml` + `robostudio_sdk.py`)
├── src-tauri/         # Optional Tauri 2.0 native desktop wrapper (.mcap/.bag/.pcd/.ply/.urdf)
└── .github/workflows/ # Cross-platform CI (`ci.yml`) & tagged multi-OS Release (`release.yml`)
```

## License

MIT — see [LICENSE](./LICENSE).
