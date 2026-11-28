# RoboStudio Cross-Platform & Mainstream Workflow Guide

RoboStudio compiles to a single, zero-dependency Rust binary with an embedded WebGL2 SPA, running identically on **macOS (Apple Silicon / Intel)**, **Ubuntu / Debian / Jetson (ARM64 / x86_64)**, **WSL2**, and **Windows 10/11**.

---

## 1. Platform Setup

### macOS (Apple Silicon / Intel)
```bash
cd studio-web && npm ci && npm run build && cd ..
cargo build --release
./target/release/robostudio serve --bind 127.0.0.1:9000 --source slam_demo
```

### Ubuntu / Jetson (x86_64 & ARM64)
```bash
./target/release/robostudio serve --bind 0.0.0.0:9000 --source slam_demo
# Open http://<jetson-ip>:9000 from any laptop, Mac, or tablet browser at 120 FPS.
```

### WSL2 (Windows Subsystem for Linux)
1. Bind to `0.0.0.0:9000` inside WSL2 so Windows Edge/Chrome accesses `http://localhost:9000` transparently:
   ```bash
   ./target/release/robostudio serve --bind 0.0.0.0:9000 --source slam_demo
   ```
2. For native ROS 2 DDS multicast discovery (`239.255.0.1:7400`) across Windows/LAN in WSL2, enable `networkingMode=mirrored` in `%USERPROFILE%\.wslconfig` (Windows 11 22H2+):
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```

### Windows Native
```powershell
cd studio-web; npm ci; npm run build; cd ..
cargo build --release
.\target\release\robostudio.exe serve --bind 127.0.0.1:9000 --source slam_demo
```

---

## 2. Mainstream Robotics & AI Workflows

### ROS 2 (Humble / Jazzy / Iron)
- **Zero-Bridge Native Discovery (RTPS/DDS)**: Open the **数据源** panel → **原生 ROS 2 DDS / RTPS** → set `ROS_DOMAIN_ID` (default `0`). RoboStudio listens on standard OMG RTPS 2.3 UDP multicast (`239.255.0.1:7400 + 250 * domain_id`) to discover FastDDS / CycloneDDS participants & topics directly.
- **Zenoh Bridge**: Point **ROS 2 / Zenoh** to `http://<robot-ip>:8000` (from `zenoh-bridge-ros2dds --rest-http-port 8000`) for bidirectional `/cmd_vel`, `/goal_pose`, and topic streaming.
- **Offline `ros2 bag` (`.mcap`)**: Drop or zero-copy open (`POST /api/datasets/open_path`) any `zstd` / `lz4` compressed ROS 2 MCAP bag — built-in fast-path for 3D sensors + dynamic `.msg` CDR reflection for arbitrary custom messages.

### ROS 1 (Melodic / Noetic)
- **Live ROS 1 Master Bridge**: Point the **原生 ROS 1 Master / TCPROS** card to `http://<robot-ip>:11311` (`ROS_MASTER_URI`). RoboStudio queries XML-RPC `getSystemState` / `getTopicTypes` directly with zero `rospy` or `roscpp` dependencies and establishes TCPROS connections.
- **Offline `.bag` v2.0**: Open legacy ROS 1 `.bag` v2.0 files directly on macOS / Windows / WSL / Ubuntu without installing ROS 1.

### PyTorch / LeRobot / Isaac Lab / MuJoCo (Python SDK)
Drop [sdk/python/robostudio_sdk.py](../sdk/python/robostudio_sdk.py) into any training or eval script:
```python
from robostudio_sdk import RoboStudioClient

rs = RoboStudioClient("http://127.0.0.1:9000")
rs.log_scalars({"train/loss": 0.031, "eval/ate_rmse": 0.048})
rs.log_points(xyz_intensity_points, reset=True)
rs.log_joints({"shoulder_pan": 0.3, "elbow_flex": 0.9})
```
Use the Timeline `[In .. Out]` Episode Slicer to export curated episodes directly into **MCAP v0 (CRC-32 verified)** or **LeRobot JSONL** datasets.
