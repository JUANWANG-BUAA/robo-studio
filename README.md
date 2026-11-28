# RoboStudio

[![Cross-Platform CI](https://github.com/JUANWANG-BUAA/robo-studio/actions/workflows/ci.yml/badge.svg)](https://github.com/JUANWANG-BUAA/robo-studio/actions/workflows/ci.yml)
[![Multi-Platform Release](https://github.com/JUANWANG-BUAA/robo-studio/actions/workflows/release.yml/badge.svg)](https://github.com/JUANWANG-BUAA/robo-studio/releases)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

**高性能、全跨平台、插件化全栈机器人开发与可视化工作台（SLAM · ROS 1 / ROS 2 · VLA / VLM · 3DGS）**

基于 **Rust + WebGL2 (Three.js + Web Workers + WebCodecs) + Vue 3 + TypeScript** 构建，编译为单个 **~4 MB 零依赖二进制文件**（内嵌完整 Web 工作台，另附零依赖 Python SDK 与 Tauri 2.0 桌面壳），原生支持 **macOS / Ubuntu / Jetson ARM64 / WSL2 / Windows**。

---

## 30 秒快速启动（使用入口）

### 方式 1：直接下载预编译单文件（推荐，零编译）
- **Linux x86_64 / macOS ARM64 一键安装**：
  ```bash
  curl -fsSL https://raw.githubusercontent.com/JUANWANG-BUAA/robo-studio/main/scripts/install.sh | bash
  robostudio serve --bind 127.0.0.1:9000 --source slam_demo
  ```
- **Windows / 全部平台手动下载**：前往 [GitHub Releases](https://github.com/JUANWANG-BUAA/robo-studio/releases/latest) 下载 `robostudio-windows-x86_64.exe` / `robostudio-linux-x86_64` / `robostudio-macos-arm64` 及 Python SDK `.whl`。

### 方式 2：源码一键启动脚本
```bash
# macOS / Ubuntu / Jetson / WSL2
./scripts/start.sh --open                   # 本地启动并自动打开浏览器 (:9000)
./scripts/start.sh --lan --port 9000        # 局域网 / Jetson / WSL2 访问 (0.0.0.0:9000)
./scripts/start.sh --ros2 --dds-domain 0    # ROS 2 模式（RTPS 发现 + foxglove_bridge :8765）
./scripts/start.sh --open-file ./data.mcap  # 启动并零拷贝直开本地 .mcap/.bag/.pcd/.ply

# Windows PowerShell
.\scripts\start.ps1 -Open
.\scripts\start.ps1 -Lan -Port 9000
```

### 方式 3：Makefile 开发者入口
```bash
make help        # 查看全部开发命令
make build       # 构建前端 SPA + Rust 单体二进制
make run         # 本地启动 (:9000)
make run-ros2    # ROS 2 模式启动
make test        # 运行全量前端类型检查 + 63 项 Rust 测试
make sdk         # 安装零依赖 Python SDK (robostudio)
```

浏览器打开 **http://127.0.0.1:9000**（局域网/Jetson/Ubuntu VM 打开 `http://<ip>:9000`）。

---

## 核心能力全景

| 领域 | 关键能力 |
|---|---|
| **120 FPS WebGL2 3D 视口** | Two-Pass **EDL 实时深度阴影** · **200 万点 GPU VBO** · **3 级空间八叉树 LOD**（200 万点 0.14s 入库） · **50 万级 Worker 计数排序 3DGS（含一阶 SH 光照）** |
| **交互式机器人工具** | **URDF 真实 3D 网格加载**（STL / OBJ / DAE / GLB + `package://` + 9 个内置高细节 STL） · **MoveIt 风格 6-DoF 解析雅可比 DLS 逆运动学**（3D Gizmo 拖拽实测 `< 0.3 mm` 收敛） · **3D 空间测距尺**（`Δd/Δxy/Δz/θ`） · **3D 标注框（一键导出 JSON / KITTI）** · **2D Nav Goal** |
| **ROS 2 原生互操作** | **原生 OMG RTPS 2.3 / DDS 组播发现**（`SO_REUSEPORT` 与 FastDDS / CycloneDDS 共存 + `DATA_FRAG` >64KB 乱序重组 + `HEARTBEAT/ACKNACK`） · **官方 `foxglove_bridge` v3.6 CDR 实时流** · **Zenoh 桥** · **MCAP v0 磁盘惰性索引 + 有界 LRU 缓存**（支持 `zstd`/`lz4` 真 `ros2 bag` 与动态 `.msg` CDR 反射） |
| **ROS 1 原生双栖** | 纯 Rust **ROS 1 `.bag` v2.0** 解析（含 `lz4` Chunk + 动态 `.msg`） · **ROS 1 Master XML-RPC + 实时 TCPROS 话题持续流式订阅** |
| **多视角视频 / VLA / 数据闭环** | 2×2 **多相机 JPEG / WebCodecs H.264-H.265（IDR+P 帧）硬件解码** + `POST /api/ingest/video` 零转码透传 · 16 步 **VLA 动作块** + VLM 2D/3D 检测 · 时间轴 **`[In..Out]` Episode 切片**（导出 CRC-32 校验 MCAP v0 / LeRobot JSONL） |
| **示波器与二次开发生态** | **PlotJuggler 级实时多信号示波器（`PLT`）**（支持安全数学公式派生 `abs(a-b)` / `diff(a)` 与 CSV 导出） · **零依赖 Python 推流 SDK**（`robostudio`） · **持久化 DIY 热插拔工坊**（`~/.robostudio/plugins/` + 4 套一键模板） · `Cmd+K` 全局命令面板 |

---

## 文档导航

- **[快速上手与界面使用指南 (`docs/QUICKSTART.md`)](./docs/QUICKSTART.md)** — 安装方式、5 套工作区预设、11 大内置面板与快捷键说明
- **[实战开发与 API 手册 (`docs/DEVELOPER_GUIDE.md`)](./docs/DEVELOPER_GUIDE.md)** — ROS 2 Jazzy/Humble 实机联调、ROS 1 接入、Python SDK 推流（含 [jazzy_robot_dev_node.py](./sdk/python/examples/jazzy_robot_dev_node.py)）、DIY 插件编写与完整 REST API 清单
- **[系统架构与二进制协议 (`docs/ARCHITECTURE.md`)](./docs/ARCHITECTURE.md)** — 解耦后的 Rust/Web 模块边界、`RSB1` 二进制线协议（`0x01..0x0A`）与扩展点
- **[全跨平台与 WSL2/Jetson 部署指南 (`docs/CROSS_PLATFORM_AND_WORKFLOWS.md`)](./docs/CROSS_PLATFORM_AND_WORKFLOWS.md)** — macOS / Ubuntu / WSL2 镜像网络 / Windows 环境配置

---

## 工程结构

```text
robo-studio/
├── crates/
│   ├── rs-core/          # RSB1 协议、Octree LOD、CDR/动态反射、6-DoF DLS IK、JPEG/H.264 NAL、
│   │                     # MCAP v0 读写 & 磁盘 LRU 流式索引、ROS 1 .bag v2.0、STL 网格、SignalBus
│   ├── rs-adapters/      # slam_demo/、open_dataset/、ros1_bridge/、dds_rtps + dds_frag、
│   │                     # foxglove_ws (JSON+CDR)、mcap_source、zenoh_bridge
│   └── rs-server/        # 分层服务：http.rs、ws_hub.rs、engine.rs、routes/{core,datasets,ros,robot,workbench}.rs
├── studio-web/           # Vue 3 + TS + WebGL2 SPA（sdk/{wireDecoder,apiClient,binaryClient}、
│                         # renderer/{urdf/,workers/,layers/}、plugins/{diy/,plot/,sources/,...}）
├── sdk/python/           # 可 pip 安装的零依赖 Python SDK（robostudio）与 ROS 2 Jazzy 实战范例
├── scripts/              # 一键入口：start.sh / start.ps1 / install.sh
├── docs/                 # 快速上手、架构设计、开发手册与跨平台部署文档
├── src-tauri/            # 可选 Tauri 2.0 原生桌面壳（.mcap/.bag/.pcd/.ply/.urdf 文件关联）
├── Makefile              # 开发者常用命令入口
└── .github/workflows/    # 三平台 CI (ci.yml) 与标签自动发版 (release.yml)
```

## License

MIT — 详见 [LICENSE](./LICENSE)。
