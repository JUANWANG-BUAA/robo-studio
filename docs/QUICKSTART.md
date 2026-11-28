# RoboStudio 快速上手指南

本指南帮助你在 2 分钟内启动 RoboStudio，并快速掌握 5 套工作区预设、11 个核心面板和日常高频交互操作。

---

## 1. 四种启动入口

### 1.1 一键安装预编译二进制（无需 Rust / Node.js）
```bash
curl -fsSL https://raw.githubusercontent.com/JUANWANG-BUAA/robo-studio/main/scripts/install.sh | bash
robostudio serve --bind 127.0.0.1:9000 --source slam_demo
```
Windows 用户直接到 [GitHub Releases](https://github.com/JUANWANG-BUAA/robo-studio/releases/latest) 下载 `robostudio-windows-x86_64.exe`，双击或在 PowerShell 运行：
```powershell
.\robostudio-windows-x86_64.exe serve --bind 127.0.0.1:9000 --source slam_demo
```

### 1.2 仓库一键启动脚本（自动检查并构建）
```bash
# 本地启动并自动打开浏览器
./scripts/start.sh --open

# 在 Ubuntu / Jetson / WSL2 上供局域网其他电脑浏览器访问
./scripts/start.sh --lan --port 9000

# 一键进入 ROS 2 模式（启用 RTPS 组播发现 + 连接本机 foxglove_bridge :8765）
./scripts/start.sh --ros2 --dds-domain 0

# 启动并直接零拷贝打开本地录包或点云文件（支持 .mcap / .bag / .pcd / .ply / .bin）
./scripts/start.sh --open-file /path/to/recording.mcap --open
```

### 1.3 Makefile 快捷入口
```bash
make build      # 构建嵌入前端 + Release 单文件
make run        # 本地启动 :9000
make run-lan    # 0.0.0.0:9000 局域网启动
make run-ros2   # ROS 2 模式启动
make test       # 跑全量前端 + Rust 测试
```

### 1.4 常用命令行参数（`robostudio serve`）
```bash
robostudio serve \
  --bind 0.0.0.0:9000 \
  --source slam_demo \
  --dds-domain 0 \
  --simplecar-foxglove ws://127.0.0.1:8765 \
  --ros1-master http://127.0.0.1:11311 \
  --dataset-dir ./datasets \
  --mcap-dir ./datasets \
  --exports-dir ./exports
```

---

## 2. 顶部工作区预设与快捷键

打开 `http://127.0.0.1:9000` 后，顶栏提供 5 套开箱即用的 Docking 布局预设：

| 预设 | 适用场景 | 核心组合面板 |
|---|---|---|
| **SLAM 建图** | 激光建图、轨迹评测、回环诊断 | 实体树 + 3D 视口 + SLAM 诊断 + 信号示波器 |
| **外参标定** | LiDAR–Camera 外参微调与反投影校验 | 3D 视口 + 雷达相机投影 + 3D 外参 Gizmo |
| **实车遥控** | 在线底盘/机械臂操控与多路监控 | 3D 视口 + 多视角相机 + 遥控桥接 |
| **MCAP 审计** | ROS 2/ROS 1 录包回放、LRU 流监控、切片导出 | 数据源管理 + 3D 视口 + 时间轴切片器 |
| **开发 / VLA** | 具身智能 VLA、6-DoF IK、DIY 插件与全链路剖析 | 实体树 + 3D 视口 + 多路相机 + 示波器 + URDF + DIY + DEV |

**高频快捷键与通用操作**：
- `Cmd + K` / `Ctrl + K`：打开全局命令面板（快速切预设、开关图层、重置视角、切换面板）。
- **布局导入 / 导出 / 重置**：顶栏支持一键导出当前 Docking 布局 JSON 分享给团队成员，或点击 `重置` 恢复默认排布。
- **拖拽打开数据**：直接把 `.mcap`、`.bag`、`.pcd`、`.ply`、`.bin`、`.txt` 拖入 `SRC 数据源` 面板，或填入本机绝对路径点击零拷贝打开。

---

## 3. 3D 视口高频工具速查

- **画质与层级**：`EDL`（Eye-Dome Lighting 实时深度阴影）、`L0 / L1 / L2`（空间八叉树多级 LOD）、`3DGS`（高斯泼溅开关及 `2.4K / 25K / 100K` 密度切换）。
- **视角模式**：`自由`（轨道拖拽）、`跟车`（锁定 `base_link`）、`俯视`（BEV 鸟瞰）。
- **交互工具（互斥切换，防误触）**：
  - **`Gizmo`**（`关 → 外参 → 末端`）：`外参` 拖拽实时标定雷达外参；`末端` 拖拽每 50ms 实时触发 6-DoF DLS IK 驱动 STL 机械臂跟随目标。
  - **`导航目标`**：在地面点击并拖拽方向放置 3D 2D-Nav-Goal 航标并驱动 VLA 动作块转向。
  - **`测距`**：点击空间任意两点，实时显示 3D 虚线尺及 `Δd / Δxy / Δz / θ`。
  - **`3D 标注`**：点击地面放置 `car / pedestrian / obstacle / grasp_target` 3D 标注框，一键导出 **JSON** 或 **KITTI** 格式标注文件。

---

## 4. 底部时间轴与 Episode 切片导出

- 支持播放/暂停、倍速调节、时间轴拖拽 Seek（对 MCAP 走 `O(log N)` 磁盘 Chunk 索引跳转）。
- 拖动 `[In .. Out]` 区间把手，选择标签（`成功` / `失败` / `边缘`），点击导出即可生成通过 **IEEE 802.3 CRC-32** 校验的标准 **MCAP v0** 或 **LeRobot JSONL** 数据切片并直接下载。

---

## 5. 常见问题排查

1. **局域网/WSL2 访问不了**：请使用 `--lan`（绑定 `0.0.0.0:9000`），并确认防火墙放行 TCP `9000`；WSL2 如需跨机 ROS 2 DDS 组播发现，建议在 `%USERPROFILE%\.wslconfig` 开启 `networkingMode=mirrored`。
2. **ROS 2 节点无法发现**：确认 `--dds-domain` 与节点环境变量 `ROS_DOMAIN_ID` 一致；RoboStudio 已默认启用 `SO_REUSEADDR`/`SO_REUSEPORT`，可与本机 FastDDS / CycloneDDS 同时运行。
3. **Ubuntu 磁盘空间不足时快速试用**：可直接将输出目录指到内存盘，例如 `--exports-dir /dev/shm/exports --plugins-dir /dev/shm/plugins`。
