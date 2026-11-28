# RoboStudio 实战开发与 API 手册

本手册面向正在开发 **SLAM / ROS 2 / ROS 1 / VLA / 机械臂控制** 的机器人工程师，介绍如何将 RoboStudio 嵌入日常研发与真机调试闭环。

---

## 1. ROS 2（Jazzy / Humble / Iron）实战联调

### 1.1 原生零桥 RTPS 发现（免装任何桥接节点）
在 Ubuntu / Jetson 上直接启动 RoboStudio（与你的 ROS 2 节点使用相同的 `ROS_DOMAIN_ID`）：
```bash
./scripts/start.sh --lan --dds-domain "${ROS_DOMAIN_ID:-0}"
```
RoboStudio 默认在 `0.0.0.0:7400 + 250*domain_id` 以 `SO_REUSEADDR + SO_REUSEPORT` 加入 `239.255.0.1` 组播组，可与本机 **eProsima FastDDS** 和 **Eclipse CycloneDDS** 无冲突共存，并在 `SRC 数据源 → 原生 ROS 2 DDS / RTPS` 实时展示发现的节点、话题、分片重组（`DATA_FRAG`）和动态 CDR 解码结果。

### 1.2 连接官方 `ros-<distro>-foxglove-bridge` 实时 3D 可视化
```bash
# 终端 1（Ubuntu / Jetson）：启动官方 ROS 2 foxglove_bridge
source /opt/ros/jazzy/setup.bash
ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765

# 终端 2（Ubuntu / Jetson）：以 ROS 2 模式启动 RoboStudio
./scripts/start.sh --ros2 --port 9000
```
RoboStudio 会自动通过 `foxglove.sdk.v1` 订阅所有 `PointCloud2`、`LaserScan`、`Odometry`、`TFMessage`、`JointState` 和 `CompressedImage` 的 CDR 通道，然后在你的 Mac / Windows 浏览器中打开 `http://<ubuntu-ip>:9000` 即可 120 FPS 实时查看。

### 1.3 录制与回放真实 `ros2 bag` MCAP（含 `zstd_fast`）
```bash
# 录制 ROS 2 Jazzy zstd 压缩 MCAP 包
ros2 bag record -s mcap --storage-preset-profile zstd_fast -o ./my_bag \
  /lidar/points /odom /tf /joint_states /robot/cmd_vel

# 方式 A：命令行直接打开
./scripts/start.sh --open-file ./my_bag/my_bag_0.mcap --open

# 方式 B：在网页 SRC 数据源粘贴路径零拷贝打开，并在 MCAP LRU 卡片查看缓存命中率
```
所有非标准快路径的话题（例如 `geometry_msgs/msg/TwistStamped` 或你自己的自定义 `.msg`）会自动触发动态 CDR 反射解码，其嵌套数值字段直接出现在 `PLT 信号示波器` 中。

---

## 2. ROS 1（Melodic / Noetic）双栖联调

- **在线 Master + TCPROS 订阅**：在 `SRC 数据源 → 原生 ROS 1 Master / .bag v2.0` 填入 `ROS_MASTER_URI`（默认 `http://127.0.0.1:11311`）点击 **连接 ROS 1 Master**，即可免装 `rospy/roscpp` 发现全部节点与话题，并点击每个话题右侧 **订阅 TCPROS** 建立真实 TCP 持续流。
- **离线 `.bag` v2.0**：直接拖入或通过 `open_path` 打开传统 `.bag` 文件（支持无压缩与 `lz4` Chunk）。

---

## 3. 使用零依赖 Python SDK 进行算法开发

### 安装 SDK
```bash
pip install ./sdk/python
# 或从 GitHub Release 安装：pip install robostudio-*.whl
```

### 嵌入 PyTorch / LeRobot / Isaac Lab / MuJoCo / `rclpy`
完整 ROS 2 Jazzy 实战示例见 [sdk/python/examples/jazzy_robot_dev_node.py](../sdk/python/examples/jazzy_robot_dev_node.py)。最小集成只需 5 行：

```python
from robostudio import RoboStudioClient

rs = RoboStudioClient("http://127.0.0.1:9000")

# 1. 实时推流任意标量曲线到 PLT 示波器（loss / PID 误差 / 延迟 / 温度）
rs.log_scalars({"ctrl/pos_err_m": 0.14, "ctrl/v_cmd": 0.85, "policy/loss": 0.032})

# 2. 推流 3D 点云（支持 [x,y,z] 或 [x,y,z,intensity]）
rs.log_points([[1.2, 0.3, 0.5, 0.9], [1.4, -0.2, 0.8, 0.7]], reset=False)

# 3. 更新 URDF 关节或实时调用 6-DoF IK
rs.log_joints({"shoulder_pan": 0.3, "shoulder_lift": -0.25, "elbow_flex": 0.9})

# 4. 零转码透传硬件编码 H.264/H.265 Annex-B NAL 到浏览器 WebCodecs
# rs.log_h264_nal(annexb_bytes, cam_id=0, width=1920, height=1080, codec="h264")
```

---

## 4. 编写持久化 DIY 插件

在网页中打开 `DIY · DIY / VLA 工坊`：
1. 可直接点击 **快速模板库**（3D 电子安全围栏、健康 KPI 卡片、一键急停 & 归零、Python SDK 推流器）一键载入并修改；
2. 点击 **持久化保存** 后，插件自动写入 `~/.robostudio/plugins/<id>.json`，下次刷新浏览器自动加载挂载；
3. 支持导出 `.robo-plugin.json` 与团队共享。

---

## 5. 核心 REST API 速查表

| 领域 | 方法与路径 | 说明 |
|---|---|---|
| **基础与数据源** | `GET /api/health` · `GET /api/sources` · `POST /api/sources/select` | 服务状态、列出/切换数据源 |
| **数据与流式缓存** | `POST /api/datasets/open_path` · `POST /api/datasets/upload` · `GET /api/datasets/stream_stats` | 零拷贝直开/上传数据集、MCAP 磁盘 LRU 缓存统计 |
| **切片与导出** | `POST /api/episodes/slice` · `GET /api/exports` · `GET /api/exports/<file>` | `[In..Out]` 导出 MCAP v0 / LeRobot JSONL |
| **ROS 2 协议栈** | `GET /api/ros2/dds/status` · `POST /api/ros2/dds/configure` · `POST /api/ros2/dds/inject_frag_demo` · `POST /api/ros2/cdr/decode` | RTPS/DDS 状态配置、`DATA_FRAG` 测试、动态 `.msg` CDR 编解码 |
| **ROS 1 协议栈** | `GET /api/ros1/status` · `POST /api/ros1/connect` · `POST /api/ros1/subscribe` · `POST /api/ros1/demo_bag` | Master 发现、实时 TCPROS 订阅、`.bag` v2.0 演示 |
| **机器人与 3D** | `GET/POST /api/robot/joints` · `POST /api/robot/ik` · `POST /api/nav/goal` · `POST /api/octree/lod` · `POST /api/3dgs/density` · `POST /api/video/codec` | 关节控制、6-DoF DLS IK、导航目标、八叉树 LOD、3DGS 密度、JPEG/H.264 切换 |
| **URDF 网格资产** | `GET /api/urdf/assets` · `GET /api/urdf/assets/<path>` · `POST /api/urdf/assets/upload?path=...` | 内置与自定义 STL/OBJ/DAE/GLB 网格托管 |
| **推流与工作台** | `GET /api/signals` · `POST /api/ingest/{scalars,points,vla,video}` · `GET/POST/DELETE /api/plugins/diy` | 标量总线、SDK 实时推流、DIY 插件持久化 CRUD |
