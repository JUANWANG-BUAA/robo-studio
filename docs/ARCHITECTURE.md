# RoboStudio 系统架构与协议设计

RoboStudio 采用 **“Rust 零依赖内核 + 单一二进制线协议 (`RSB1`) + 模块化 WebGL2 前端”** 三层解耦架构，最终内嵌编译为单个 `~4 MB` 可执行文件。

---

## 1. 整体数据流

```mermaid
flowchart LR
  subgraph Sources["数据源层 (rs-adapters)"]
    S1["ROS 2 RTPS 2.3 / DDS<br/>(SPDP/SEDP + DATA_FRAG)"]
    S2["ROS 2 foxglove_bridge<br/>(JSON + CDR)"]
    S3["ROS 2 Zenoh Bridge"]
    S4["ROS 1 Master XML-RPC<br/>+ Live TCPROS"]
    S5["Out-of-Core MCAP LRU<br/>+ ROS 1 .bag + PCD/PLY/KITTI/TUM"]
    S6["Python SDK / HTTP Push<br/>(/api/ingest/*)"]
  end

  subgraph Core["内核层 (rs-core + rs-server)"]
    E["engine.rs 20Hz Runtime"]
    ST["StudioStore<br/>VoxelMap + Octree + SignalBus + EpisodeRing"]
    IK["6-DoF DLS IK<br/>(ik.rs)"]
    WS["ws_hub.rs<br/>RSB1 Binary Broadcast"]
    REST["routes/{core,datasets,ros,robot,workbench}"]
  end

  subgraph Web["WebGL2 前端 (studio-web)"]
    WD["wireDecoder.ts (RSB1)"]
    AC["apiClient.ts (REST)"]
    ENG["StudioSceneEngine<br/>EDL 2M VBO + 500K 3DGS Worker<br/>+ URDF STL/GLB + Gizmo + Measure"]
    PAN["Docking 工作台<br/>PLT 示波器 / 4-Cam WebCodecs / DIY / DEV"]
  end

  Sources --> E --> ST
  E --> WS --> WD --> ENG
  WD --> PAN
  PAN --> AC --> REST --> ST
  REST --> IK --> WS
```

---

## 2. Rust Workspace 模块边界

所有核心模块均为纯 Rust 跨平台实现（零 C 依赖、零 `tokio`、零 `std::os::unix` 硬编码）：

### `crates/rs-core`（纯算法与协议层，无网络 I/O）
- **`wire.rs` / `ws_codec.rs`**：`RSB1` 小端二进制线协议（`0x01..0x0A`）与纯 std RFC 6455 WebSocket 编解码。
- **`voxel.rs` / `octree.rs`**：增量体素去重地图 + 3 级空间八叉树 LOD 金字塔（`0.60m / 0.25m / 0.08m`，200 万点 ~0.14s 入库）。
- **`cdr.rs` / `cdr_dynamic.rs`**：OMG CDR LE/BE 编解码；内置 6 类高频 3D 传感器快路径，并支持解析任意 ROS 2 `.msg` / `ros2msg` 多段 Schema 动态反射解码。
- **`mcap_reader.rs` / `mcap_writer.rs` / `mcap_stream/`**：符合 MCAP v0 规范（8 字节 `u64` Chunk 长度、IEEE 802.3 CRC-32），支持 `zstd`（`ruzstd`）与 `lz4`（`lz4_flex`）及磁盘尾部索引 + 有界 LRU Chunk 缓存。
- **`rosbag1.rs`**：纯 Rust ROS 1 `#ROSBAG V2.0` 读取器（无压缩 & `lz4` Chunk、`LaserScan`/`Odometry`/自定义 `.msg`）。
- **`jpeg.rs` / `h264.rs` / `h264_nal.rs`**：纯 Rust Baseline DCT JPEG 编码器、ITU-T H.264 Baseline Annex-B 编码器，以及零转码 H.264/H.265 NAL 拆分、SPS/PPS 缓存与 `avc1.XXYYZZ` 识别。
- **`ik.rs`**：SO-101 6-DoF 解析 3×5 雅可比 + Levenberg–Marquardt 阻尼最小二乘（DLS）逆运动学求解器 + Yoshikawa 可操作度。
- **`stl_mesh.rs` / `dataset.rs` / `slam.rs` / `tf.rs` / `signals.rs`**：9 个程序化 Binary STL 网格、PCD(LZF)/PLY(3DGS)/KITTI/TUM 解析、Horn SE(3) 对齐与 ATE/RPE、TF 树、256×1000 环形标量总线 `SignalBus`。

### `crates/rs-adapters`（数据源适配层，统一实现 `DataSourceAdapter`）
- **`slam_demo/`**：拆分为 `mod.rs` / `world_gen.rs` / `sensors.rs` / `vla_arm.rs`。
- **`open_dataset/`**：拆分为 `mod.rs` / `pointcloud.rs` / `trajectory.rs` / `rosbag.rs`。
- **`dds_rtps.rs` + `dds_frag/`**：纯 std OMG RTPS 2.3 监听（`socket2` `SO_REUSEADDR`/`SO_REUSEPORT`）、SPDP/SEDP、>64KB `DATA_FRAG (0x16)` 乱序重组与 `HEARTBEAT/ACKNACK`。
- **`foxglove_ws.rs`**：兼容 `foxglove.sdk.v1` 与 `foxglove.websocket.v1`，同时支持 Foxglove JSON 与官方 ROS 2 `foxglove_bridge` CDR 通道。
- **`ros1_bridge/`**：拆分为 `mod.rs` / `xmlrpc.rs` / `tcpros.rs`（XML-RPC 节点发现 + `requestTopic` + 实时 TCPROS 长连接帧解码）。
- **`mcap_source.rs` / `zenoh_bridge.rs` / `simplecar_http.rs`**。

### `crates/rs-server`（分层 HTTP/WS 服务层，零巨型单体）
- **`http.rs`**：纯 HTTP/1.1 请求解析、响应编码、MIME 与内嵌 SPA 静态文件服务。
- **`ws_hub.rs`**：WebSocket 升级、客户端注册表、广播扇出与快照重放（Rehydrate）。
- **`engine.rs`**：`AppState` 生命周期、20Hz 调度主循环、事件归集与 TCP 监听。
- **`routes/{mod,core,datasets,ros,robot,workbench}.rs`**：声明式路由与 5 个职责单一的领域路由模块。
- **`api.rs`**：精简公共门面（~109 行）。

---

## 3. `RSB1` 二进制 WebSocket 线协议（`/ws/bin`）

每帧以固定 20 字节小端帧头开头：`magic[0..4] = "RSB1"`、`msg_type[4]: u8`、`reserved[5..8]`、`timestamp_ns[8..16]: u64 LE`、`seq[16..20]: u32 LE`。

| `msg_type` | 名称 | 载荷格式 |
|---|---|---|
| `0x01` | `VoxelChunkDelta` | `count: u32`, `voxel_mm: u16`, `flags: u8` (`bit0=reset`), `pad: u8`, `count × [x,y,z,i] f32` |
| `0x02` | `LiveScanPoints` | `count: u32`, `frame_mode: u8`, `pad[3]`, `count × [x,y,z,i] f32` |
| `0x03` | `TfBatch` | UTF-8 JSON (`TfBatchPayload`) |
| `0x04` | `PoseGraph` | UTF-8 JSON (`PoseGraph` nodes / edges / gt_path / ATE-RPE stats) |
| `0x05` | `CameraRgb24` | `w: u32`, `h: u32`, `frame_seq: u32`, RGB24 bytes |
| `0x06` | `TelemetryTimeline` | UTF-8 JSON (`TelemetryTimelinePayload`) |
| `0x07` | `VlaVlmOverlay` | UTF-8 JSON (`prompt`, `action_chunk`, `detections_2d`, `bboxes_3d`) |
| `0x08` | `CompressedVideoFrame` | `cam_id: u8`, `codec_byte: u8` (`low4: 0=JPEG,1=H264,2=H265; bit7: 1=delta`), `raw_kb: u16`, `w/h/frame_seq: u32`, bitstream bytes |
| `0x09` | `JointStates` | UTF-8 JSON (`JointStatesPayload`: names / positions / velocities / efforts / ee_target / nav_goal) |
| `0x0A` | `GaussianSplatBatch` | `count: u32`, `flags: u8` (`bit0=reset`), `pad[3]`, `count × 14 f32` (56B/splat) |

---

## 4. 前端模块化架构（`studio-web/src/`）

- **SDK 分层**：`sdk/wireDecoder.ts`（纯 DataView 无状态解码）· `sdk/apiClient.ts`（纯 REST 客户端）· `sdk/binaryClient.ts`（WS 生命周期与响应式状态门面）。
- **WebGL2 渲染引擎**：`renderer/StudioSceneEngine.ts` + `edlShader.ts` + `VoxelPointCloudGpu.ts`（200 万点 VBO）+ `workers/splatSortWorker.ts`（Web Worker 16-bit 计数排序）+ `urdf/{builtinModels.ts,meshLoader.ts}` + 11 个解耦 `SceneLayerPlugin`（含 `GaussianSplatLayer`、`UrdfModelLayer`、`MeasureAnnotateLayer`、`VlaOverlayLayer`、`NavGoalLayer` 等）。
- **插件化面板**：`plugins/sources/*`、`plugins/diy/*`、`plugins/plot/*`、`Viewport3DPanel.vue`、`MultiCamVideoPanel.vue`、`UrdfControlPanel.vue`、`DevInspectorPanel.vue` 等，全部通过 `sdk/registry.ts` 注册并支持用户持久化 DIY 插件动态挂载。
