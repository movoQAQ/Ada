# Ada 定位系统融合设计文档（Adaptive-LIO + T-DT Backend 原生原子协议方案）

> 工作区路径：`d:\Robomaster\Ada`
> 本文档定义将最新版 **Adaptive-LIO**（基线提交 `3ff5772`）与 **T-DT Backend**（基线提交 `76e1263`，并合入 Jazzy 兼容与 Mid-360 大闭环修复）深度融合的完整定位系统架构、数学契约、原子通信协议、去 Legacy 化改造与工程验收规范。

---

## 目录

- [第 1 章：设计目标与总体架构](#第-1-章设计目标与总体架构)
- [第 2 章：坐标系、REP-105 TF 树与外参/协方差数学契约](#第-2-章坐标系rep-105-tf-树与外参协方差数学契约)
- [第 3 章：原子接口协议契约 (`localization_interfaces`)](#第-3-章原子接口协议契约-localization_interfaces)
- [第 4 章：Adaptive-LIO 前端原子化与 18 状态 ESKF 精确暖/冷重置设计](#第-4-章adaptive-lio-前端原子化与-18-状态-eskf-精确暖冷重置设计)
- [第 5 章：前后端协同状态机与故障恢复策略](#第-5-章前后端协同状态机与故障恢复策略)
- [第 6 章：T-DT Backend 去 Legacy 化改造与 Mid-360/Jazzy 增强](#第-6-章t-dt-backend-去-legacy-化改造与-mid-360jazzy-增强)
- [第 7 章：驱动集成与统一 Bringup 编排](#第-7-章驱动集成与统一-bringup-编排)
- [第 8 章：默认配置与关键调参指南](#第-8-章默认配置与关键调参指南)
- [第 9 章：构建、测试与实车验收方案](#第-9-章构建测试与实车验收方案)

---

## 第 1 章：设计目标与总体架构

### 1.1 为什么彻底放弃 Legacy 机制

此前基于 `ada-localization` 的早期集成采用 `common.frontend: legacy` 与 `output.legacy.*` 兼容路径，在实车部署和长时间运行中存在 5 类结构性缺陷：

1. **缺乏会话与代次身份（Session & Epoch）**：Legacy 模式下后端无法识别前端是否经历了进程重启、冷重置或代次切换，若前端重连或重播数据时直接覆盖旧 `odom` 原点，后端因子图与局部窗口会混入跨越不同原点的误约束。
2. **异源时间同步风险（`message_filters::ApproximateTime`）**：旧链路将里程计与点云拆分为 `/odom/lidar` 和 `/livox/scan` 两条独立 ROS 话题再由后端近似时间匹配；在高帧率抖动或队列丢包时存在错帧匹配或隐式裁剪丢点的风险，且难以保证二者严格共享同一滤波器后验快照。
3. **点云被动裁剪损失全局几何信息**：旧路径复用 `/livox/scan`（经过导航用 Z 轴裁剪和车体裁剪）会导致 Scan Context 描述子失去顶部高度信息，并引入与机器人绝对高度相关的特征漂移。
4. **无原子暖/冷重置协议**：运行期一旦出现 IMU 断档、时间跳变或激光失锁，旧方案只能人为杀死并重启前后端双进程，无法在运动中通过重力保持暖重置无缝接续 `T_map_odom`。
5. **TF 树冲突与旧话题冗余**：`output.legacy.publish_tf` 会额外发布 `map -> base_link` 与 `odom -> base_link`（或 `imu -> base_link`）形成多父节点 TF 冲突；`/tdt_lio_pose`、`/tdt_lio_twist`、`/LAM_danger_situation` 等兼容输出亦增加下游耦合负担。

**本融合方案（`Ada` 工作区）坚持以下原则**：
- **前端保留最新版 Adaptive-LIO 全部核心能力**：完整保留 IMU 质量门控（`ImuQualityGate`）、静止重力对齐初始化（`StaticIMUInit`）、`IMU_DESKEW_END` 分段去畸变、局部体素地图与 Ceres 点面优化、几何退化诊断、辅助雷达同步裁剪/发布隔离、采样性能优化以及 `ImuOdomPredictor` 高频预测重放。
- **彻底去除所有 Legacy 代码与配置**：后端移除 `common.frontend: legacy`、`message_filters::ApproximateTime`、`publisher_legacy.cpp`、`output.legacy.*` 全部配置与代码路径，仅保留唯一原生原子协议接口。
- **REP-105 单父 TF 树与全生命周期自治**：`map -> odom -> imu -> base_link` 严格单父树；启动期故障同代次自愈，运行期中断由后端下发 `ResetFrontend` 自动协调换代，主动重置在连续惯性流支撑下执行 18 维 ESKF 精确暖重置。

### 1.2 总体融合架构图

```mermaid
flowchart LR
    subgraph Driver["驱动层 livox_ros_driver2"]
        Lidar["Mid-360 / 辅助雷达<br/>CustomMsg / PointCloud2"]
        ImuRaw["内置 IMU<br/>sensor_msgs/Imu"]
    end

    subgraph Frontend["前端节点 adaptive_lio_node"]
        Gate["ImuQualityGate + StartupImuWindow<br/>质量门控 / 孤立时间恢复"]
        Init["StaticIMUInit<br/>重力对齐初始化 g=(0,0,-g)"]
        LIO["lidarodom_m (18-DoF ESKF + Ceres)<br/>IMU_DESKEW_END / 体素地图 / 几何诊断"]
        Pred["ImuOdomPredictor (ImuOdomOutput)<br/>50Hz+ 实时重放 / 真实 Twist"]
        Warm["warm_reset + ResetTransactionCache<br/>18维精确暖重置 / 冷重置"]
    end

    subgraph Protocol["原子协议 localization_interfaces"]
        FrameTopic["/frontend/frame<br/>(FrontendFrame: 后验+未裁剪局部点云)"]
        PredTopic["/frontend/odometry<br/>(FrontendOdometry: 高频预测+身份)"]
        SessTopic["/frontend/session<br/>(FrontendSession: TransientLocal)"]
        ResetSrv["/adaptive_lio/reset_internal<br/>(ResetFrontend.srv)"]
    end

    subgraph Backend["后端节点 backend_node"]
        Conn["FrontendConnection + FrontendSession<br/>身份准入 / 代次屏障 / 幂等重试"]
        Match["TrackingMatcher + RecoveryMatcher<br/>DCReg Schur 补白化 + ScanContext/G-PROBE"]
        Graph["PoseGraph (GTSAM 4.2 Fixed-Lag)<br/>里程计 + 先验图 + Loop(Place-Seed/PCM) + UWB"]
        SM["5状态机<br/>INITIALIZING / NORMAL / OBS_DEGRADED / SUSPECT / LOST"]
        Pub["Publisher<br/>严格身份复核输出"]
    end

    subgraph Consumers["下游导航与决策"]
        OutOdom["/localization/odometry<br/>(nav_msgs/Odometry, map->imu)"]
        OutPose["/backend_node/localization_pose<br/>(PoseWithCovarianceStamped, map->base_link)"]
        OutState["/backend_node/localization_state<br/>(String 状态与代次)"]
        OutCloud["/localization/lio_world_cloud<br/>(PointCloud2, map系)"]
        TF["TF2: map -> odom -> imu -> base_link"]
    end

    Lidar --> LIO
    ImuRaw --> Gate
    Gate --> Init
    Init --> LIO
    Gate --> Pred
    LIO -->|LioStateUpdate| Pred
    LIO -->|未裁剪帧末局部点云+后验| FrameTopic
    Pred -->|高频预测| PredTopic
    Warm <-->|状态切换| LIO
    Warm --> SessTopic
    Warm <--> ResetSrv

    FrameTopic --> Conn
    PredTopic --> Conn
    SessTopic --> Conn
    ResetSrv <--> Conn
    Conn --> Match
    Conn --> Graph
    Match --> Graph
    Graph --> SM
    SM --> Pub
    Pub --> OutOdom
    Pub --> OutPose
    Pub --> OutState
    Pub --> OutCloud
    Pub --> TF
    Pred -->|odom -> imu -> base_link| TF
```

### 1.3 工作区包结构与依赖 DAG

```text
d:\Robomaster\Ada\
├── cmake/Warnings.cmake                 # 统一编译告警策略 (-Wall -Wextra -Wpedantic -Werror)
├── config/
│   ├── adaptive_lio.yaml                # 前端默认 Mid-360 配置
│   ├── backend.yaml                     # 纯原子协议后端默认配置
│   └── backend_mapping_mid360.yaml      # Mid-360 大闭环建图配置 (extends: backend.yaml)
├── docs/design.md                       # 本文档
├── scripts/build.sh                     # Linux 构建与测试脚本
├── README.md
└── src/
    ├── localization_interfaces/         # 原子消息、重置服务及 ResetTransactionCache
    ├── livox_ros_driver2/               # 内置 Livox-SDK2 的 ROS 2 驱动包
    ├── adaptive_lio/                    # 升级版 Adaptive-LIO 原子协议前端
    ├── backend/                         # 去 Legacy 化 T-DT 后端与离线地图工具
    └── bringup/                         # 统一启动编排与端到端协议测试
```

依赖有向无环图（DAG）：
- `localization_interfaces`（基础协议包，无外部算法依赖）
- `livox_ros_driver2`（独立驱动与 `CustomMsg` 定义）
- `adaptive_lio` $\to$ 依赖 `localization_interfaces`、`livox_ros_driver2`
- `backend` $\to$ 依赖 `localization_interfaces`、`GTSAM 4.2`、`nanoflann`、`PCL`、`TBB`
- `bringup` $\to$ 运行与测试依赖 `adaptive_lio`、`backend`、`livox_ros_driver2`、`localization_interfaces`

---

## 第 2 章：坐标系、REP-105 TF 树与外参/协方差数学契约

### 2.1 REP-105 单父 TF 树

本系统严格遵守 REP-105 规范，保证任一子坐标系仅有唯一发布者：

```text
map  ──(backend_node, 帧回调投影发布)──▶  odom  ──(adaptive_lio_node, IMU高频重放)──▶  imu  ──(adaptive_lio_node, 静态外参)──▶  base_link
```

| TF 边 | 发布节点 | 配置键（前端 / 后端） | 说明 |
| :--- | :--- | :--- | :--- |
| `map -> odom` | `backend_node` | `common.map_frame` / `common.odom_frame` | 由因子图最新可信 `T_map_odom` 投影发布；`SUSPECT`/`LOST` 下按 `tfFrozen()` 冻结 |
| `odom -> imu` | `adaptive_lio_node` | `odom_frame` / `sensor_frame` | `ImuOdomOutput` 在 50 Hz 预测网格发布（受 `publish_tf` 控制） |
| `imu -> base_link` | `adaptive_lio_node` | `common.fusion_aft_to_base_xyzrpy` / `common.fusion_base_link_frame` | 由 `publish_base_link_tf` 控制；若机器人已有 URDF `robot_state_publisher` 发布该静态关系，可设 `publish_base_link_tf:=false` |

**重要约定**：原 Adaptive-LIO 中的默认 `child_frame_id` `"aft_mapped"` 在融合系统中统一映射为 ROS 参数 `sensor_frame`（默认值 `"imu"`），使 `/frontend/frame`、`/frontend/odometry`、后端 `common.sensor_frame` 与 TF 树保持严格一致。

### 2.2 `odom` 坐标系重力对齐保证

在 `StaticIMUInit::TryInit()` 中，前端根据静止窗口加速度均值 $\bar{a}$ 计算单位比力方向 $\hat{a} = \bar{a}/\|\bar{a}\|$，求最小倾角旋转（零偏航）将 $\hat{a}$ 对齐至世界 $+Z$ 轴：

$$
R_{WI,0} = \mathrm{FromTwoVectors}(\hat{a}, e_z), \qquad g_W = (0, 0, -g_{\mathrm{norm}})^\top.
$$

该构造保证在任何坡面或倾斜安装角启动时，前端 `odom` 坐标系的 $+Z$ 轴均严格垂直地面向上（重力平行于 $-Z$）。这直接满足后端的三项关键前提：
1. **描述子水平整平（`level_with_odom_roll_pitch`）**：使用前端估计的 roll/pitch 即可将扫描点云无偏转平至水平面；
2. **UWB 无先验图重力对齐因子**：后端利用 `odom` 重力方向约束 roll/pitch，仅需求解 4-DoF `(x, y, z, yaw)` 对齐；
3. **绕 $+Z$ 轴暖重置的物理合法性**：由于重力方向与 `odom` $+Z$ 轴重合，绕 $+Z$ 轴旋转 $-\psi$ 归零航向不会破坏水平重力对齐与滤波器动力学一致性。

### 2.3 车体外参精确换算与对齐验证

两套代码库对传感器（`imu`）与车体（`base_link`）之间的外参方向定义互逆，必须保持严格对齐：

- **Adaptive-LIO 约定**（`common.fusion_aft_to_base_xyzrpy: [x, y, z, r, p, y]`）：
  定义从 `imu` 到 `base_link` 的刚体变换 $T_{IB} = (R_{IB}, t_{IB})$：
  $$
  p_I = R_{IB} \, p_B + t_{IB}, \qquad T_{WB} = T_{WI} T_{IB}.
  $$
- **T-DT Backend 约定**（`common.body` 与 `backend::BodyTransform`）：
  查看 `body.cpp` 可知：
  $$
  R_{WB} = R_{WI} \, R_{\mathrm{sensor\_to\_body}}^\top, \qquad p_{WB} = p_{WI} + R_{WB} \, \mathrm{offset}.
  $$
  对比 $T_{WB} = (R_{WI} R_{IB},\; p_{WI} + R_{WI} t_{IB})$，令两者完全相等即得精确换算关系：
  $$
  R_{\mathrm{sensor\_to\_body}} = R_{IB}^\top = R_{BI}, \qquad \mathrm{offset} = R_{IB}^\top \, t_{IB}.
  $$

以工作区默认配置 `fusion_aft_to_base_xyzrpy: [0.00292, -0.18463, -0.22094, 0, 0, 0]` 为例：

| 组件 | 字段 | 数学意义 | 默认配置值 |
| :--- | :--- | :--- | :--- |
| Adaptive-LIO | `fusion_aft_to_base_xyzrpy` | $t_{IB},\; \mathrm{rpy}_{IB}$ (`imu -> base_link`) | `[0.00292, -0.18463, -0.22094, 0, 0, 0]` |
| T-DT Backend | `common.body.rotation` | $R_{IB}^\top$ 的欧拉角（度） | `roll_deg: 0.0, pitch_deg: 0.0, yaw_deg: 0.0` |
| T-DT Backend | `common.body.offset` | $R_{IB}^\top \, t_{IB}$（米） | `x: 0.00292, y: -0.18463, z: -0.22094` |

当雷达/IMU 相对车体存在非零安装角（例如倾斜 $45^\circ$）时，必须先将 $R_{IB}$ 求逆再将平移向量 $t_{IB}$ 旋入 `body` 系填入 `common.body.offset`，否则杆臂速度补偿和 `~/localization_pose` 会出现方向性误差。

### 2.4 $6 \times 6$ 位姿协方差一致性证明

- **Adaptive-LIO (`ProjectOdometry`, `src/algo/odom_projection.h`)**：
  18 维 ESKF 误差定义为位置加性误差 $\delta p_W$ 与右乘旋转误差 $R_{\mathrm{true}} = R_{WI}\exp([\delta\theta_I]_\times)$。`ProjectOdometry` 当 $T_{IB} = I$ 时构造雅可比：
  $$
  J_{\mathrm{pose}} = \begin{bmatrix} I_3 & 0 & 0 & 0_{3\times 9} \\ 0 & 0 & R_{WI} & 0_{3\times 9} \end{bmatrix}, \qquad
  \Sigma_{\mathrm{ROS}} = J_{\mathrm{pose}} P J_{\mathrm{pose}}^\top.
  $$
  即前 3 维为 **世界系加性位置误差**，后 3 维为 **世界系固定轴旋转误差** $R_{WI}\delta\theta_I$。
- **T-DT Backend (`worldAdditiveToLocalPoseCovariance`, `src/backend/src/covariance.cpp`)**：
  明确规定 ROS 输入协方差为 `[header/world 位置加性误差, world 固定轴姿态误差]`，转换到 GTSAM `Pose3` 局部右切空间时执行：
  $$
  \Sigma_{\mathrm{GTSAM}} = \mathrm{blkdiag}(R_{WI}^\top, R_{WI}^\top) \, \Sigma_{\mathrm{ROS}} \, \mathrm{blkdiag}(R_{WI}, R_{WI}).
  $$

两者在位置误差与旋转切空间的定义上 **100% 严格共轭一致**，无额外杆臂或左右扰动错配，可直接用于后端里程计相对因子构造与协方差传递。

---

## 第 3 章：原子接口协议契约 (`localization_interfaces`)

### 3.1 话题与服务总表

| 类型 | 默认名称 | 消息/服务定义 | QoS / 方向 | 核心契约 |
| :--- | :--- | :--- | :--- | :--- |
| Topic | `/frontend/frame` | `localization_interfaces/msg/FrontendFrame` | Reliable, depth 64 (`adaptive_lio`) / 50 (`backend`) | 同一观测端点的后验位姿、真实速度、6×6协方差与未裁剪局部去畸变点云 |
| Topic | `/frontend/odometry` | `localization_interfaces/msg/FrontendOdometry` | Reliable, depth 200 | 带 `instance_id` 和 `epoch` 的高频 IMU 预测里程计 |
| Topic | `/frontend/session` | `localization_interfaces/msg/FrontendSession` | Reliable + TransientLocal, depth 1 | 进程身份、当前代次、`reset_required`（可恢复中断）与 `failed`（不可恢复失败） |
| Service | `/adaptive_lio/reset_internal` | `localization_interfaces/srv/ResetFrontend` | `backend_node` $\to$ `adaptive_lio_node` | 幂等协调前端重置（暖重置带精确坐标边界，冷重置重建会话） |
| Service | `/localization_start` | `std_srvs/srv/SetBool` | 外部 $\to$ `adaptive_lio_node` | `wait_for_start=true` 时控制准入开始接收传感器数据 |
| Service | `/localization_reset` | `std_srvs/srv/Trigger` | 外部 $\to$ `backend_node` | 人工触发全局协调前端重置（假定调用期间平稳/尽量静止作为兜底，若有暖边界则运动无损） |
| Service | `~/save_map` | `std_srvs/srv/Trigger` | 外部 $\to$ `backend_node` | 建图模式下原子保存优化后全局点云、关键帧、描述子地图包 |
| Service | `~/relocalize` | `std_srvs/srv/Trigger` | 外部 $\to$ `backend_node` | `LOST` 状态下手动触发重定位 |

### 3.2 `FrontendFrame` 字段与校验规则

后端 `LocalizationNode::configureFrontendInputs()`（`src/backend/apps/node_input.cpp`）对每一帧执行强原子校验：

1. `instance_id` 非零且属于当前唯一活动会话；`epoch == frontend_.epoch()`；`sequence` 严格单调递增（从 `1` 开始）。
2. `odometry.header.frame_id == odom_frame`（默认 `"odom"`）且 `odometry.child_frame_id == sensor_frame`（默认 `"imu"`）。
3. `cloud.header.frame_id == odometry.child_frame_id` 且 `cloud.header.stamp == odometry.header.stamp`（强同步零偏差）。
4. `begin` 与 `odometry.header.stamp` 均有效且 `begin <= odometry.header.stamp`。
5. `odometry.pose` 有限且四元数近似单位化；`cloud` 为小端序且包含合法 `FLOAT32` `x, y, z` 字段。
6. `odometry.twist.twist.linear` 与 `angular` 填写 `ProjectOdometry()` 计算的帧末 IMU 局部线速度 $R_{WI}^\top v_W$ 与无偏角速度 $\omega_m - b_g$，直接供后端关键帧运动门限与速度异常检查使用（旧 `ada-localization` legacy 链路缺失了 twist）。

---

## 第 4 章：Adaptive-LIO 前端原子化与 18 状态 ESKF 精确暖/冷重置设计

### 4.1 保留最新 Adaptive-LIO 核心特性

本融合工作区完整保留并强化了 `Adaptive-LIO` (`3ff5772`) 的全部核心能力：
- **双节点分离的传感器安全防护**：
  - `ImuQualityGate`：对陀螺/加速度计饱和、NaN/Inf、超限断档（`max_gap_seconds`）和孤立时间戳跳变（50 ms 恢复窗检测）进行诊断与降级处理；
  - `StartupImuWindow`：同时要求传感器时间戳与挂钟接收时间覆盖稳定窗，避免启动期旧包堆积伪造静止窗口；
  - `EstimatorStartup`：严格锁定首次有效输出边界与重试退出码机制。
- **连续时间运动补偿与自适应观测**：
  - `IMU_DESKEW_END` 模式：在 frozen IMU 预测轨迹上将每个激光点去畸变至扫描帧末时刻的 IMU 坐标系（`point3D::end_point`）；
  - Ceres 点到面残差配准 + 自适应体素地图维护（位移/旋转触发跳帧、FOV 分步裁剪）；
  - 几何退化分析（`EvaluateLidarGeometry`）、创新门限（`AcceptMatch`）与 18 维 `ESKFD` 松耦合观测更新（`ObserveSE3`）。
- **高频输出分离线程 (`ImuOdomOutput` / `ImuOdomPredictor`)**：
  - 独立单线程执行器接收 IMU 并入队，后台输出线程维护 2s 历史窗口并在每次激光后验到达时从后验锚点重放至最新 IMU 时刻，以 50 Hz 网格发布 `/odom`、`/frontend/odometry` 与 `odom -> imu` TF。

### 4.2 未裁剪局部点云直通通道

旧 `ada-localization` 的后端复用了经过 `cloud_pub` Z 轴裁剪（`[-1.0, 2.0]` m）与车体裁剪（`enable_body_filter`）后的 `/livox/scan`。在融合架构中，我们在 `lidarodom_m::ProcessMeasurements()` 第 4 步提交后验快照时，**直接并行抽取主/融合点云帧末未裁剪点**：

- 仅过滤 `!pt.end_point.allFinite()` 的异常点，直接将 `point3D::end_point`（**帧末 `imu` 局部坐标系，单位米，未经 Z 裁剪与车体盒裁剪**）填入 `FrontendFrameData::cloud_local`；
- 在非融合模式（`enable_aux_bundle_fusion: false`）下，`p_frame->point_surf` 仅包含主雷达点，副雷达仅用于 `/livox/scan` 发布展示，不污染前端体素图与后端匹配；
- 默认 `frontend_cloud_voxel: 0.0` 保留前端降采样后全量有效点，保证后端 Scan Context 获得完整顶部建筑/天花板特征且无绝对高度裁剪偏差。

### 4.3 18 状态 ESKF 精确重力保持暖重置数学推导

**目标**：在不丢失机器人物理速度、重力对齐、陀螺/加速度计零偏以及真实联合不确定度的前提下，在后验时间戳 $t_b$ 建立以当前水平位置为原点、当前偏航角归零的新 `odom_new` 局部坐标系，并给出新旧坐标系刚体变换边界 $T_{\text{old},\text{new}}$。

#### (1) 航向提取与名义状态重参数化

设当前 `ESKFD` 后验状态为 $x_{\text{old}} = (p_{\text{old}}, v_{\text{old}}, R_{\text{old}}, b_g, b_a, g_{\text{old}}) \in \mathbb{R}^3 \times \mathbb{R}^3 \times SO(3) \times \mathbb{R}^3 \times \mathbb{R}^3 \times \mathbb{R}^3$。
为避免机体俯仰接近 $\pm 90^\circ$ 时的奇异点，取旋转矩阵第一列 $r_1 = R_{\text{old}} e_1$（若其水平分量平方和 $\le 10^{-12}$，则退而取第二列 $r_2 = R_{\text{old}} e_2$）：

$$
h = \begin{cases} r_1, & r_{1x}^2 + r_{1y}^2 > 10^{-12} \\ r_2, & \text{otherwise} \end{cases}, \qquad
\psi = \begin{cases} \operatorname{atan2}(h_y, h_x), & \text{use } r_1 \\ \operatorname{atan2}(-h_x, h_y), & \text{use } r_2 \end{cases}.
$$

定义绕世界 $+Z$ 轴旋转 $-\psi$ 的旋转矩阵 $R_z(-\psi)$，新坐标系下的名义状态为：

$$
\begin{aligned}
p_{\text{new}} &= 0, &
v_{\text{new}} &= R_z(-\psi)\, v_{\text{old}}, &
R_{\text{new}} &= R_z(-\psi)\, R_{\text{old}}, \\
b_{g,\text{new}} &= b_g, &
b_{a,\text{new}} &= b_a, &
g_{\text{new}} &= R_z(-\psi)\, g_{\text{old}} = g_{\text{old}} \quad (\text{因 } g_{\text{old}} \parallel e_z).
\end{aligned}
$$

对应的同刻坐标系边界变换（`ResetFrontend.Response::old_from_new`）为：

$$
T_{\text{old},\text{new}} = \begin{bmatrix} R_z(\psi) & p_{\text{old}} \\ 0 & 1 \end{bmatrix},
$$

满足 $T_{\text{old},\text{new}} \, T_{\text{new},I}(t_b) = (R_z(\psi) R_z(-\psi) R_{\text{old}},\; R_z(\psi)\cdot 0 + p_{\text{old}}) = T_{\text{old},I}(t_b)$。

#### (2) 18 维误差状态切空间精确雅可比推导

`Adaptive-LIO` 的 `ESKFD` 状态顺序为 $[p(0{:}2), v(3{:}5), \theta(6{:}8), b_g(9{:}11), b_a(12{:}14), g(15{:}17)]$，其中旋转采用**右扰动**：
$$
R_{\text{old}}^{\text{true}} = R_{\text{old}} \exp([\delta\theta_{\text{old}}]_\times), \qquad
R_{\text{new}}^{\text{true}} = R_{\text{new}} \exp([\delta\theta_{\text{new}}]_\times).
$$
对水平向量 $h$ 做一阶左旋转扰动 $\delta\phi_W = R_{\text{old}} \delta\theta_{\text{old}}$，航向角 $\psi$ 的一阶变化量为：

$$
\delta\psi = \gamma^\top \delta\phi_W = \gamma^\top R_{\text{old}} \, \delta\theta_{\text{old}}, \qquad
\gamma = \begin{pmatrix} -\dfrac{h_z h_x}{h_x^2 + h_y^2}, & -\dfrac{h_z h_y}{h_x^2 + h_y^2}, & 1 \end{pmatrix}^\top.
$$

新坐标系下的真实旋转矩阵为（同时去除其新航向）：

$$
R_{\text{new}}^{\text{true}} = R_z(-\psi - \delta\psi) \, R_{\text{old}} \exp([\delta\theta_{\text{old}}]_\times)
= \exp([-e_z \delta\psi]_\times) \, R_{\text{new}} \exp([\delta\theta_{\text{old}}]_\times).
$$

利用伴随恒等式 $\exp([-e_z \delta\psi]_\times) R_{\text{new}} = R_{\text{new}} \exp([-(R_{\text{new}}^\top e_z)\delta\psi]_\times)$ 及 $R_{\text{new}}^\top e_z = R_{\text{old}}^\top R_z(\psi) e_z = R_{\text{old}}^\top e_z$，得到旋转切空间雅可比：

$$
\delta\theta_{\text{new}} = \delta\theta_{\text{old}} - (R_{\text{old}}^\top e_z)(\gamma^\top R_{\text{old}}) \, \delta\theta_{\text{old}}
\implies J_{\theta,\theta} = I_3 - (R_{\text{old}}^\top e_z)(\gamma^\top R_{\text{old}}).
$$

对于速度 $v_{\text{new}}^{\text{true}} = R_z(-\psi - \delta\psi)(v_{\text{old}} + \delta v_{\text{old}}) \approx v_{\text{new}} + R_z(-\psi)\delta v_{\text{old}} - (e_z \times v_{\text{new}})\delta\psi$：

$$
J_{v,v} = R_z(-\psi), \qquad
J_{v,\theta} = -(e_z \times v_{\text{new}})(\gamma^\top R_{\text{old}}).
$$

物理验证：机体系速度 $v_B = R^\top v$ 在新旧变换中一阶误差完全一致（仅靠倾斜角 $\delta\phi_{x,y}$ 耦合，与任意偏航规范自由度正交）。

因此完整的 $18 \times 18$ 雅可比矩阵为：

$$
J = \begin{bmatrix}
0 & 0 & 0 & 0 & 0 & 0 \\
0 & R_z(-\psi) & -(e_z \times v_{\text{new}})(\gamma^\top R_{\text{old}}) & 0 & 0 & 0 \\
0 & 0 & I_3 - (R_{\text{old}}^\top e_z)(\gamma^\top R_{\text{old}}) & 0 & 0 & 0 \\
0 & 0 & 0 & I_3 & 0 & 0 \\
0 & 0 & 0 & 0 & I_3 & 0 \\
0 & 0 & 0 & 0 & 0 & R_z(-\psi)
\end{bmatrix}.
$$

最后为新 `odom` 规范原点与航向注入正定先验方差 $\sigma_{\text{gauge},p}^2 = 10^{-4}\text{ m}^2$、$\sigma_{\text{gauge},\psi}^2 = 10^{-4}\text{ rad}^2$：

$$
P_{\text{new}} = \frac{1}{2}\left( J P_{\text{old}} J^\top + (J P_{\text{old}} J^\top)^\top \right)
+ \operatorname{diag}\!\left( \sigma_{\text{gauge},p}^2 I_3,\; 0_3,\; \sigma_{\text{gauge},\psi}^2 (R_{\text{new}}^\top e_z)(R_{\text{new}}^\top e_z)^\top,\; 0_9 \right).
$$

当 `update_gravity_ == false` 时将重力块（$15{:}17$）置零，与 `ESKFD::SetInitialConditions()` 与 `ValidSnapshot()` 保持一致。该变换已在 `test_warm_reset.cpp` 中通过 18 维中心数值有限差分验证。

#### (3) 零丢帧重置与重放平滑衔接

在执行 `ResetFrontend` 服务时：
1. `reset_cache_.begin(request, response)` 保证幂等去重与在途互斥；
2. 置 `resetting_ = true`，在隔离锁内让 `imuHandler` 把重置瞬间抵达的新 IMU 样本暂存至 `staged_imu_` 而不丢弃；
3. 安全停止并 `join` `lidarodom_m` 工作线程与 `ImuOdomOutput` 工作线程；
4. 若满足 `reset_mode == "warm"`、无会话故障、`lio_->CanWarmReset()`，且 `last_imu_` 到最早未消费 IMU 的时间间隔不超过 `max_imu_gap_s`，则执行 **暖重置**：
   - 调用 `lio_->ExecuteWarmReset(&warm, &anchor_imu, &remaining_imus)` 原地重设 ESKF 状态与清零局部体素图；
   - 新代次 `ImuOdomOutput` 通过 `SetWarmSeed()` 从 `anchor_imu` 直接启动（跳过静止初始化等待），将未消费 IMU 与 `staged_imu_` 无缝喂回两侧；
   - 响应返回 `outcome = COMPLETED` 与 `has_boundary = true`。
5. 若不满足暖重置条件（如启动中断、IMU 断档或 `reset_mode == "cold"`），则自动回退 **冷重置**：重建全新 `lidarodom_m`、`ImuQualityGate`、`StartupImuWindow`、`EstimatorStartup` 与 `ImuOdomOutput`，`has_boundary = false`，推进 `epoch` 并发布新 `FrontendSession`。

---

## 第 5 章：前后端协同状态机与故障恢复策略

```mermaid
stateDiagram-v2
    [*] --> Initializing: 启动 epoch=0<br/>FrontendSession(reset_required=false, failed=false)

    Initializing --> Initializing: 启动期IMU中断/超时(StartupPhase::Starting)<br/>同epoch内重建内部会话自动重连
    Initializing --> Normal: 先验图全局配准 / UWB对齐 / 建图首帧成功<br/>发布 map->odom TF

    Normal --> ObsDegraded: 单周期观测与预测冲突(NIS失败)<br/>拒绝冲突校正，沿用前端里程计
    ObsDegraded --> Normal: 后续全局观测通过验收
    ObsDegraded --> Suspect: 连续冲突达阈值 或 速度/位姿异常

    Normal --> Suspect: 前端漂移导致局部匹配无法支撑
    Suspect --> Normal: 地图/描述子/UWB重寻 map->odom 成功
    Suspect --> Lost: 连续恢复失败 或 后端估计器异常

    Normal --> Lost: 运行期可恢复输入中断<br/>FrontendSession(reset_required=true)
    Lost --> Normal: 后端下发 ResetFrontend -> 前端冷重置换代<br/>发布新epoch -> 后端重定位建立新锚点

    Normal --> Normal: 人工/策略触发 /localization_reset<br/>ResetFrontend -> 暖重置返回 old_from_new<br/>无缝接续里程计锚点与协同变换

    Lost --> FailedBarrier: 前端不可恢复异常<br/>FrontendSession(failed=true)
    FailedBarrier --> Initializing: 人工调用 /localization_reset<br/>强制重置换代恢复
```

核心隔离保障：
- 后端 `FrontendSession` 类严格隔离**进程身份 (`instance_id`)** 与**重置代次 (`epoch`)**，使用 `retired_` 集合阻止重放或迟到的旧进程响应篡改当前活动状态；
- `Publisher` 在 `publication_mutex_` 下于实际发送 ROS 消息前再次调用 `controller_->projectionIsCurrent(projection)` 复核版本，确保消费端绝不会在 `SUSPECT`/`LOST` 或换代瞬间收到撕裂的 TF 与里程计。

---

## 第 6 章：T-DT Backend 去 Legacy 化改造与 Mid-360/Jazzy 增强

### 6.1 Legacy 清理清单

| 移除项 | 原位置 | 处理方式 |
| :--- | :--- | :--- |
| `common.frontend: legacy` | `config.hpp`, `parameters.cpp`, `node.cpp` | 删除；强制校验 `common.frontend == "adaptive_lio"`，否则启动即抛出 `std::invalid_argument` |
| `message_filters::ApproximateTime` 同步器 | `node.hpp`, `node.cpp`, `CMakeLists.txt`, `package.xml` | 彻底移除 `SyncPolicy`、`sync_`、`odom_sub_`、`cloud_sub_`、`high_rate_odom_sub_` 与依赖 |
| `atomic_input_` 双分支逻辑 | `frontend_connection.hpp/.cpp` | 简化为纯原子协议 `FrontendConnection::configure(std::string service)` |
| `common.odom_topic` / `sync_odom_topic` / `cloud_topic` / `input_cloud_in_local_frame` / `odom_cloud_sync.*` | `config.hpp`, `parameters.cpp` | 从参数 Schema 彻底移除，防止误配残留 |
| `output.legacy.*` 与 `publisher_legacy.cpp` | `publisher.hpp/.cpp`, `publisher_state.cpp`, `publisher_legacy.cpp` | 删除文件及 `/tdt_lio_pose`、`/tdt_lio_twist`、`/tdt_lio_path`、`/LAM_danger_situation`、`map->body` TF；无条件启用 `/localization/odometry` |
| 默认重置服务名 `/pointlio/reset_internal` | `fusion_parameters.cpp` | 默认值更新为 `/adaptive_lio/reset_internal` |

### 6.2 合入的补丁增强 (`z-localization-adaptive-lio.patch`)

1. **ROS 2 Jazzy 编译与运行兼容性**：
   - `backend/CMakeLists.txt` 声明 `project(backend LANGUAGES C CXX)`，使 PCL/VTK 的 MPI_C 探测在 Jazzy 上正常通过；
   - `node_setup.cpp` 中 `save_service_` 使用 `rclcpp::ServicesQoS()` 替代已废弃参数风格；
   - 保留离线工具 `backend_loop_inspect`（`EXCLUDE_FROM_ALL`）。
2. **Mid-360 大闭环增强 (`place_seed` & PCM 修复)**：
   - 新增 `loop.place_seed_enabled` 与 `loop.place_seed_min_keyframe_gap`：当里程计漂移过大导致预测位姿初值验证失败时，对满足关键帧间隔且存在描述子航向候选的重访位置尝试地点原点第二初值，且仍须经过完整的几何检验、重叠度检验、历史 PCM 与全图 6D 联合 NIS 卡方检验；
   - 历史目标子图在 `place_seed_enabled` 开启时允许向后包含有界前向邻域（严格排除进入当前源滑窗的近邻帧），避免首帧锚点扫描过于稀疏；
   - 修复 `normalizeLoopNumerics()`：`loop.pcm.min_consistent_loops: 0` 显式关闭历史支持需求而不禁用当前同源候选团 PCM，仅负数回退默认值；
   - 在 `backend_graph_test` 与 `backend_localization_test` 保留全部 3 项回归用例。

### 6.3 后端标准化对外输出接口

| 话题 | 消息类型 | 坐标系 (`header.frame_id` / `child_frame_id`) | 说明 |
| :--- | :--- | :--- | :--- |
| `/localization/odometry` | `nav_msgs/msg/Odometry` | `map` $\to$ `imu` | 高频投影传感位姿、局部速度与 6×6 协方差；不可信时速度清零且方差抬升至 `10 m` / `π rad` |
| `/backend_node/localization_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `map`（`base_link` 原点） | 经 `BodyTransform` 与杆臂传播后的高精度车体位姿与协方差 |
| `/backend_node/localization_state` | `std_msgs/msg/String` | — | TransientLocal 机器可读状态（`status`, `pose_trusted`, `tf_frozen`, `epoch`, `generation`, `pose_revision`, `reason`） |
| `/localization/lio_world_cloud` | `sensor_msgs/msg/PointCloud2` | `map` | 经实时全局位姿变换至 `map` 系的点云（可配限频与可信度过滤） |
| `/tf` | `tf2_msgs/msg/TFMessage` | `map` $\to$ `odom` | 后端全局校正漂移变换 |

---

## 第 7 章：驱动集成与统一 Bringup 编排

### 7.1 `livox_ros_driver2` 选型说明

工作区选用 `Adaptive-LIO` 分支内置 `Livox-SDK2` 共享库的 `livox_ros_driver2`（位于 `src/livox_ros_driver2`），并修复 `CMakeLists.txt` 的 C 语言探测与未设置 `ROS_DISTRO` 环境变量时的空串保护：
- 支持 `x86_64` 与 `aarch64` 开箱即编译，无需额外向 `/usr/local/lib` 手工安装 `liblivox_lidar_sdk_shared.so`；
- 驱动启动文件位于 `livox_ros_driver2/launch/msg_MID360_launch.py`；
- 单雷达使用时可在 `launch/msg_MID360_launch.py` 中配置 `multi_topic = 0` + `MID360_config.json`（默认发布 `/livox/lidar` 与 `/livox/imu`），多雷达使用时配合 `multi_topic = 1` + `mixed_HAP_MID360_config.json` 与 `adaptive_lio.yaml` 中的按 IP 命名话题（如 `/livox/lidar_192_168_1_173`）对接。

### 7.2 统一启动入口 `bringup/launch/bringup.launch.py`

典型使用命令：

```bash
# 1. 建图模式（通用默认配置 + Livox 驱动）
ros2 launch bringup bringup.launch.py driver:=true mode:=mapping

# 2. Mid-360 大场景闭环建图模式
ros2 launch bringup bringup.launch.py \
  backend_config:=/path/to/Ada/config/backend_mapping_mid360.yaml \
  mode:=mapping rviz:=true

# 3. 先验地图定位模式
ros2 launch bringup bringup.launch.py \
  driver:=true mode:=localization prior_map:=/path/to/saved_map_bundle

# 4. ROS Bag 离线回放（自动透传 use_sim_time 与话题覆盖）
ros2 launch bringup bringup.launch.py \
  use_sim_time:=true mode:=mapping \
  lidar_topic:=/livox/lidar imu_topic:=/livox/imu
```

---

## 第 8 章：默认配置与关键调参指南

工作区根目录 `config/` 存放统一配置文件（并在安装阶段打包进对应包 `share/` 目录）：

1. **`config/adaptive_lio.yaml`**：
   - `common.lid_topic` / `common.imu_topic`：默认 `/livox/lidar`、`/livox/imu`；双雷达部署可设为对应 IP 话题并开启 `common.aux_lidar_topic` 与 `aux_lidar.enable_bundle_fusion`。
   - `common.gnorm`: Livox Mid-360 内置 IMU 输出单位为 $g$，保持 `9.805`；若使用标准 SI 单位（$\text{m/s}^2$）IMU 或仿真数据请改为 `1.0`。
   - `mapping_module.enable_mapping: false`：建图、关键帧与 Scan Context 统一由 `backend` 接管，关闭前端旧 Scantext 线程以节省 CPU/内存。
   - `odometry.lidar_covariance_mode`: 默认 `fixed`（经过实车/公开集回放验证的安全模式），`fixed_position_variance: 0.01`、`fixed_rotation_variance: 0.01`。
2. **`config/backend.yaml`**：
   - `common.frontend: adaptive_lio`、`reset.service: /adaptive_lio/reset_internal`，不含任何 `legacy` 键（`ParameterReader::validateParameterSchema()` 对未消费键实行严格白名单拒止，杜绝拼写静默失效）。
   - `prior_map.enabled: false`、`uwb.enabled: false` 默认便于直接建图试跑；赛场使用时可按需开启 UWB 在线标定（`uwb.estimate_zero_pose_online`、`uwb.estimate_time_offset_online`）与 `prior_map.directory`。
3. **`config/backend_mapping_mid360.yaml`**：
   - 通过 `extends: backend.yaml` 启用 `place_seed_enabled: true`、`candidate_max_distance: 40.0`、`pcm.min_consistent_loops: 0`、`pcm.min_candidate_clique_size: 3` 与 `graph.robust.kernel: huber`，专门应对 Mid-360 大场景里程计漂移后的首次全局闭环拉回。

---

## 第 9 章：构建、测试与实车验收方案

### 9.1 依赖与构建

目标运行环境：Ubuntu 22.04（ROS 2 Humble）或 Ubuntu 24.04（ROS 2 Jazzy），编译器支持 C++17。

- **核心系统依赖**：`ros-<distro>-desktop` / `ros-base`、`libeigen3-dev`、`libpcl-dev`、`libceres-dev`、`libgoogle-glog-dev`、`libgflags-dev`、`libyaml-cpp-dev`、`libtbb-dev`、`libapr1-dev`、`libmetis-dev`、`python3-yaml`、`python3-numpy`
- **特定版本要求**：
  - **GTSAM 4.2.x**（`backend/CMakeLists.txt` 显式拒绝 `>= 4.3`）；
  - **nanoflann 1.4.3**（与 `SearchParams` 接口匹配；若系统为 1.5+ 建议源码安装 1.4.3 头文件）。

一键构建与测试：

```bash
cd /path/to/Ada
chmod +x scripts/build.sh
./scripts/build.sh --test
```

### 9.2 测试矩阵

| 层级 | 测试目标 | 验证内容 |
| :--- | :--- | :--- |
| 接口单测 | `localization_interfaces` | `ResetTransactionCache` 去重、并发在途冲突、边界复用及消息序列化往返 |
| 前端算法与 ROS 测试 | `adaptive_lio_warm_reset_test` 等 10 项 CTest | 18 维 ESKF 暖重置中心有限差分雅可比一致性（$<10^{-6}\|P\|$）、俯仰近 $90^\circ$ 分支、`ImuOdomPredictor::SeedWarmReset` 连续推进、IMU 质量门与启动保护 |
| 后端核心与启动测试 | `backend_*_test` | 因子图滑窗、UWB 对齐、SC/G-PROBE 描述子、`PlaceSeed` 与 PCM 闭环回归、地图原子保存与权能拒绝恢复 |
| 全链路协议集成测试 | `bringup_composition_test`, `bringup_reset_protocol_test` | 启动参数透传、冷重置、运动中精确暖重置边界接续、运行期中断协调恢复、启动期中断自愈 |

### 9.3 实车上线前检查清单

1. **外参一致性核对**：确认 `adaptive_lio.yaml` 的 `fusion_aft_to_base_xyzrpy` 与 `backend.yaml` 的 `common.body` 按第 2.3 节公式换算一致；若已有 URDF 发布 `imu -> base_link`，启动时加 `publish_base_link_tf:=false`。
2. **IMU 单位与静止等待**：检查 `/livox/imu` 加速度模长（Mid-360 为 `~1.0`，保持 `gnorm: 9.805`；其他 SI 单位 IMU 改 `1.0`）；上电前 `1.0 s` 保持载体基本静止以完成高精度重力对齐。
3. **TF 单父验证**：启动后运行 `ros2 run tf2_tools view_frames`，确认仅存在唯一链 `map -> odom -> imu -> base_link`，无 `map -> base_link` 或 `camera_init` 幽灵节点。
4. **参数白名单校验**：启动 `backend_node` 无 `unknown backend parameters detected` 异常日志。
5. **动态暖重置验收**：在直线/转向匀速运动中调用 `ros2 service call /localization_reset std_srvs/srv/Trigger {}`，观察 `/backend_node/localization_state` 迅速恢复 `NORMAL` 且 `/localization/odometry` 无明显位置跳变。
