# Ada · Adaptive-LIO + T-DT Backend 融合定位工作区

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![ROS 2 Humble / Jazzy](https://img.shields.io/badge/ROS_2-Humble_%7C_Jazzy-22314E?logo=ros)
![GTSAM 4.2](https://img.shields.io/badge/GTSAM-4.2.x-287A6B)
![Atomic Protocol](https://img.shields.io/badge/Protocol-Atomic_No_Legacy-536A8A)
![GPL-2.0-only](https://img.shields.io/badge/License-GPL--2.0--only-287A6B)

`Ada` 是将最新版 **Adaptive-LIO** 前端里程计与 **T-DT Backend** 因子图定位后端深度融合的完整 ROS 2 定位工作区，包含驱动、原子协议接口、前端里程计、图优化后端、统一启动编排与端到端协议测试。

本方案**彻底移除了 `legacy` 输入同步器与兼容输出链路**，前后端统一基于 `localization_interfaces` 原子协议协同运行，严格遵循 REP-105 单父 TF 树（`map -> odom -> imu -> base_link`），并实现了 **18 维 ESKF 重力保持精确暖重置** 与 **全生命周期故障自动协调恢复**。

完整架构推导、数学契约、状态机与验收标准见 [**设计文档 (docs/design.md)**](docs/design.md)。

---

## 目录

- [工作区结构与依赖 DAG](#工作区结构与依赖-dag)
- [环境与依赖](#环境与依赖)
- [一键构建与测试](#一键构建与测试)
- [统一配置与外参核对](#统一配置与外参核对)
- [典型运行场景](#典型运行场景)
- [建图到先验定位全流程](#建图到先验定位全流程)
- [对外接口与 REP-105 TF 树](#对外接口与-rep-105-tf-树)
- [更多文档](#更多文档)

---

## 工作区结构与依赖 DAG

```text
Ada/
├── cmake/Warnings.cmake                 # 统一告警策略 (-Wall -Wextra -Wpedantic -Werror)
├── config/
│   ├── adaptive_lio.yaml                # 前端默认 Mid-360 配置（单源安装至 adaptive_lio share）
│   ├── backend.yaml                     # 纯原子协议后端默认配置（无任何 legacy 键）
│   └── backend_mapping_mid360.yaml      # Mid-360 大闭环建图配置 (extends: backend.yaml)
├── docs/design.md                       # 完整融合设计文档
├── scripts/build.sh                     # Linux 一键构建与测试脚本
├── README.md
└── src/
    ├── localization_interfaces/         # 原子消息、重置服务与 ResetTransactionCache
    ├── livox_ros_driver2/               # 内置 Livox-SDK2 (amd64/arm64/riscv64) 的 ROS 2 驱动
    ├── adaptive_lio/                    # 原子协议版 Adaptive-LIO 前端与 18-DoF 精确暖重置
    ├── backend/                         # 去 Legacy 化 T-DT 后端（含 Jazzy 与 Mid-360 闭环增强）
    └── bringup/                         # 统一启动入口与前后端协议集成测试
```

包依赖顺序（DAG）：

```text
localization_interfaces ──┬──▶ adaptive_lio ──┐
livox_ros_driver2       ──┘                   ├──▶ bringup
localization_interfaces ─────▶ backend      ──┘
```

---

## 环境与依赖

| 类别 | 要求 |
| --- | --- |
| 操作系统与 ROS 2 | Ubuntu 22.04（ROS 2 Humble）或 Ubuntu 24.04（ROS 2 Jazzy） |
| 编译工具链 | C++17、CMake ≥ 3.16、`ament_cmake`、`colcon` |
| 前端核心库 | Eigen ≥ 3.3、PCL、Ceres Solver、glog、gflags、yaml-cpp |
| 后端核心库 | **GTSAM 4.2.x**（不支持 ≥ 4.3）、**nanoflann 1.4.3**、oneTBB、OpenMP C++、PCL |
| 驱动依赖 | `libapr1-dev`（Livox-SDK2 共享库已内置于 `src/livox_ros_driver2/Livox-SDK2/` 并自动安装） |
| 启动与测试 | `launch`、`launch_ros`、`rviz2`、`python3-yaml`、`python3-numpy`、`launch_testing_ament_cmake` |

Ubuntu 依赖安装参考（不含 GTSAM 4.2.x 源码编译）：

```bash
sudo apt update && sudo apt install -y \
  build-essential cmake git python3-colcon-common-extensions \
  libeigen3-dev libpcl-dev libceres-dev libgoogle-glog-dev libgflags-dev \
  libyaml-cpp-dev libtbb-dev libapr1-dev libmetis-dev \
  libopencv-dev libnanoflann-dev libsuitesparse-dev \
  python3-yaml python3-numpy \
  ros-${ROS_DISTRO}-pcl-conversions ros-${ROS_DISTRO}-tf2-eigen \
  ros-${ROS_DISTRO}-tf2-geometry-msgs ros-${ROS_DISTRO}-rviz2 \
  ros-${ROS_DISTRO}-domain-coordinator ros-${ROS_DISTRO}-launch-testing-ament-cmake
```

---

## 一键构建与测试

仅验证不依赖 ROS 的前端核心、热重置、计时及回放退出码检查：

```bash
bash src/adaptive_lio/test/run_core_tests.sh
```

完整测试还包括真实 ROS/PCL 点云转换和 launch 参数测试，需以下 ROS 工作区构建流程。

计时统计的均值与调用次数覆盖本次进程运行；导出的 CSV 每个阶段只保留最近 4096 个样本，
按各阶段调用顺序排列。不同列不保证是同一帧，CSV 的分位数也不代表整个运行过程。

```bash
cd /path/to/Ada
chmod +x scripts/build.sh

# 仅编译（Release）
./scripts/build.sh

# 编译并运行全套单元 / 集成 / 协议测试
./scripts/build.sh --test

# 指定自定义 GTSAM 4.2.x 目录或清理重编
./scripts/build.sh --clean --gtsam-dir /opt/gtsam-4.2/lib/cmake/GTSAM --test
```

构建完成后激活工作区环境：

```bash
source install/setup.bash
```

---

## 统一配置与外参核对

工作区根目录 [config/](config/) 是全栈配置的唯一权威源（`colcon build` 时自动安装到对应包 `share/` 目录）：

1. **[config/adaptive_lio.yaml](config/adaptive_lio.yaml)**：
   - 默认单 Mid-360 话题 `/livox/lidar`、`/livox/imu`；与 `livox_ros_driver2` 默认 `multi_topic=0` + `MID360_config.json` 严格对齐。
   - `common.gnorm: 9.805` 适配 Livox 内置 IMU（单位 $g$）；使用标准 SI 单位（$\text{m/s}^2$）IMU 或仿真数据时，在 YAML 中改为 `1.0` 或启动时加 `gnorm:=1.0`。
   - `mapping_module.enable_mapping: false`：建图与 Scan Context 统一由 `backend` 接管。
   - `/livox/scan` 裁剪参数仅影响避障/可视化点云，不影响发往后端的 `/frontend/frame` 完整未裁剪局部点云。
2. **[config/backend.yaml](config/backend.yaml)**：
   - 仅接受 `common.frontend: adaptive_lio` 与 `reset.service: /adaptive_lio/reset_internal`，不含任何 `legacy` 键；后端启动时执行严格白名单参数校验，拼写错误或遗留字段会直接报错拒止。
3. **[config/backend_mapping_mid360.yaml](config/backend_mapping_mid360.yaml)**：
   - 继承 `backend.yaml`，启用 `loop.place_seed_enabled: true`、`candidate_max_distance: 40.0`、`pcm.min_consistent_loops: 0`、`pcm.min_candidate_clique_size: 3` 与 `graph.robust.kernel: huber`，用于 Mid-360 大场景漂移后的闭环拉回。
4. **车体外参双向对齐（`imu -> base_link`）**：
   - 前端 `common.fusion_aft_to_base_xyzrpy` 定义 $T_{IB} = (R_{IB}, t_{IB})$；
   - 后端 `common.body` 定义 $R_{\mathrm{sensor\_to\_body}} = R_{IB}^\top$、$\mathrm{offset} = R_{IB}^\top t_{IB}$（详细推导见 [docs/design.md 第 2.3 节](docs/design.md)）；
   - 若机器人已有 URDF `robot_state_publisher` 发布 `imu -> base_link`，启动时追加 `publish_base_link_tf:=false` 避免重复 TF。

---

## 典型运行场景

```bash
# 1. 实机建图（连同 Livox Mid-360 驱动一键启动）
ros2 launch bringup bringup.launch.py driver:=true mode:=mapping

# 2. 双雷达 / 按 IP 分话题实机启动
ros2 launch bringup bringup.launch.py \
  driver:=true driver_multi_topic:=1 \
  driver_config:="$(ros2 pkg prefix livox_ros_driver2)/share/livox_ros_driver2/config/mixed_HAP_MID360_config.json" \
  lidar_topic:=/livox/lidar_192_168_1_163 imu_topic:=/livox/imu_192_168_1_163 \
  aux_lidar_topic:=/livox/lidar_192_168_1_160 mode:=mapping

# 3. Mid-360 大场景闭环建图 + RViz
ros2 launch bringup bringup.launch.py \
  backend_config:="$PWD/config/backend_mapping_mid360.yaml" \
  mode:=mapping rviz:=true

# 4. 先验地图定位
ros2 launch bringup bringup.launch.py \
  driver:=true mode:=localization prior_map:="$PWD/pcd/site_prior"

# 5. ROS Bag 离线回放
ros2 launch bringup bringup.launch.py \
  use_sim_time:=true mode:=mapping rviz:=true \
  lidar_topic:=/livox/lidar imu_topic:=/livox/imu
# 另一终端回放：
ros2 bag play /absolute/path/to/bag --clock
```

---

## 建图到先验定位全流程

```bash
# 1. 停止传感器输入并保存原始地图包
ros2 service call /stop std_srvs/srv/Trigger "{}"
ros2 service call /backend_node/save_map std_srvs/srv/Trigger "{}"

# 2. 离线自动清理动态残影
ros2 run backend clean_map_bundle \
  --in "$PWD/pcd/runtime_ada" \
  --out "$PWD/pcd/site_auto_clean"

# 3. （可选）在 CloudCompare 中精修 pcd/site_auto_clean/map.pcd 并保存为 pcd/site_refined.pcd

# 4. 按规则网格重建先验地图包与 Scan Context 描述子
ros2 run backend build_pcd_map_bundle \
  --input "$PWD/pcd/site_refined.pcd" \
  --out-bundle "$PWD/pcd/site_prior" \
  --x-min 0 --x-max 28 --y-min 0 --y-max 15 \
  --sensor-z 0.0 --bundle-step 1.5 \
  --map-voxel 0.15 --scan-voxel 0.4 \
  --descriptor-type scan_context --sc-lidar-height 0.35

# 5. 车体外参标定（按需覆盖 odom_topic）
ros2 launch backend body_calibration.launch.py odom_topic:=/localization/odometry
```

---

## 对外接口与 REP-105 TF 树

### REP-105 单父 TF 树

```text
map ──(backend_node)──▶ odom ──(adaptive_lio_node)──▶ imu ──(adaptive_lio_node / URDF)──▶ base_link
```

### 核心话题与服务

统一入口的 `odom_frame`、`sensor_frame` 和非空 `body_frame` 会同时传给前后端。
后端独立启动时，这三个参数默认为空，保留 YAML 中的 `common.odom_frame`、
`common.sensor_frame` 和 `common.body.frame`；非空启动参数覆盖 YAML，保留 body 外参。

暖重置使用局部航向坐标约定：当机体 X 轴的水平投影长度小于 0.5 时，改用 Y 轴，
避免近垂直姿态下航向导数放大。坐标约定切换处不保证局部 yaw 连续，
但返回的 `old_from_new` 刚体变换保持物理位姿与机体系速度、重力一致。

| 类别 | 名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| 内部原子协议 | `/frontend/frame` | `localization_interfaces/msg/FrontendFrame` | 同刻后验位姿、真实速度、6×6 协方差与未裁剪局部去畸变点云 |
| 内部原子协议 | `/frontend/odometry` | `localization_interfaces/msg/FrontendOdometry` | 带 `instance_id`/`epoch` 的 50Hz+ 高频预测里程计 |
| 内部原子协议 | `/frontend/session` | `localization_interfaces/msg/FrontendSession` | 进程身份、代次、`reset_required`、`failed`（TransientLocal） |
| 内部重置服务 | `/adaptive_lio/reset_internal` | `localization_interfaces/srv/ResetFrontend` | 后端协调前端执行 18-DoF 精确暖重置或冷重置 |
| 下游输出 | `/localization/odometry` | `nav_msgs/msg/Odometry` | 全局 `map -> imu` 传感器位姿、局部速度与协方差 |
| 下游输出 | `/backend_node/localization_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 经杆臂传播的 `map -> base_link` 车体位姿与协方差 |
| 下游输出 | `/backend_node/localization_state` | `std_msgs/msg/String` | 定位状态（`INITIALIZING/NORMAL/OBS_DEGRADED/SUSPECT/LOST`）与代次 |
| 下游输出 | `/localization/lio_world_cloud` | `sensor_msgs/msg/PointCloud2` | 变换至 `map` 系的实时点云 |
| 控制服务 | `/localization_start` | `std_srvs/srv/SetBool` | `wait_for_start:=true` 时开启传感器准入并重置启动超时 |
| 控制服务 | `/localization_reset` | `std_srvs/srv/Trigger` | 触发前后端协调重置（运动中执行精确暖重置，故障时回退冷重置） |
| 控制服务 | `/stop` | `std_srvs/srv/Trigger` | 停止前端传感器采集与工作线程（用于建图保存前冻结） |
| 控制服务 | `/backend_node/save_map` | `std_srvs/srv/Trigger` | 原子保存优化后全局地图包 |
| 控制服务 | `/backend_node/relocalize` | `std_srvs/srv/Trigger` | `LOST` 状态下手动触发重定位 |

---

## 更多文档

| 文档 | 内容 |
| --- | --- |
| [docs/design.md](docs/design.md) | 融合架构、坐标系/外参/协方差证明、18-DoF 暖重置推导、去 Legacy 清单与实车验收 |
| [src/localization_interfaces/README.md](src/localization_interfaces/README.md) | 原子协议消息与幂等重置事务契约 |
| [src/adaptive_lio/README.md](src/adaptive_lio/README.md) | Adaptive-LIO 算法与独立调优说明 |
| [src/backend/README.md](src/backend/README.md) | 定位后端接口、状态机与离线地图工具 |
| [src/backend/docs/parameters.md](src/backend/docs/parameters.md) | 后端完整参数列表与场景调参建议 |

---

## 许可证

本工作区采用 [GPL-2.0-only](LICENSE)。`adaptive_lio` 与 `livox_ros_driver2` 及第三方子模块保留各自上游许可证。
