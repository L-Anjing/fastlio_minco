<div align="center">

# FAST-LIO × TerrainMinco

### Nav2 规划前端 + 自研地形感知全局规划

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue.svg?style=flat-square&logo=ros)](https://docs.ros.org/en/humble/) [![Nav2](https://img.shields.io/badge/Frontend-Nav2%20planning-9cf.svg?style=flat-square)]() [![Livox](https://img.shields.io/badge/Sensor-MID--360-orange.svg?style=flat-square)]() [![FAST-LIO2](https://img.shields.io/badge/SLAM-FAST--LIO2-green.svg?style=flat-square)]() [![License](https://img.shields.io/badge/License-MIT-yellow.svg?style=flat-square)](LICENSE)

**Livox MID-360** &nbsp;&bull;&nbsp; **FAST-LIO2** &nbsp;&bull;&nbsp; **Terrain-aware A\* + MINCO** &nbsp;&bull;&nbsp; **Nav2 planning front-end** &nbsp;&bull;&nbsp; **ROS 2 Humble**

[系统架构](#系统一览) &nbsp;&bull;&nbsp; [快速开始](#快速开始) &nbsp;&bull;&nbsp; [离线地图清理](#离线地图清理) &nbsp;&bull;&nbsp; [技术文档](#技术文档) &nbsp;&bull;&nbsp; [配置入口](#配置入口) &nbsp;&bull;&nbsp; [工作区布局](#工作区布局)

</div>

---

> **把雷达看到的世界，变成机器人可以执行的路线。**

本仓库是一套 ROS 2 实车导航工作区：从 MID-360 点云与 IMU 输入开始，完成激光里程计、先验地图重定位、地面与障碍分割，再生成避障且考虑坡道/台阶方向的全局路径。规划部分以 Nav2 的规划前端为宿主，规划算法与地形语义为自研实现；导航包负责输出路径，底盘控制由外部程序接入。

> 🎬 **实车演示视频**
> <div align="center">
>   <!-- 在此处插入您的视频，例如： <video src="your_video.mp4" controls width="100%"></video> 或 HTML iframe -->
>   <p><em>( Update sooner )</em></p>
> </div>

---

## 🗺️ 系统一览

```mermaid
flowchart LR
    L[Livox MID-360] -->|点云 + IMU| F[FAST-LIO2]
    L -->|实时点云| G[地面分割]
    F -->|里程计 / TF| R[先验图重定位]
    R -->|map → odom| N[TerrainMinco 导航]
    F -->|建图保存| S[实扫 PCD]
    S -->|直接使用| P[定位与规划地图]
    S --> D[可选离线清理]
    M[场地先验 PCD / 可选 STL] --> D
    D -->|清理副本| P
    P --> R
    P -->|地图 + 地形语义| N
    G -->|地面 / 障碍点云| N
    N -->|/plan · nav_msgs/Path| C[外部控制器 / MPC]
```

| 能力 | 组件 | 输出重点 |
| --- | --- | --- |
| 雷达驱动 | `livox_ros_driver2` | MID-360 点云与 IMU |
| 里程计与重定位 | `fast_lio` | `/Odometry`、`/OdometryHighFreq`、TF、先验图对齐 |
| 离线地图清理 | [`pcd_map_cleaner`](src/pcd_map_cleaner/README.md) | 场地模型配准、场内障碍物清理、场外定位特征保留、RViz 对比 |
| 地面与障碍分割 | `linefit_ground_segmentation_ros` | `/segmentation/ground`、`/segmentation/obstacle` |
| 地形感知全局规划 | `navigation` | `/map`、`/terrain/*` 输入，`/plan` 输出 |

---

## 🚀 快速开始

环境：Ubuntu + ROS 2 Humble。以下命令假设工作区位于 `fastlio_minco`；若放在其他位置，请将该路径替换为实际目录。

### 1. 环境配置与编译

#### 1.1 依赖安装

```bash
# 克隆主仓库及所有子模块
git clone --recurse-submodules https://github.com/L-Anjing/fastlio_minco.git
cd fastlio_minco
source /opt/ros/humble/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro humble -y
```

#### 1.2 配置文件参数修改

按下方[配置入口](#配置入口)中的文件路径修改参数。按“雷达安装外参”和“机器人本体尺寸与障碍范围”两类同步检查；相关参数旁已标注 `TODO`。

#### 1.3 编译工作区

```bash
source /opt/ros/humble/setup.bash
./build.sh
source install/setup.bash
```

从工作区根目录运行以上命令。脚本要求当前终端已加载 ROS 2 环境，并以 Release 模式执行 `colcon build --symlink-install`。只编译清理包及其工作区依赖时，使用 `./build.sh --packages-up-to pcd_map_cleaner`。

---

### 2. 生成实扫地图

1. 确认 [`mid360.yaml`](src/fast_lio/config/mapping/mid360.yaml) 中 `pcd_save/pcd_save_en: true`。
2. 启动建图链路；移动机器人完成扫描后按 `Ctrl+C`，FAST-LIO 会按配置保存 PCD。

```bash
./launch_mapping.sh
```

`launch_mapping.sh` 会打开独立终端启动 MID-360 驱动和 FAST-LIO mapping，不需要另行启动雷达驱动。

---

### 离线地图清理

**此步骤可选。** 如果有标准场地模型，可在建图结束后用 [`pcd_map_cleaner`](src/pcd_map_cleaner/README.md) 自动清理场内的人车残影、临时支架等。程序把场地模型对齐到实扫坐标系，保留场外点、边界保护带和待复核点。输出沿用实扫点的原始字段、坐标和相对顺序，不覆盖原图，也不填补遮挡空洞。

在工作区根目录运行下列示例。将 `MODEL` 指向本地模型目录，`--prior` 指定标准场地 PCD，`--input` 指定 FAST-LIO 实扫地图。只有先验 PCD 时可去掉 `--mesh` 一行。

```bash
source install/setup.bash
PKG="$PWD/src/pcd_map_cleaner"
MODEL="$HOME/workspace/stl_to_pcd"
OUT="$PKG/results/map_clean_$(date +%Y%m%d_%H%M%S)"
ros2 run pcd_map_cleaner clean_map \
  --prior "$MODEL/map.pcd" \
  --mesh "$MODEL/model.STL" \
  --input "$PWD/src/fast_lio/PCD/scans.pcd" \
  --config "$PKG/config/field.yaml" \
  --output "$OUT"
```

- **可选多帧验证**。有对应的原始雷达包时，在命令末尾追加 `--bag "$PWD/rosbag_home/test1"`。匹配失败会退回单图模式，原因记录在 `report.json`。
- **更换场地**。从 [通用配置](src/pcd_map_cleaner/config/default.yaml) 开始，核对模型单位和永久保护区 `protect`。[示例配置](src/pcd_map_cleaner/config/field.yaml) 使用毫米制模型，启用临时圆柱识别和架脚追踪。程序从已确认物体向下追踪，按附近实测平台拟合保护面，无需输入架子坐标。
- **复核结果**。配准可信度不足时不会生成清理图。成功后先检查 `preview.png`，再用 RViz 对比原图、删除点和待复核点。模型未包含的固定设备也可能被判为临时障碍物。生成的地图、报告和日志保存在包内的 `results/`，由 Git 忽略。

在同一终端依次执行以下命令。退出对比窗口后，用清理副本进行无硬件静态规划。

```bash
ros2 launch pcd_map_cleaner view.launch.py result:="$OUT"
MAP_PCD="$OUT/scans_cleaned.pcd" ./launch_nav_chain.sh --static
```

本地示例的单图和 Rosbag 增强模式均保留了全部 2,880,534 个场外点，均通过 13 条静态路线测试。详见[验证结果与局限](src/pcd_map_cleaner/README.md#本地示例结果)。

---

### 3. 重定位与规划

```bash
./launch_nav_chain.sh
```

脚本会依次启动雷达驱动、先验图重定位、地面分割和 Nav2/RViz。默认使用 `src/fast_lio/PCD/scans.pcd`。要用上一步复核过的副本重定位，在同一终端改用 `MAP_PCD="$OUT/scans_cleaned.pcd" ./launch_nav_chain.sh`。重定位成功后，在导航 RViz 中使用 **Nav2 Goal** 设置终点，规划路径通过 `/plan` 发布。

---

## 📚 技术文档

| 包 | 文档内容 |
| --- | --- |
| [`fast_lio`](src/fast_lio/README.md) | 坐标系与外参、建图/重定位链路、高频里程计、配置与诊断 |
| [`pcd_map_cleaner`](src/pcd_map_cleaner/README.md) | 场地配准、边界保护、局部支撑面拟合、Rosbag 验证、输出与复测 |
| [`navigation`](src/navigation/README.md) | 地形栅格、TerrainMinco 规划器、动态障碍、行为树、路径接口 |
| [`linefit_ground_segmentation_ros`](src/linefit_ground_segmentation_ros/README.md) | 分割节点、车体滤除、话题与参数说明 |
| [`linefit_ground_segmentation`](src/linefit_ground_segmentation/README.md) | LineFit 分割算法库与核心参数 |
| [`pcd_to_occupancy_map`](src/pcd_to_occupancy_map/README.md) | 先验 PCD 转占据栅格与地形语义栅格 |

---

## ⚙️ 配置入口

按以下两类调整，参数旁用 `TODO` 标识。路径相对工作空间根目录；修改后重新编译并重启节点。

### 三层地图与静态规划

[先验地图与人工校正](src/pcd_to_occupancy_map/README.md) · [静态规划与路线复测](src/navigation/README.md#静态三层规划)

```bash
bash launch_nav_chain.sh --static
```

离线模式使用场地 PCD 和独立的本机 ROS 域 187，不启动雷达、定位或底盘。等 RViz 的 Navigation 显示 active 后，用 **2D Pose Estimate** 设置起点，用 **Nav2 Goal** 拖出目标朝向。青色方框是 Nav2 发布的底盘轮廓，粉色线是 `/plan`。不加 `--static` 时使用实车定位提供的起点。

### 雷达安装外参

| 配置文件路径 | 需同步修改的参数 |
| --- | --- |
| [`src/fast_lio/config/mapping/mid360.yaml`](src/fast_lio/config/mapping/mid360.yaml) | `robot_extrinsic`：安装旋转 `lidar_to_robot_R`、安装位置 `lidar_to_robot_T`。 |
| [`src/linefit_ground_segmentation_ros/launch/segmentation_params.yaml`](src/linefit_ground_segmentation_ros/launch/segmentation_params.yaml) | `sensor_height`：同步实际离地高度；当前地面为 `base_link.z=0`，与外参 T.z 一致。 |

倒装时 `gravity_aligned_frame` 保持 `base_link`，同一 MID-360 的内部 `sensor_extrinsic` 不随安装位置修改。

### 机器人本体尺寸与障碍范围

| 配置文件路径 | 需同步核对的参数 |
| --- | --- |
| [`src/fast_lio/config/mapping/mid360.yaml`](src/fast_lio/config/mapping/mid360.yaml) | `self_filter.box_min / box_max`：车体过滤包围盒。 |
| [`src/linefit_ground_segmentation_ros/launch/segmentation_params.yaml`](src/linefit_ground_segmentation_ros/launch/segmentation_params.yaml) | `self_filter.box_min / box_max`：同步车体包围盒；`obstacle_min_height / obstacle_max_height`：障碍高度范围。 |
| [`src/navigation/params/nav2_params.yaml`](src/navigation/params/nav2_params.yaml) | `global_costmap.footprint` 定义以 `base_link` 为中心的 0.60 × 0.60 m 正方形。`TerrainMinco.flat_clearance_radius` 控制平地搜索半径，当前为 0.35 m，发布前按方形轮廓检查碰撞。`obstacle_layer.obstacle_mark` 的 `min_obstacle_height / max_obstacle_height` 应与分割高度范围匹配。 |

车体包围盒使用 `base_link` 坐标，不随雷达位置平移或翻转。Nav2 高度使用 `map` 坐标，当前平地地面 z=0 时与离地高度比较。

---

## 📂 工作区布局

```text
build.sh
launch_mapping.sh
launch_nav_chain.sh
src/
├── fast_lio/                         # 里程计、重定位与地图生成
├── pcd_map_cleaner/                  # 场地模型辅助清理、地图审计与 RViz 对比
├── livox_ros_driver2/                # MID-360 ROS 2 驱动
├── linefit_ground_segmentation/      # 地面分割核心算法库
├── linefit_ground_segmentation_ros/  # ROS 2 分割节点与参数
├── pcd_to_occupancy_map/             # PCD 转占据栅格、地形语义栅格及平台和通道拓扑消息
└── navigation/                       # Nav2 规划前端 + TerrainMinco + RViz
```

> `navigation` 只负责全局路径规划，不发布底盘速度指令。外部控制器订阅 `/plan`，并结合适合控制闭环的速度反馈执行路径。
