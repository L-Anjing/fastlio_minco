<div align="center">

# FAST-LIO × TerrainMinco

### Nav2 规划前端 + 自研地形感知全局规划

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue.svg?style=flat-square&logo=ros)](https://docs.ros.org/en/humble/) [![Nav2](https://img.shields.io/badge/Frontend-Nav2%20planning-9cf.svg?style=flat-square)]() [![Livox](https://img.shields.io/badge/Sensor-MID--360-orange.svg?style=flat-square)]() [![FAST-LIO2](https://img.shields.io/badge/SLAM-FAST--LIO2-green.svg?style=flat-square)]() [![License](https://img.shields.io/badge/License-MIT-yellow.svg?style=flat-square)](LICENSE)

**Livox MID-360** &nbsp;&bull;&nbsp; **FAST-LIO2** &nbsp;&bull;&nbsp; **Terrain-aware A\* + MINCO** &nbsp;&bull;&nbsp; **Nav2 planning front-end** &nbsp;&bull;&nbsp; **ROS 2 Humble**

[系统架构](#系统一览) &nbsp;&bull;&nbsp; [快速开始](#快速开始) &nbsp;&bull;&nbsp; [技术文档](#技术文档) &nbsp;&bull;&nbsp; [配置入口](#配置入口) &nbsp;&bull;&nbsp; [工作区布局](#工作区布局)

</div>

---

> **把雷达看到的世界，变成机器人可以执行的路线。**

本仓库是一套 ROS 2 实车导航工作区：从 MID-360 点云与 IMU 输入开始，完成激光里程计、先验地图重定位、地面与障碍分割，再生成避障且考虑坡道/台阶（待测试）方向的全局路径。规划部分以 Nav2 的规划前端为宿主，规划算法与地形语义为自研实现；导航包负责输出路径，底盘控制由外部程序接入。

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
    P[先验 PCD] -->|地图 + 地形语义| N
    G -->|地面 / 障碍点云| N
    N -->|/plan · nav_msgs/Path| C[外部控制器 / MPC]
```

| 能力 | 组件 | 输出重点 |
| --- | --- | --- |
| 雷达驱动 | `livox_ros_driver2` | MID-360 点云与 IMU |
| 里程计与重定位 | `fast_lio` | `/Odometry`、`/OdometryHighFreq`、TF、先验图对齐 |
| 地面与障碍分割 | `linefit_ground_segmentation_ros` | `/segmentation/ground`、`/segmentation/obstacle` |
| 地形感知全局规划 | `navigation` | `/map`、`/terrain/*` 输入，`/plan` 输出 |

---

## 🚀 快速开始

环境：Ubuntu + ROS 2 Humble。以下命令假设工作区位于 `fastlio_minco`；若放在其他位置，请将该路径替换为实际目录。

### 1. Enviroment Configuration And Package Build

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

#### 1.3 Build

```bash
cd fastlio_minco/
./build.sh
```

脚本会加载 ROS 2 Humble，并以 Release 模式执行 `colcon build --symlink-install`。首次构建前先完成上面的 rosdep 依赖安装；构建完成后在新终端 source `install/setup.bash`。

---

### 2. Prior Map Creation

1. 确认 [`mid360.yaml`](src/fast_lio/config/mapping/mid360.yaml) 中 `pcd_save/pcd_save_en: true`。
2. 启动建图链路；移动机器人完成扫描后按 `Ctrl+C`，FAST-LIO 会按配置保存 PCD。

```bash
cd fastlio_minco/
./launch_mapping.sh
```

`launch_mapping.sh` 会打开独立终端启动 MID-360 驱动和 FAST-LIO mapping，不需要另行启动雷达驱动。

---

### 3. Reloc And Plan

```bash
cd fastlio_minco
./launch_nav_chain.sh
```

脚本会依次启动雷达驱动、先验图重定位、地面分割和 Nav2/RViz。默认先验图为 `src/fast_lio/PCD/scans.pcd`；也可以通过 `MAP_PCD=/绝对路径/地图.pcd` 指定其他地图。重定位成功后，在导航 RViz 中使用 **Nav2 Goal** 设置终点，规划路径通过 `/plan` 发布。

---

## 📚 技术文档

| 包 | 文档内容 |
| --- | --- |
| [`fast_lio`](src/fast_lio/README.md) | 坐标系与外参、建图/重定位链路、高频里程计、配置与诊断 |
| [`navigation`](src/navigation/README.md) | 地形栅格、TerrainMinco 规划器、动态障碍、行为树、路径接口 |
| [`linefit_ground_segmentation_ros`](src/linefit_ground_segmentation_ros/README.md) | 分割节点、车体滤除、话题与参数说明 |
| [`linefit_ground_segmentation`](src/linefit_ground_segmentation/README.md) | LineFit 分割算法库与核心参数 |
| [`pcd_to_occupancy_map`](src/pcd_to_occupancy_map/README.md) | 先验 PCD 转占据栅格与地形语义栅格 |

---

## ⚙️ 配置入口

按以下两类调整，参数旁用 `TODO` 标识。路径相对工作空间根目录；修改后重新编译并重启节点。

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
| [`src/navigation/params/nav2_params.yaml`](src/navigation/params/nav2_params.yaml) | `global_costmap` 的 `robot_radius`、`TerrainMinco.flat_clearance_radius`：车体水平包络；`obstacle_layer.obstacle_mark` 的 `min_obstacle_height / max_obstacle_height`：与分割高度范围匹配。 |

车体包围盒使用 `base_link` 坐标，不随雷达位置平移或翻转。Nav2 高度使用 `map` 坐标，当前平地地面 z=0 时与离地高度比较。

---

## 📂 工作区布局

```text
build.sh
launch_mapping.sh
launch_nav_chain.sh
src/
├── fast_lio/                         # 里程计、重定位与地图生成
├── livox_ros_driver2/                # MID-360 ROS 2 驱动
├── linefit_ground_segmentation/      # 地面分割核心算法库
├── linefit_ground_segmentation_ros/  # ROS 2 分割节点与参数
├── pcd_to_occupancy_map/             # PCD 转占据栅格与地形语义栅格
└── navigation/                       # Nav2 规划前端 + TerrainMinco + RViz
```

> `navigation` 只负责全局路径规划，不发布底盘速度指令。外部控制器订阅 `/plan`，并结合适合控制闭环的速度反馈执行路径。
