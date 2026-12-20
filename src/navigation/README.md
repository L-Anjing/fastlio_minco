# Navigation：地形感知全局规划

`navigation` 基于 Nav2 的 `planner_server` 与 `bt_navigator`，接收目标点和地图/障碍/地形输入，输出平滑的全局路径 `/plan`。该包不包含局部控制器、速度平滑器或底盘驱动。

## 数据流

```text
/map + /segmentation/{obstacle,ground} → global_costmap ─┐
/map + /terrain/{type,direction,topology} ───────────────┴→ TerrainMincoPlanner → /plan
                                                                    └→ /terrain_minco/plan_meta
```

[pcd_to_occupancy_map](../pcd_to_occupancy_map/README.md) 从先验 PCD 生成地图与地形。实车模式额外接入 LineFit 的障碍和地面点云。

## 规划器

插件 `navigation/TerrainMincoPlanner` 先在滚动全局 costmap 上运行地形语义 A*，再将路线简化并交给分段五次 MINCO 优化，输出标准 `nav_msgs/msg/Path`。

- 平地搜索按 `TerrainMinco.flat_clearance_radius` 过滤车身中心，当前为 0.35 m。正方形的几何外接圆半径约 0.424 m，因此新路径和缓存路径都要按车身轮廓复核转向和移动中扫过的栅格，碰到障碍格或越出地图即拒绝。
- 坡道/台阶使用沿 `/terrain/direction` 对齐的矩形包络，并在搜索与轨迹验收时限制路径切线方向；默认最大偏角约 15°，地面与中层之间坡道上行、楼梯下行，中层与高层之间楼梯双向。
- Nav2 软膨胀默认关闭。规划器仍根据先验地图和实时障碍栅格检查硬净空与车身轮廓。
- `seed_spacing`、`output_spacing`、`validation_spacing` 分别控制初始路线采样、输出路径采样和最终验证采样。

在 [`params/nav2_params.yaml`](params/nav2_params.yaml) 修改 `global_costmap.global_costmap.ros__parameters.footprint` 后重启。插件从 Nav2 轮廓计算半长、半宽。省略 `flat_clearance_radius` 时，搜索半径回退到几何外接圆半径。只有启用 `inflation_layer.enabled` 后，`inflation_radius` 才生效。当前底盘以 `base_link` 为中心，边长 0.60 m，额外填充为零。

## 静态三层规划

在工作区根目录运行以下命令。需要 ROS 2 Humble 的 Nav2 planner、BT navigator、lifecycle manager 和 RViz 插件。新环境可用根目录说明中的 `rosdep install` 安装。

```bash
bash launch_nav_chain.sh --static
```

1. 等待地图加载和 Navigation 显示 active。离线模式由 `static_pose.py` 发布 `map → base_link`，没有 AMCL，Localization 显示 inactive 属正常现象。
2. 用 **2D Pose Estimate** 在可通行区域拖出起点和朝向。默认起点为 (9.0, -2.125) m，朝向坡道。青色正方形显示 `/global_costmap/published_footprint`。
3. 用 **Nav2 Goal** 设置目标。例如选深蓝色高台内 (5.075, -5.4) m 附近。粉色 `/plan` 经绿色坡道和橙色台阶到达高台。目标激活时行为树会继续请求规划，修改起点也会触发重规划。这里仅展示路径，不模拟车辆跟踪。

脚本使用 `ROS_LOCALHOST_ONLY=1` 和独立域 187，可用 `STATIC_ROS_DOMAIN_ID` 调整。离线 Nav2 使用完整静态地图，关闭实时障碍层和额外膨胀。实车入口仍使用 FAST-LIO 位姿和滚动代价地图。不要让离线 TF 和实车 TF 进入同一 ROS 域。

可追加 `use_rviz:=false` 无界面测试，通过 `/initialpose`、`/goal_pose` 设起终点。追加 `use_nav2:=false` 可使用独立规划器，此时使用 **2D Goal Pose**，起点默认 (1.0, -0.5) m。

在另一终端复测当前场地的路径。测试会发布起终点，务必使用与实车分开的 ROS 域。可从地图原点 (0, 0) m 朝向地图正 X 轴出发，经坡道到第一层 (3.7, -3.2) m。

```bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187
python3 src/navigation/test/check_static_routes.py
```

A* 先检查有向图。平地只在同一区域扩展，跨层使用逐格验证的直线通道。平滑保留出入口和通道内部锚点，输出和缓存复用再次检查通道方向、边界和占据状态。先验图缺失、图层时间或几何不匹配时暂停规划。未观测区域不作为通道。

先验栅格与 Nav2 全局代价地图分辨率均为 0.03 m。路径输出间距为一格（0.03 m），轨迹校验间距为半格（0.015 m）。静态与实车入口共用 0.60 × 0.60 m 正方形轮廓，实车使用前需核对车体实际包络和安全余量。

静态演示默认在出入口周围 1.42 m 内使用与通道轴线对齐的方形车体，适用于能够保持车身朝向并横移的底盘。路径姿态仍表示轨迹切向，不能用它推断车身实际朝向。传 `aligned_landing_radius:=0.0` 时，平台按平地规则检查，与实车默认设置一致。LineFit 仍可能把上层路面或踏步标为实时障碍。

## 动态障碍与实时性

实车模式下，全局代价地图以 20 Hz 更新、10 Hz 发布，行为树以 10 Hz 请求路径安全检查。障碍层用 `/segmentation/obstacle` 标记和清除障碍，用 `/segmentation/ground` 清除旧障碍，射线清除范围为 12 m。障碍移走后仍需持续发布最新观测，包括空障碍帧，并让清除射线覆盖旧障碍格。只停发障碍点云可能使上一帧继续标记旧障碍。离线 `--static` 模式关闭实时障碍层。

每次请求都检查接入段和缓存路径剩余段。只有先验图层、拓扑、窗口几何和当前 costmap 数据均未变化时，才复用预处理结果。通道中允许向前寻找符合偏角限制的接入点，并暂停可选的缩短路线优化。障碍进入安全走廊、目标改变或机器人明显偏离时，缓存失效并运行新的 A* + MINCO。障碍减少后则按 `costmap_stable_time`、`optimization_check_frequency`、`optimization_cooldown` 和 `minimum_length_improvement_ratio` 控制可选的路线优化，避免小幅波动引发频繁换路。

若路径变化过频，检查 `/terrain_minco/plan_meta.reason` 和 planner 日志：`obstacle_entered_corridor` 表示新 costmap 判定路径被挡；`robot_deviated` 表示机器人相对缓存路径偏离；`goal_changed` 表示目标变化。也应在 RViz 同时查看 `/segmentation/obstacle` 与 `/global_costmap/costmap`，区分感知、清除和规划器问题。

## 路径接口

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/plan` | `nav_msgs/msg/Path` | 当前完整全局几何路径；外部控制器应整体替换旧路径 |
| `/terrain_minco/plan_meta` | `navigation/msg/PlanMeta` | 路径身份和本次发布信息 |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | 规划器实际使用的合成 costmap |

外部控制器应检查 `PlanMeta.status`。只有 `VALID=1` 与相同 header 的 `/plan` 配对。收到 `REPLANNING=2`（旧路径失效，正在重算）或 `BLOCKED=3`（本次规划失败）时应停止使用旧路径，等待新的有效路径。这两种状态没有配对的有效路径。规划器不直接向底盘发送停车指令。

`path_id` 在接受新路径时递增，`publish_seq` 在每次发布状态时递增。`replanned` 表示是否新规划，`path_start_s` 表示当前位置在原路径最近采样点的弧长，`reason` 给出复用、重规划或失败原因。

## 行为树与启动

行为树位于 [`behavior_trees/plan_to_pose.xml`](behavior_trees/plan_to_pose.xml)。Nav2 收到目标后立即规划。若规划失败，`NavigateToPose` 保持激活，每次失败后等待 500 ms 再用最新位置和代价地图重试。障碍清除或起点恢复可通行后，无需重新下发目标。永久不可达的目标也会持续重试，直到取消或被新目标替换。直接调用 `ComputePathToPose` 和独立规划器仍为单次请求。

```bash
ros2 launch navigation bringup_navigation.py
```

启动参数和 RViz 延时定义在 [`launch/bringup_navigation.py`](launch/bringup_navigation.py)。组合式 Nav2 节点及 lifecycle 管理位于 [`launch/navigation_launch.py`](launch/navigation_launch.py)。独立调试时需确保 `map → base_link` TF、`/map` 和地形栅格已可用。

## RViz

[`rviz/nav2.rviz`](rviz/nav2.rviz) 展示先验地图、全局 costmap、规划路径与地形叠加。排查动态障碍时同时打开障碍点云和全局 costmap：前者验证分割输出，后者验证代价层合成结果。
