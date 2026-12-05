# LineFit Ground Segmentation ROS

ROS 2 分割节点把 Livox 点云划分为地面和障碍两路，供导航 costmap 做射线清除与障碍标记。

## 话题

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 输入 | `/livox/lidar/pointcloud` | `sensor_msgs/msg/PointCloud2` | MID-360 原始点云 |
| 输出 | `/segmentation/ground` | `sensor_msgs/msg/PointCloud2` | 地面点，供 costmap 清除旧障碍 |
| 输出 | `/segmentation/obstacle` | `sensor_msgs/msg/PointCloud2` | 障碍高度带内的点，供 costmap 标记障碍 |

默认配置：[`launch/segmentation_params.yaml`](launch/segmentation_params.yaml)，启动入口：[`launch/segmentation.launch.py`](launch/segmentation.launch.py)。

## 处理顺序

1. 按输入消息时间戳查询一次 `livox_frame -> base_link` 安装 TF；不可用时跳过整帧，不用 `z + sensor_height` 猜测倒装点的高度。
2. 在配置的车体三维包围盒内删除自身回波；包围盒外的近距离物体仍保留。
3. `gravity_aligned_frame: base_link` 时复用安装 TF 的旋转，仍以雷达为原点、地面 `z=-sensor_height` 做原有径向分箱与拟合。平地仅校正安装方向，不查询 `base_link_hf`。留空保留正装原始点分割方式。
4. 以完整安装 TF 算出的车体系高度判断障碍范围；高度带内的点即使被 LineFit 标为 Ground 也输出至 obstacle，不同时输出至 ground。低于高度带且标签为 Ground 的点才用于清除。无效 XYZ 点丢弃。
5. 输出坐标和 frame 保持原始雷达系。`restamp_output: true` 仍按现有策略给两路输出设置同一当前 ROS 时间；false 保留采样时间。本轮未改时间策略。

## 常用参数

| 参数 | 当前值 | 作用 |
| --- | ---: | --- |
| `n_threads` | 4 | 分割算法使用的工作线程数 |
| `r_max` | 11.0 m | 参与处理的最大径向距离 |
| `n_bins` / `n_segments` | 120 / 360 | 径向与角度方向的分区数量 |
| `sensor_height` | 0.6154 m | 雷达相对地面的安装高度 |
| `max_dist_to_line` | 0.10 m | 点到拟合地面线的最大距离 |
| `min_slope` / `max_slope` | -0.4 / 0.4 | 地面线坡度判定范围 |
| `obstacle_min_height` / `obstacle_max_height` | 0.15 / 1.5 m | 运行 YAML 保持不变 |
| `self_filter.box_min` / `box_max` | `[-0.7,-0.7,-0.1]` / `[0.7,0.7,1.4]` m | 保留现有车体尺寸 |
| `restamp_output` | true | 将输出消息时间戳改为当前 ROS 时间 |
| `visualize` | false | 打开算法可视化调试 |

实际参数以 YAML 为准。传感器高度、车体盒和障碍高度范围应按实车尺寸核对；错误包围盒会删除真实障碍或把车体回波送进 costmap。

## 运行检查

```bash
ros2 launch linefit_ground_segmentation_ros segmentation.launch.py
ros2 topic hz /livox/lidar/pointcloud
ros2 topic hz /segmentation/ground
ros2 topic hz /segmentation/obstacle
```

用 RViz 查看输入与两路输出，并确认点云 frame 能通过 TF 转换到 `base_link`/`map`。若 costmap 留下移动障碍的旧栅格，需进一步检查地面清除点云和 clearing 射线是否覆盖旧位置。

## 平地离线回归

加载本机 ROS 2 环境后，在工作空间根目录执行：

```bash
bash build.sh --packages-up-to linefit_ground_segmentation_ros --executor sequential
source install/setup.bash
ctest --test-dir build/linefit_ground_segmentation_ros --output-on-failure
```

测试直接注入模拟静态 TF 和合成点云，调用现有节点回调；不启动雷达驱动、FAST-LIO 或 Nav2，也不进行实机测试。测试程序不安装为节点。覆盖正装/倒装、静态 TF 时间范围、缺失 TF 不发布、原始坐标和两种时间戳策略、低矮障碍与车体过滤、无效点、点数/分段数不能整除线程数及少于线程数的情况。

本轮定向 CMake 编译、安装完成，CTest 的 `observation_pipeline` 通过（1/1，0.28 s）。运行 YAML 与修改前逐字节一致；离线 overlay 的上下游高度范围一致。colcon 在此执行环境停滞后已中断，编译结果来自上述两包的直接 CMake 构建，不声称完整 colcon 构建或实机测试通过。

`test/flat_obstacle_params.yaml` 仅是离线实验 overlay，不由正常 launch 加载。它设置 0.05～0.30 m 高度带并提供匹配的 Nav2 源高度过滤；运行参数仍为 0.15～1.5 m。由于 `max_dist_to_line=0.10`，6 cm 点可能被原始 LineFit 标为 Ground，测试检查最终输出会把它归为障碍且不会同时作为地面清除点。该实验范围未验证整机碰撞覆盖，不能作为实机运行配置。

## 本轮源码结论与边界

- 历史 `65959e8` 的配置为 `gravity_aligned_frame: ""`，不经过旋转分支；`56299c1` 启用 `base_link` 并修复了该分支未初始化的 Eigen 矩阵。仓库没有明确标注“正装实测通过”的 tag，以上是可核对的代码差异，不替代历史实测记录。更早的 `e2ce58e` 直接保留输入 stamp；`65959e8` 已引入当前的 `restamp_output=true`，并非本轮倒装修复新增。
- FAST-LIO 的 `publish_static_sensor_transforms()` 用静态广播发布 `base_link -> livox_frame -> imu_link`；驱动的 frame_id 为 `livox_frame`。真正的静态变换不因输入时间晚于发布时刻而产生 future extrapolation。启动时尚未收到 `/tf_static`、frame 名称/发布源错误会导致查询失败；`base_link_hf` 要经 `odom` 的动态链路，不能据此认定静态 TF 延迟。没有现场完整错误日志，无法确定当时属于哪一种。
- 本轮删除两次独立查询及错误高度回退；安装变换有效后，过滤/高度使用完整变换，LineFit 使用同一变换的旋转部分。保留雷达原点、分箱和高度定义。两处线程分工改为先乘后除以覆盖余数；拒绝 NaN/Inf，避免它们进入分箱/拟合。
- 输出 restamp 会改变 Nav2/RViz 查询全局动态 TF 的时刻，但不影响本节点之前的静态查询。尚无证据证明它是当前静态查询失败的原因，所以保留策略；全局 TF 时间覆盖仍需另行验证。
- 当前 Nav2 的 obstacle_mark 最低高度为 map 系的 0.08 m。默认上游最低 0.15 m 时不构成平地冲突；离线实验若只把上游改成 0.05 m，则 0.05～0.08 m 会被下游再次滤掉，因此单独提供匹配 overlay。未修改 Nav2 运行配置和融合算法。
- TF 失败时本节点不发布空云冒充自由空间；但 Nav2 `observation_persistence=0` 仍保留最近一帧，而非自动擦除旧栅格，`expected_update_rate=0` 不报告观测超时。失去输入时旧障碍可能重复标记；清除射线稀疏、11 m 上游截断及静态层已有占据也会影响清除。本轮仅记录，不增加清除云、TTL 或其他地图机制。
- 尚需实机验证：倒装安装 TF 是否唯一且持续可见、两路点云连续性、Nav2/RViz 动态 TF 时间覆盖、旧障碍射线清除效果及完整碰撞覆盖。
