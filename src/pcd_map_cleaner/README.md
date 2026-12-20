# pcd_map_cleaner

用标准场地表面筛选 FAST-LIO 拼接图里的多余物体，离线生成定位地图副本。实扫坐标、强度和所有附加字段按原记录保留。处理只删点，遮挡造成的空洞不填。原图和先验输入均只读。

## 构建与运行

在 ROS 2 Humble 和已包含 livox_ros_driver2 的工作区内执行。依赖 PCL、OpenCV、Eigen3、yaml-cpp、JsonCpp、rosbag2_cpp。首次编译用 packages-up-to 构建消息依赖。机器上已有驱动消息包时也可用 packages-select。

```bash
cd /home/zxz/workspace/fastlio_minco
source /opt/ros/humble/setup.bash
colcon build --packages-up-to pcd_map_cleaner --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

OUT="$PWD/src/pcd_map_cleaner/results/map_clean_$(date +%Y%m%d_%H%M%S)"
ros2 run pcd_map_cleaner clean_map \
  --prior "$HOME/workspace/stl_to_pcd/map.pcd" \
  --mesh "$HOME/workspace/stl_to_pcd/model.STL" \
  --input "$PWD/src/fast_lio/PCD/scans.pcd" \
  --config "$PWD/src/pcd_map_cleaner/config/field.yaml" \
  --output "$OUT" \
  --bag "$PWD/rosbag_home/test1"
```

* 单图模式去掉最后一行和上一行的续行符。没有 STL 时再去掉 mesh 参数，使用先验 PCD 的局部平面与栅格外轮廓。
* 必填 prior、input、output。输入实扫图为未压缩 binary PCD，坐标为米，XYZ 均须为有限 float32。先验 XYZ 也需 float32。可选二进制 STL 应与先验点云同框同单位。选择全新或空目录，重复运行不会覆盖已有结果。
* 返回 0 表示处理完成，2 表示配准可信度不足，只生成诊断和配准预览，1 表示输入或处理错误。以退出状态和完整 report.json 为准，异常中断的目录不可直接用于定位。

## 在新场地使用

复制 config/default.yaml。通用设置按 Z 轴朝上、存在占主导的水平面且墙面足够丰富的场地设计。自动配准适合中小型场地。若先验最长轴超过 300 个单位，程序按毫米解释，否则按米解释。可用 prior_scale 或命令行 --prior-scale 0.001 明确指定，命令行优先。场地配置 field.yaml 使用毫米，不绑定实扫起点或柱子位置。

1. 临时体素化后估计水平面，在四个高度带做俯视模板匹配，按 5° 遍历航向，选取 10 组候选。以先验法向量做三阶段鲁棒点到面 ICP，匹配门限为 32、16、8.5 cm，逐步增加参与点数。对称场地应检查朝向和角点，得分接近时用人工初值。默认要求先验点 9.5 cm 内匹配率至少 48%，竖直面至少 18%，内点点到面 RMSE 小于 5 cm，独立候选分差至少 0.025。
2. 人工校准时二选一。initial_pose 写先验米制坐标到实扫坐标的 [tx,ty,tz,roll,pitch,yaw]，角度为度，旋转为 Rz Ry Rx。pairs 写三组以上不共线的 [先验 XYZ, 实扫 XYZ]，双方均为米。人工初值也会进行 ICP 和重合率检查。仅有平面时航向和水平平移不可观测，应补充结构或人工标定，避免仅调低门限。
3. 自动边界由 STL 三角面投影或 PCD 投影闭运算获得。boundary 可替换外轮廓，protect 设置多个永久保护区，两者的 XY 都在缩放后的先验坐标系中。内缩 boundary_margin 默认为 0.10 m，栅格另保守留一格。模型内部缺口用附近实测结构的高度众数估计地面。保护区优先于所有删点规则。
4. 对每个 3 cm 体素计算点到先验采样所支持的 STL 三角面距离，在候选门限处截断。若无 STL，使用 KD 树、局部平面与有限切向容差。每个 0.5 m 局部块按中位数加 4.4478 倍 MAD 和 1 cm 余量确定保护带，默认限制在 4 至 10 cm。15 cm 以外的点作为三维连通簇种子。常规清理在删除前重新核对原始点到表面的距离。
5. remove_compact 控制单图的紧凑障碍物判断。基于支撑面、尺寸、体素密度与边界接触判断，不能识别物体身份。新增固定设备也可能符合这些条件，建议用 protect 保护，或将 remove_compact 设为 false。配置 remove_cylinders 启用跨高度切片圆拟合，可调整 cylinder_radius 和 cylinder_height。示例配置仅以模型内部缺口中的点拟合圆柱，拟合后按实测柱底及径向距离清理。其他场地可将 cylinders_only_in_holes 设为 false，通用配置默认关闭圆柱删除。

6. `trace_feet` 默认开启。对已经确认的物体，程序在其俯视投影外圈采集实测支撑点，按中位数和 MAD 反复排除离群值，拟合局部平面。只有支撑高度集中、采样分布足够且平面稳定时，才沿相连体素向下追踪。先验有高差、模型缺口或边界保护的区域跳过补删。最后逐点比较实测面高度，同一体素里的平台点可单独保留。物体的坐标和平台层高均由数据确定。
   * `foot_padding` 限制追踪超出物体投影的水平距离，默认 0.06 m，本场地取 0.09 m。搜索范围扩大可能覆盖相邻的未建模低矮物件。
   * `foot_clearance` 为实测支撑面上方的最小保留高度，默认 0.025 m。实际保护高度取该值和局部残差稳健标准差的 3.5 倍中较大者，波动过大时放弃追踪。这个局部规则允许删除常规 4 至 10 cm 保护带内的点。需严格维持原保护带时将 `trace_feet` 设为 false。
   * `report.json` 中的 `foot_extension` 记录补删数、使用的保护高度与局部平面。以先验米制原点 `origin_prior_m` 为局部坐标零点，`local_plane` 的三个参数对应 z = ax + by + c。

人工配置示例仅演示格式，使用前替换为实际测量值。

```yaml
prior_scale: 0.001
initial_pose: [-0.51, 0.38, -1.00, 0, 0, -90]
# 或去掉 initial_pose 并设置 pairs
# pairs:
#   - [[0, 0, 1], [-0.51, 0.38, 0]]
#   - [[1, 0, 1], [-0.51, -0.62, 0]]
#   - [[0, 1, 1], [0.49, 0.38, 0]]
protect:
  - [[1.0, 2.0], [1.5, 2.0], [1.5, 2.8], [1.0, 2.8]]
```

## 时序增强

bag 段用于 ROS 2 Livox CustomMsg 和按帧顺序拼接的 FAST-LIO 全量实扫图。topic、skip、lines、filter_num、雷达到车体的行主序旋转和平移、自车过滤框须对应原建图配置。示例 test1 跳过初始化 3 帧。若原图被降采样、重排或重新编码强度，通常无法匹配。

程序按帧检查反射率直方图、总点数与逐点强度。约 5 ms 一段，排除等时刻歧义和强度不符的点，拟合局部刚体变换并剔除残差尾部，重拟合后 P95 低于 2 cm 的窗口才用于射线。对候选体素按帧统计命中和穿过，忽略终点前 13 cm。至少 5 帧穿过且穿过帧数至少为占据帧数的两倍才提供动态证据。证据可扩展到满足条件的连通簇，因此 moving 标签并非每个点独立检验均通过。射线只用于几何差异候选，不改变实扫点坐标。检查失败时丢弃全部临时投票，在 report.json 的 temporal.fallback 写明原因并继续单图模式。

## 查看和接入

包内的 `results/` 仅保存本地生成物，Git 忽略整个目录。以下命令查看已有的增强版。查看单图版时将目录名换成 `map_clean_rack_single`。查看刚生成的结果时，沿用上一步的 `OUT` 即可。

```bash
cd /home/zxz/workspace/fastlio_minco
source install/setup.bash
OUT="$PWD/src/pcd_map_cleaner/results/map_clean_rack"
ros2 launch pcd_map_cleaner view.launch.py result:="$OUT"
```

RViz 默认展示 comparison，灰蓝为保护区，绿色为保留结构，黄色为待复核，红色为紧凑物体，紫色为圆柱，橙红为时序判定删除。可在 Displays 切换原图、清理图、对齐先验、删除点、待复核点。移动原图后可传 input:=绝对路径。六层发布均为完整分辨率，使用 Reliable 和 Transient Local。查看单层时先取消 comparison。

| 文件 | 内容 |
|---|---|
| scans_cleaned.pcd | 保留记录，含所有待复核点 |
| removed.pcd / uncertain.pcd | 删除点和待复核点两个子集 |
| prior_aligned.pcd / comparison.pcd | 变换后的先验与全量着色对比 |
| preview.png | 左侧原图，中间清理图，右侧叠加先验、黄色复核点和红色删除点 |
| alignment.yaml | 单位比例、刚体矩阵、边界及层级轮廓，均按先验米制定义，矩阵方向为先验到实扫 |
| report.json | 配准指标、点数、聚类、圆柱、时序和运行时间 |

确认后以副本启动无硬件静态规划。保留原图作为默认地图。实车仍有临时障碍时必须依靠实时感知避障。

```bash
MAP_PCD="$OUT/scans_cleaned.pcd" bash launch_nav_chain.sh --static
```

## 复测

```bash
colcon test --packages-select pcd_map_cleaner
colcon test-result --test-result-base build/pcd_map_cleaner
python3 src/pcd_map_cleaner/test/audit_field.py "$OUT"
python3 src/pcd_map_cleaner/test/profiles.py "$OUT"
python3 src/pcd_map_cleaner/test/check_consumers.py "$OUT/scans_cleaned.pcd" \
  "$PWD/rosbag_home/test1" "$OUT/check_$(date +%s)"
```

合成回归包含两种带固定凸沿的平台，平台高 0.37 和 0.83 m，实测面分别偏高 18 mm 和偏低 14 mm。开关追踪规则前后按原始索引验证新增删点只来自障碍物。其他测试覆盖矩形、凹口、旋转平移、毫米及米、19 mm 施工偏差、人工对应点、保护区、拒绝配准和输出防覆盖。后面三个脚本仅用于本工作区示例。审计用 NumPy、PyYAML、SciPy，剖面图另需 Matplotlib 和 Noto Sans CJK。消费端检查依赖已构建的 navigation 和 fast_lio，分别使用仅本机的 ROS 域 183 和 184，测试前确保域空闲。验证一次启动重定位成功后即停止回放，未做完整轨迹评估。

### 本地示例结果

输入 scans.pcd 共 6,610,044 点。先验与实扫自动配准内点 RMSE 约 1.31 cm。两份输出均经 PCL 读回和独立二进制比对，按配准后的连续场地轮廓检查，2,880,534 个场外点全部保留。

| 指标 | 原图 | 单图模式 | test1 增强 |
|---|---:|---:|---:|
| 保留点数 | 6,610,044 | 6,476,289 | 6,416,083 |
| 删除点数 | 0 | 133,755 | 193,961 |
| 处理耗时 | — | 13.71 s | 25.70 s |
| 待复核点 | — | 137,173 | 76,808 |
| Nav2 路径通过 | 13/13 | 13/13 | 13/13 |
| 启动重定位 Fine 残差 | 1.6 cm | 2.0 cm | 3.3 cm |

两种模式相对各自旧版均多删除 4,658 点，其中 4,645 点落在一级平台架子检查框内。框内先验平台以上 4 至 10 cm 的点从旧版 3,216 点降至 23 点。新拟合实测面上下 2.5 cm 内的 3,478 点全部保留。旧版使用相同检查框和高度基准。下列命令按原始点顺序比较同模式、同配准的两份结果，输出 rack_comparison.png 和 rack_comparison.json。检查框坐标只出现在测试脚本中。

```bash
PKG="$PWD/src/pcd_map_cleaner"
python3 -B "$PKG/test/compare_rack.py" "$PKG/results/map_clean_result" "$PKG/results/map_clean_rack"
```

场内距先验采样点 4 cm 内的 3,297,092 点中有 1,208 点被删除，均在一级平台高度附近。原实扫 Z = 0.60 ± 0.035 m 检查框包括低矮架脚，框内删除了 1,199 / 4,691 点。以上两个范围有重叠。地面、二级平台、坡道、楼梯和墙沿的近模型抽查区均未删点。手选区域只反映位置，无法据此证明架子已全部移除或真实细节零误删。两份清理图均成功重定位，原图对同一采集包首次匹配的残差更小。以上结果不证明定位精度提升。
