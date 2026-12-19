# 08 代价地图、定位与建图

本部分覆盖 `nav2_costmap_2d`、`nav2_voxel_grid`、`nav2_amcl`、`nav2_map_server`、`nav2_loopback_sim`。

## 1. nav2_costmap_2d：分层代价地图

### 1.1 分层结构

```text
Costmap2DROS (LifecycleNode, TF, update thread)
└── LayeredCostmap
    ├── plugins: [StaticLayer, ObstacleLayer, VoxelLayer, InflationLayer, ...]
    └── filters: [KeepoutFilter, SpeedFilter, ...]
        （每个 plugin 均实现 nav2_costmap_2d::Layer）
```

- **`Costmap2D`**（`costmap_2d.hpp`）：基础栅格数据结构。包含 `size_x_/size_y_/resolution_/origin_x_/origin_y_`、`unsigned char *costmap_`；方法 `worldToMap`、`mapToWorld`、`getCost`、`setCost`、`getIndex`、`indexToCells`、`updateOrigin`（滚动窗口平移）、`resetMap`、`getCharMap`。
- **`LayeredCostmap`**（`layered_costmap.hpp`）：维护 master costmap、插件列表、滚动窗口、更新/初始化状态；`updateMap()` 按顺序调用各层 `updateBounds` 与 `updateCosts`。
- **`Costmap2DROS`**（`costmap_2d_ros.hpp`）：生命周期节点，负责参数/插件加载、TF 监听、`mapUpdateLoop`、发布 costmap 与 footprint、清除服务、参数动态回调、状态发布。
- **`Costmap2DPublisher`**：以 `nav_msgs/msg/OccupancyGrid` 发布 `/costmap`（含 metadata）与代价地图，支持 `always_send_full_costmap`、`publish_frequency`。
- **`Footprint`**：机器人足迹多边形（由 `robot_radius` 或 `footprint` 参数生成），提供 `cellInFootprint`、`setPolygon`、`getFootprint` 等。
- **碰撞检查器**：
  - `FootprintCollisionChecker`：在代价地图上做多边形/点碰撞与距离计算，支持 `footprintCost`、`footprintCostAtPose`、`lineCost`（按线段扫描）。
  - `CostmapTopicCollisionChecker`：结合 costmap 订阅与时序容忍做路径碰撞校验（供平滑器/行为使用）。

### 1.2 代价语义

定义于 `cost_values.hpp`：

| 常量 | 值 | 含义 |
| --- | --- | --- |
| `FREE_SPACE` | 0 | 自由空间 |
| `INSCRIBED_INFLATED_OBSTACLE` | 253 | 机器人中心在该栅格内必碰撞（膨胀内切区） |
| `LETHAL_OBSTACLE` | 254 | 致命障碍 |
| `NO_INFORMATION` | 255 | 未知区域 |

### 1.3 更新流程

1. `Costmap2DROS::on_configure`：声明参数、读取 `plugins`/`filters` 列表，通过 `pluginlib` 加载各 `Layer` 并 `initialize`；创建 `LayeredCostmap`、发布器、TF 相关接口、清除服务。
2. `on_activate`：激活地图；若未手动启动更新线程，则启动 `mapUpdateLoop` 线程。
3. `mapUpdateLoop`（频率 `update_frequency`）：
   - 获取当前机器人位姿/TF，必要时更新滚动窗口原点（`updateOrigin`）；
   - 检查 `LayeredCostmap::isInitialized()`；
   - 调用 `updateMap()`：
     - `current_ = true`，对每个插件调用 `updateBounds(...)` 汇总扩展边界；
     - 将 `costmap_` 复位为 `NO_INFORMATION/FREE_SPACE` 等初始状态（依赖 `LayeredCostmap` 配置）；
     - 对每个插件调用 `updateCosts(master_grid, minx, miny, maxx, maxy)`，各层只写入自己负责区域。
   - 触发 `Costmap2DPublisher::publishCostmap()`（受 `publish_frequency` 控制）。
4. 动态参数回调：修改膨胀半径、footprint 等参数会触发插件 `onFootprintChanged`/`reset` 或重建，并按需更新地图。

### 1.4 Layer 接口与插件

基类（`layer.hpp`）：`initialize(parent, name, tf, costmap_ros)`、`activate/deactivate`、`reset`、`isClearable`、`isCurrent`、`getFootprint`、`updateBounds(robot_x, robot_y, robot_yaw, minx, miny, maxx, maxy)`、`updateCosts(master_grid, minx, miny, maxx, maxy)`、`matchSize`、`onFootprintChanged`。

`CostmapLayer`（`costmap_layer.hpp`）提供层内局部栅格、`addExtraBounds`、`useExtraBounds`、`touch`、`copyMapRegion` 等辅助。

| 插件类 | 文件 | 职责与要点 |
| --- | --- | --- |
| `nav2_costmap_2d::StaticLayer` | `plugins/static_layer.cpp` | 订阅 `map`（TF 对齐），按 `map_subscribe_transient_local` 接收静态地图；`subscribe_to_updates`；`trinary`/`scale`/`raw` 模式；`transform_tolerance` |
| `nav2_costmap_2d::ObstacleLayer` | `plugins/obstacle_layer.cpp` | 订阅 `observation_sources`（LaserScan/PointCloud2），经 `ObservationBuffer` 按时间/距离保留观测，支持 `raytrace_range`、`obstacle_range`、`clearing`、`marking` |
| `nav2_costmap_2d::VoxelLayer` | `plugins/voxel_layer.cpp` | 继承 `ObstacleLayer`，使用 `nav2_voxel_grid::VoxelGrid` 进行 3D 体素标记与栅格投影；支持 `publish_voxel_map`、`z_voxels`、`z_resolution`、`origin_z`、`unknown_threshold`、`mark_threshold` |
| `nav2_costmap_2d::InflationLayer` | `plugins/inflation_layer.cpp` | 基于 `DistanceTransform`（OpenMP 并行）计算距离场并膨胀；参数 `inflation_radius`、`cost_scaling_factor`、`inflate_unknown`、`inflate_around_unknown` |
| `nav2_costmap_2d::LegacyInflationLayer` | `plugins/legacy_inflation_layer.cpp` | 旧版膨胀算法（兼容/对比） |
| `nav2_costmap_2d::AsymmetricInflationLayer` | `plugins/asymmetric_inflation_layer.cpp` | 非对称膨胀（如仅前方/特定方向），用于特殊车辆外形 |
| `nav2_costmap_2d::RangeSensorLayer` | `plugins/range_sensor_layer.cpp` | 处理 `sensor_msgs/Range`（红外/超声波），`topics`、`clear_on_max_reading` |
| `nav2_costmap_2d::DenoiseLayer` | `plugins/denoise_layer.cpp` | 去除孤立障碍像素（`connectivity` 4/8 邻域，最小分组大小） |
| `nav2_costmap_2d::PluginContainerLayer` | `plugins/plugin_container_layer.cpp` | 嵌套/容器化加载其他代价地图插件（支持动态参数化组合） |
| `nav2_costmap_2d::KeepoutFilter` | `plugins/costmap_filters/keepout_filter.cpp` | 禁止区域滤波：根据 mask 与 `costmap_filter_info`（`base`/`multiplier`）设置禁行/软代价 |
| `nav2_costmap_2d::SpeedFilter` | `plugins/costmap_filters/speed_filter.cpp` | 速度限制区域：发布 `speed_limit` 话题（`nav2_msgs/msg/SpeedLimit`），自动按 mask 值映射限制百分比/绝对速度 |
| `nav2_costmap_2d::BinaryFilter` | `plugins/costmap_filters/binary_filter.cpp` | 二值 mask 叠加 |
| `nav2_costmap_2d::ZoneParameterFilter` | `plugins/costmap_filters/zone_parameter_filter.cpp` | 区域参数覆盖（支持按区域动态修改控制器参数等扩展） |

### 1.5 核心服务和话题

- 清除服务（`ClearCostmapService`，服务名前缀为节点名）：
  - `/<costmap>/clear_entirely_<costmap>`（`std_srvs/srv/Empty` 或 `ClearEntireCostmap`）
  - `/<costmap>/clear_around_<costmap>`（`nav2_msgs/srv/ClearCostmapAroundRobot`）
  - `/<costmap>/clear_except_<costmap>`（`nav2_msgs/srv/ClearCostmapExceptRegion`）
- 其他服务：`GetCostmap`、`GetCosts`（`nav2_msgs/srv/...`）、`SetFootprint`/动态参数。
- 话题：`costmap`、`costmap_raw`（可选）、`costmap_updates`、`costmap_metadata`；`footprint`（`geometry_msgs/msg/PolygonStamped`）。
- 关键参数：
  - 公共：`update_frequency`、`publish_frequency`、`global_frame`、`robot_base_frame`、`rolling_window`、`width`/`height`、`resolution`、`origin_x/y`、`transform_tolerance`、`robot_radius` 或 `footprint`、`footprint_padding`、`always_send_full_costmap`、`plugins`、`filters`。
  - 局部与全局通常分别配置（全局：`rolling_window: false`；局部：`rolling_window: true`、`width/height` 较小）。

### 1.6 `nav2_voxel_grid`

- 路径：`nav2_voxel_grid/`
- 核心类：`VoxelGrid`（`voxel_grid.hpp`），以扁平数组存储每个体素的状态位（`VoxelStatus`：`UNKNOWN`、`FREE`、`MARKED` 等），支持 `markVoxel`、`clearVoxel`、`markVoxelInMap`、`clearVoxelColumn`、`getVoxelStatus`、`getVoxelColumn`、`reset`、`resize`。
- 被 `VoxelLayer` 用于 3D 观测的累积、射线清除与投影。

## 2. nav2_amcl：自适应蒙特卡洛定位

### 2.1 概述与组件

- 可执行文件/组件：`amcl` / `nav2_amcl::AmclNode`（`nav2_amcl/src/amcl_node.cpp`）
- 核心结构：
  - `nav2_amcl::Map`（`include/nav2_amcl/map/map.hpp`）：加载 `OccupancyGrid`，提供栅格/世界坐标转换、空闲/占据查询、距离查询。
  - 粒子滤波库 `pf/`：`pf.hpp`、`pf_vector.hpp`、`pf_kdtree.hpp`、`pf_pdf.hpp`、`eig3.hpp`（C 风格实现：粒子集合、K-D 树重采样、正态 PDF、特征值分解）。
  - 运动模型插件：`nav2_amcl::DifferentialMotionModel`、`nav2_amcl::OmniMotionModel`（`motion_model/`），参数通过 `robot_model_type` 选择。
  - 传感器模型：`nav2_amcl::Laser` 基类及 `BeamModel`、`LikelihoodFieldModel`、`LikelihoodFieldModelProb`（`sensors/laser/laser.hpp`）；通过 `laser_model_type` 选择；支持 `laser_likelihood_max_dist`、波束参数、混合权重等。
  - `AmclNode`：生命周期节点，负责地图订阅、激光处理、粒子云更新、TF 发布、服务、参数回调、位姿持久化。

### 2.2 处理流程

1. `on_configure`：
   - 读取参数（粒子数、模型类型、坐标系、`scan_topic`、`map_topic`、初始位姿、粒子滤镜/重采样等）；
   - 创建 `map_sub_`、`initial_pose_sub_`、`scan` 订阅与发布器（`amcl_pose`、`particle_cloud`）；
   - 创建服务：`reinitialize_global_localization`、`set_initial_pose`、`request_nomotion_update`；
   - 初始化 `pf` 与运动/激光模型（若配置初始位姿则初始化）。
2. `on_activate`：激活发布器并创建 bond。
3. `mapCallback`：接收地图后更新内部 `Map`，计算似然场（`LikelihoodFieldModel`），按 `always_reset_initial_pose`/`initial_pose` 初始化粒子云。
4. `laserReceived(scan)`：
   - 将激光数据转换到 `base_link` / `odom` 坐标系；
   - 由里程计位姿差计算运动增量 `delta`，调用运动模型对所有粒子施加噪声并预测；
   - 若收到有效激光且满足更新条件，调用 `updateFilter`：
     - 对每个粒子设置权重（激光观测似然）；
     - 归一化权重，按有效粒子数动态调整粒子数量（KLD 采样，`min_particles`–`max_particles`）；
     - 根据 `pf_resample_mode`/随机数阈值决定重采样（K-D 树加速）；
     - 按权重计算均值/协方差，更新当前位姿与 `amcl_pose`。
   - `calculateMaptoOdomTransform`：由滤波位姿与里程计位姿计算 `map->odom`，经 TF 广播（`tf_broadcast`）。
   - 发布 `particle_cloud`，按 `tf broadcast`/`publish_frequency` 节奏发布。
5. 服务处理：
   - `reinitialize_global_localization`：重置全部粒子到自由空间；
   - `set_initial_pose`：按给定位姿与协方差初始化粒子；
   - `request_nomotion_update`：即使机器人未移动也强制一次更新/重采样。
6. 位姿持久化：若 `save_pose_rate >= 0`，定期写入 `~/.ros/amcl_pose_<frame>` 并在下次启动恢复（需 `always_reset_initial_pose` 为 false）。

### 2.3 关键参数

| 参数 | 说明 |
| --- | --- |
| `min_particles` / `max_particles` | 粒子数量范围（默认 500 / 2000） |
| `alpha1..alpha5` | 运动模型噪声系数 |
| `robot_model_type` | `nav2_amcl::DifferentialMotionModel` 或 `nav2_amcl::OmniMotionModel` |
| `laser_model_type` | `likelihood_field`（默认，`LikelihoodFieldModel`）、`beam`、`likelihood_field_prob` |
| `scan_topic` / `map_topic` | 激光与地图话题（默认 `scan` / `map`） |
| `scan_frame` / `base_frame` / `odom_frame` / `global_frame_id` | 坐标系（默认 `base_link`、`odom`、`map`） |
| `transform_tolerance` | TF 发布容忍度 |
| `update_min_d` / `update_min_a` | 触发滤波更新的最小位移/旋转 |
| `resample_interval` | 重采样间隔（次） |
| `initial_pose`（x/y/z/yaw）与 `set_initial_pose` | 启动初始位姿 |
| `tf_broadcast` | 是否广播 `map->odom` |
| `save_pose_rate` / `always_reset_initial_pose` / `first_map_only` | 位姿持久化与地图更新策略 |
| `tf_broadcast`、`z_hit`、`z_max`、`z_rand`、`sigma_hit`、`lambda_short`、`laser_likelihood_max_dist`、`max_beams` | 观测模型参数 |

## 3. nav2_map_server：地图服务

### 3.1 组成

| 组件 | 可执行文件 | 职责 |
| --- | --- | --- |
| `MapServer` | `map_server` | 加载 YAML+图像地图，`map` 锁存话题发布，提供 `map`（`nav_msgs/srv/GetMap`）与 `load_map`（`nav2_msgs/srv/LoadMap`）服务 |
| `MapSaver` | `map_saver`（服务）/ `map_saver_cli` | 订阅地图并按 `SaveMap` 服务或命令行保存为 YAML + 图像（pgm/png 等） |
| `CostmapFilterInfoServer` | 组件 `costmap_filter_info_server`（由 launch 以 `keepout_costmap_filter_info_server` 等名称启动） | 发布 `nav2_msgs/msg/CostmapFilterInfo`（`filter_mask_topic`、`filter_info_topic`、`type`、`base`、`multiplier`） |
| `VectorObjectServer` | `vector_object_server` | 管理多边形/圆等矢量形状，生成占用栅格 `vo_map`，提供 Add/Get/Remove shapes 服务，支持参数配置初始形状、`overlay_type` |
| `map_io` | 库 | `loadMapYaml`、`loadMapFromFile`、`loadMapFromYaml`、`saveMapToFile`、`SaveParameters` 等核心 I/O |
| `map_mode` | 库 | `TRINARY`、`SCALE`、`RAW` 三种栅格映射模式 |

### 3.2 MapServer 流程

1. `on_configure`：
   - 读取 `yaml_filename`（可空）、`topic_name`（默认 `map`）、`frame_id`（默认 `map`）；
   - 若提供了 YAML 则调用 `loadMapResponseFromYaml` 解析 `image`、`resolution`、`origin`、`negate`、`occupied_thresh`、`free_thresh`、`mode`；
   - 创建 `nav_msgs/srv/GetMap` 服务 `map_server/map`、`nav2_msgs/srv/LoadMap` 服务 `map_server/load_map`；
   - 创建锁存发布器（`LatchedPublisherQoS`）发布 `OccupancyGrid`。
2. `on_activate`：激活发布器并在有地图时发布一次。
3. `loadMapCallback`：使用 GraphicsMagick 加载图像（支持 pgm/png/bmp 等），按 `MapMode` 将像素灰度映射为 0–100 或 -1(未知)，构造 `OccupancyGrid`（含 `origin`、`resolution`、`width`、`height`、`data`），更新并再次发布。

### 3.3 MapSaver 流程

- 服务 `map_saver/save_map`（`nav2_msgs/srv/SaveMap`），请求字段含 `map_topic`、`map_url`、`image_format`、`free_thresh`、`occupied_thresh`、`mode` 等。
- 订阅指定地图话题（默认 `map`，使用 transient local），超时 `save_map_timeout` 内等待地图；将栅格转换为图像（GraphicsMagick）写入 `map_url`（自动生成 `.yaml` 与图像文件）。

### 3.4 地图格式

- YAML 关键字段：`image`、`mode`（`trinary`/`scale`/`raw`）、`resolution`、`origin: [x, y, yaw]`、`negate`、`occupied_thresh`、`free_thresh`。
- 图像像素值到占用概率的转换由 `map_io`/`map_mode` 实现；保存时反向转换。

## 4. nav2_loopback_sim：轻量回环仿真

- 路径：`nav2_loopback_sim/`
- 类：`nav2_loopback_sim::LoopbackSimulator`（`loopback_simulator.hpp/.cpp`）、`ClockPublisher`。
- 工作方式：
  1. 加载静态地图（`map` 话题）与参数（`base_frame_id`、`odom_frame_id`、`map_frame_id`、`scan_frame_id`、`scan_publish_rate`、`enable_stamped_cmd_vel`、`initial_pose`、`use_sim_time` 等）；
  2. 订阅控制指令（`cmd_vel` 或 `TwistStamped`）与 `initialpose`；
  3. 以固定高频（`update_duration`）积分机器人运动学，发布 `odom`、`tf(odom->base)`、`tf(map->odom)`（近似直连）；
  4. 基于地图做 2D 射线投射（`raycast`）生成模拟激光 `LaserScan`，发布 `scan`；
  5. `ClockPublisher` 按 `clock_frequency` 发布 `/clock` 并广播时间相关 TF。
- 用途：在没有 Gazebo 的环境中快速验证导航栈、行为树、控制链与简单系统测试；不模拟真实动力学与障碍交互。
- 启动：`ros2 launch nav2_loopback_sim loopback_simulation.launch.py`。

## 5. 模块间关系小结

```mermaid
flowchart LR
    YAML["地图 YAML + 图像"] --> MAP["MapServer<br/>/map 话题 + load_map"]
    MAP --> AMCL["AMCL<br/>粒子滤波 + map->odom TF"]
    MAP --> STATIC["StaticLayer"]
    SCAN["LaserScan / PointCloud2"] --> OBS["ObstacleLayer / VoxelLayer"]
    SCAN --> AMCL
    STATIC --> COSTMAP["Costmap2DROS (global/local)"]
    OBS --> COSTMAP
    VOX["nav2_voxel_grid"] --> VOXEL["VoxelLayer"]
    COSTMAP --> INFL["InflationLayer"]
    COSTMAP --> FILT["Keepout/Speed/Binary/Zone Filters"]
    FILT --> SL["SpeedLimit 话题 -> controller_server"]
    COSTMAP --> PLAN["planner_server"]
    COSTMAP --> CTRL["controller_server"]
    COSTMAP --> BEH["behavior_server"]
    MAP --> LOOP["loopback_sim<br/>射线投射生成 scan"]
```
