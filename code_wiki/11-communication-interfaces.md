# 11 通信接口参考

本文汇总 Nav2 对外的 Action、Service、Topic、Message、错误码与 TF 约定。接口名均为源码中的默认名，未考虑 launch 中可能的 remapping/namespace。

## 1. Action 接口

### 1.1 总览

| Action 名 | 类型（`nav2_msgs/action/`） | 服务器 | 请求字段（核心） | 结果/反馈（核心） |
| --- | --- | --- | --- | --- |
| `navigate_to_pose` | `NavigateToPose` | `bt_navigator` | `pose`、`behavior_tree` | Result：`error_code/error_msg`；Feedback：`current_pose`、`navigation_time`、`estimated_time_remaining`、`number_of_recoveries`、`distance_remaining`、`position_tracking_error`、`heading_tracking_error` |
| `navigate_through_poses` | `NavigateThroughPoses` | `bt_navigator` | `poses`、`behavior_tree` | Result：`error_code/error_msg`、`waypoint_statuses`；Feedback：额外 `number_of_poses_remaining`、`waypoint_statuses` |
| `compute_path_to_pose` | `ComputePathToPose` | `planner_server` | `goal`、`start`、`viapoints`、`planner_id`、`use_start` | Result：`path`、`planning_time`、`error_code`、`error_msg` |
| `compute_path_through_poses` | `ComputePathThroughPoses` | `planner_server` | `goals`、`start`、`planner_id`、`use_start` | Result：`path`、`last_reached_index`、`planning_time`、`error_code`、`error_msg` |
| `follow_path` | `FollowPath` | `controller_server` | `path`、`controller_id`、`goal_checker_id`、`progress_checker_id`、`path_handler_id` | Result：`result`、`error_code`、`error_msg`；Feedback：`tracking_feedback` |
| `smooth_path` | `SmoothPath` | `smoother_server` | `path`、`smoother_id`、`max_smoothing_duration`、`check_for_collisions` | Result：`path`、`smoothing_duration`、`was_completed`、`error_code/error_msg` |
| `spin` | `Spin` | `behavior_server` | `target_yaw`、`time_allowance`、`disable_collision_checks` | Result：`total_elapsed_time`、`error_code/error_msg`；Feedback：`angular_distance_traveled` |
| `backup` | `BackUp` | `behavior_server` | `target`（Point）、`speed`、`time_allowance`、`disable_collision_checks` | Result：`total_elapsed_time`、`error_code/error_msg`；Feedback：`distance_traveled` |
| `drive_on_heading` | `DriveOnHeading` | `behavior_server` | 同 BackUp | 同 BackUp |
| `wait` | `Wait` | `behavior_server` | `time` | Result：`total_elapsed_time`、`error_code/error_msg`；Feedback：`time_left` |
| `assisted_teleop` | `AssistedTeleop` | `behavior_server` | `time_allowance` | Result：`total_elapsed_time`、`error_code/error_msg`；Feedback：`current_teleop_duration` |
| `follow_waypoints` | `FollowWaypoints` | `waypoint_follower` | `poses`、`number_of_loops`、`goal_index` | Result：`missed_waypoints`、`error_code/error_msg`；Feedback：`current_waypoint` |
| `follow_gps_waypoints` | `FollowGPSWaypoints` | `waypoint_follower` | `gps_poses`、`number_of_loops`、`goal_index` | Result：`missed_waypoints`、`error_code/error_msg`；Feedback：`current_waypoint` |
| `compute_route` | `ComputeRoute` | `route_server` | `start_id`/`start`、`goal_id`/`goal`、`use_start`、`use_poses` | Result：`planning_time`、`path`、`route`、`error_code/error_msg` |
| `compute_and_track_route` | `ComputeAndTrackRoute` | `route_server` | 同上 | Result：`execution_duration`、`error_code/error_msg`；Feedback：`last_node_id`、`next_node_id`、`current_edge_id`、`route`、`path`、`operations_triggered`、`rerouted` |
| `dock_robot` | `DockRobot` | `docking_server` | `use_dock_id`、`dock_id`/`dock_pose`、`dock_type`、`max_staging_time`、`navigate_to_staging_pose` | Result：`success`、`error_code`、`num_retries`、`error_msg`；Feedback：`state`、`docking_time`、`num_retries` |
| `undock_robot` | `UndockRobot` | `docking_server` | `dock_type`、`max_undocking_time` | Result：`success`、`error_code`、`error_msg` |
| `follow_object` | `FollowObject` | `following_server` | `pose_topic`、`tracked_frame`、`max_duration` | Result：`total_elapsed_time`、`error_code`、`num_retries`、`error_msg`；Feedback：`state`、`following_time`、`num_retries` |
| `dummy_behavior` | `DummyBehavior` | 测试用 dummy 插件 | `command` | `total_elapsed_time`、`error_code/error_msg` |

### 1.2 主要 Action 错误码

> 所有 Action 均含通用错误：`NONE=0`、`GOAL_REJECTED=1`、`SEND_GOAL_FAILURE=2`、`UNKNOWN`。以下为各 Action 特有码（完整定义见 `nav2_msgs/action/*.action` 注释）。

| Action | 错误码 |
| --- | --- |
| `FollowPath` | `100` UNKNOWN、`101` INVALID_CONTROLLER、`102` TF_ERROR、`103` INVALID_PATH、`104` PATIENCE_EXCEEDED、`105` FAILED_TO_MAKE_PROGRESS、`106` NO_VALID_CONTROL、`107` CONTROLLER_TIMED_OUT、`108` TIMEOUT |
| `ComputePathToPose` | `200` UNKNOWN、`201` INVALID_PLANNER、`202` TF_ERROR、`203` START_OUTSIDE_MAP、`204` GOAL_OUTSIDE_MAP、`205` START_OCCUPIED、`206` GOAL_OCCUPIED、`207` TIMEOUT、`208` NO_VALID_PATH |
| `ComputePathThroughPoses` | `300`–`309`：INVALID_PLANNER、TF_ERROR、START/GOAL_OUTSIDE_MAP、START/GOAL_OCCUPIED、TIMEOUT、NO_VALID_PATH、NO_VIA_POINTS_GIVEN |
| `ComputeRoute` / `ComputeAndTrackRoute` | `400` UNKNOWN、`401` TF_ERROR、`402` NO_VALID_GRAPH、`403` INDETERMINANT_NODES_ON_GRAPH、`404` TIMEOUT、`405` NO_VALID_ROUTE、`406` OPERATION_FAILED、`407` INVALID_EDGE_SCORER_USE |
| `SmoothPath` | `500` UNKNOWN、`501` INVALID_SMOOTHER、`502` TIMEOUT、`503` SMOOTHED_PATH_IN_COLLISION、`504` FAILED_TO_SMOOTH_PATH、`505` INVALID_PATH |
| `FollowWaypoints` / `FollowGPSWaypoints` | `600` UNKNOWN、`601` TASK_EXECUTOR_FAILED、`602` NO_WAYPOINTS_GIVEN / NO_VALID_WAYPOINTS、`603` STOP_ON_MISSED_WAYPOINT |
| `Spin` | `700` UNKNOWN、`701` TIMEOUT、`702` TF_ERROR、`703` COLLISION_AHEAD |
| `BackUp` | `710` UNKNOWN、`711` TIMEOUT、`712` TF_ERROR、`713` INVALID_INPUT、`714` COLLISION_AHEAD |
| `DriveOnHeading` | `720` UNKNOWN、`721` TIMEOUT、`722` TF_ERROR、`723` COLLISION_AHEAD、`724` INVALID_INPUT |
| `AssistedTeleop` | `730` UNKNOWN、`731` TIMEOUT、`732` TF_ERROR、`733` TELEOP_INPUT_TIMEOUT |
| `Wait` | `740` UNKNOWN、`741` TIMEOUT |
| `FollowObject` | `801` TF_ERROR、`802` FAILED_TO_DETECT_OBJECT、`803` FAILED_TO_CONTROL、`804` TIMEOUT、`899` UNKNOWN |
| `NavigateToPose` | `9000` UNKNOWN、`9001` FAILED_TO_LOAD_BEHAVIOR_TREE、`9002` TF_ERROR、`9003` TIMEOUT |
| `NavigateThroughPoses` | `9100` UNKNOWN、`9101` FAILED_TO_LOAD_BEHAVIOR_TREE、`9102` TF_ERROR、`9103` TIMEOUT |
| `DockRobot` / `UndockRobot` | `901` DOCK_NOT_IN_DB、`902` DOCK_NOT_VALID、`903` FAILED_TO_STAGE、`904` FAILED_TO_DETECT_DOCK、`905` FAILED_TO_CONTROL、`906` FAILED_TO_CHARGE、`907` TIMEOUT、`999` UNKNOWN |

## 2. Service 接口

| Service 名（默认） | 类型（`nav2_msgs/srv/` 或标准） | 服务器 | 作用 |
| --- | --- | --- | --- |
| `/lifecycle_manager_*/manage_nodes` | `ManageLifecycleNodes` | `lifecycle_manager` | 生命周期批处理命令：`STARTUP=0`、`PAUSE=1`、`RESUME=2`、`RESET=3`、`SHUTDOWN=4`、`CONFIGURE=5`、`CLEANUP=6` |
| `/lifecycle_manager_*/is_active` | `std_srvs/srv/Trigger` | `lifecycle_manager` | 查询被管理节点是否全部激活 |
| `<costmap>/clear_entirely_<costmap>` | `ClearEntireCostmap` | `Costmap2DROS` | 清空代价地图（可按插件列表） |
| `<costmap>/clear_except_<costmap>` | `ClearCostmapExceptRegion` | `Costmap2DROS` | 清空指定距离外的代价地图 |
| `<costmap>/clear_around_<costmap>` | `ClearCostmapAroundRobot` | `Costmap2DROS` | 清空机器人周围指定距离内区域 |
| `<costmap>/clear_around_pose_<costmap>` | `ClearCostmapAroundPose` | `Costmap2DROS` | 清空指定位姿周围区域 |
| `<costmap>/get_cost_<costmap>` | `GetCosts` | `Costmap2DROS` | 查询一组位姿（或足迹）的代价值 |
| `<costmap>/get_costmap` | `GetCostmap` | `Costmap2DROS` | 获取完整代价地图与元数据（服务名为 `get_` + `Costmap2DPublisher` 的 topic 名） |
| `map_server/map` | `nav_msgs/srv/GetMap` | `MapServer` | 获取当前地图 |
| `map_server/load_map` | `LoadMap` | `MapServer` | 从 YAML 文件重新加载地图 |
| `map_saver/save_map` | `SaveMap` | `MapSaver` | 保存当前地图为 YAML + 图像 |
| `amcl/reinitialize_global_localization` | `std_srvs/srv/Empty` | `AmclNode` | 全局重定位（重置所有粒子） |
| `amcl/set_initial_pose` | `SetInitialPose` | `AmclNode` | 设置初始位姿与协方差 |
| `amcl/request_nomotion_update` | `std_srvs/srv/Empty` | `AmclNode` | 强制一次无运动更新 |
| `planner_server/is_path_valid` | `IsPathValid` | `PlannerServer` | 校验路径在代价地图上是否可行 |
| `route_server/set_route_graph` | `SetRouteGraph` | `RouteServer` | 运行期切换路由图文件 |
| `route_server/DynamicEdgesScorer/adjust_edges` | `DynamicEdges` | `DynamicEdgesScorer` 插件 | 动态关闭/打开边或调整边代价（由 `edge_cost_functions` 加载该插件时创建） |
| `docking_server/reload_database`（`~/reload_database`） | `ReloadDockDatabase` | `DockDatabase` / `DockingServer` | 重新加载停靠数据库 |
| `collision_monitor/toggle`（`~/toggle`） | `Toggle` | `CollisionMonitor` | 启用/停用碰撞监视 |
| `collision_monitor/<source>/add_exclusion_zone`、`remove_exclusion_zone` | `AddExclusionZone` / `RemoveExclusionZone` | `CollisionMonitor` / `CollisionDetector` | 动态增删传感器排除区 |
| `vector_object_server/add_shapes`、`get_shapes`、`remove_shapes` | `AddShapes` / `GetShapes` / `RemoveShapes` | `VectorObjectServer` | 添加/获取/删除矢量对象形状 |

> 注：`<costmap>` 为代价地图节点名（如 `local_costmap`、`global_costmap`），服务名前缀来自 `Costmap2DROS::getName()`（真实服务名形如 `/global_costmap/clear_entirely_global_costmap`、`/local_costmap/get_costmap`）。

## 3. Topic 接口

| Topic（默认） | 类型 | 发布/订阅方 | 说明 |
| --- | --- | --- | --- |
| `map` | `nav_msgs/msg/OccupancyGrid` | MapServer → Costmap/AMCL | 锁存地图 |
| `initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 客户端 → AMCL | 初始位姿 |
| `amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL | 当前定位位姿与协方差 |
| `particle_cloud` | `nav2_msgs/msg/ParticleCloud` | AMCL | 粒子云（位姿+权重） |
| `scan` | `sensor_msgs/msg/LaserScan` | 传感器 / 仿真 → AMCL/Costmap/CollisionMonitor | 激光数据（话题可参数化） |
| `odom` | `nav_msgs/msg/Odometry` | 底盘/仿真 → Controller/VelocitySmoother/LoopbackSim | 里程计 |
| `tf`、`tf_static` | `tf2_msgs/msg/TFMessage` | 各节点 | 坐标变换 |
| `clock` | `rosgraph_msgs/msg/Clock` | LoopbackSim / Gazebo → 所有节点 | 仿真时间 |
| `<costmap>/costmap` | `nav_msgs/msg/OccupancyGrid` | Costmap2DROS | 代价地图可视化/消费 |
| `<costmap>/costmap_updates` | `map_msgs/msg/OccupancyGridUpdate` | Costmap2DROS | 增量更新（可选） |
| `<costmap>/costmap_raw` | `nav2_msgs/msg/Costmap` | Costmap2DROS | 原始代价地图（供 Behavior/Route/Collision 等使用） |
| `<costmap>/footprint` | `geometry_msgs/msg/PolygonStamped` | Costmap2DROS | 当前足迹 |
| `plan` | `nav_msgs/msg/Path` | PlannerServer | 最近一次全局规划路径 |
| `transformed_global_plan` | `nav_msgs/msg/Path` | ControllerServer | 变换/裁剪到局部代价地图的路径 |
| `plan_smoothed` | `nav_msgs/msg/Path` | SmootherServer | 平滑后的路径 |
| `cmd_vel_nav` | `geometry_msgs/msg/Twist` 或 `TwistStamped` | ControllerServer/Behavior 等 → VelocitySmoother | bringup 中将 controller 的 `cmd_vel` 重映射为此名 |
| `cmd_vel_smoothed` | 同上 | VelocitySmoother → CollisionMonitor | 平滑后的速度 |
| `cmd_vel` | 同上 | CollisionMonitor → 底盘 | 最终速度指令 |
| `speed_limit` | `nav2_msgs/msg/SpeedLimit` | SpeedFilter → ControllerServer | 动态限速（百分比或绝对值） |
| `tracking_feedback` | `nav2_msgs/msg/TrackingFeedback` | ControllerServer | 跟踪误差/剩余路径等 |
| `behavior_tree_log` | `nav2_msgs/msg/BehaviorTreeLog` | BtNavigator / RosTopicLogger | BT 状态变化事件 |
| `filtered_dynamic_pose` | `geometry_msgs/msg/PoseStamped` | FollowingServer | 目标跟踪（经 `PoseFilter` 平滑）的目标位姿 |
| `route` | `nav2_msgs/msg/Route` | RouteServer | 当前路由（节点/边） |
| `route_graph` | `visualization_msgs/msg/MarkerArray` | RouteServer | 路由图可视化（锁存） |
| `collision_monitor_state`（`state_topic`） | `nav2_msgs/msg/CollisionMonitorState` | CollisionMonitor | 当前动作类型与触发多边形 |
| `collision_detector_state`（`state_topic`） | `nav2_msgs/msg/CollisionDetectorState` | CollisionDetector | 各多边形是否检测到碰撞 |
| `costmap_filter_info` / `filter_mask` | `nav2_msgs/msg/CostmapFilterInfo` / `nav_msgs/msg/OccupancyGrid` | CostmapFilterInfoServer / MapServer | 区域滤波信息与 mask |
| `vo_map` | `nav_msgs/msg/OccupancyGrid` | VectorObjectServer | 矢量对象生成的占用栅格 |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | LifecycleManager 等 | 健康诊断 |

## 4. Message 类型

| 消息 | 用途 |
| --- | --- |
| `Particle` / `ParticleCloud` | AMCL 粒子（位姿+权重）与粒子云 |
| `Costmap` / `CostmapMetaData` / `CostmapUpdate` | 原始代价地图、元数据、增量更新 |
| `CostmapFilterInfo` | 区域滤波器类型、mask 话题、`base`/`multiplier` |
| `SpeedLimit` | 限速消息（`percentage` + `speed_limit`） |
| `TrackingFeedback` | 控制器跟踪反馈（位置/航向误差、当前路径点、机器人位姿、距离目标、速度、剩余长度） |
| `BehaviorTreeLog` / `BehaviorTreeStatusChange` | BT 事件日志与节点状态变化 |
| `Route` / `RouteNode` / `RouteEdge` | 路由结果（`route_cost`、有序节点与边） |
| `EdgeCost` | 边 ID 与调整后的代价（DynamicEdges 服务用） |
| `ParticleCloud`、`Particle` | 同 AMCL |
| `CollisionMonitorState` / `CollisionDetectorState` | 碰撞监视动作/状态与检测结果 |
| `PolygonObject` / `CircleObject` / `ExclusionZoneDescription` | 矢量对象与排除区描述 |
| `WaypointStatus` | 航点状态（PENDING/COMPLETED/SKIPPED/FAILED + 索引、位姿、错误码/信息） |
| `VoxelGrid` | 体素栅格数据（调试点云/体素层发布） |
| `CriticsStats` | DWB/MPPI critics 统计调试信息 |

## 5. TF 与坐标契约

```text
map ──(AMCL/SLAM/仿真)──> odom ──(里程计/仿真)──> base_link (或 base_footprint)
                                                   ├── laser / base_scan
                                                   └── 其他传感器
```

- 全局代价地图 `global_frame` 默认 `map`；局部代价地图 `global_frame` 默认 `odom`。
- 所有服务器通过 `transform_tolerance` 控制 TF 查询超时/容忍；新版本增加 `transform_staleness_threshold` 拒绝过期 TF。
- 关键位姿查询工具：`nav2_util::getCurrentPose`、`lookupTransformWithStalenessCheck`、`getFreshPose`。
- AMCL 负责 `map->odom`；仿真器/底盘驱动负责 `odom->base_link`。

## 6. 参数与扩展约定

- 插件列表参数：
  - `controller_plugins` / `goal_checker_plugins` / `progress_checker_plugins` / `path_handler_plugins`
  - `planner_plugins`、`smoother_plugins`、`behavior_plugins`
  - `costmap plugins` / `filters`（层插件）
- 插件类型参数：`<plugin_id>.plugin`（如 `FollowPath.plugin: "nav2_mppi_controller::MPPIController"`）。
- 动态参数：`add_on_set_parameters_callback` + `add_post_set_parameters_callback`，支持运行时调参。
- 节点命名空间：`namespace` 参数通过 `RewrittenYaml` 注入 YAML 根键；接口随节点命名空间重映射。
- 严格参数加载：`warn_on_missing_params` / `strict_param_loading` 用于排查 YAML 中拼写错误或遗漏。
