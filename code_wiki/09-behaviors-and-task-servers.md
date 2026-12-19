# 09 行为与任务服务器

本文覆盖 `nav2_behaviors`、`nav2_waypoint_follower`、`nav2_route`、`nav2_docking`、`nav2_following`、`nav2_collision_monitor`、`nav2_velocity_smoother`。

## 1. nav2_behaviors：恢复/辅助行为服务器

### 1.1 组件与接口

- 可执行文件/组件：`behavior_server` / `behavior_server::BehaviorServer`
- 源码：`nav2_behaviors/src/behavior_server.cpp`
- 插件接口：`nav2_core::Behavior`；内置插件（`behavior_plugin.xml`）：
  - `nav2_behaviors::Spin` → Action `spin`（`nav2_msgs/action/Spin`）
  - `nav2_behaviors::BackUp` → Action `backup`（`nav2_msgs/action/BackUp`）
  - `nav2_behaviors::DriveOnHeading` → Action `drive_on_heading`（`nav2_msgs/action/DriveOnHeading`）
  - `nav2_behaviors::Wait` → Action `wait`（`nav2_msgs/action/Wait`）
  - `nav2_behaviors::AssistedTeleop` → Action `assisted_teleop`（`nav2_msgs/action/AssistedTeleop`）
- 接口：
  - 订阅 `local_costmap/costmap_raw`（`nav2_costmap_2d::CostmapSubscriber`）与 `local_costmap/published_footprint`（`FootprintSubscriber`），用于行为执行前的碰撞检查；
  - 通过 `nav2_util::TwistPublisher` 发布 `cmd_vel`（bringup 中进入 `velocity_smoother`）；
  - 参数：`cycle_frequency`、`behavior_plugins`（ID 列表，默认 `["spin","backup","drive_on_heading","wait"]`）、`local_costmap_topic`、`local_footprint_topic`、`transform_tolerance`、`simulate_ahead_time` 等（部分在插件命名空间下）。

### 1.2 TimedBehavior 模板与执行流程

`nav2_behaviors::TimedBehavior<ActionT>`（`timed_behavior.hpp`）是所有行为插件的公共基类：

1. 在 `configure(parent, name, tf, costmap_ros)` 中从参数构造 `SimpleActionServer`、速度发布器、`CostmapSubscriber`、碰撞检查器等；
2. Action 回调中调用 `onRun(goal_handle)` 循环：
   - 检查取消/抢占；
   - 读取当前位姿与速度；
   - 调用插件 `onCycleUpdate()` 计算速度并返回状态（`RUNNING`/`SUCCEEDED`/`FAILED`）；
   - 通过碰撞检查器（`isCollisionFree` / `maxAllowedTimeToCollision`）在超时前检查预测轨迹；
   - 发布 `TwistStamped`（`cmd_vel`），按 `cycle_frequency` 休眠；
   - 超时（`time_allowance`）或失败时终止；
3. 退出时发布零速度并结束 Action。
4. 插件需实现：`onConfigure()`、`onCleanup()`、`onRun()`、`onCycleUpdate()`、`onActionCompletion()` 等钩子。

### 1.3 各行为插件

| 插件 | 核心参数 | 逻辑要点 |
| --- | --- | --- |
| Spin | `simulate_ahead_time`、`max_rotational_vel`、`min_rotational_vel`、`rotational_acc_lim` | 以三角速度曲线原地旋转到目标角度；支持 `time_allowance` 与 `disable_collision_checks` |
| BackUp | `simulate_ahead_time`、`acceleration_limit`、`deceleration_limit`、`minimum_speed` | 沿机器人负 x 方向后退指定距离（默认参数示例见 `nav2_params.yaml`） |
| DriveOnHeading | 同 BackUp（模板 `DriveOnHeading<>`，支持参数化时间/速度） | 沿当前朝向直线行驶指定距离，供其他行为复用 |
| Wait | `wait` Action 的 `time` 字段 | 等待指定时长（用于恢复/让行），不输出速度 |
| AssistedTeleop | `projection_time`、`simulation_time_step`、`teleop_command_timeout`、`cmd_vel_teleop` | 订阅人工遥控速度 `cmd_vel_teleop`，做运动预测与碰撞检查，必要时限速/停止；Action 生命周期内有效 |

## 2. nav2_waypoint_follower：航点任务服务器

### 2.1 组件与接口

- 可执行文件/组件：`waypoint_follower` / `nav2_waypoint_follower::WaypointFollower`
- 源码：`nav2_waypoint_follower/src/waypoint_follower.cpp`
- Action：
  - `follow_waypoints`（`nav2_msgs/action/FollowWaypoints`）
  - `follow_gps_waypoints`（`nav2_msgs/action/FollowGPSWaypoints`）
- 内部客户端：`navigate_to_pose` Action 客户端；GPS 模式使用 `robot_localization/srv/FromLL` 服务客户端将经纬度转换到 `map` 坐标系。
- 插件接口：`nav2_core::WaypointTaskExecutor`；插件：
  - `nav2_waypoint_follower::WaitAtWaypoint`（`wait_at_waypoint`）
  - `nav2_waypoint_follower::InputAtWaypoint`（`input_at_waypoint`）
  - `nav2_waypoint_follower::PhotoAtWaypoint`（`photo_at_waypoint`）
- 参数（`ParameterHandler`）：`loop_rate`（默认 20）、`stop_on_failure`（默认 true）、`waypoint_task_executor_plugin`（默认 `wait_at_waypoint`）、`global_frame_id`（默认 `map`）、`action_server_result_timeout` 等。

### 2.2 执行流程

1. 接收 `FollowWaypoints` 目标：目标数组 `poses`，可选 `goal_index`? 按 Action 定义；
2. 按顺序对每个位姿：
   - 发送 `NavigateToPose` 目标并等待结果（处理取消/抢占）；
   - 失败时：若 `stop_on_failure=true` 立即以失败结束并返回当前 `missed_waypoints`；否则记录并继续；
   - 到达后按 `waypoint_task_executor_plugin` 执行到点任务（`processAtWaypoint(pose, index)`）；
3. GPS 版本：先将所有 `GeoPoint` 经 `FromLL` 转为 `map` 下的 `PoseStamped`，再复用上述流程；
4. 返回结果：`missed_waypoints`（失败索引列表）。

### 2.3 到点任务插件

| 插件 | 参数 | 行为 |
| --- | --- | --- |
| `WaitAtWaypoint` | `enabled`、`waypoint_pause_duration`（默认 0；YAML 示例配置为 200ms） | 到点后等待指定毫秒；时长为 0 时自动禁用 |
| `InputAtWaypoint` | `enabled`、`timeout`（以源码参数为准） | 到达后在终端等待用户输入（非交互环境可忽略/禁用） |
| `PhotoAtWaypoint` | `image_topic`、`image_format`、`save_dir`、`enabled` | 订阅图像话题并保存当前帧到磁盘（依赖 `cv_bridge`） |

> 参数默认值注意：`ParameterHandler` 中 `stop_on_failure` 默认 `true`，但 `nav2_bringup/params/nav2_params.yaml` 中显式配置为 `false`。

## 3. nav2_route：路由图规划与跟踪

### 3.1 架构与类

- 可执行文件/组件：`route_server` / `nav2_route::RouteServer`
- 源码目录：`nav2_route/src/`
- 组件划分（均作独立类便于单测）：
  - `GraphLoader` / `GraphSaver` / `Graph`（`graph_loader.hpp` 等）：加载/保存路由图；
  - `GeoJsonGraphFileLoader`、`GeoJsonGraphFileSaver`：GeoJSON 插件实现；
  - `NodeSpatialTree`：基于 K-D 树（nanoflann）的节点空间检索；
  - `GoalIntentExtractor`：将 Action 请求（起点/终点位姿或节点 ID）解析为图节点；支持最近邻+代价 BFS 精化（`start_pose`/`goal_pose` 模式）；
  - `RoutePlanner`：改进 Dijkstra 搜索（参考 SMAC A* 实现），边权重由 `EdgeScorer` 打分；支持只规划稀疏路由或生成密集 `nav_msgs/Path`；
  - `EdgeScorer` + 插件：`DistanceScorer`、`DynamicEdgesScorer`、`PenaltyScorer`、`CostmapScorer`、`SemanticScorer`、`TimeScorer`、`GoalOrientationScorer`、`StartPoseOrientationScorer`；
  - `OperationsManager` + 插件：`AdjustSpeedLimit`、`ReroutingService`、`TriggerEvent`、`CollisionMonitor`、`TimeMarker`（在进出边/到达节点时执行自定义操作、动态重路由）；
  - `RouteTracker`：跟踪稀疏路线进度，判断节点到达（`radius_to_achieve_node`）、触发操作、支持 reroute 与缓存；通过 `getCurrentRoute{Loop}` 反馈给 Action；
  - `PathConverter`：将稀疏路线转换为 `nav_msgs/Path`，支持拐角平滑（`smooth_corners`）。
- 接口：
  - Action：`compute_route`（`nav2_msgs/action/ComputeRoute`）、`compute_and_track_route`（`nav2_msgs/action/ComputeAndTrackRoute`）；
  - Service：`set_route_graph`（`nav2_msgs/srv/SetRouteGraph`）；
  - Topic：`route`（`nav2_msgs/msg/Route`）、`route_graph`（`visualization_msgs/msg/MarkerArray` 锁存，调试可视化）；
  - 参数：`graph_filepath`、`graph_file_loader`、`graph_file_saver`、`edge_cost_functions`、`edge_scorers`（各打分器参数）、`operations`、`route_frame`、`base_frame`、`max_planning_time`、`costmap_topic`、`radius_to_achieve_node`、`smooth_corners`、`default_max_vel`/`default_min_vel` 等。

### 3.2 图格式与流程

- 默认图格式为 GeoJSON（`nav2_route/graphs/*.geojson` 提供示例）：`features` 包含 `nodes` 与 `edges`，每个 feature 带 `id`、`startid`/`endid`、`coordinates`、`properties`（如 `speed_limit`、`cost`、`metadata`、`operations`）。
- 规划流程：
  1. `GraphLoader` 根据 `graph_filepath` 以 GeoJSON 插件加载节点/边到内存图，并建立 K-D 树索引；
  2. 请求进入：`GoalIntentExtractor` 确定起点节点与终点节点（支持 pose ↔ node 的多种组合，可选 BFS 以路径长度代替欧氏距离选点）；
  3. `RoutePlanner::findRoute`：Dijkstra 扩展，每条边调用 `EdgeScorer::score`（各打分插件可返回额外 cost 或 `EdgeCost` 无效标记），生成最优节点/边序列；
  4. 生成双方言结果：稀疏 `Route`（节点+边 ID 与语义属性）与密集 `Path`（`PathConverter`，可平滑）；
  5. `ComputeRoute`：返回单次结果；`ComputeAndTrackRoute`：进入 `RouteTracker` 跟踪：
     - 周期检查当前位姿到当前目标节点距离，达到 `radius_to_achieve_node` 触发 `edge_reached`/`node_reached` 操作；
     - 根据反馈（如操作插件请求 reroute、路段被动态标记失效）重新规划并保留当前边上的进度；
     - 发布 `route` 话题和 Action Feedback（当前节点/边、状态、路径等）。

### 3.3 使用模式

- 直接替换全局规划：`ComputeRoute` 输出密集路径交给 `FollowPath`；或使用 bean 树 `navigate_to_pose_w_replanning_and_recovery_with_route.xml` 将路由与局部规划结合。
- 稀疏路由 + 自由空间规划：取路由的下一节点，用 `ComputePathToPose` 规划到该节点，再继续。
- 上层应用（`nav2_simple_commander/example_route`）可直接调用 `ComputeAndTrackRoute` 并按反馈执行任务。

## 4. nav2_docking：自动停靠

### 4.1 包组成

- `opennav_docking_core`：停靠抽象接口 `ChargingDock`（`charging_dock.hpp`）与异常 `DockingException` 家族（`DockingTFError`、`DockNotInDB`、`DockNotValid`、`FailedToStage`、`FailedToDetectDock`、`FailedToControl`、`FailedToCharge` 等；另有 `NonChargingDock` 便利基类）。
- `opennav_docking`：核心实现——`DockingServer`、`DockDatabase`、`Navigator`、`Controller`、`PoseFilter`、`ParameterHandler`；内置停靠插件 `SimpleChargingDock`、`SimpleNonChargingDock`（测试用 `TestFailureDock`）。
- `opennav_docking_bt`：BT 节点（`DockRobot`、`UndockRobot` 等 Action 节点与条件节点）。

### 4.2 DockingServer 流程

- 类：`opennav_docking::DockingServer`（`opennav_docking/src/docking_server.cpp`）
- Action：`dock_robot`（`nav2_msgs/action/DockRobot`）、`undock_robot`（`nav2_msgs/action/UndockRobot`）
- Service：`reload_dock_database`（`nav2_msgs/srv/ReloadDockDatabase`）
- 内部组件：
  - `DockDatabase`：从参数 `dock_plugins` 加载停靠插件实现（按 `Dock` 类型），并从 `docks` 参数/`dock_database` YAML 加载停靠点实例（类型、位姿/帧、ID 等）；监听 dynamic params 热更新。
  - `Navigator`：通过 `navigate_to_pose` Action 将机器人导航到停靠点的 staging pose（预停靠位姿），Action 名由 `navigator_bt_xml` 等参数控制。
  - `Controller`：基于 `nav2_graceful_controller::SmoothControlLaw` 的停靠控制，支持目标位姿调节、航向旋转、碰撞检测与 `PoseFilter`（感知位姿平滑）。
  - 参数：`dock_plugins`、`docks`、`dock_database`、`fixed_frame`、`base_frame`、`dock_backwards`、`dock_prestaging_tolerance`、`dock_approach_timeout`、`max_retries`、`initial_perception_timeout`、`retry_wait_duration`、`controller` 子参数等。
- `dockRobot` 流程：
  1. 解析请求：使用 `dock_id` 或 `dock_pose`（以及 `dock_type`）；若指定 `nav` 相关字段可先导航至预停靠区；
  2. 从 `DockDatabase` 获取 `Dock` 插件实例并初始化/激活；
  3. `doInitialPerception`：停靠插件检测/精化停靠位姿（如视觉/传感器）；
  4. `Navigator::goToPose` 导航到 staging pose（若允许/需要），失败时按 `max_retries` 重试；
  5. `rotateToDock`：按 `shouldRotateToDock()` 决定是否旋转对齐；
  6. `approachDock`：调用 `Controller::computeVelocityCommand` 闭环靠近、检测精化位姿（`PoseFilter` 平滑）、碰撞检测，发布 `cmd_vel`；完成后调用 `dock->isDocked()`；
  7. `waitForCharge`：如为充电桩，等待 `isCharging()`，超时按 `charge_timeout` 处理；
  8. `stashDockData`：保存停靠状态供后续 `undock` 使用；返回包含 `success`、`error_code`、`error_msg` 的结果与进度 Feedback（`state` 枚举反映各阶段）。
- `undockRobot` 流程：反向操作，使用 `dock_type` 或上次停靠信息，执行脱离位姿/插件控制，失败重试。

### 4.3 停靠插件接口（`ChargingDock`）

关键虚函数：`configure(...)`、`cleanup/activate/deactivate`、`getStagingPose(pose, frame, id)`、`getRefinedPose(pose, id)`、`isDocked()`、`isCharging()`、`disableCharging()`、`hasStoppedCharging()`、`startDetectionProcess/stopDetectionProcess`、`isCharger()`、`shouldRotateToDock()`。默认实现 `SimpleChargingDock`/`SimpleNonChargingDock` 支持基于静态位姿与简单检测的停靠。

## 5. nav2_following：目标跟随

- 可执行文件/组件：`opennav_following`（节点类 `opennav_following::FollowingServer`，位于 `nav2_following/opennav_following/`）。
- Action：`follow_object`（`nav2_msgs/action/FollowObject`）。
- BT 节点：`FollowObject`（位于 `nav2_following/opennav_following/` 的 BT 插件）。
- 复用 `opennav_docking::Controller` 与 `PoseFilter` 实现平滑跟踪控制；使用 `nav2_util::OdomSmoother`、TF 与碰撞检测。
- 流程（`followObject`）：
  1. 订阅/读取目标位姿（参数 `tracked_object_topic` 等，支持目标 pose 输入）；
  2. 目标位姿经 TF 转换到固定 frame（`base_frame`/`fixed_frame`），超时/丢失策略由参数控制（可 `failure_tolerance` 超时失败）；
  3. 以 `keep_distance`/`desired_distance` 等参数生成期望跟踪位姿，调用 `Controller::computeVelocityCommand` 生成速度并通过 `TwistPublisher` 发布；
  4. 支持取消/抢占，周期反馈目标距离、状态等；停止时发布零速度。
- 关键参数（以 `parameter_handler.cpp` 为准）：`controller_frequency`（默认 50Hz）、`detection_timeout`、`rotate_to_object_timeout`、`static_object_timeout`（`-1` 表示禁用静态目标超时）、`desired_distance`（默认 1.0m）、`linear_tolerance`、`angular_tolerance`、`max_retries`、`base_frame`、`fixed_frame`、`transform_tolerance`、`transform_staleness_threshold`、`skip_orientation`、`search_by_rotating`、`search_angle`、`odom_topic`、`odom_duration`、`filter_coef`、`controller.use_collision_detection`。
- 话题：发布 `filtered_dynamic_pose`（经 `PoseFilter` 平滑的目标位姿）；速度经 `TwistPublisher` 发布。

## 6. nav2_collision_monitor：碰撞监视

### 6.1 节点

| 节点 | 可执行文件 | 职责 |
| --- | --- | --- |
| `CollisionMonitor` | `collision_monitor` | 订阅速度指令与传感器，按多边形安全区判断并按动作修改/拦截输出速度；发布状态与调试 marker |
| `CollisionDetector` | `collision_detector` | 纯检测模式（无 `cmd_vel` 输入/输出），仅根据多边形与传感器发布 `CollisionDetectorState` 与 marker |

### 6.2 核心流程（`CollisionMonitor::process`）

1. 订阅 `cmd_vel_in_topic`（默认 `cmd_vel_smoothed`，通过 `TwistSubscriber` 兼容 TwistStamped/Twist）；输出 `cmd_vel_out_topic`（默认 `cmd_vel`）。
2. `configurePolygons`：从 `polygons` 参数构建多边形对象：
   - 类型：`polygon`（静态多边形）、`circle`（圆形/半径）、`velocity_polygon`（随速度切换子多边形）；
   - 动作类型 `action_type`：`stop`（停止）、`slowdown`（按比例减速）、`limit`（限制到指定速度）、`approach`（接近减速/停止，依赖 `simulation_time_step` 与 `approach` 参数）；
   - 参数：`points`、`radius`/`footprint_topic`、`action_type`、`min_points`（或 `max_points`）、`trigger_consecutive_points`、`release_consecutive_points`、`slowdown_ratio`、`linear_limit`、`angular_limit`、`time_before_collision`、`simulation_time_step`、`visualize`、`enabled` 等。
3. 订阅传感器源（`observation_sources`）：`scan`（LaserScan）、`pointcloud`（PointCloud2）、`range`（Range）、`costmap`（来自 costmap 服务）；每个 source 配置 `topic`、`data_type`、`marking`/`clearing`? 主要是观测获取、超时与 TF。
4. `process(cmd_vel_in, header)`：
   - 初始化 `Action robot_action{DO_NOTHING, cmd_vel_in, ...}`；
   - 对每个多边形：根据当前速度更新多边形（velocity_polygon），获取各传感器落入多边形的碰撞点；
   - 依据碰撞点与 `action_type` 确定动作：`processStop`、`processSlowdown`、`processLimit`、`processApproach`；若多个多边形同时触发，取最严格动作；
   - 应用动作生成最终速度，发布 `cmd_vel_out`、`CollisionMonitorState`（`state` 与多边形 ID/动作）与调试 MarkerArray；
   - 机器人静止且位于危险区时保持停止；若禁用（`enabled` 参数或服务 toggle）则直通速度。
5. 服务：`~/toggle`（`nav2_msgs/srv/Toggle`）启停监视器。
6. 发布：`state_topic`、`collision_points_marker`、`triggering_points` 等。

### 6.3 关键参数

`base_frame_id`、`transform_tolerance`、`cmd_vel_in_topic`、`cmd_vel_out_topic`、`state_topic`、`polygons`、`observation_sources`、`enabled`、`debug` 等；典型默认配置见 `nav2_collision_monitor/params/collision_monitor_params.yaml`。

## 7. nav2_velocity_smoother：速度平滑器

- 可执行文件/组件：`velocity_smoother` / `nav2_velocity_smoother::VelocitySmoother`
- 源码：`nav2_velocity_smoother/src/velocity_smoother.cpp`
- 接口：
  - 输入：`cmd_vel`（默认 `cmd_vel_nav`? 实际默认参数名 `topic`/`cmd_vel` 在 bringup 中重映射；支持 Twist/TwistStamped）
  - 输出：`cmd_vel_smoothed`
  - 订阅：`odom`（当 `feedback` 为 `OPEN_LOOP`/`CLOSED_LOOP` 时使用 `OdomSmoother` 获取实际速度）
  - 服务：`~/stop`（启用/禁用平滑/急停）等（以接口定义为准）
- 流程（`smootherTimer`，频率 `smoothing_frequency`）：
  1. 若收到新 `cmd_vel`，比对其时间戳与 `velocity_timeout`；超时未收到则输出零速度（或按配置停止）；
  2. 处理速度死区（`deadband_velocity`、`velocity_timeout`）；
  3. 构建目标速度（未建模维度置零；支持 `min_velocity`/`max_velocity` 约束与 `min_accel`/`max_accel`/`min_decel`/`max_decel` 加速度限制）；
  4. 约束模式 `feedback: OPEN_LOOP` 使用上一条命令速度，`CLOSED_LOOP` 使用里程计实际速度；
  5. 根据加速度限制与 `max_decel` 计算当前速度变化，并做 `scale_velocities`（按各轴最大允许比例缩放）与 `use_sim_time` 兼容处理；
  6. 发布 `TwistStamped` 到输出话题，并广播调试话题（如 `cmd_vel_smoothed`/`velocity_scaling` 等）。
- 关键参数：`smoothing_frequency`、`feedback`、`max_velocity`、`min_velocity`、`max_accel`、`max_decel`、`odom_topic`、`odom_duration`、`deadband_velocity`、`velocity_timeout`、`scale_velocities`、`enable_stamped_cmd_vel`。

## 8. 模块关系

```mermaid
flowchart LR
    BTN["bt_navigator / 客户端"] -->|FollowWaypoints| WP["waypoint_follower"]
    WP -->|NavigateToPose| BTN
    BTN -->|行为 Action| BEH["behavior_server"]
    BTN -->|ComputeAndTrackRoute| ROUTE["route_server"]
    BTN -->|DockRobot/UndockRobot| DOCK["docking_server"]
    DOCK -->|NavigateToPose| BTN
    BTN -->|FollowObject| FOL["following_server"]
    ROUTE -->|密集/稀疏路径| BTN
    BEH -->|cmd_vel| VS["velocity_smoother"]
    DOCK -->|cmd_vel| VS
    FOL -->|cmd_vel| VS
    VS -->|cmd_vel_smoothed| CM["collision_monitor"]
    CM -->|cmd_vel| BASE["底盘"]
```
