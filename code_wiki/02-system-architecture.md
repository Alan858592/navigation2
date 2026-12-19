# 02 系统架构

## 1. 总体运行时架构

```mermaid
flowchart TB
    subgraph Client["任务客户端"]
        SC["nav2_simple_commander<br/>BasicNavigator"]
        RVIZ["RViz 插件<br/>Nav2Panel / GoalTool / RouteTool"]
        APP["用户应用 / 行为树"]
    end

    BTN["bt_navigator<br/>NavigateToPose / NavigateThroughPoses"]
    BT["BehaviorTree.CPP 引擎<br/>默认树 + 恢复/重规划"]

    PLAN["planner_server<br/>GlobalPlanner 插件"]
    CTRL["controller_server<br/>Controller + GoalChecker + ProgressChecker + PathHandler"]
    SMOOTH["smoother_server<br/>Smoother 插件"]
    BEHAV["behavior_server<br/>Spin/BackUp/DriveOnHeading/Wait/AssistedTeleop"]
    WAYPT["waypoint_follower<br/>FollowWaypoints / FollowGPSWaypoints"]
    ROUTE["route_server<br/>路由图规划/跟踪"]
    DOCK["docking_server<br/>DockRobot / UndockRobot"]
    FOLLOW["following_server<br/>FollowObject"]

    CM["collision_monitor"]
    VS["velocity_smoother"]
    LM["nav2_lifecycle_manager"]

    subgraph Nav["导航基础设施"]
        CMAP["nav2_costmap_2d<br/>local_costmap / global_costmap"]
        AMCL["nav2_amcl"]
        MAPS["nav2_map_server<br/>MapServer / MapSaver / FilterInfo"]
    end

    TF["TF / Odom / LaserScan / PointCloud"]
    ROBOT["机器人底盘 / 仿真器"]

    SC -->|Action| BTN
    SC -->|Action| WAYPT
    SC -->|Action| ROUTE
    SC -->|Action| DOCK
    SC -->|Action| FOLLOW
    SC -->|Action| BEHAV
    SC -->|Action| PLAN
    SC -->|Action| CTRL
    SC -->|Action| SMOOTH
    RVIZ -->|Action/Service| BTN
    APP -->|Action| BTN

    BTN --> BT
    BT -->|ComputePathToPose / ComputePathThroughPoses| PLAN
    BT -->|FollowPath| CTRL
    BT -->|SmoothPath| SMOOTH
    BT -->|Spin / BackUp / Wait / DriveOnHeading / AssistedTeleop| BEHAV
    BT -->|ClearCostmap / ToggleCollisionMonitor| CMAP
    BT -->|FollowObject| FOLLOW
    BT -->|ComputeAndTrackRoute| ROUTE
    BT -->|DockRobot / UndockRobot| DOCK
    WAYPT -->|NavigateToPose| BTN
    DOCK -->|NavigateToPose| BTN

    PLAN --> CMAP
    CTRL --> CMAP
    SMOOTH --> CMAP
    BEHAV --> CMAP
    ROUTE --> CMAP
    FOLLOW --> CTRL
    CMAP --> MAPS
    AMCL --> MAPS
    CMAP --> TF
    AMCL --> TF

    CTRL -->|cmd_vel_nav| VS
    VS -->|cmd_vel_smoothed| CM
    CM -->|cmd_vel| ROBOT
    BEHAV -->|cmd_vel| VS
    DOCK -->|cmd_vel| VS
    FOLLOW -->|cmd_vel| VS
    ROBOT -->|odom / scan / imu| TF
    LM -.->|manage_nodes 服务 / bond| PLAN
    LM -.->|manage_nodes 服务 / bond| CTRL
    LM -.->|manage_nodes 服务 / bond| BTN
    LM -.->|manage_nodes 服务 / bond| SMOOTH
    LM -.->|manage_nodes 服务 / bond| BEHAV
    LM -.->|manage_nodes 服务 / bond| CMAP
    LM -.->|manage_nodes 服务 / bond| AMCL
    LM -.->|manage_nodes 服务 / bond| MAPS
```

### 各层职责

- **任务层**：`bt_navigator` 用行为树组合“规划 → 跟路径 → 卡住检测 → 恢复”；`waypoint_follower`、`route_server`、`docking_server`、`following_server` 提供面向具体任务的动作接口。
- **算法服务层**：`planner_server`、`controller_server`、`smoother_server`、`behavior_server` 只负责生命周期、动作循环、插件管理与异常转错误码，具体算法全部在插件中。
- **基础设施层**：`nav2_costmap_2d` 提供全局/局部代价地图；`nav2_amcl` 与 `nav2_map_server` 提供定位与地图；`nav2_voxel_grid` 支撑体素层。
- **安全与执行层**：`velocity_smoother` 做速度/加速度约束；`collision_monitor` 做安全防护；两者通过 `cmd_vel` 话题链形成安全输出。
- **编排层**：`nav2_lifecycle_manager` 统一管理所有生命周期节点；`nav2_ros_common::LifecycleNode` 提供 bond 心跳。

## 2. 生命周期架构

### 2.1 节点状态机

Nav2 主要服务器继承 `nav2::LifecycleNode`（继承自 `rclcpp_lifecycle::LifecycleNode`），遵循 ROS 2 生命周期状态机：

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Configured: configure
    Configured --> Inactive: cleanup
    Configured --> Active: activate
    Inactive --> Active: activate
    Active --> Inactive: deactivate
    Active --> Unconfigured: shutdown
    Inactive --> Unconfigured: cleanup
    Unconfigured --> Finalized: shutdown
```

- `on_configure`：读取参数、创建 TF/订阅/发布/动作服务器、加载插件。
- `on_activate`：激活发布器/动作服务器/插件、**创建 bond**（`createBond()`）。
- `on_deactivate`：停用资源、销毁 bond。
- `on_cleanup`：释放所有运行时资源与插件实例。
- `on_error`：返回 FAILURE 使节点进入错误状态。

### 2.2 LifecycleManager 编排

`nav2_lifecycle_manager::LifecycleManager` 是普通 `rclcpp::Node`，通过 `LifecycleServiceClient` 依次调用被管理节点的 `change_state` / `get_state` 服务。

- 启动时 `startup()`：对所有节点执行 `TRANSITION_CONFIGURE` 再 `TRANSITION_ACTIVATE`。
- 支持命令：`STARTUP`、`CONFIGURE`、`CLEANUP`、`RESET`、`SHUTDOWN`、`PAUSE`、`RESUME`（`ManageLifecycleNodes` 服务）。
- `bond_timeout`（默认 4s）内收不到心跳则判定节点失效；`bond_respawn_max_duration` 内尝试重启并重连（`attempt_respawn_reconnection`）。
- 提供 `/lifecycle_manager_navigation/is_active` 服务与 `/managed_nodes_activated` 锁存话题。
- 由 `nav2_bringup` 根据是否启用 SLAM、定位、keepout/speed 区域、路由等动态拼装 `node_names`。

### 2.3 典型节点列表（navigation_launch.py）

```text
controller_server, smoother_server, planner_server, route_server,
behavior_server, velocity_smoother, collision_monitor, bt_navigator,
waypoint_follower, docking_server, following_server
```

定位/建图相关：

- `localization_launch.py`：`map_server`、`amcl`、`lifecycle_manager_localization`
- `slam_launch.py`：`map_saver_server`、`slam_toolbox`、`lifecycle_manager_slam`
- 区域滤波器：`keepout_filter_mask_server`、`keepout_costmap_filter_info_server`、`speed_filter_mask_server`、`speed_costmap_filter_info_server`

## 3. 核心数据流：NavigateToPose

以默认行为树 `navigate_to_pose_w_replanning_and_recovery.xml` 为例：

1. 客户端发送 `nav2_msgs/action/NavigateToPose`（可指定 `behavior_tree` 覆盖默认 XML）。
2. `bt_navigator` 中 `NavigateToPoseNavigator`（插件）接收目标，`BtActionServer` 加载并执行行为树。
3. 行为树选择器节点读取默认插件：
   - `ProgressCheckerSelector`、`GoalCheckerSelector`、`PathHandlerSelector`、`ControllerSelector`、`PlannerSelector`。
4. `RateController(1Hz)` 内的 `ComputePathToPose` 调用 `planner_server`：
   - 若 `GlobalUpdatedGoal` 未更新且目标仍近（`IsGoalNearby`）、剩余路径有效（`TruncatePathLocal` + `ValidatePath`），跳过重规划；
   - 否则调用全局规划器插件计算 `nav_msgs/Path`。
5. `FollowPath` 调用 `controller_server`：
   - 传入路径与控制/检查器 ID；
   - `ControllerServer` 在控制循环里变换路径与目标、检查是否到达目标、调用控制器插件计算速度；
   - 通过 `cmd_vel_nav` 发布 `TwistStamped`。
6. 速度链：`velocity_smoother` 将 `cmd_vel_nav` 平滑为 `cmd_vel_smoothed`，`collision_monitor` 根据传感器与多边形限制后输出 `cmd_vel`。
7. 失败恢复：树外层 `RecoveryNode` 最多重试 6 次；恢复动作包括清除局部/全局代价地图、`Spin 1.57rad`、`Wait 5s`、子树叶 `BackupWithReset`。
8. 反馈：Navigator 的 `onLoop` 从 TF 获取当前位姿、从黑板取路径，发布当前时间、剩余距离、重试次数等反馈；`ControllerServer` 额外发布 `tracking_feedback`。
9. 结果：`BtActionServer::executeCallback` 汇总错误码（内部错误 + 黑板上的 `*_error_code`，按配置前缀取优先级最高者）并返回 `NavigateToPose.Result`。

### 设计要点

- 规划与控制解耦：`bt_navigator` 通过 Action 调用，服务器本身不持有导航状态树。
- 重规划策略可在 XML 中替换（按距离/时间/速度/仅目标更新/仅路径失效等，见 `nav2_bt_navigator/behavior_trees/`）。
- 错误码沿 BT 节点黑板的 `*_error_code` / `*_error_msg` 汇聚。

## 4. 插件体系

所有可替换算法遵循统一的 `pluginlib` 模式：

```mermaid
flowchart LR
    A["nav2_core::BaseClass<br/>（抽象接口）"] --> B["算法实现类<br/>PLUGINLIB_EXPORT_CLASS"]
    B --> C["插件 XML<br/>library path + class type"]
    C --> D["服务器 ClassLoader<br/>读取 <id>.plugin 参数"]
    D --> E["configure() / activate()<br/>按生命周期初始化和启停"]
```

| 接口 | 定义位置 | 载荷服务器 | 典型插件 |
| --- | --- | --- | --- |
| `nav2_core::GlobalPlanner` | `nav2_core/include/nav2_core/global_planner.hpp` | `planner_server` | `NavfnPlanner`、`SmacPlannerHybrid/2D/Lattice`、`ThetaStarPlanner` |
| `nav2_core::Controller` | `nav2_core/include/nav2_core/controller.hpp` | `controller_server` | `MPPIController`、`DWBLocalPlanner`、`RegulatedPurePursuitController`、`GracefulController`、`RotationShimController` |
| `nav2_core::GoalChecker` | `nav2_core/include/nav2_core/goal_checker.hpp` | `controller_server` | `SimpleGoalChecker`、`StoppedGoalChecker`、`PositionGoalChecker`、`AxisGoalChecker`、`AdaptiveToleranceGoalChecker` |
| `nav2_core::ProgressChecker` | `nav2_core/include/nav2_core/progress_checker.hpp` | `controller_server` | `SimpleProgressChecker`、`PoseProgressChecker` |
| `nav2_core::PathHandler` | `nav2_core/include/nav2_core/path_handler.hpp` | `controller_server` | `FeasiblePathHandler` |
| `nav2_core::Smoother` | `nav2_core/include/nav2_core/smoother.hpp` | `smoother_server` | `SimpleSmoother`、`SavitzkyGolaySmoother`、`ConstrainedSmoother` |
| `nav2_core::Behavior` | `nav2_core/include/nav2_core/behavior.hpp` | `behavior_server` | `Spin`、`BackUp`、`DriveOnHeading<>`、`Wait`、`AssistedTeleop` |
| `nav2_core::WaypointTaskExecutor` | `nav2_core/include/nav2_core/waypoint_task_executor.hpp` | `waypoint_follower` | `WaitAtWaypoint`、`InputAtWaypoint`、`PhotoAtWaypoint` |
| `nav2_core::NavigatorBase` / `BehaviorTreeNavigator<ActionT>` | `nav2_core/include/nav2_core/behavior_tree_navigator.hpp` | `bt_navigator` | `NavigateToPoseNavigator`、`NavigateThroughPosesNavigator` |
| `nav2_costmap_2d::Layer` | `nav2_costmap_2d/include/nav2_costmap_2d/layer.hpp` | `Costmap2DROS` | `StaticLayer`、`ObstacleLayer`、`VoxelLayer`、`InflationLayer`、`LegacyInflationLayer`、`AsymmetricInflationLayer`、`RangeSensorLayer`、`DenoiseLayer`、`PluginContainerLayer`、各类 Filter |
| `opennav_docking_core::ChargingDock` | `nav2_docking/opennav_docking_core/include/opennav_docking_core/charging_dock.hpp` | `DockingServer` | `SimpleChargingDock`、`SimpleNonChargingDock` |
| `nav2_route::EdgeCostFunction` / `RouteOperation` / `GraphFileLoader` 等 | `nav2_route/` | `RouteServer` | `DistanceScorer`、`CostmapScorer`、`AdjustSpeedLimit`、`ReroutingService`、`GeoJsonGraphFileLoader` 等 |
| BT 节点（`BT::ActionNodeBase` / `BT::ConditionNode` 等） | `nav2_behavior_tree/plugins/` | `BehaviorTreeEngine` | 80+ 个 Action/Condition/Decorator/Control 节点 |

参数约定：每个插件在服务器参数下以 `<plugin_id>.plugin` 指定类型，例如：

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
```

## 5. TF 坐标系约定

```text
map ──(AMCL / SLAM)──> odom ──(odom 源 / 仿真器)──> base_link / base_footprint ──> laser/scan/camera ...
```

- `map`：全局世界坐标系，全局代价地图与全局规划通常使用。
- `odom`：连续但可能漂移的里程计坐标系，局部代价地图与局部控制通常使用。
- `base_link` / `base_footprint`：机器人本体坐标系（默认参数为 `base_link` 或 `base_footprint`）。
- AMCL 通过 `calculateMaptoOdomTransform` 计算并广播 `map->odom`；`tf_broadcast` 控制是否广播。
- 各服务器参数 `transform_tolerance` / `transform_staleness_threshold` 控制 TF 查询容忍度与新鲜度校验（由 `nav2_util::lookupTransformWithStalenessCheck`、`getFreshPose` 等实现）。

## 6. 线程、执行器与通信

- 大多数服务器在 `on_configure` 中创建独立回调组与 `nav2::NodeThread`（单线程执行器线程），例如 `Costmap2DROS`、`PlannerServer`、`ControllerServer`、`AmclNode`。
- `nav2::SimpleActionServer` 支持在独立线程中执行长任务，并处理 pending/preempt 目标。
- `nav2::LifecycleNode` 提供 `create_subscription` / `create_publisher` / `create_service` / `create_action_server` / `create_action_client` / `create_timer` 统一封装，并自动应用 QoS 覆盖参数（`qos_overrides.*`）。
- 支持 `use_composition=True` 将所有服务器加载进 `nav2_container` 组件容器；`use_intra_process_comms` 可进一步启用进程内零拷贝通信。
- QoS 约定：地图/静态数据使用锁存 QoS；激光/点云使用 SensorData QoS；控制/里程计使用标准可靠 QoS（见 `nav2_ros_common/qos_profiles.hpp`）。

## 7. 安全与控制链

```mermaid
flowchart LR
    C1["controller_server / behavior_server / docking_server / following_server"] -->|cmd_vel_nav 或 cmd_vel| VS["velocity_smoother<br/>限速/加速度/死区/超时"]
    VS -->|cmd_vel_smoothed| CM["collision_monitor<br/>scan/pointcloud/costmap + polygons"]
    CM -->|cmd_vel| BASE["底盘驱动"]
    CM -->|state / markers| RV["RViz / 监控"]
```

- `nav2_bringup/launch/navigation_launch.py` 将 `controller_server` 的 `cmd_vel` 重映射为 `cmd_vel_nav`，`velocity_smoother` 订阅 `cmd_vel_nav` 并发布 `cmd_vel_smoothed`，`collision_monitor` 订阅 `cmd_vel_smoothed` 并发布最终 `cmd_vel`。
- `velocity_smoother` 支持开环/闭环（基于 `OdomSmoother`）反馈与速度矢量按比例缩放（`scale_velocities`）。
- `collision_monitor` 的动作类型：`stop`、`slowdown`、`limit`、`approach`；多边形来源：`polygon`、`circle`、`velocity_polygon`，并支持排除区（exclusion zones）。

## 8. 架构优缺点与扩展性

**优点**

- 插件接口稳定、职责清晰，新增算法无需修改服务器。
- 行为树把任务逻辑从 C++ 中解耦，支持运行时选择不同 XML/子树。
- 生命周期 + bond 让多节点系统启停和故障发现统一。
- 代价地图层与滤镜可组合，支持 keepout/speed zone 等应用需求。
- 支持组合节点，便于部署到资源受限平台。

**注意事项**

- 节点间 Action/Service 调用链条长，排障需结合 `lifecycle_manager`、各服务器日志、TF 与话题。
- 所有服务器需按依赖顺序完成 configure/activate（由 `node_names` 顺序保证）。
- 插件参数按命名空间动态声明，拼写错误可能导致参数未生效（可开启 `strict_param_loading` 检查）。
- 控制链中的 `cmd_vel` 重映射与 `collision_monitor`/`velocity_smoother` 话题配置必须一致。
