# 05 核心接口与公共基础包

本部分对应 `nav2_core`、`nav2_ros_common`、`nav2_util`、`nav2_common`、`nav2_msgs` 五个基础包，是所有算法与服务器的公共底座。

## 1. nav2_core：插件接口层

`nav2_core` 为 INTERFACE 头文件库，不包含实现，所有导航算法服务器通过其抽象基类与插件解耦。

### 1.1 接口一览

| 接口类 | 头文件 | 核心方法（语义） | 载荷服务器 |
| --- | --- | --- | --- |
| `nav2_core::Controller` | `nav2_core/include/nav2_core/controller.hpp` | `configure(parent, name, tf, costmap_ros)`、`cleanup()`、`activate()`、`deactivate()`、`newPathReceived(raw_global_path)`、`computeVelocityCommands(pose, velocity, goal_checker, transformed_global_plan, global_goal)`、`cancel()`、`setSpeedLimit(limit, percentage)`、`reset()` | `controller_server` |
| `nav2_core::GlobalPlanner` | `nav2_core/include/nav2_core/global_planner.hpp` | `configure(parent, name, tf, costmap_ros)`、`cleanup/activate/deactivate`、`createPlan(start, goal, viapoints, cancel_checker)` | `planner_server` |
| `nav2_core::Behavior` | `nav2_core/include/nav2_core/behavior.hpp` | `configure(parent, name, tf, local_collision_checker, global_collision_checker)`、`cleanup/activate/deactivate`、`getResourceInfo()` | `behavior_server` |
| `nav2_core::Smoother` | `nav2_core/include/nav2_core/smoother.hpp` | `configure(parent, name, tf, costmap_sub, footprint_sub)`、`cleanup/activate/deactivate`、`smooth(path, max_time)` | `smoother_server` |
| `nav2_core::GoalChecker` | `nav2_core/include/nav2_core/goal_checker.hpp` | `initialize(parent, plugin_name, costmap_ros)`、`reset()`、`isGoalReached(query_pose, goal_pose, velocity, transformed_global_plan)`、`getTolerances(pose_tolerance, vel_tolerance, path_length_tolerance)`、`isGoalXYReached(...)` | `controller_server` |
| `nav2_core::ProgressChecker` | `nav2_core/include/nav2_core/progress_checker.hpp` | `initialize(parent, plugin_name)`、`reset()`、`check(current_pose)` | `controller_server` |
| `nav2_core::PathHandler` | `nav2_core/include/nav2_core/path_handler.hpp` | `initialize(parent, logger, plugin_name, costmap_ros, tf)`、`setPlan(path)`、`findPlanSegment(pose)`、`transformLocalPlan(...)`、`getTransformedGoal(stamp)` | `controller_server` |
| `nav2_core::WaypointTaskExecutor` | `nav2_core/include/nav2_core/waypoint_task_executor.hpp` | `initialize(parent, plugin_name)`、`processAtWaypoint(curr_pose, waypoint_index)` | `waypoint_follower` |
| `nav2_core::NavigatorBase` / `BehaviorTreeNavigator<ActionT>` | `nav2_core/include/nav2_core/behavior_tree_navigator.hpp` | `NavigatorBase` 提供 `on_configure/on_activate/on_deactivate/on_cleanup/preempt`；派生类实现 `getDefaultBTFilepath`、`getName`、`goalReceived`、`onLoop`、`onPreempt`、`goalCompleted`、`publishFeedback` | `bt_navigator` |

### 1.2 异常类型

| 头文件 | 异常类 | 用途 |
| --- | --- | --- |
| `controller_exceptions.hpp` | `ControllerException` 及派生类 | 控制器无法计算速度、路径无效、TF 错误等 |
| `planner_exceptions.hpp` | `PlannerException`、`StartOutsideMapBounds`、`GoalOutsideMapBounds`、`NoValidPathCouldBeFound`、`StartInCollision`、`GoalInCollision`、`GoalOccupied`、`NoValidControl` 等 | 规划失败原因精细上报 |
| `smoother_exceptions.hpp` | `SmootherException`、`InvalidPath`、`FailedToSmoothPath`、`NoPath` 等 | 平滑失败原因 |
| `behavior.hpp` / `route_exceptions.hpp` | 行为与路由异常 | 行为执行/路由图错误 |

这些异常在服务器中被捕获并映射为 Action 结果中的 `uint16 error_code`（定义在 `nav2_msgs/msg/...` 或各 Action 的 result 中），供行为树决定是否触发恢复。

### 1.3 接口设计要点

- 生命周期与插件生命周期一致：服务器 `on_configure` 调用插件 `configure`，`on_activate/deactivate/cleanup` 级联调用。
- 控制器接口已演进为路径处理解耦模式：`newPathReceived()` 仅接收原始新路径通知，`computeVelocityCommands()` 由服务器传入经 `PathHandler` 变换/裁剪后的局部路径与全局目标；插件无需自行持有完整全局路径。
- 行为插件通过 `getResourceInfo()` 声明所需的代价地图资源（局部/全局），服务器按需提供碰撞检查器。
- 所有插件通过 `pluginlib::ClassLoader` 按参数中的类型名加载，无需在服务器中 hard-code 算法。
- `nav2_core` 依赖 `nav2_behavior_tree` 与 `nav2_costmap_2d` 仅为获得 `BtActionServer`、`Costmap2DROS` 类型定义，不持有实现。

## 2. nav2_ros_common：ROS 2 公共封装

位置：`nav2_ros_common/include/nav2_ros_common/`，为 INTERFACE 头文件库。

### 2.1 LifecycleNode

`nav2::LifecycleNode` 继承 `rclcpp_lifecycle::LifecycleNode`，是所有 Nav2 服务器节点的基类。

关键能力：

- **生命周期回调**：`on_configure/on_activate/on_deactivate/on_cleanup/on_shutdown/on_error`；`on_error` 默认返回 `CallbackReturn::FAILURE`。
- **Bond 管理**：`createBond()` / `destroyBond()`，在 activate 时启动心跳、deactivate 时销毁，配合 `LifecycleManager` 的健康监控；bond 参数由 `bond_timeout` 等参数控制。
- **自动启停**：`autostart_node` 参数为 true 时在构造后通过定时器调用 `autostart()` 自动推进 lifecycle。
- **统一工厂**：`create_publisher`、`create_subscription`、`create_service`、`create_action_server`、`create_action_client`、`create_timer` 等模板方法，内部委托 `nav2::interfaces` 创建，自动应用 QoS 覆盖参数（`qos_overrides`）与回调组。
- **参数工具**：`declare_or_get_parameter`（`lifecycle_node.hpp` / `node_utils.hpp`），统一处理“已声明/未声明”的参数读取。
- **调试与关闭**：`printLifecycleNodeNotification()`、`runCleanups()`（清理回调注册表）、`register_rcl_preshutdown_callback()`、可选 introspection 模式（参数与接口内省）。

### 2.2 SimpleActionServer

`nav2::SimpleActionServer<ActionT>` 封装 `rclcpp_action::Server`：

- 通过模板回调 `execute_callback` 在独立线程（`std::async`）中执行任务，不阻塞执行器。
- 支持 **pending goal** 缓存、**preemption**（新目标抢占当前目标）、取消请求检查（`is_cancel_requested`、`is_preempt_requested`）。
- 提供结果接口：`succeeded_current`、`terminate_current`、`terminate_all`、`terminate_pending_goal`、`publish_feedback`。
- 生命周期控制：`activate()` / `deactivate()`（仅 active 时接受新目标）、`is_running()`、`is_server_active()`。
- 实时性支持：`setSoftRealTimePriority()`；超时与错误详情辅助：`log_error_details_if_available`。
- `handle_goal` 中可配置是否接受新目标；`work()` 循环等待/执行新目标；内部使用递归互斥锁保护状态。

### 2.3 其他组件

| 文件 | 类/函数 | 作用 |
| --- | --- | --- |
| `node_thread.hpp` | `nav2::NodeThread` | 为节点创建独立单线程 `SingleThreadedExecutor` 并循环 spin，析构时取消并 join |
| `node_utils.hpp` | `nav2::add_parameter_prefix`、`get_child_name`、`get_plugin_names`、`validate_messages`、`declare_or_get_parameter`、`setIntrospectionMode` 等 | 参数/插件名/消息校验/内省 |
| `interface_factories.hpp` | `create_publisher/subscription/service/action_server/action_client/timer` | 依据节点与 QoS 配置创建 ROS 接口 |
| `qos_profiles.hpp` | `nav2::qos::StandardTopicQoS`、`SensorDataQoS`、`LatchedQoS` 等 | 统一 QoS 约定 |
| `tf2_factories.hpp` | `create_buffer`、`create_listener` 等 | 创建 TF buffer/listener |
| `rate.hpp` | `nav2::Rate` | 支持 ROS 时钟/稳态时钟的循环速率控制（仿真时间兼容） |
| `simple_action_server.hpp` | 同上 | 见 2.2 |
| `lifecycle_node.hpp` | 同上 | 见 2.1 |
| `publisher.hpp`、`subscription.hpp`、`service_server.hpp`、`service_client.hpp`、`action_client.hpp` | 统一封装 | 提供与 `LifecycleNode` 解耦的发布/订阅/服务/动作客户端与服务器包装（自动处理 QoS、执行器与生命周期激活） |
| `validate_messages.hpp` | `validate_messages` | 校验消息 header/时间戳等字段完整性 |

## 3. nav2_util：通用工具库

位置：`nav2_util/include/nav2_util/`。

### 3.1 类的职责

| 类/文件 | 职责与关键方法 |
| --- | --- |
| `OdomSmoother`（`odometry_utils.hpp`） | 订阅 `/odom`，维护里程计速度滑动窗口；`getOdometry()`、`getTwist()` 提供平滑后的位姿/速度，可选 `smooth_cmd_vel` 等；供 `controller_server`、`velocity_smoother`、`loopback_sim` 等使用 |
| `LifecycleServiceClient`（`lifecycle_service_client.hpp`） | 封装对单节点 `change_state`/`get_state` 服务的调用，维护当前状态；由 `LifecycleManager` 使用 |
| `ControllerUtils`（`controller_utils.hpp`） | 控制器异常码与错误原因映射、参数前缀处理等 |
| `ParameterHandler`（`parameter_handler.hpp`） | 动态参数回调辅助：注册参数设置前/后回调、检查更新 |
| `robot_utils.hpp` | `getCurrentPose`、`getCurrentGoal` 等基于 TF 的位姿查询 |
| `geometry_utils.hpp` / `path_utils.hpp` | 位姿与路径几何运算（路径长度、裁剪、坐标变换、朝向归一化） |
| `twist_publisher.hpp` / `twist_subscriber.hpp` | 兼容 `Twist` 与 `TwistStamped` 的发布/订阅封装，带 QoS 与回调组参数 |
| `lifecycle_bringup_commandline.cpp` | 独立命令行工具，用于批量改变生命周期节点状态 |
| `string_utils.hpp`、`array_parser.hpp`、`line_iterator.hpp`、`occ_grid_utils.hpp`、`raytrace_line_2d.hpp`、`smoother_utils.hpp` | 字符串解析、栅格/线段迭代、占用栅格工具、平滑辅助 |
| `execution_timer.hpp`、`costmap.hpp`、`occ_grid_values.hpp` 等 | 执行计时、代价地图抽象与栅格取值常量 |

### 3.2 设计作用

- 把跨包重复逻辑（TF 查询、里程计平滑、生命周期调用、消息兼容）集中在工具库，避免服务器间重复实现。
- 与 `nav2_ros_common` 的分工：`nav2_ros_common` 偏“ROS 接口/节点封装”，`nav2_util` 偏“领域工具”。

## 4. nav2_common：构建与 Launch 工具

位置：`nav2_common/`。

- **CMake**：`cmake/nav2_package.cmake` 提供 `nav2_package()`，统一 C++ 标准、编译选项、`ament_target_dependencies`、安装规则。
- **Python launch 工具**（`nav2_common/launch/`）：
  - `RewrittenYaml`：加载 YAML 并以 `root_key`（namespace）重写，支持 `param_rewrites`、`convert_types`、`key_rewrites`。
  - `ReplaceString`：替换 launch 文件中的占位字符串。
  - `LaunchConfigAsBool`：将 launch 配置值（字符串）转换为 bool。
  - `HasNodeParams`：检查 YAML 中是否存在指定节点参数段。
  - `NodeName`、`ParameterBehavior` 等辅助。

这些工具是 `nav2_bringup` 参数化 launch 的基础。

## 5. nav2_msgs：消息接口定义

位置：`nav2_msgs/{msg,srv,action}/`。

- **Action（19 个）**：`AssistedTeleop`、`BackUp`、`ComputeAndTrackRoute`、`ComputePathThroughPoses`、`ComputePathToPose`、`ComputeRoute`、`DockRobot`、`DriveOnHeading`、`DummyBehavior`（测试用）、`FollowGPSWaypoints`、`FollowObject`、`FollowPath`、`FollowWaypoints`、`NavigateThroughPoses`、`NavigateToPose`、`SmoothPath`、`Spin`、`UndockRobot`、`Wait`。
- **Service（20 个）**：`AddExclusionZone`、`AddShapes`、`ClearCostmapAroundPose`、`ClearCostmapAroundRobot`、`ClearCostmapExceptRegion`、`ClearEntireCostmap`、`DynamicEdges`、`GetCostmap`、`GetCosts`、`GetShapes`、`IsPathValid`、`LoadMap`、`ManageLifecycleNodes`、`ReloadDockDatabase`、`RemoveExclusionZone`、`RemoveShapes`、`SaveMap`、`SetInitialPose`、`SetRouteGraph`、`Toggle`。
- **Message（22 个）**：`BehaviorTreeLog`、`BehaviorTreeStatusChange`、`CircleObject`、`CollisionDetectorState`、`CollisionMonitorState`、`Costmap`、`CostmapFilterInfo`、`CostmapMetaData`、`CostmapUpdate`、`CriticsStats`、`EdgeCost`、`ExclusionZoneDescription`、`Particle`、`ParticleCloud`、`PolygonObject`、`Route`、`RouteEdge`、`RouteNode`、`SpeedLimit`、`TrackingFeedback`、`VoxelGrid`、`WaypointStatus`。

> 说明：AMCL 的 `reinitialize_global_localization`、`request_nomotion_update` 服务使用标准 `std_srvs/srv/Empty`，不在 `nav2_msgs/srv/` 中；`set_initial_pose` 使用 `nav2_msgs/srv/SetInitialPose`。

> 具体字段与默认接口名统一见 [11-communication-interfaces.md](11-communication-interfaces.md)。
