# 06 BT Navigator 与行为树

## 1. nav2_bt_navigator

### 1.1 定位与入口

`bt_navigator` 是导航任务的“大脑”，负责接收高层导航 Action，并用 BehaviorTree.CPP 运行 XML 描述的任务逻辑；它本身不实现规划/控制算法，而是通过 BT 节点调用各服务器。

- 可执行文件：`bt_navigator`
- 组件类：`nav2_bt_navigator::BtNavigator`（`nav2_bt_navigator/src/bt_navigator.cpp`）
- 插件接口：`nav2_core::BehaviorTreeNavigator<ActionT>`（`nav2_core/include/nav2_core/behavior_tree_navigator.hpp`）
- Navigator 插件：
  - `nav2_bt_navigator::NavigateToPoseNavigator` → Action `navigate_to_pose`（`nav2_msgs/action/NavigateToPose`）
  - `nav2_bt_navigator::NavigateThroughPosesNavigator` → Action `navigate_through_poses`（`nav2_msgs/action/NavigateThroughPoses`）

### 1.2 生命周期与执行流程

1. **on_configure**：
   - 读取 `navigators` 参数（插件 ID 列表），通过 `pluginlib::ClassLoader` 加载 Navigator 插件；
   - 调用插件的 `configure`，使用 `nav2::SimpleActionServer` 创建对应 Action 服务器；
   - 读取默认 BT 文件/XML 路径、`bt_loop_duration`、`default_server_timeout`、`plugin_lib_names`、`error_code_name_prefixes` 等参数。
2. **on_activate**：激活各 Navigator 的 Action 服务器与 BT 节点插件；必要时加载自定义插件库。
3. **目标到达**：`goalReceived` 解析目标；若请求中带有 `behavior_tree` 字段，则选择对应 XML，否则使用 Navigator 默认 XML。
4. **BT 执行**：`BehaviorTreeEngine::createTreeFromFile` 构造树，注入黑板（目标位姿、当前位姿、路径、错误码、插件 ID 等）；循环 tick（`bt_loop_duration`）并检查取消请求。
5. **结果**：`BtActionServer::executeCallback` 汇总 `internal_error` 与黑板上带前缀的 `*_error_code`/`*_error_msg`，按 `error_code_name_prefixes` 配置的优先级取最高优先级错误，填入 Action `Result`。
6. **反馈**：Navigator 的 `onLoop` 获取当前位姿与计划路径，发布剩余距离、当前时间、重试次数、导航时间等 Feedback。

### 1.3 默认行为树文件

位于 `nav2_bt_navigator/behavior_trees/`：

| 文件 | 用途 |
| --- | --- |
| `navigate_to_pose_w_replanning_and_recovery.xml` | `navigate_to_pose` 默认树：1Hz 重规划 + 规划/控制恢复 + 系统级恢复循环 |
| `navigate_through_poses_w_replanning_and_recovery.xml` | `navigate_through_poses` 默认树：经多个位姿，0.333Hz 重规划，`RemovePassedGoals` + `ComputePathThroughPoses` |
| `navigate_on_route_graph_w_recovery.xml` | 路由图专用：首里/末里自由空间连接 + `ComputeRoute` + `route_smoother` + 控制 + 恢复 |
| `navigate_w_routing_global_planning_and_control_w_recovery.xml` | 路由与自由空间规划/控制组合的变体 |
| `navigate_to_pose_w_replanning_goal_patience_and_recovery.xml` | 带目标更新“耐心”策略的重规划变体 |
| `navigate_to_pose_w_bounds_check.xml` | 起点/终点越界检查相关示例树 |
| `navigate_w_replanning_distance.xml` / `_time.xml` / `_speed.xml` | 按距离/时间/速度触发重规划的策略变体 |
| `navigate_w_replanning_only_if_goal_is_updated.xml` / `navigate_w_replanning_only_if_path_becomes_invalid.xml` | 仅目标更新/仅路径失效时重规划 |
| `navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml`、`nav_to_pose_with_consistent_replanning_and_if_path_becomes_invalid.xml` | 组合恢复与失效重规划 |
| `odometry_calibration.xml`、`follow_point.xml` | 示例/辅助任务树 |
| `subtrees/backup_with_reset.xml` | `BackupWithReset` 子树：基于上一次后退位姿的防重复后退逻辑 |

### 1.4 默认树结构解析

`navigate_to_pose_w_replanning_and_recovery.xml` 的核心层次（简化）：

```text
RecoveryNode (number_of_retries=6, name=NavigateRecovery)
├── PipelineSequence (name=NavigateWithReplanning)
│   ├── ProgressCheckerSelector
│   ├── GoalCheckerSelector
│   ├── PathHandlerSelector
│   ├── ControllerSelector
│   ├── PlannerSelector
│   ├── RateController (hz=1.0)
│   │   └── RecoveryNode (retries=1, name=ComputePathToPose)
│   │       ├── Fallback (name=FallbackComputePathToPose)
│   │       │   ├── ReactiveSequence (name=CheckIfNewPathNeeded)
│   │       │   │   ├── Inverter → GlobalUpdatedGoal
│   │       │   │   ├── IsGoalNearby (proximity_threshold=4.0)
│   │       │   │   ├── TruncatePathLocal
│   │       │   │   └── ValidatePath
│   │       │   └── ComputePathToPose (goal, path, planner_id)
│   │       └── Sequence（恢复）
│   │           ├── WouldAPlannerRecoveryHelp
│   │           └── ClearEntireCostmap (global_costmap)
│   └── RecoveryNode (retries=1, name=FollowPath)
│       ├── FollowPath (path, controller_id, goal_checker_id/...)
│       └── Sequence（恢复）
│           ├── WouldAControllerRecoveryHelp
│           └── ClearEntireCostmap (local_costmap)
└── Sequence（系统级恢复）
    ├── Fallback: WouldAControllerRecoveryHelp / WouldAPlannerRecoveryHelp
    └── ReactiveFallback (name=RecoveryFallback)
        ├── GoalUpdated
        └── RoundRobin (wrap_around=true, name=RecoveryActions)
            ├── Sequence (ClearingActions): ClearLocalCostmap + ClearGlobalCostmap
            ├── Spin (spin_dist=1.57)
            ├── Wait (wait_duration=5.0)
            └── SubTree BackupWithReset (backup_dist=0.30, reset_distance=1.0)
```

关键行为：

- **重规划节流**：`RateController(1.0)` 保证规划频率约 1Hz；若目标未变（`Inverter(GlobalUpdatedGoal)`）、目标已近（`IsGoalNearby`）且剩余路径通过 `ValidatePath`，则跳过重规划复用原路径。
- **失败重试**：内层 `RecoveryNode(retries=1)` 在主分支失败时按错误码决定是否清除对应代价地图并重试；外层 `RecoveryNode(retries=6)` 在主流程反复失败时进入 `RecoveryActions` 轮转：先清全局+局部代价地图，再次失败则 `Spin`、`Wait`、`BackupWithReset`。
- **错误感知恢复**：`WouldAPlannerRecoveryHelp`、`WouldAControllerRecoveryHelp`、`WouldARouteRecoveryHelp` 根据黑板上的 `*_error_code` 判断恢复动作是否可能有效（例如不应对 TF 错误盲目清图）。
- **恢复行为端口**：`Spin` 使用 `spin_dist`；`Wait` 使用 `wait_duration`；`BackUp` 使用 `backup_dist`/`backup_speed`；错误码通过 `error_code_id`/`error_msg` 端口写回黑板。
- **动态选择插件**：`*Selector` 节点通过 `*_selector` 话题接收选择值，并将 `selected_*` 写入黑板；其端口包含 `default_*` 与 `topic_name`。
- **导航路线变体**：`navigate_on_route_graph_w_recovery.xml` 先 `ComputeRoute`（可选首/末里 `ComputePathToPose` + `ConcatenatePaths`），再 `SmoothPath` 到 `route_smoother`，最后 `FollowPath`。

### 1.5 关键参数

| 参数 | 说明 |
| --- | --- |
| `navigators` | 启用的 Navigator 插件 ID 列表（默认 `["navigate_to_pose", "navigate_through_poses"]`） |
| `default_nav_to_pose_bt_xml` / `default_nav_through_poses_bt_xml` | 默认 BT 文件绝对路径 |
| `bt_loop_duration` | 黑板与树 tick 周期（ms） |
| `default_server_timeout` | Action/Service 客户端等待服务端超时（ms） |
| `plugin_lib_names` | 需额外加载的自定义 BT 节点插件库列表 |
| `error_code_name_prefixes` | 结果错误码汇总前缀及优先级（如 `follow_path_error_code`） |
| `groot_server_port`（Groot 监控） | 可选，用于实时查看 BT 状态 |
| `transform_tolerance` | TF 变换容忍度 |
| `always_reload_bt_xml` | 是否每次重载 XML（调试用） |

## 2. nav2_behavior_tree

### 2.1 包结构与职责

- `include/nav2_behavior_tree/`：引擎、Action 服务器、节点基类、树节点注册辅助。
- `plugins/action/`、`plugins/condition/`、`plugins/control/`、`plugins/decorator/`：内置 BT 节点插件。
- `src/`：`behavior_tree_engine.cpp`、`bt_action_server.cpp` 等实现。
- `nav2_tree_nodes.xml` / CMake 生成的注册表：描述所有内置节点的端口与类型。
- 每个插件编译为独立共享库（或按分类打包），通过 `plugin_lib_names`/`BT_BUILTIN_PLUGINS` 加载。

### 2.2 核心类

| 类 | 文件 | 职责 |
| --- | --- | --- |
| `BehaviorTreeEngine` | `behavior_tree_engine.hpp/.cpp` | 管理 `BT::BehaviorTreeFactory`、从文件/XML/字符串创建树、注册插件、Groot 监控（`addGrootMonitoring`、`resetGrootMonitor`、`registerTreeFromFile`）、运行循环 `run(tree, onLoop, cancelRequested, loopTimeout)`、`haltAllActions(tree)` |
| `BtActionServer<ActionT>` | `bt_action_server.hpp/.cpp` | 生命周期节点侧的 BT 任务服务器：配置/激活/停用/清理、`loadBehaviorTree`、`executeCallback`、抢占/取消处理、`publishFeedback`、错误码汇总与黑板清理、`RosTopicLogger` 发布 |
| `BtActionNode<ActionT, GoalT, ResultT, FeedbackT>` | `bt_action_node.hpp` | Action 客户端型 BT 节点基类：异步发送目标、超时/取消、`on_tick`、`on_wait_for_result`、`on_success/on_aborted/on_cancelled/on_timeout`、恢复计数 |
| `BtServiceNode<ServiceT>` | `bt_service_node.hpp` | Service 客户端型 BT 节点基类：`on_tick`、`on_completion`、`check_future`、超时 |
| `BtCancelActionNode<ActionT>` | `bt_cancel_action_node.hpp` | 异步取消目标型节点基类 |
| `RosTopicLogger` | `ros_topic_logger.hpp` | 将 BT 状态变化写入 `behavior_tree_log` 话题，供可视化/调试 |
| 节点辅助宏/函数 | `bt_utils.hpp`、`bt_constants.hpp` | 黑板键常量、端口校验、坐标转换、异常捕获 |

### 2.3 `BtActionServer` 执行细节

- `on_configure`：创建动作服务器（通过 `nav2::SimpleActionServer`）、加载 `plugin_lib_names` 中的外部 BT 库。
- `handleGoal`：校验目标，若已有目标则将新目标放入 pending 队列（或按策略抢占），等待 `goalReceived` 回调决定行为树路径。
- `executeCallback`（独立线程）：
  1. 解析 `behavior_tree` 或默认 XML，`loadBehaviorTree` 创建树并注册黑板；
  2. 写入黑板默认键：`goal`、`start`、`path`、`error_code` 等；
  3. 调用 `engine.run`，传入 `onLoop`、`cancelRequested`（检查取消/抢占）、`bt_loop_duration`；
  4. 结束或超时后 `haltAllActions`，汇总错误码与消息，清理黑板中残留的 `*_error_code`；
  5. 返回成功/失败/取消结果给 Action 客户端。
- **错误码优先级**：`error_code_name_prefixes`（如 `["follow_path", "compute_path_to_pose", "smooth_path"]`）决定从黑板哪个键取值；未列出时取非零错误码中最高优先级项，最终写入 `result.error_code` 与 `result.error_msg`（或对应字段）。
- **抢占语义**：NavigateToPose/NavigateThroughPoses 支持 `preempt`：取消当前树执行并加载待处理目标。

### 2.4 内置 BT 节点分类（核心集合）

> 完整清单以 `nav2_behavior_tree/plugins/` 目录与 `nav2_tree_nodes.xml` 为准，以下为按功能归类的关键节点。

#### Action 节点（调用导航服务器）

| 文件（`plugins/action/`） | 功能 |
| --- | --- |
| `compute_path_to_pose_action.cpp` | 调用 planner `compute_path_to_pose` |
| `compute_path_through_poses_action.cpp` | 调用 planner `compute_path_through_poses` |
| `follow_path_action.cpp` | 调用 controller `follow_path`（可带 controller_id/goal_checker_id/progress_checker_id/path_handler_id） |
| `smooth_path_action.cpp` | 调用 smoother `smooth_path` |
| `navigate_to_pose_action.cpp` / `navigate_through_poses_action.cpp` | 调用 bt_navigator 自身（组合子树/路由） |
| `spin_action.cpp`、`backup_action.cpp`、`drive_on_heading_action.cpp`、`wait_action.cpp`、`assisted_teleop_action.cpp` | 调用 behavior_server |
| `compute_and_track_route_action.cpp`、`compute_route_action.cpp` | 调用 route_server |
| `follow_object_action.cpp` | 调用 following_server（另有 `follow_object_cancel_node`） |
| 各 `*_cancel_node.cpp`（controller、spin、backup、drive_on_heading、wait、assisted_teleop、compute_and_track_route、follow_object） | 取消对应 Action 目标 |
| `planner_selector_node` / `controller_selector_node` / `goal_checker_selector_node` / `progress_checker_selector_node` / `path_handler_selector_node` / `smoother_selector_node` | 动态插件 ID 选择（订阅 `*_selector` 话题） |
| `remove_passed_goals_action.cpp`、`truncate_path_local_action.cpp`、`truncate_path_action.cpp`、`validate_path_action.cpp` | 路径裁剪/校验/已过目标清理 |
| `get_current_pose_action.cpp`、`get_pose_from_path_action.cpp`、`concatenate_paths_action.cpp`、`append_goal_pose_to_goals_action.cpp`、`get_next_few_goals_action.cpp` | 位姿/路径/目标数据处理 |
| `clear_costmap_service.cpp`（提供 ClearEntireCostmap、ClearCostmapExceptRegion、ClearCostmapAroundRobot 等服务节点）、`reinitialize_global_localization_service.cpp`、`toggle_collision_monitor_service.cpp` | 代价地图/定位/安全监视维护 |
| `check_pose_occupancy_action.cpp`、`check_stop_status_action.cpp`、`remove_in_collision_goals_action.cpp`、`log_action.cpp` | 占用检查、停止状态检查、碰撞目标剔除、日志 |
| `assisted_teleop_action.cpp`（以及各行为 action） | 行为类 Action |

> 停靠专用 BT 节点 `DockRobot`、`UndockRobot` 位于独立包 `opennav_docking_bt`（`include/opennav_docking_bt/*.hpp`、`src/*.cpp`），需要时通过 `plugin_lib_names` 或该包插件库加载。

#### Condition 节点（`plugins/condition/`）

- `globally_updated_goal_condition`、`goal_updated_condition`、`goal_reached_condition`、`initial_pose_received_condition`、`is_goal_nearby_condition`、`is_stuck_condition`、`is_within_path_tracking_bounds_condition`、`is_battery_low_condition`、`is_battery_charging_condition`、`path_expiring_timer_condition`、`distance_traveled_condition`、`time_expired_condition`、`transform_available_condition`、`are_poses_near_condition`、`are_error_codes_present_condition`。
- 恢复辅助条件：`would_a_planner_recovery_help_condition`、`would_a_controller_recovery_help_condition`、`would_a_smoother_recovery_help_condition`、`would_a_route_recovery_help_condition`。

#### Control / Decorator 节点（`plugins/control/`, `plugins/decorator/`）

- Control：`pipeline_sequence`、`recovery_node`、`round_robin_node`、`nonblocking_sequence`、`persistent_sequence`、`pause_resume_controller`。
- Decorator：`rate_controller`、`distance_controller`、`speed_controller`、`goal_updated_controller`、`goal_updater_node`、`path_longer_on_approach`、`single_trigger_node`。

### 2.5 默认树使用的核心节点速览

`NavigateToPose` 默认树依赖：

- 控制：`RecoveryNode`、`PipelineSequence`、`RoundRobin`、`Sequence`、`Fallback`、`RateController`。
- 动作：`ComputePathToPose`、`FollowPath`、`ClearEntireCostmap`、`Spin`、`Wait`、`SubTree BackupWithReset`（内部使用 `BackUp`、`GetCurrentPose`、`ArePosesNear`、`Script`/`ScriptCondition`/`RunOnce`）。
- 条件：`GlobalUpdatedGoal`、`GoalUpdated`、`IsGoalNearby`、`ValidatePath`、`WouldAPlannerRecoveryHelp`、`WouldAControllerRecoveryHelp`、`WouldARouteRecoveryHelp`。
- 数据变换：`TruncatePathLocal`（`navigate_through_poses` 中还有 `RemovePassedGoals`）。
- 动态选择：`PlannerSelector`、`ControllerSelector`、`GoalCheckerSelector`、`ProgressCheckerSelector`、`PathHandlerSelector`。
- 路由树额外使用：`ComputeRoute`、`SmoothPath`、`GetPoseFromPath`、`ConcatenatePaths`、`ArePosesNear`。

### 2.6 黑板约定

- 全局黑板键包括：`goal`、`path`、`route`、`route_path`、`goals`、`waypoint_statuses`、`tracking_feedback`、`number_of_retries`、`navigation_time`、`estimated_time_remaining`、`distance_remaining` 等。
- 各动作节点在完成/失败时写入 `<action>_error_code`、`<action>_error_msg`（如 `compute_path_error_code`、`follow_path_error_code`、`compute_route_error_code`、`smoother_error_code`、`spin_error_code`、`wait_error_code`、`backup_error_code`），由 `BtActionServer` 依据 `error_code_name_prefixes` 统一汇聚到 Action Result。
- Selector 节点将选定 ID（如 `controller_selector_id`）写入黑板供对应 Action 节点读取。

## 3. 扩展指南：新增/修改行为树

### 3.1 仅修改任务逻辑

1. 复制 `navigate_to_pose_w_replanning_and_recovery.xml` 并调整节点组合、重试次数、恢复行为顺序。
2. 通过参数 `default_nav_to_pose_bt_xml` 或目标请求中的 `behavior_tree` 指向新文件。
3. 使用 `tools/bt_nodes_validation` 校验树中节点/端口并更新文档（`tools/update_bt_diagrams`、`tools/update_readme_table`）。

### 3.2 新增自定义 BT 节点

1. 继承 `nav2_behavior_tree::BtActionNode<ActionT>`、`BtServiceNode<ServiceT>` 或 `BT::ConditionNode`/`BT::DecoratorNode`。
2. 在构造函数中调用 `providedBasicPorts({...})` 声明输入/输出端口。
3. 通过 `pluginlib` 导出：`PLUGINLIB_EXPORT_CLASS(MyNode, BT::TreeNode)`，并在 `plugin.xml` 中注册库路径与类名。
4. 安装插件库并在参数 `plugin_lib_names` 或 `bt_navigator` 的插件库列表中加入。
5. 在 XML 中以注册名引用；调试时可结合 Groot2 或 `behavior_tree_log` 话题。

### 3.3 自定义 Navigator 插件

继承 `nav2_core::BehaviorTreeNavigator<ActionT>`（参考 `NavigateToPoseNavigator`）：

- 实现 `getDefaultBTFilepath`、`goalReceived`、`onLoop`、`goalCompleted`、`publishFeedback` 等钩子；
- 在 `bt_navigator` 的 `navigators` 参数中注册，并配置对应 Action 参数命名空间。

## 4. 调试与可观测性

- **Groot2 监控**：启用 `groot_server_port`（`BehaviorTreeEngine::addGrootMonitoring`）可通过 Groot2 实时查看执行中的节点状态。
- **`behavior_tree_log` 话题**：`RosTopicLogger` 发布节点状态变化（`nav2_msgs/msg/BehaviorTreeLog`），RViz/rosbag 可回放。
- **错误码**：Action Result 中的 `error_code` 来自黑板；结合各服务器日志定位失败阶段。
- **常用命令**：

```bash
ros2 node info /bt_navigator
ros2 action list | grep navigate
ros2 topic echo /behavior_tree_log
ros2 param get /bt_navigator bt_loop_duration
```
