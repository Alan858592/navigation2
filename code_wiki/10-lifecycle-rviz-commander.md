# 10 生命周期管理、RViz 与 Python 客户端

## 1. nav2_lifecycle_manager

### 1.1 类与职责

| 类 | 文件 | 职责 |
| --- | --- | --- |
| `nav2_lifecycle_manager::LifecycleManager` | `nav2_lifecycle_manager/src/lifecycle_manager.cpp` | 继承 `rclcpp::Node`；按 `node_names` 顺序管理一组生命周期节点；提供 `manage_nodes`、`is_active` 服务；通过 bond 监控节点健康并在断链时尝试重启/重连 |
| `nav2_lifecycle_manager::LifecycleManagerClient` | `lifecycle_manager_client.hpp` | 供外部节点（如 `nav2_simple_commander`）调用的客户端封装：`startup()`、`shutdown()`、`pause()`、`resume()`、`reset()`、`configure()`、`cleanup()`、`is_active()` |
| `nav2_util::LifecycleServiceClient` | `nav2_util/lifecycle_service_client.hpp` | 单节点生命周期接口封装（`change_state`/`get_state`），维护当前状态 |

### 1.2 服务与接口

- Service：
  - `<node_name>/manage_nodes`（`nav2_msgs/srv/ManageLifecycleNodes`），请求 `command` 枚举：
    - `0` STARTUP：configure + activate 所有节点
    - `1` PAUSE：deactivate 所有节点
    - `2` RESUME：activate 所有节点
    - `3` RESET：重置节点（先 deactivate/cleanup，再 configure/activate）
    - `4` SHUTDOWN：deactivate + cleanup + shutdown 所有节点
    - `5` CONFIGURE：configure
    - `6` CLEANUP：cleanup
  - `<node_name>/is_active`（`std_srvs/srv/Trigger`）：检查所有被管理节点是否 active，等待完成超时。
- Topic：`/managed_nodes_activated`（`std_msgs/msg/Bool` 锁存），反映整体激活状态。
- 参数：`node_names`（节点名列表）、`autostart`（构造后延迟自动 startup）、`bond_timeout`（默认 4.0s）、`bond_respawn_max_duration`（默认 10.0s）、`attempt_respawn_reconnection`（默认 true）、`bond_heartbeat_period`（默认 0.25s）、`service_timeout` 等。

### 1.3 生命周期推进与 bond 监控

1. **构造**：声明参数，创建 `manage_nodes` 与 `is_active` 服务、`is_active` 锁存发布器、`diagnostic_updater`；若 `autostart=true`，启动定时器调用 `startup()`。
2. **startup()**：遍历 `node_names`，对每个节点依次 `configure`（若为 UNCONFIGURED）再 `activate`；同时建立 bond 连接（`createBond`）。
3. **bond 定时检查**（`bond_timeout > 0`）：
   - 每个被管理节点的 `nav2::LifecycleNode` 在 activate 时调用 `createBond()` 发布心跳；
   - `LifecycleManager` 使用 `bond::Bond` 监听 `<node>/bond`；若 `isBroken()`，记录错误；当所有节点失活时触发 `reset(true)` 并清空 bond 表；
   - 若 `attempt_respawn_reconnection=true`，启动 `bond_respawn_timer_`，在 `bond_respawn_max_duration_` 内尝试重新建立连接并 `startup()`；超时则放弃。
4. **pause/resume/reset/shutdown**：批量调用各节点的生命周期转换，失败时返回 false 并记录日志/诊断。
5. **诊断**：定期发布各节点状态与激活状态到 `diagnostic_updater`（"Nav2 Health"），可通过 `ros2 topic echo /diagnostics` 查看。

### 1.4 与 bringup 的关系

`nav2_bringup/launch/bringup_launch.py` 汇集 localization/navigation/slam 子 launch 中的生命周期节点名，组成 `lifecycle_manager_nav2` 的 `node_names`，从而单个服务即可启停整个栈。各子 launch 也保留独立 manager（`lifecycle_manager_localization`、`lifecycle_manager_navigation`、`lifecycle_manager_slam`）以便单独调试。

## 2. nav2_rviz_plugins

插件描述见 `nav2_rviz_plugins/plugins_description.xml`。

| 插件类型名 | 类 | 基类 | 功能 |
| --- | --- | --- | --- |
| `nav2_rviz_plugins/GoalTool` | `nav2_rviz_plugins::GoalTool` | `rviz_common::Tool` | 在地图上点击/拖拽设置目标位姿并发送 `NavigateToPose`（支持方向调整） |
| `nav2_rviz_plugins/Navigation 2` | `nav2_rviz_plugins::Nav2Panel` | `rviz_common::Panel` | 导航控制面板：显示生命周期/导航状态，启动/暂停/重置/关闭整个栈，发送导航目标，显示反馈 |
| `nav2_rviz_plugins/Selector` | `nav2_rviz_plugins::Selector` | `rviz_common::Panel` | 监控/切换 planner、controller、goal checker、progress checker、path handler 等参与状态（通过黑板/话题） |
| `nav2_rviz_plugins/Docking` | `nav2_rviz_plugins::DockingPanel` | `rviz_common::Panel` | 停靠控制面板：选择 dock、发送 `DockRobot`/`UndockRobot`、查看停靠反馈 |
| `nav2_rviz_plugins/CostmapCostTool` | `nav2_rviz_plugins::CostmapCostTool` | `rviz_common::Tool` | 点击代价地图查询栅格代价/坐标（调试 keepout/speed/障碍层） |
| `nav2_rviz_plugins/Route Tool` | `nav2_rviz_plugins::RouteTool` | `rviz_common::Panel` | 路由图与 `ComputeAndTrackRoute` 交互、起点/终点设置、路由反馈 |
| `nav2_rviz_plugins/ParticleCloud` | `nav2_rviz_plugins::ParticleCloudDisplay` | `rviz_common::Display` | 显示 AMCL 粒子云（`nav2_msgs/msg/ParticleCloud`）并按权重/协方差着色 |

`nav2_bringup/rviz/nav2_default_view.rviz` 为默认 RViz 配置，加载上述面板与显示项。

## 3. nav2_simple_commander：Python 高层客户端

### 3.1 模块与数据结构

- 主包：`nav2_simple_commander/`
- 核心类：`BasicNavigator(Node)`（`robot_navigator.py`）
- 枚举：
  - `TaskResult`：`UNKNOWN=0`、`SUCCEEDED=1`、`CANCELED=2`、`FAILED=3`
  - `RunningTask`：`NONE`、`NAVIGATE_TO_POSE`、`NAVIGATE_THROUGH_POSES`、`FOLLOW_PATH`、`FOLLOW_WAYPOINTS`、`FOLLOW_GPS_WAYPOINTS`、`SPIN`、`BACKUP`、`DRIVE_ON_HEADING`、`ASSISTED_TELEOP`、`DOCK_ROBOT`、`UNDOCK_ROBOT`、`COMPUTE_AND_TRACK_ROUTE`、`FOLLOW_OBJECT`
- 辅助模块：
  - `costmap_2d.py`：`PyCostmap2D`（读取/查询代价地图，`costmap_ros` 订阅与坐标转换）
  - `occupancy_grid.py`：`PyOccupancyGrid`（占用栅格与地图元数据）
  - `footprint_collision_checker.py`：`FootprintCollisionChecker`（Python 端足迹碰撞/距离检查）
  - `line_iterator.py`：`LineIterator`（Bresenham 线段迭代）

### 3.2 BasicNavigator 主要方法

| 类别 | 方法 | 说明 |
| --- | --- | --- |
| 初始状态 | `setInitialPose(initial_pose)` | 发布 `initialpose`（AMCL） |
| 定位导航 | `goToPose(pose, behavior_tree='')` | 调用 `NavigateToPose` |
| 定位导航 | `goThroughPoses(poses, behavior_tree='')` | 调用 `NavigateThroughPoses` |
| 航点 | `followWaypoints(poses, ...)`、`followGpsWaypoints(gps_poses)` | 调用 `FollowWaypoints` / `FollowGPSWaypoints` |
| 行为 | `spin(...)`、`backup(...)`、`driveOnHeading(...)`、`assistedTeleop(time_allowance)` | 调用 behavior_server |
| 路径 | `followPath(path, controller_id='', goal_checker_id='')` | 调用 `FollowPath` |
| 停靠 | `dockRobotByPose(dock_pose, ...)`、`dockRobotByID(dock_id, nav_to_dock=True)`、`undockRobot(dock_type='')` | 调用 docking_server |
| 跟随 | `followObjectByTopic(topic, max_duration=0)`、`followObjectByFrame(frame, max_duration=0)` | 调用 following_server |
| 任务控制 | `cancelTask()`、`isTaskComplete(task)`、`getFeedback(task)`、`getResult()`、`clearPreviousState()`、`setTaskError()`、`getTaskError()` | 统一等待/结果/错误处理（基于 Event 与 action future） |
| 规划辅助 | `getPath(start, goal, planner_id='', use_start=True)`、`getPathThroughPoses(...)` | 直接调用 `ComputePathToPose` / `ComputePathThroughPoses` |
| 路由 | `getRoute(graph_filepath, start, goal)`、`getAndTrackRoute(...)` | 加载路由图并规划/跟踪 |
| 平滑 | `smoothPath(path, smoother_id='', max_time=...)` | 调用 `SmoothPath` |
| 地图/代价地图 | `changeMap(map_filepath)`、`clearAllCostmaps()`、`clearLocalCostmap()`、`clearGlobalCostmap()`、`clearCostmapExceptRegion()`、`clearCostmapAroundRobot()`、`clearLocal/GlobalCostmapAroundPose()`、`getGlobalCostmap()`、`getLocalCostmap()` | 地图重载、清除与读取代价地图 |
| 安全 | `toggleCollisionMonitor(enable)` | 调用 `ToggleCollisionMonitor` / collision monitor toggle |
| 生命周期 | `lifecycleStartup()`、`lifecycleShutdown()` | 调用生命周期管理器启动/关闭节点 |

> 详细签名以 `robot_navigator.py` 为准；所有方法内部使用 `nav2_msgs` Action/Service 客户端并通过 `isTaskComplete` 等待结果。

### 3.3 典型用法

```python
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

navigator = BasicNavigator()

goal = PoseStamped()
goal.header.frame_id = "map"
goal.header.stamp = navigator.get_clock().now().to_msg()
goal.pose.position.x = 1.0
goal.pose.position.y = 1.0
goal.pose.orientation.w = 1.0

navigator.goToPose(goal)
while not navigator.isTaskComplete():
    feedback = navigator.getFeedback()
    if feedback:
        navigator.info(f"剩余距离: {feedback.distance_remaining:.2f} m")

result = navigator.getResult()
if result == TaskResult.SUCCEEDED:
    navigator.info("导航成功")
elif result == TaskResult.CANCELED:
    navigator.warn("导航被取消")
else:
    navigator.error("导航失败")
```

### 3.4 安装的示例可执行脚本

`setup.py` 注册的 `console_scripts`：

- `example_nav_to_pose`、`example_nav_through_poses`、`example_waypoint_follower`、`example_follow_path`、`example_route`、`example_assisted_teleop`
- `demo_picking`、`demo_inspection`、`demo_security`、`demo_recoveries`

这些示例通常与 `nav2_bringup` 或仿真配合运行；`nav2_simple_commander/launch/` 提供对应 launch 文件（如 `nav_to_pose_example_launch.py`、`route_example_launch.py`、`waypoint_follower_example_launch.py`、`follow_path_example_launch.py`）。
