# 01 项目概览

## 1. 项目定位

**Nav2（Navigation2）** 是 ROS 2 官方移动机器人导航框架，目标是把机器人从任意位姿安全、可靠地导航到目标位姿，并支持路径平滑、恢复行为、航点任务、路由图、自动停靠、目标跟随等上层任务。

它不是一个单体节点，而是由 **46 个 ROS 2 包**（含元包 `navigation2` 与 `nav2_dwb_controller`）组成的系统：

- **服务器层**：`bt_navigator`、`planner_server`、`controller_server`、`smoother_server`、`behavior_server`、`waypoint_follower`、`route_server`、`docking_server`、`following_server`、`collision_monitor`、`velocity_smoother`。
- **能力层**：`nav2_costmap_2d`、`nav2_amcl`、`nav2_map_server`、`nav2_voxel_grid`、`nav2_loopback_sim`。
- **插件实现层**：规划器（NavFn / SMAC / Theta*）、控制器（MPPI / DWB / RPP / Graceful / RotationShim）、平滑器（Simple / Savitzky-Golay / Constrained）、代价地图层与滤波器、行为插件、BT 节点插件。
- **基础设施层**：`nav2_core`（接口）、`nav2_ros_common`（ROS 公共封装）、`nav2_util`（工具）、`nav2_common`（CMake/Launch 工具）、`nav2_msgs`（消息定义）。
- **应用/工具层**：`nav2_simple_commander`（Python API）、`nav2_rviz_plugins`（RViz 面板与工具）、`tools/`、`nav2_system_tests`。

## 2. 仓库顶层结构

```text
.
├── navigation2/                 # 元包：汇总所有运行期依赖
├── nav2_core/                   # 插件接口头文件（header-only/INTERFACE）
├── nav2_ros_common/             # 生命周期节点、Action/Service/Publisher 工厂、QoS 等
├── nav2_util/                   # 里程计平滑、TF/几何/路径/生命周期客户端等工具
├── nav2_common/                 # ament CMake 宏与 Python launch 工具
├── nav2_msgs/                   # Nav2 自定义 msg/srv/action
├── nav2_bt_navigator/           # 行为树导航服务器 + Navigator 插件 + 默认 BT XML
├── nav2_behavior_tree/          # BT 引擎封装 + 全部 BT 节点插件
├── nav2_planner/                # 规划服务器
├── nav2_controller/             # 控制服务器 + Goal/Progress/PathHandler 插件
├── nav2_smoother/               # 路径平滑服务器 + 平滑插件
├── nav2_behaviors/              # 行为服务器 + Spin/BackUp/Drive/Wait/Teleop 插件
├── nav2_waypoint_follower/      # 航点跟随服务器 + 到点任务插件
├── nav2_route/                  # 路由图规划/跟踪服务器与插件
├── nav2_docking/                # 自动停靠框架（3 个包）与 BT 节点
├── nav2_following/              # 动态目标跟随服务器
├── nav2_costmap_2d/             # 分层代价地图 + 层/滤波器插件
├── nav2_voxel_grid/             # 3D 体素栅格数据结构
├── nav2_amcl/                   # 自适应蒙特卡洛定位
├── nav2_map_server/             # 地图加载/保存、滤波信息、矢量对象服务器
├── nav2_loopback_sim/           # 无物理引擎的轻量仿真器
├── nav2_collision_monitor/      # 碰撞监视与安全减速/停止
├── nav2_velocity_smoother/      # 速度平滑与加速度限制
├── nav2_lifecycle_manager/      # 生命周期编排与 bond 健康监控
├── nav2_rviz_plugins/           # RViz 面板、Goal/Route/Cost 工具、粒子云显示
├── nav2_simple_commander/       # Python 高层导航 API 与示例
├── nav2_navfn_planner/          # NavFn 全局规划插件
├── nav2_smac_planner/           # SMAC（2D/Hybrid-A*/State Lattice）规划插件
├── nav2_theta_star_planner/     # Theta* 全局规划插件
├── nav2_mppi_controller/        # MPPI 控制器与 critics/motion models
├── nav2_dwb_controller/         # DWB 控制器元包（8 个子包）
├── nav2_regulated_pure_pursuit_controller/
├── nav2_graceful_controller/
├── nav2_rotation_shim_controller/
├── nav2_constrained_smoother/   # Ceres 约束平滑插件
├── nav2_bringup/                # launch、参数、地图、RViz 配置
├── nav2_system_tests/           # 系统级集成测试与 dummy 插件
├── tools/                       # BT 可视化/校验、规划与平滑 benchmark 脚本
├── doc/                         # 需求、用例、设计 PDF 与图片
├── Dockerfile                   # 多阶段构建镜像
└── .github/ .circleci/          # CI 配置
```

## 3. 包清单与职责

> 完整依赖见 [03-dependency-analysis.md](03-dependency-analysis.md)。

### 3.1 基础与接口

| 包 | 路径 | 职责 |
| --- | --- | --- |
| `nav2_core` | `nav2_core/` | 定义 `Controller`、`GlobalPlanner`、`Behavior`、`Smoother`、`GoalChecker`、`ProgressChecker`、`PathHandler`、`WaypointTaskExecutor`、`BehaviorTreeNavigator` 等插件接口与异常类型 |
| `nav2_ros_common` | `nav2_ros_common/` | `nav2::LifecycleNode`、`SimpleActionServer`、`NodeThread`、标准 QoS、接口工厂、节点名工具、TF 工厂、消息校验 |
| `nav2_util` | `nav2_util/` | `OdomSmoother`、TF/机器人/几何/路径工具、`LifecycleServiceClient`、`ParameterHandler`、Twist 发布/订阅封装、代价地图/占用栅格辅助 |
| `nav2_common` | `nav2_common/` | `nav2_package()` CMake 宏；launch 工具 `RewrittenYaml`、`LaunchConfigAsBool`、`ReplaceString`、`HasNodeParams` |
| `nav2_msgs` | `nav2_msgs/` | 19 个 Action、20 个 Service、22 个 Message 定义 |

### 3.2 导航任务服务器

| 包 | 可执行文件 / 组件 | 职责 |
| --- | --- | --- |
| `nav2_bt_navigator` | `bt_navigator` / `nav2_bt_navigator::BtNavigator` | 加载 Navigator 插件（`navigate_to_pose`、`navigate_through_poses`），用行为树调度规划/控制/恢复 |
| `nav2_behavior_tree` | 大量 `.so` BT 节点插件 | BehaviorTree.CPP 引擎封装、BT 节点基类与全部内置节点 |
| `nav2_planner` | `planner_server` / `nav2_planner::PlannerServer` | 提供 `compute_path_to_pose`、`compute_path_through_poses` Action；加载全局规划器插件；提供 `IsPathValid` 服务 |
| `nav2_controller` | `controller_server` / `nav2_controller::ControllerServer` | 提供 `follow_path` Action；控制循环；加载控制器、目标检查器、进度检查器、路径处理器插件 |
| `nav2_smoother` | `smoother_server` / `nav2_smoother::SmootherServer` | 提供 `smooth_path` Action；加载平滑插件并做碰撞校验 |
| `nav2_behaviors` | `behavior_server` / `behavior_server::BehaviorServer` | 提供 `spin`、`backup`、`drive_on_heading`、`wait`、`assisted_teleop` Action |
| `nav2_waypoint_follower` | `waypoint_follower` / `nav2_waypoint_follower::WaypointFollower` | 提供 `follow_waypoints`、`follow_gps_waypoints` Action；循环调用 `navigate_to_pose` 并执行到点任务插件 |
| `nav2_route` | `route_server` / `nav2_route::RouteServer` | 基于路由图的最短路径规划与跟踪、边打分插件、路径操作插件、GeoJSON 图加载/保存 |
| `nav2_docking` | `opennav_docking`、`opennav_docking_bt`、`opennav_docking_core` | 停靠/脱离任务框架、停靠数据库、停靠控制器、ChargingDock 插件接口与 BT 节点 |
| `nav2_following` | `opennav_following` | 动态目标跟随服务器（`follow_object` Action）及 BT 节点 |
| `nav2_collision_monitor` | `collision_monitor`、`collision_detector` | 基于多边形与传感器数据的停止/减速/限速/接近防护；独立检测器模式 |
| `nav2_velocity_smoother` | `velocity_smoother` / `nav2_velocity_smoother::VelocitySmoother` | 对 `cmd_vel` 做速度/加速度/减速度约束、死区与超时处理，输出 `cmd_vel_smoothed` |

### 3.3 地图与定位

| 包 | 职责 |
| --- | --- |
| `nav2_costmap_2d` | `Costmap2D` 栅格、`LayeredCostmap`、`Costmap2DROS` 生命周期节点、层插件（静态/障碍/体素/膨胀/异步膨胀/测距/去噪/容器）、滤波器插件（keepout/speed/binary/zone）、足迹与碰撞检查、清除代价地图服务、发布器/订阅器 |
| `nav2_voxel_grid` | 高效的 3D 体素栅格（marked / unknown / free 状态存储），供 `VoxelLayer` 使用 |
| `nav2_amcl` | AMCL 粒子滤波定位：地图加载、激光模型（beam / likelihood field）、运动模型插件（差速/全向）、粒子云发布、`map->odom` TF 发布、位姿持久化 |
| `nav2_map_server` | `MapServer`（YAML+图像加载、`map` 话题、`GetMap`/`LoadMap`）、`MapSaver`（`SaveMap`、CLI/服务器）、`CostmapFilterInfoServer`、`VectorObjectServer`（矢量形状→占用栅格）、`map_io` |
| `nav2_loopback_sim` | 用 `cmd_vel` 积分模拟 odom/TF，基于地图做激光射线投射，发布 `/clock`，替代 Gazebo 做快速验证 |

### 3.4 规划、控制、平滑插件

| 包 | 插件类 / 能力 |
| --- | --- |
| `nav2_navfn_planner` | `NavfnPlanner`：基于势场的 Dijkstra/A* 全局规划 |
| `nav2_smac_planner` | `SmacPlanner2D`（2D A*）、`SmacPlannerHybrid`（Hybrid-A*，Dubin/Reeds-Shepp）、`SmacPlannerLattice`（State Lattice）；解析扩展、代价下采样、路径平滑 |
| `nav2_theta_star_planner` | `ThetaStarPlanner`：支持视线（LOS）优化的 Theta* |
| `nav2_regulated_pure_pursuit_controller` | `RegulatedPurePursuitController`：纯跟踪 + 曲率/代价调节 + 碰撞检测 + 可选倒车 |
| `nav2_graceful_controller` | `GracefulController`：平滑控制律、初始旋转、接近轨迹选择 |
| `nav2_rotation_shim_controller` | `RotationShimController`：先用旋转对准路径再委托主控制器 |
| `nav2_mppi_controller` | `MPPIController`：采样优化控制；`MotionModel`（差速/全向/Ackermann）、Critics 插件、噪声生成、轨迹验证器 |
| `nav2_dwb_controller` | `dwb_core`（`DWBLocalPlanner`）、`dwb_plugins`（轨迹生成器/目标检查器）、`dwb_critics`（10+ critics）、`costmap_queue`、`dwb_msgs`、`nav_2d_msgs`、`nav_2d_utils` |
| `nav2_constrained_smoother` | `ConstrainedSmoother`：基于 Ceres 的曲率/障碍约束平滑 |

### 3.5 客户端、可视化、测试与工具

| 包/目录 | 职责 |
| --- | --- |
| `nav2_simple_commander` | `BasicNavigator` 及 `PyCostmap2D`、`FootprintCollisionChecker` 等 Python 类；10 个示例可执行脚本 |
| `nav2_rviz_plugins` | `GoalTool`、`Nav2Panel`、`Selector`、`DockingPanel`、`CostmapCostTool`、`RouteTool`、`ParticleCloud` 显示插件 |
| `nav2_lifecycle_manager` | `LifecycleManager` 节点与 `LifecycleManagerClient`，管理节点序列、状态切换与 bond 监控 |
| `nav2_bringup` | `bringup_launch.py`、`navigation_launch.py`、`localization_launch.py`、`slam_launch.py`、`tb3/tb4` 仿真 launch、`nav2_params.yaml`、地图与路由图 |
| `nav2_system_tests` | 系统/规划/定位/行为/航点/路由/错误码等集成测试与 dummy 规划/控制插件 |
| `tools/` | `bt2img.py`、BT 节点校验、planner/smoother benchmarking、覆盖率/重试脚本 |

## 4. 关键设计特征总结

1. **接口与实现分离**：`nav2_core` 不实现算法，只定义插件 API；算法包通过 `PLUGINLIB_EXPORT_CLASS` 导出，服务器通过 `pluginlib::ClassLoader` 加载。
2. **配置驱动**：服务器通过参数声明插件列表（如 `controller_plugins`、`planner_plugins`、`behavior_plugins`）及各插件命名空间内的 `plugin` 类型名。
3. **行为树优先**：导航任务逻辑主要在 XML 中编排，新增任务组合通常无需改 C++ 服务器。
4. **统一生命周期与健康监测**：`nav2::LifecycleNode` 封装 bond 创建/销毁、自动清理、动态参数重声明；`LifecycleManager` 负责整体启停。
5. **可组合与可降级**：支持 ROS 2 composition 将各服务器加载进同一容器；支持 `velocity_smoother`/`collision_monitor` 串接形成安全链。
