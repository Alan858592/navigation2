# 13 代码地图与扩展指南

## 1. 按包索引关键代码

### 1.1 接口与公共基础

| 包 | 关键文件/入口 | 说明 |
| --- | --- | --- |
| `nav2_core` | `include/nav2_core/controller.hpp`、`global_planner.hpp`、`behavior.hpp`、`smoother.hpp`、`goal_checker.hpp`、`progress_checker.hpp`、`path_handler.hpp`、`waypoint_task_executor.hpp`、`behavior_tree_navigator.hpp`；异常：`*_exceptions.hpp` | 插件接口与抽象 Navigator |
| `nav2_ros_common` | `include/nav2_ros_common/lifecycle_node.hpp`、`simple_action_server.hpp`、`node_thread.hpp`、`interface_factories.hpp`、`qos_profiles.hpp`、`node_utils.hpp`、`tf2_factories.hpp`、`rate.hpp` | 生命周期节点、Action/接口封装 |
| `nav2_util` | `include/nav2_util/odometry_utils.hpp`、`lifecycle_service_client.hpp`、`robot_utils.hpp`、`geometry_utils.hpp`、`path_utils.hpp`、`twist_publisher.hpp`、`twist_subscriber.hpp`、`parameter_handler.hpp`、`controller_utils.hpp` | 通用工具 |
| `nav2_common` | `cmake/nav2_package.cmake`、`launch/rewritten_yaml.py`、`launch/launch_config_as_bool.py`、`launch/replace_string.py`、`launch/has_node_params.py` | 构建/launch 宏与 Python 工具 |
| `nav2_msgs` | `action/*.action`（19 个）、`srv/*.srv`（20 个）、`msg/*.msg`（22 个） | 接口定义 |

### 1.2 导航任务服务器

| 包 | 关键文件/入口 | 说明 |
| --- | --- | --- |
| `nav2_bt_navigator` | `src/bt_navigator.cpp`（`BtNavigator`）、`src/navigators/navigate_to_pose.cpp`、`navigate_through_poses.cpp`、`behavior_trees/*.xml`、`plugins.xml` | BT 导航入口与默认树 |
| `nav2_behavior_tree` | `include/nav2_behavior_tree/behavior_tree_engine.hpp`、`bt_action_server.hpp`、`bt_action_node.hpp`、`bt_service_node.hpp`、`bt_cancel_action_node.hpp`、`src/behavior_tree_engine.cpp`、`src/bt_action_server.cpp`、`plugins/{action,condition,control,decorator}/` | BT 引擎与全部节点插件 |
| `nav2_planner` | `src/planner_server.cpp`、`include/nav2_planner/planner_server.hpp`、`src/main.cpp` | 全局规划服务器 |
| `nav2_controller` | `src/controller_server.cpp`、`include/nav2_controller/controller_server.hpp`、`plugins/simple_goal_checker.cpp`、`simple_progress_checker.cpp`、`feasible_path_handler.cpp`、`*.xml` | 控制服务器与检查器插件 |
| `nav2_smoother` | `src/nav2_smoother.cpp`、`src/simple_smoother.cpp`、`src/savitzky_golay_smoother.cpp`、`plugins.xml` | 平滑服务器与内置平滑器 |
| `nav2_behaviors` | `src/behavior_server.cpp`、`include/nav2_behaviors/timed_behavior.hpp`、`plugins/{spin,back_up,drive_on_heading,wait,assisted_teleop}.cpp`、`behavior_plugin.xml` | 行为服务器与插件 |
| `nav2_waypoint_follower` | `src/waypoint_follower.cpp`、`src/parameter_handler.cpp`、`plugins/{wait_at_waypoint,input_at_waypoint,photo_at_waypoint}.cpp`、`plugins.xml` | 航点跟随与到点任务 |
| `nav2_route` | `src/route_server.cpp`、`route_planner.cpp`、`route_tracker.cpp`、`graph_loader.cpp`、`graph_saver.cpp`、`edge_scorer.cpp`、`operations_manager.cpp`、`goal_intent_extractor.cpp`、`path_converter.cpp`、`plugins.xml`、`graphs/*.geojson` | 路由图完整实现与样例图 |
| `opennav_docking` | `opennav_docking/src/docking_server.cpp`、`dock_database.cpp`、`navigator.cpp`、`controller.cpp`、`pose_filter.cpp`、`plugins.xml` | 停靠服务器与核心组件 |
| `opennav_docking_core` | `include/opennav_docking_core/charging_dock.hpp`、`non_charging_dock.hpp`、`docking_exceptions.hpp` | 停靠插件接口/异常 |
| `opennav_docking_bt` | `opennav_docking_bt/`（BT 节点与插件 XML） | 停靠 BT 节点 |
| `opennav_following` | `opennav_following/src/following_server.cpp`、`include/opennav_following/following_server.hpp` | 目标跟随服务器 |
| `nav2_collision_monitor` | `src/collision_monitor_node.cpp`、`collision_detector_node.cpp`、`polygon.cpp`、`velocity_polygon.cpp`、`source.cpp`、`observation_source.cpp` | 碰撞监视/检测实现 |
| `nav2_velocity_smoother` | `src/velocity_smoother.cpp`、`include/nav2_velocity_smoother/velocity_smoother.hpp` | 速度平滑 |

### 1.3 地图、定位与代价地图

| 包 | 关键文件/入口 | 说明 |
| --- | --- | --- |
| `nav2_costmap_2d` | `include/nav2_costmap_2d/{costmap_2d,layered_costmap,costmap_2d_ros,layer,costmap_layer}.hpp`、`src/{costmap_2d,layered_costmap,costmap_2d_ros}.cpp`、`plugins/*.cpp`、`plugins/costmap_filters/*.cpp`、`costmap_plugins.xml`、`src/clear_costmap_service.cpp`、`footprint_collision_checker.cpp`、`costmap_topic_collision_checker.cpp` | 分层代价地图核心与插件 |
| `nav2_voxel_grid` | `include/nav2_voxel_grid/voxel_grid.hpp`、`src/voxel_grid.cpp` | 3D 体素栅格 |
| `nav2_amcl` | `src/amcl_node.cpp`、`include/nav2_amcl/amcl_node.hpp`、`motion_model/*.cpp`、`sensors/laser/*.cpp`、`pf/*.cpp`、`map/map.cpp` | AMCL 节点与算法实现 |
| `nav2_map_server` | `src/map_server/map_server.cpp`、`src/map_saver/map_saver.cpp`、`src/map_io.cpp`、`src/map_mode.cpp`、`src/costmap_filter_info/costmap_filter_info_server.cpp`、`src/vo_server/vector_object_server.cpp` | 地图读写/服务/矢量对象 |
| `nav2_loopback_sim` | `src/loopback_simulator.cpp`、`src/clock_publisher.cpp`、`launch/loopback_simulation.launch.py` | 回环仿真 |

### 1.4 规划/控制/平滑插件

| 包 | 关键文件 | 插件类型 |
| --- | --- | --- |
| `nav2_navfn_planner` | `include/nav2_navfn_planner/{navfn.hpp,navfn_planner.hpp}`、`src/navfn.cpp`、`src/navfn_planner.cpp`、`global_planner_plugin.xml` | `nav2_navfn_planner::NavfnPlanner` |
| `nav2_smac_planner` | `include/nav2_smac_planner/{a_star.hpp,a_star_impl.hpp,smac_planner_hybrid.hpp,smac_planner_2d.hpp,smac_planner_lattice.hpp,smoother.hpp,node_*.hpp,analytic_expansion*.hpp}`、`src/*` | `SmacPlanner2D`、`SmacPlannerHybrid`、`SmacPlannerLattice` |
| `nav2_theta_star_planner` | `include/nav2_theta_star_planner/{theta_star.hpp,theta_star_planner.hpp}`、`src/*` | `ThetaStarPlanner` |
| `nav2_mppi_controller` | `include/nav2_mppi_controller/{controller,optimizer,critic_manager,critic_function,motion_models,noise_generator,trajectory_validator}.hpp`、`src/*`、`critics/*` | `MPPIController` |
| `nav2_dwb_controller` | `dwb_core/`（`DWBLocalPlanner`、`trajectory_utils`）、`dwb_plugins/`（`StandardTrajectoryGenerator`、`KinematicParameters`）、`dwb_critics/`（10+ critics）、`costmap_queue/`、`dwb_msgs/`、`nav_2d_msgs/`、`nav_2d_utils/` | `DWBLocalPlanner` |
| `nav2_regulated_pure_pursuit_controller` | `include/.../regulated_pure_pursuit_controller.hpp`、`parameter_handler.hpp`、`src/regulated_pure_pursuit_controller.cpp`、`src/parameter_handler.cpp` | `RegulatedPurePursuitController` |
| `nav2_graceful_controller` | `include/.../{graceful_controller,smooth_control_law,parameter_handler}.hpp`、`src/*` | `GracefulController`（`SmoothControlLaw` 被停靠复用） |
| `nav2_rotation_shim_controller` | `include/.../nav2_rotation_shim_controller.hpp`、`src/nav2_rotation_shim_controller.cpp` | `RotationShimController` |
| `nav2_constrained_smoother` | `include/nav2_constrained_smoother/{smoother,optimizer_params,path_utils}.hpp`、`src/*`、`src/main.cpp` | `ConstrainedSmoother` |

### 1.5 客户端、可视化、启动、测试

| 包/目录 | 关键文件/入口 |
| --- | --- |
| `nav2_lifecycle_manager` | `src/lifecycle_manager.cpp`、`include/.../lifecycle_manager.hpp`、`lifecycle_manager_client.hpp`、`src/main.cpp` |
| `nav2_rviz_plugins` | `src/{nav2_panel,goal_tool,selector,docking_panel,costmap_cost_tool,route_tool,particle_cloud_display}.cpp`、`plugins_description.xml` |
| `nav2_simple_commander` | `nav2_simple_commander/robot_navigator.py`、`costmap_2d.py`、`occupancy_grid.py`、`footprint_collision_checker.py`、`line_iterator.py`、示例脚本、`launch/*.py`、`setup.py` |
| `nav2_bringup` | `launch/{bringup_launch,navigation_launch,localization_launch,slam_launch,rviz_launch,tb3_simulation_launch,tb4_simulation_launch}.py`、`params/nav2_params.yaml`、`maps/`、`rviz/`、`urdf/` |
| `nav2_system_tests` | `CMakeLists.txt`、`src/system/test_system_launch.py`、`src/planning/`、`src/behaviors/`、`src/costmap_filters/`、`src/error_codes/`、`src/route/`、`dummy_*` |
| `tools` | `bt2img.py`、`bt_nodes_validation/`、`planner_benchmarking/`、`smoother_benchmarking/`、`update_bt_diagrams.bash` 等 |

## 2. 常见扩展点

### 2.1 新增全局规划器

1. 继承 `nav2_core::GlobalPlanner`，实现 `configure/cleanup/activate/deactivate/createPlan`；
2. 通过 `PLUGINLIB_EXPORT_CLASS` 导出并在 `plugin.xml` 注册；
3. 在 `nav2_params.yaml` 的 `planner_server.planner_plugins` 添加 ID，并配置 `<id>.plugin`。

### 2.2 新增控制器

1. 继承 `nav2_core::Controller`，实现 `configure/newPathReceived/computeVelocityCommands/setSpeedLimit/cancel/reset` 等（`newPathReceived` 只做轻量状态重置，局部路径由服务器通过参数传入）；
2. 如需新目标/进度检查逻辑，分别实现 `GoalChecker` / `ProgressChecker` / `PathHandler`；
3. 注册插件并在 `controller_server` 参数中配置 `controller_plugins` 及 `<id>.plugin`。

### 2.3 新增代价地图层或滤波器

1. 继承 `nav2_costmap_2d::Layer`（或 `CostmapLayer` / `CostmapFilter`）；
2. 实现 `updateBounds`/`updateCosts`、`activate/deactivate`、`matchSize`；滤波器需订阅 `CostmapFilterInfo` 与 mask；
3. 在 `costmap_plugins.xml` 注册并加入 `local_costmap`/`global_costmap` 的 `plugins` 或 `filters` 列表；参数放在 `<layer_name>` 子命名空间。

### 2.4 新增行为插件

1. 继承 `nav2_behaviors::TimedBehavior<ActionT>`，实现 `onConfigure/onCleanup/onRun/onCycleUpdate`；
2. 新增对应 Action（在自有包 `action/` 定义）或复用现有 Action；
3. 注册到插件 XML 并在 `behavior_server.behavior_plugins` 添加 ID，参数使用 `<behavior_id>.*`（插件内部通过 `behavior_name_` 前缀读取）。

### 2.5 新增 BT 节点或行为树

- 节点：见 [06 章 3.2](06-bt-navigator-and-behavior-tree.md)；关键是继承 `BtActionNode`/`BtServiceNode`、注册端口、`PLUGINLIB_EXPORT_CLASS`、加入 `plugin_lib_names`。
- 树：复制并修改 XML，传入 `default_nav_to_pose_bt_xml` 或 Action 的 `behavior_tree` 字段。

### 2.6 新增路由边打分/操作/图格式插件

1. 接口位于 `nav2_route/include/nav2_route/interfaces/`：`EdgeCostFunction`、`RouteOperation`、`GraphFileLoader`/`GraphFileSaver`；
2. 实现后注册到 `nav2_route/plugins.xml`；
3. 在 `route_server` 参数 `edge_cost_functions` / `operations` / `graph_file_loader` / `graph_file_saver` 中配置；图内 `properties` 的语义数据可用于插件获取额外信息。

### 2.7 新增停靠插件

1. 继承 `opennav_docking_core::ChargingDock`（非充电停靠可继承 `NonChargingDock`）；
2. 实现 staging pose、检测精化、`isDocked/isCharging`、充电控制、检测流程控制等接口；
3. 注册插件并在 `docking_server.dock_plugins` 与 `docks`/`dock_database` 中配置。

### 2.8 新增任务/应用逻辑

- 优先组合现有 Action（Python 用 `nav2_simple_commander`，C++ 可直接使用 `rclcpp_action` 客户端）或编写新的行为树 XML；
- 需要在多个导航步骤间共享状态时，可编写自定义 BT 节点或在 `nav2_route` 中通过 `RouteOperation` 插件在节点/边触发事件。

## 3. 源码阅读顺序建议

1. `nav2_core/include/nav2_core/*.hpp`：先掌握所有插件契约。
2. `nav2_ros_common/include/nav2_ros_common/lifecycle_node.hpp` 与 `simple_action_server.hpp`：理解节点生命周期与动作执行模型。
3. `nav2_bt_navigator/src/bt_navigator.cpp`、`nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`：掌握任务编排主线。
4. `nav2_planner/src/planner_server.cpp`、`nav2_controller/src/controller_server.cpp`、`nav2_smoother/src/nav2_smoother.cpp`：理解规划/控制/平滑调度。
5. `nav2_costmap_2d/src/{costmap_2d_ros,layered_costmap}.cpp` 与 `plugins/`：理解地图更新与插件。
6. `nav2_amcl/src/amcl_node.cpp`、`nav2_map_server/src/{map_server,map_io}.cpp`：理解定位与地图。
7. 按需阅读各规划/控制/行为插件与 `nav2_route`、`nav2_docking`、`nav2_collision_monitor` 等扩展模块。
8. `nav2_bringup/launch/*.py` + `params/nav2_params.yaml`：将代码与实际运行配置对应起来。

## 4. 相关资源

- 仓库内 `doc/`：需求、设计文档与架构图（PDF/图片）。
- 各包 `README.md`：如 `nav2_route`（路由架构与性能数据）、`nav2_loopback_sim`、`nav2_system_tests`、`nav2_map_server` 等。
- 文档其他章节：[02 系统架构](02-system-architecture.md)、[03 依赖关系](03-dependency-analysis.md)、[04 构建与运行](04-build-and-run.md)、[11 通信接口](11-communication-interfaces.md)。
