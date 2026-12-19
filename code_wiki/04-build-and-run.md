# 04 构建与运行

## 1. 环境要求

- 操作系统：Ubuntu（当前仓库 CI 覆盖 ROS 2 Humble / Jazzy / Lyrical，`Dockerfile` 默认 `FROM_IMAGE=ros:rolling`）。
- ROS 2 发行版及开发工具：`colcon`、`rosdep`、`vcstool`（可选）、C++17 编译器、CMake ≥ 3.20。
- 新增构建依赖：`pluginlib`、`tf2` 系列、`behaviortree_cpp`、`graphicsmagick`、`libceres-dev`、`eigen`、`nlohmann-json-dev`、`ompl`、`nanoflann_vendor`、`point_cloud_transport`、`robot_localization`、Qt6（RViz 插件）等，均由 `package.xml` 与 `rosdep` 管理。
- 运行期：地图（`*.yaml` + 图像）、机器人 URDF/TF、里程计与激光/点云数据、或使用 `nav2_loopback_sim` / Gazebo 仿真。

> 官方详细安装与排错见 README 中链接的 `docs.nav2.org`；本仓库自带 `Dockerfile`、`.devcontainer/` 与 CI 脚本可用于可重复构建。

## 2. 源码构建（colcon）

```bash
# 创建工作区并放入源码
mkdir -p ~/nav2_ws/src
cd ~/nav2_ws/src
git clone https://github.com/ros-navigation/navigation2.git

# 安装系统依赖
cd ~/nav2_ws
rosdep install -y --from-paths src --ignore-src -r

# 编译（开发推荐 symlink-install）
colcon build --symlink-install

# 加载环境
source install/setup.bash
```

### 常用构建选项

```bash
# 只编译某个包（需先 source 依赖工作区）
colcon build --symlink-install --packages-select nav2_bt_navigator

# 编译并运行测试
colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select nav2_controller
colcon test-result --verbose

# 并行度与内存控制（大型工作区建议限制并行作业数）
MAKEFLAGS="-j4" colcon build --symlink-install

# 开启覆盖率/调试符号可按 CI mixin 方式配置（见 tools/ 与 .github/workflows）
```

### 关键构建宏

- `nav2_common` 提供 `nav2_package()` CMake 宏，统一设置 C++17、编译警告、符号可见性、`ament_package()` 等。
- 多数包同时提供 **可执行文件** 与 **组件库**（`rclcpp_components_register_nodes`），支持 composition 部署。
- `nav2_msgs` 同时生成 C++ 与 Python 消息接口（`rosidl_default_generators`）。
- `nav2_simple_commander` 使用 `ament_python` + `setup.py` 安装，提供 10 个 `console_scripts` 示例。

## 3. Docker 构建与运行

`Dockerfile` 是多阶段构建：

1. `cacher` 阶段：通过 `tools/underlay.repos` 导入 ROS 2 上游 underlay 源码，并缓存 `package.xml`/`COLCON_IGNORE`。
2. `builder` 阶段：安装编译依赖（`ccache`、`lld`、`lcov`、`ros-$ROS_DISTRO-rmw-*` 等），用 `rosdep` 安装依赖，构建 underlay 与 overlay（当前仓库）。
3. 支持 build-arg 控制：

```bash
# 构建镜像（构建上下文为仓库根目录）
docker build -t nav2:latest \
  --build-arg UNDERLAY_MIXINS="debug ccache lld" \
  --build-arg OVERLAY_MIXINS="debug ccache lld" \
  ./
```

`tools/underlay.repos` 指定 underlay 仓库与版本；`tools/underlay.jazzy.repos`、`tools/underlay.lyrical.repos` 提供发行版对应清单。`.devcontainer/` 提供 VSCode Dev Container 配置。

## 4. 启动方式

### 4.1 完整导航栈（本地化模式）

```bash
ros2 launch nav2_bringup bringup_launch.py \
  map:=$HOME/maps/my_map.yaml \
  params_file:=/path/to/nav2_params.yaml \
  use_sim_time:=false \
  autostart:=true \
  use_composition:=True \
  namespace:=""
```

`bringup_launch.py` 是总入口，会根据参数组合并：

- `localization_launch.py` 或 `slam_launch.py`（`slam:=True` 时）；
- `navigation_launch.py`；
- 可选的 keepout/speed 区域 mask 与 filter info 服务器；
- 一个统一的 `lifecycle_manager_nav2`，其 `node_names` 由上述模块动态汇总。

### 4.2 bringup_launch.py 常用参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `namespace` | `''` | 顶层命名空间；`RewrittenYaml` 会将其作为根键重写参数 |
| `slam` | `False` | 为 `True` 时使用 SLAM（`slam_toolbox` + `map_saver_server`）而非 AMCL 定位 |
| `map` | `''` | 地图 YAML 路径（localization 模式必需） |
| `params_file` | `nav2_bringup/params/nav2_params.yaml` | 全栈参数文件 |
| `autostart` | `True` | 生命周期管理器自动启动所有节点 |
| `use_sim_time` | `False` | 使用仿真时钟 |
| `use_composition` | `True` | 将节点加载到 `nav2_container` 组件容器 |
| `use_intra_process_comms` | `False` | 容器内启用进程内通信 |
| `container_name` | `nav2_container` | 容器名称 |
| `use_respawn` | `False` | 非组合模式下节点崩溃自动重启 |
| `log_level` | `info` | 日志级别 |
| `use_localization` | `True` | 是否启动定位/地图相关节点 |
| `serve_static_map` | 跟随 `use_localization` | 是否启动 `map_server` 提供静态地图 |
| `use_keepout_zones` | `True` | 启用 keepout 区域滤波器相关节点 |
| `use_speed_zones` | `True` | 启用 speed 区域滤波器相关节点 |
| `keepout_mask` / `speed_mask` | `''` | 区域掩码地图 YAML 路径 |
| `graph` | `''` | 路由图 GeoJSON 路径（传给 `route_server`） |

### 4.3 navigation_launch.py

单独启动导航节点（不含地图/定位）：

```bash
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=/path/to/nav2_params.yaml \
  use_sim_time:=false
```

启动内容：

- `controller_server`（`cmd_vel` 重映射为 `cmd_vel_nav`）
- `smoother_server`
- `planner_server`
- `route_server`
- `behavior_server`
- `velocity_smoother`
- `collision_monitor`
- `bt_navigator`
- `waypoint_follower`
- `docking_server`
- `following_server`
- `lifecycle_manager_navigation`，`node_names` 为上述 11 个节点

### 4.4 localization_launch.py / slam_launch.py / rviz_launch.py

```bash
# 定位：map_server + amcl + lifecycle_manager_localization
ros2 launch nav2_bringup localization_launch.py map:=/path/to/map.yaml

# 建图：slam_toolbox + map_saver_server + lifecycle_manager_slam
ros2 launch nav2_bringup slam_launch.py slam_params_file:=/path/to/slam_toolbox.yaml

# RViz
ros2 launch nav2_bringup rviz_launch.py
```

### 4.5 仿真与回环仿真

```bash
# TurtleBot3 Gazebo（默认 headless、use_composition=True、use_sim_time=True）
ros2 launch nav2_bringup tb3_simulation_launch.py

# TurtleBot4 Gazebo
ros2 launch nav2_bringup tb4_simulation_launch.py

# 无物理引擎：基于地图射线投射的 loopback simulator
ros2 launch nav2_loopback_sim loopback_simulation.launch.py \
  params_file:=/path/to/nav2_params.yaml \
  scan_frame_id:=base_scan
```

`tb3_simulation_launch.py` 典型参数：`slam`、`map`、`graph`、`use_sim_time`、`params_file`、`autostart`、`use_composition`、`use_intra_process_comms`、`use_respawn`、`rviz_config_file`、`use_simulator`、`use_robot_state_pub`、`use_rviz`、`headless`、`world`、`robot_name`、`robot_sdf`、`x_pose/y_pose/yaw` 等。

### 4.6 Python 客户端示例

```bash
ros2 run nav2_simple_commander example_nav_to_pose
ros2 run nav2_simple_commander example_nav_through_poses
ros2 run nav2_simple_commander example_waypoint_follower
ros2 run nav2_simple_commander example_follow_path
ros2 run nav2_simple_commander example_route
ros2 run nav2_simple_commander example_assisted_teleop
ros2 run nav2_simple_commander demo_picking
ros2 run nav2_simple_commander demo_inspection
ros2 run nav2_simple_commander demo_security
ros2 run nav2_simple_commander demo_recoveries
```

`nav2_simple_commander/launch/` 提供对应 launch（如 `nav_to_pose_example_launch.py`、`route_example_launch.py`、`waypoint_follower_example_launch.py`）。

## 5. 参数配置体系

默认参数文件：`nav2_bringup/params/nav2_params.yaml`，包含以下顶层节点段：

| 节点段 | 关键配置 |
| --- | --- |
| `amcl` | 粒子数（500–2000）、运动模型 `nav2_amcl::DifferentialMotionModel`、激光模型 `likelihood_field`、`scan_topic: scan` |
| `bt_navigator` | `navigators: ["navigate_to_pose", "navigate_through_poses"]`、默认 BT XML、`bt_loop_duration`、`bt_search_directories`、`error_code_name_prefixes` |
| `controller_server` | `controller_frequency: 20.0`、`controller_plugins: ["FollowPath"]`（默认 MPPI）、`goal_checker_plugins`、`progress_checker_plugins`、`path_handler_plugins`、`failure_tolerance` |
| `local_costmap` / `global_costmap` | `rolling_window`、`plugins`、`filters`、`update_frequency`、`publish_frequency`、`robot_radius`/`footprint`、`plugins` 列表及参数 |
| `map_server` | `yaml_filename`（默认空，由 launch 传入）、`topic_name`、`frame_id` |
| `map_saver` | `save_map_timeout`、`free_thresh_default`、`occupied_thresh_default` |
| `planner_server` | `planner_plugins: ["GridBased"]`（默认 NavFn，`use_astar: false`、`tolerance: 0.5`）、`expected_planner_frequency` |
| `smoother_server` | `smoother_plugins: ["simple_smoother", "route_smoother"]`（均为 `SimpleSmoother`，参数不同） |
| `behavior_server` | `cycle_frequency`、`behavior_plugins: ["spin","backup","drive_on_heading","assisted_teleop","wait"]`、`local_costmap_topic: local_costmap/costmap_raw`、`local_footprint_topic: local_costmap/published_footprint` 等 |
| `waypoint_follower` | `loop_rate`、`stop_on_failure`、`waypoint_task_executor_plugin: "wait_at_waypoint"` |
| `route_server` | `graph_filepath`、`edge_cost_functions`、`operations`、`radius_to_achieve_node`、`smooth_corners` |
| `velocity_smoother` | `smoothing_frequency`、`max_velocity/min_velocity/max_accel/max_decel`、`deadband_velocity`、`velocity_timeout`、`feedback` |
| `collision_monitor` | `cmd_vel_in_topic: cmd_vel_smoothed`、`cmd_vel_out_topic: cmd_vel`、`polygons`、`observation_sources`（scan/pointcloud/range/costmap） |
| `docking_server` | `dock_plugins`、`dock_approach_timeout`、`max_retries`、`fixed_frame`、`base_frame`、`dock_prestaging_tolerance` |
| `keepout_filter_mask_server` / `speed_filter_mask_server` | `topic_name`、`yaml_filename` |
| `keepout_costmap_filter_info_server` / `speed_costmap_filter_info_server` | `type`、`filter_info_topic`、`mask_topic`、`base`、`multiplier` |

### 参数加载机制

- `nav2::declare_or_get_parameter` 统一封装“未声明则声明并取默认值 / 已声明则读取”的逻辑，支持 `automatically_declare_parameters_from_overrides` 与 YAML 覆盖。
- 支持动态参数：多数服务器/插件注册 `add_on_set_parameters_callback` 与 `add_post_set_parameters_callback`，运行中修改参数即时生效。
- 插件参数采用两级命名：服务器下 `<plugin_id>.plugin` 决定类型，其余 `<plugin_id>.<param>` 传递实现参数。
- 可选严格模式：`warn_on_missing_params`、`strict_param_loading`、`introspection_mode` 等参数用于参数校验/内省。
- `RewrittenYaml` 在 launch 中完成：根命名空间插入、`autostart` 等参数替换、`KEEPOUT_ZONE_ENABLED` / `SPEED_ZONE_ENABLED` 值替换。

## 6. 运行流程示例（仿真）

```bash
# 终端 1：启动 Gazebo/TurtleBot3 仿真 + Nav2 + RViz
ros2 launch nav2_bringup tb3_simulation_launch.py

# 终端 2：发送目标（方法一：RViz 使用 Nav2 GoalTool）
# 方法二：Simple Commander
ros2 run nav2_simple_commander example_nav_to_pose

# 检查生命周期状态
ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger "{}"
ros2 lifecycle get /bt_navigator
```

独立调试单个节点：

```bash
# 启动控制器服务器（需已运行依赖参数与 costmap 提供者/或配合 bringup）
ros2 run nav2_controller controller_server --ros-args --params-file nav2_bringup/params/nav2_params.yaml

# 手动推进生命周期
ros2 lifecycle set /controller_server configure
ros2 lifecycle set /controller_server activate

# 通过生命周期管理器整体启停
ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"
```

## 7. 测试与验证

```bash
# 单包测试
colcon test --packages-select nav2_core nav2_util nav2_costmap_2d
colcon test-result --verbose

# 全仓测试（耗时长，依赖仿真/系统测试）
colcon test

# 系统测试单独运行示例（需编译并 source）
ros2 launch nav2_system_tests test_system_launch.py
```

更多测试分类与工具见 [12-testing-tools-and-ci.md](12-testing-tools-and-ci.md)。

## 8. 常见问题排查

| 现象 | 排查方向 |
| --- | --- |
| 生命周期节点停留在 `unconfigured`/`inactive` | 检查 `lifecycle_manager` 的 `node_names`、节点日志、参数文件格式（YAML 需每个节点有 `ros__parameters`）、TF 是否可用 |
| `planner_server`/`controller_server` 配置失败 | 检查插件类型名（`<id>.plugin`）与插件 XML 是否安装到 `share/<pkg>`；依赖包是否编译成功 |
| 控制无输出或机器人不动 | 检查 `cmd_vel` 重映射链：`cmd_vel_nav` → `velocity_smoother` → `cmd_vel_smoothed` → `collision_monitor` → `cmd_vel`；检查 `collision_monitor` 是否处于 STOP |
| 代价地图未更新/空 | 检查 `Costmap2DROS` 生命周期是否 active、`local_costmap`/`global_costmap` 参数段是否双层嵌套（节点名与命名空间）、传感器话题与 TF |
| TF 超时/过期 | 检查 `map->odom->base_link` 链路、`transform_tolerance`、`transform_staleness_threshold`、时钟（`use_sim_time` 与 `/clock`） |
| 行为树加载失败 | 校验 XML（`tools/bt_nodes_validation`）、节点插件库是否在 `plugin_lib_names`/`BT_BUILTIN_PLUGINS` 中、文件路径是否存在 |
| 编译报错 `backward_ros`/依赖缺失 | 执行 `rosdep install`；确认 ROS 发行版与分支匹配；查看 `Dockerfile`/`tools/underlay.*.repos` |
| 参数不生效 | 确认参数位于正确节点命名空间；检查 `RewrittenYaml` 与 `namespace`；可启用 `strict_param_loading` 查看缺失参数告警 |

## 9. 日志与可观测性

- 日志：标准 ROS 2 日志（`--log-level`、`RCLCPP_*`）；`bt_navigator` 可发布 `behavior_tree_log`（`RosTopicLogger`）。
- 可视化：RViz 插件（`Nav2Panel`、`GoalTool`、`ParticleCloud`、`RouteTool`、`CostmapCostTool`）；代价地图、局部/全局路径、恢复行为均通过话题可视化。
- 诊断：`LifecycleManager` 注册 `diagnostic_updater`（"Nav2 Health"）；`/managed_nodes_activated` 与 `/is_active` 用于外部监控。
- 基准测试：`tools/planner_benchmarking`、`tools/smoother_benchmarking`。
