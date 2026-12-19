# 03 依赖关系分析

> 数据来源：各包 `package.xml`（`depend` / `build_depend` / `buildtool_depend` / `exec_depend` / `test_depend`）。本文只列与运行/构建相关的包间依赖，测试专用依赖在 [12-testing-tools-and-ci.md](12-testing-tools-and-ci.md) 说明。

## 1. 分层依赖关系

```mermaid
flowchart TB
    subgraph L4["应用与工具层"]
        SIMPLE["nav2_simple_commander"]
        RV["nav2_rviz_plugins"]
        BRING["nav2_bringup"]
        TEST["nav2_system_tests"]
    end

    subgraph L3["任务/服务器层"]
        BTN["nav2_bt_navigator / bt_navigator"]
        CT["nav2_controller"]
        PL["nav2_planner"]
        SM["nav2_smoother"]
        BH["nav2_behaviors"]
        WP["nav2_waypoint_follower"]
        RT["nav2_route"]
        DK["opennav_docking"]
        FW["opennav_following"]
        CM["nav2_collision_monitor"]
        VS["nav2_velocity_smoother"]
        LM["nav2_lifecycle_manager"]
        LSIM["nav2_loopback_sim"]
    end

    subgraph L2["算法与能力层"]
        BT["nav2_behavior_tree"]
        CMAP["nav2_costmap_2d"]
        MAP["nav2_map_server"]
        AMCL["nav2_amcl"]
        VOX["nav2_voxel_grid"]
        NAVFN["nav2_navfn_planner"]
        SMAC["nav2_smac_planner"]
        THETA["nav2_theta_star_planner"]
        MPPI["nav2_mppi_controller"]
        DWB["nav2_dwb_controller/*"]
        RPP["nav2_regulated_pure_pursuit_controller"]
        GR["nav2_graceful_controller"]
        SHIM["nav2_rotation_shim_controller"]
        CSM["nav2_constrained_smoother"]
        DKCORE["opennav_docking_core"]
        DKBT["opennav_docking_bt"]
    end

    subgraph L1["接口与公共基础层"]
        CORE["nav2_core"]
        COMMON["nav2_common"]
        ROSC["nav2_ros_common"]
        UTIL["nav2_util"]
        MSGS["nav2_msgs"]
    end

    L4 --> L3
    L4 --> L2
    L3 --> L2
    L3 --> L1
    L2 --> L1
    BT --> MSGS
    CMAP --> VOX
    MAP -.->|地图话题| CMAP
    DKCORE --> ROSC
    ROSC --> MSGS
    UTIL --> MSGS
    CORE --> CMAP
    CORE --> BT
    CORE --> UTIL
```

> 说明：`nav2_core` 的 `package.xml` 声明依赖 `nav2_behavior_tree`、`nav2_costmap_2d`、`nav2_util` 等以获取头文件类型（`Controller`/`GlobalPlanner` 等接口签名中用到 `Costmap2DROS`、`NavigatorBase` 依赖 `BtActionServer`）；`nav2_ros_common` 为 INTERFACE 头文件库，依赖 `nav2_msgs`。

## 2. 包间直接依赖矩阵

### 2.1 基础层

| 包 | 内部依赖 | 说明 |
| --- | --- | --- |
| `nav2_common` | 无 | 纯 CMake 宏 + Python launch 工具 |
| `nav2_msgs` | `nav2_common` | 仅消息/service/action 定义与构建宏 |
| `nav2_ros_common` | `nav2_common`, `nav2_msgs` | 头文件库；生命周期节点、接口工厂等 |
| `nav2_util` | `nav2_common`, `nav2_msgs`, `nav2_ros_common` | 工具库 + `lifecycle_bringup_commandline` 可执行 |
| `nav2_core` | `nav2_common`, `nav2_costmap_2d`, `nav2_behavior_tree`, `nav2_util` | INTERFACE 插件接口头文件库 |

### 2.2 能力/算法层

| 包 | 内部依赖 |
| --- | --- |
| `nav2_voxel_grid` | `nav2_common` |
| `nav2_map_server` | `nav2_common`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_costmap_2d` | `nav2_common`, `nav2_msgs`, `nav2_ros_common`, `nav2_util`, `nav2_voxel_grid` |
| `nav2_amcl` | `nav2_common`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_behavior_tree` | `nav2_common`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_navfn_planner` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_ros_common`, `nav2_util` |
| `nav2_smac_planner` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_ros_common`, `nav2_util` |
| `nav2_theta_star_planner` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_ros_common`, `nav2_util` |
| `nav2_mppi_controller` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_regulated_pure_pursuit_controller` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_graceful_controller` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_ros_common`, `nav2_util` |
| `nav2_rotation_shim_controller` | `nav2_common`, `nav2_controller`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_constrained_smoother` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `opennav_docking_core` | `nav2_common`, `nav2_ros_common` |
| `opennav_docking_bt` | `nav2_behavior_tree`, `nav2_common`, `nav2_msgs`, `nav2_ros_common` |
| `dwb_msgs` | `nav_2d_msgs` |
| `nav_2d_msgs` | 无 |
| `costmap_queue` | `nav2_common`, `nav2_costmap_2d` |
| `dwb_core` | `dwb_msgs`, `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_ros_common`, `nav2_util`, `nav_2d_msgs`, `nav_2d_utils` |
| `dwb_critics` | `costmap_queue`, `dwb_core`, `dwb_msgs`, `nav2_common`, `nav2_costmap_2d`, `nav2_ros_common`, `nav2_util`, `nav_2d_msgs`, `nav_2d_utils` |
| `dwb_plugins` | `dwb_core`, `dwb_msgs`, `nav2_common`, `nav2_ros_common`, `nav2_util`, `nav_2d_msgs`, `nav_2d_utils` |
| `nav_2d_utils` | `nav2_common`, `nav2_msgs`, `nav2_util`, `nav_2d_msgs` |
| `nav2_dwb_controller` | 上述 DWB 全部子包（元包） |

### 2.3 服务器与任务层

| 包 | 内部依赖 |
| --- | --- |
| `nav2_bt_navigator` | `nav2_behavior_tree`, `nav2_common`, `nav2_core`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_planner` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_controller` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_smoother` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_behaviors` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_waypoint_follower` | `nav2_common`, `nav2_core`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_route` | `nav2_common`, `nav2_core`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `opennav_docking` | `nav2_common`, `nav2_graceful_controller`, `nav2_msgs`, `nav2_ros_common`, `nav2_util`, `opennav_docking_core` |
| `opennav_following` | `nav2_common`, `nav2_msgs`, `nav2_ros_common`, `nav2_util`, `opennav_docking`, `opennav_docking_core` |
| `nav2_collision_monitor` | `nav2_common`, `nav2_costmap_2d`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_velocity_smoother` | `nav2_common`, `nav2_ros_common`, `nav2_util` |
| `nav2_lifecycle_manager` | `nav2_common`, `nav2_msgs`, `nav2_ros_common`, `nav2_util` |
| `nav2_loopback_sim` | `nav2_common`, `nav2_ros_common`, `nav2_util` |

### 2.4 应用层

| 包 | 内部依赖 |
| --- | --- |
| `nav2_simple_commander` | `nav2_msgs` |
| `nav2_rviz_plugins` | `nav2_common`, `nav2_lifecycle_manager`, `nav2_msgs`, `nav2_ros_common`, `nav2_route`, `nav2_util` |
| `nav2_bringup` | `nav2_common`, `nav2_loopback_sim`, `navigation2`（间接拉入全部运行包） |
| `navigation2` | 几乎所有 `nav2_*` 与 `opennav_*` 运行包（`exec_depend`） |
| `nav2_system_tests` | `nav2_amcl`, `nav2_behavior_tree`, `nav2_bringup`, `nav2_common`, `nav2_lifecycle_manager`, `nav2_map_server`, `nav2_msgs`, `nav2_navfn_planner`, `nav2_planner`, `nav2_ros_common`, `nav2_util`, `navigation2` |

## 3. 关键外部依赖

| 领域 | 依赖包 | 使用位置 |
| --- | --- | --- |
| ROS 2 核心 | `rclcpp`, `rclcpp_lifecycle`, `rclcpp_action`, `rclcpp_components`, `lifecycle_msgs`, `rcl_interfaces` | 全仓库 |
| 消息/几何 | `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, `std_srvs`, `visualization_msgs`, `map_msgs`, `geographic_msgs`, `action_msgs`, `unique_identifier_msgs` | 消息定义、服务器、插件 |
| TF | `tf2`, `tf2_ros`, `tf2_geometry_msgs`, `tf2_sensor_msgs` | 位姿变换、传感器数据变换 |
| 插件/动态加载 | `pluginlib`, `class_loader` | 所有插件服务器、MDPI 控制 |
| 行为树 | `behaviortree_cpp`（BehaviorTree.CPP 4.x） | `nav2_behavior_tree`、`bt_navigator` |
| 代价地图处理 | `eigen`, `angles`, `laser_geometry`, `message_filters`, `point_cloud_transport` | `nav2_costmap_2d`、`nav2_collision_monitor` |
| 地图 I/O | `graphicsmagick`, `yaml_cpp_vendor`, `uuid` | `nav2_map_server` |
| 平滑/优化 | `libceres-dev`, `eigen` | `nav2_constrained_smoother` |
| 规划 | `ompl`, `nlohmann-json-dev`, `nanoflann_vendor`（路由） | `nav2_smac_planner`、`nav2_route` |
| 健康监控 | `bondcpp`, `bond`, `diagnostic_updater` | `nav2_ros_common`、`nav2_lifecycle_manager` |
| 航点/GPS | `robot_localization`, `cv_bridge` | `nav2_waypoint_follower`（GPS 到 map 坐标转换、拍照任务） |
| RViz | `rviz_common`, `rviz_default_plugins`, `rviz_rendering`, Qt6 | `nav2_rviz_plugins` |
| 构建/测试 | `ament_cmake`, `ament_cmake_python`, `ament_cmake_ros`, `backward_ros`, `ament_*_lint` | 全仓库 |
| 仿真/启动（bringup） | `launch`, `launch_ros`, `nav2_minimal_tb3_sim`, `nav2_minimal_tb4_sim`, `ros_gz_sim`, `ros_gz_bridge`, `slam_toolbox`, `diff_drive_controller`, `joint_state_broadcaster`, `xacro` | `nav2_bringup` |
| 第三方 | `backward_ros`（栈回溯）、Qt6（RViz 插件）、`nanoflann_vendor`、`ompl`、`nlohmann-json-dev` | 错误诊断、RViz 界面、路由/规划算法 |

## 4. 构建顺序要点

1. **消息优先**：`nav2_msgs`（以及 DWB 的 `nav_2d_msgs`、`dwb_msgs`）先生成接口代码。
2. **公共库其次**：`nav2_common` → `nav2_ros_common` → `nav2_util` → `nav2_core`。
3. **能力包**：`nav2_voxel_grid` → `nav2_costmap_2d`（同时依赖 `nav2_msgs`/`nav2_util`/`nav2_ros_common`）；`nav2_map_server` 与 `nav2_behavior_tree` 可并行构建（地图通过话题供代价地图使用，无编译期依赖）。
4. **服务器**：planner/controller/smoother/behaviors/route/waypoint 等依赖 `nav2_core` 与 `nav2_costmap_2d`。
5. **算法插件**：多数仅依赖 `nav2_core` 与 `nav2_costmap_2d`；`nav2_rotation_shim_controller` 额外依赖 `nav2_controller` 的工具/类型；主控制器可通过插件在运行期选择（如 RPP），无编译期包依赖。
6. **顶层**：`nav2_bringup` 依赖元包 `navigation2`；`nav2_system_tests` 最后构建。

> 使用 `colcon build` 时，依赖关系会由 `package.xml` 自动生成拓扑顺序；如需单包迭代，可先 source 已安装工作区再构建单个包（`--packages-select`）。

## 5. 依赖设计评价

- **低层稳定**：`nav2_core`、`nav2_ros_common`、`nav2_msgs` 变更影响面大，应保持接口兼容。
- **无环依赖**：`nav2_core` 虽然引用 `nav2_behavior_tree`/`nav2_costmap_2d` 头文件，但这两者不反向依赖 `nav2_core`，整体无循环依赖。
- **可选能力耦合度**：
  - `opennav_docking` 复用 `nav2_graceful_controller::SmoothControlLaw`；
  - `opennav_following` 复用 `opennav_docking::Controller` 与 `PoseFilter`；
  - `nav2_rotation_shim_controller` 在运行期通过 `<primary_controller>.plugin` 参数加载主控制器插件（常见为 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`），包本身不直接依赖 RPP 包。
  - `nav2_costmap_2d` 通过话题 `map` 消费 `nav2_map_server` 的输出，二者无编译期包依赖。
- **元包用于聚合**：`navigation2`、`nav2_dwb_controller` 仅导出依赖，便于 `rosdep`/apt 安装整套栈。
- **测试隔离**：`nav2_system_tests` 提供 dummy planner/controller 与错误注入插件，避免依赖真实仿真即可验证错误码路径。
