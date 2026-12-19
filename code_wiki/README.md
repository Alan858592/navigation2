# Nav2 Code Wiki

> 面向开发者的 Nav2（ROS 2 Navigation Stack）代码全景文档
>
> - 仓库：`ros-navigation/navigation2`
> - 版本：`1.5.0`（`navigation2/package.xml`）
> - 分析基线提交：`44f83e7 Fix costmap publishing below publish_frequency (#6678)`
> - 许可证：Apache-2.0
> - 语言/构建：C++17、Python 3、`ament_cmake` / `ament_python`、ROS 2

## 文档导航

| 编号 | 文档 | 内容 |
| --- | --- | --- |
| 01 | [项目概览](01-project-overview.md) | 项目定位、仓库目录、46 个 ROS 包清单与职责 |
| 02 | [系统架构](02-system-architecture.md) | 运行时架构、生命周期、TF、导航数据流、插件机制 |
| 03 | [依赖关系](03-dependency-analysis.md) | 分层依赖、包间依赖矩阵、外部依赖与构建顺序 |
| 04 | [构建与运行](04-build-and-run.md) | colcon/Docker 构建、bringup/仿真/测试启动方式、参数体系 |
| 05 | [核心接口与公共基础](05-core-and-common.md) | `nav2_core`、`nav2_ros_common`、`nav2_util`、`nav2_common`、`nav2_msgs` |
| 06 | [BT Navigator 与行为树](06-bt-navigator-and-behavior-tree.md) | `nav2_bt_navigator`、`nav2_behavior_tree`、默认树与扩展方式 |
| 07 | [规划与控制](07-planning-and-control.md) | `nav2_planner`、`nav2_controller`、`nav2_smoother` 及全部规划/控制插件 |
| 08 | [代价地图、定位与建图](08-costmap-localization-mapping.md) | `nav2_costmap_2d`、`nav2_amcl`、`nav2_map_server`、`nav2_voxel_grid`、`nav2_loopback_sim` |
| 09 | [行为与任务服务器](09-behaviors-and-task-servers.md) | `nav2_behaviors`、`nav2_waypoint_follower`、`nav2_route`、`nav2_docking`、`nav2_following`、`nav2_collision_monitor`、`nav2_velocity_smoother` |
| 10 | [生命周期管理、RViz 与 Python 客户端](10-lifecycle-rviz-commander.md) | `nav2_lifecycle_manager`、`nav2_rviz_plugins`、`nav2_simple_commander` |
| 11 | [通信接口参考](11-communication-interfaces.md) | Action / Service / Topic / Message / TF / 参数与错误码 |
| 12 | [测试、工具与 CI](12-testing-tools-and-ci.md) | 单元/系统测试、benchmark 工具、GitHub Actions、pre-commit、Semgrep |
| 13 | [代码地图与扩展指南](13-code-map.md) | 按包索引关键源文件、入口、配置；常见二次开发扩展点 |

## 项目速览

Nav2 是 ROS 2 的移动机器人导航栈，提供从定位、建图、全局规划、局部控制、恢复行为到任务编排的一整套能力。其核心设计特征：

1. **模块化包结构**：每个服务器（规划、控制、行为、路径平滑、路由、停靠等）独立成包，通过 ROS 2 Action/Service/Topic 组合。
2. **插件化算法**：`nav2_core` 定义抽象接口，全局规划器、控制器、代价地图层、行为、平滑器、目标检查器、路径处理器等均以 `pluginlib` 插件加载。
3. **行为树驱动任务编排**：`bt_navigator` 加载 BehaviorTree.CPP 4.x 的 XML，默认树为 `navigate_to_pose_w_replanning_and_recovery.xml`，通过 BT 节点调用各服务器。
4. **生命周期管理**：所有主要服务器均继承 `nav2::LifecycleNode`，由 `nav2_lifecycle_manager` 统一 configure/activate、监控 bond 并在节点崩溃后重连。
5. **代价地图分层**：`nav2_costmap_2d` 支持静态层、障碍层、体素层、膨胀层、滤波层等，并通过 `Costmap2DROS` 以固定频率更新和发布。
6. **安全链**：控制输出经 `velocity_smoother` 限幅/限加速，再经 `collision_monitor` 进行停止/减速/限制/接近防护，最终输出 `cmd_vel`。

## 核心启动命令（速查）

```bash
# 1) 安装依赖并编译（假设已将仓库放到 ~/nav2_ws/src/navigation2）
cd ~/nav2_ws
rosdep install -y --from-paths src --ignore-src -r
colcon build --symlink-install
source install/setup.bash

# 2) 启动完整导航栈（需已有地图与定位/仿真）
ros2 launch nav2_bringup bringup_launch.py \
  map:=/path/to/map.yaml \
  params_file:=/path/to/nav2_params.yaml

# 3) TurtleBot3 Gazebo 仿真全流程
ros2 launch nav2_bringup tb3_simulation_launch.py

# 4) 无物理仿真（loopback simulator）
ros2 launch nav2_loopback_sim loopback_simulation.launch.py

# 5) Python 客户端示例
ros2 run nav2_simple_commander example_nav_to_pose
```

更完整的构建参数、launch 参数、配置项与排错见 [04-build-and-run.md](04-build-and-run.md)。

## 阅读建议

- 首次接触 Nav2：先读 [01](01-project-overview.md) → [02](02-system-architecture.md) → [04](04-build-and-run.md)。
- 要修改导航算法：读 [05](05-core-and-common.md)（接口）→ [06](06-bt-navigator-and-behavior-tree.md)（任务编排）→ [07](07-planning-and-control.md)（规划/控制/平滑）。
- 要接入新传感器/地图/定位：读 [08](08-costmap-localization-mapping.md) 与 [11](11-communication-interfaces.md)。
- 要做应用层任务（路由、停靠、跟随、行为、航点）：读 [09](09-behaviors-and-task-servers.md) 与 [10](10-lifecycle-rviz-commander.md)。
- 要扩展插件或排查构建/测试：读 [13](13-code-map.md) 与 [12](12-testing-tools-and-ci.md)。

## 文档约定

- “关键类/函数”表格中的路径均相对于仓库根目录。
- 接口名按源码中的默认命名给出；实际运行时可能因 `namespace`、参数重映射而变化。
- 架构图使用 Mermaid 语法，支持 GitHub / VSCode Markdown Preview。
- 版本信息以分析时的仓库内容为准；若后续升级，请以 `package.xml` 与源码为准复核。
