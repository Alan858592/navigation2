# 07 规划与控制

本文覆盖 `nav2_planner`、`nav2_controller`、`nav2_smoother` 三个核心服务器及其全部算法插件。

## 1. nav2_planner：全局规划服务器

### 1.1 节点与接口

- 可执行文件/组件：`planner_server` / `nav2_planner::PlannerServer`
- 源码：`nav2_planner/src/planner_server.cpp`
- Action：
  - `compute_path_to_pose`（`nav2_msgs/action/ComputePathToPose`）
  - `compute_path_through_poses`（`nav2_msgs/action/ComputePathThroughPoses`）
- Service：`is_path_valid`（`nav2_msgs/srv/IsPathValid`）
- Topic：`plan`（`nav_msgs/msg/Path`，发布最近一次规划结果）
- 参数：`planner_plugins`（ID 列表）、`expected_planner_frequency`、`planner_<id>.plugin`、`costmap`（由 `local/global_costmap` 提供，通常为 `global_costmap`）。

### 1.2 生命周期与核心流程

1. `on_configure`：加载 `planner_plugins` 中每个 `GlobalPlanner` 插件；创建 Action 服务器和 `IsPathValid` 服务。
2. `on_activate`：激活插件、TF buffer 与动作服务器。
3. `getPlan(start, goal)`：
   - 将位姿变换到全局代价地图坐标系（`transformPoseInTargetFrame`）；
   - 校验起点/终点是否在地图范围内或障碍内（插件可抛出对应异常）；
   - 调用插件 `createPlan(start, goal, cancel_checker)`；
   - 失败时按异常类型返回对应 `error_code`；成功后发布 `plan` 并返回路径。
4. `computePlanThroughPoses`：对相邻位姿两两调用 `getPlan` 拼接路径；支持在失败时保留已规划前缀并返回部分结果。
5. `onLoop` 周期检查插件活跃度与成本地图更新。

### 1.3 全局规划插件

#### 1.3.1 NavFn（`nav2_navfn_planner::NavfnPlanner`）

- 路径：`nav2_navfn_planner/`
- 算法：在代价地图上构建传播势场（Dijkstra 或 A*），从目标反向传播，再沿梯度下降到起点生成路径。
- 关键方法：`makePlan`、`computePotential`、`getPlanFromPotential`、`smoothApproachToGoal`。
- 关键参数：`tolerance`（终点容差）、`use_astar`、`allow_unknown`、`use_fast_planner`（可选）。
- 特点：成熟稳定，适合 2D 平面、对运动学无约束的场景。

#### 1.3.2 SMAC Planner（`nav2_smac_planner`）

- 包含三种插件：
  - `SmacPlanner2D`（`smac_planner_2d.cpp`）：2D 栅格 A*，支持双线性插值启发式。
  - `SmacPlannerHybrid`（`smac_planner_hybrid.cpp`）：Hybrid-A*，节点为带朝向的位姿；运动基元支持 `DUBIN`、`REEDS_SHEPP`，解析扩展（`analytic_expansion`）加速收敛。
  - `SmacPlannerLattice`（`smac_planner_lattice.cpp`）：State Lattice，无碰撞预计算基元/图（`lattice` generator，支持 `CG`/`OD` 图），适合车辆类运动学约束。
- 公共组件：
  - `AStar`/`AStarAlgorithm`：模板化搜索主循环、代价下采样（`costmap_downsampler`）、搜索信息发布（`goal_pose`、`nodes`、`vehicle_footprint`、`expansions`）。
  - `Node2D` / `NodeHybrid` / `NodeLattice`：节点存储与比较。
  - `AnalyticExpansion`：从当前节点到目标的解析轨迹枚举与碰撞检查。
  - `Smoother`：基于梯度/共轭梯度的路径平滑（`smoother.hpp`）。
- 关键参数：`downsample_costmap`、`downsampling_factor`、`max_iterations`、`allow_unknown`、`tolerance`、`motion_model_for_search`、`minimum_turning_radius`、`reverse_penalty`、`change_penalty`、`non_straight_penalty`、`cost_penalty`、`analytic_expansion_ratio`、`lattice_filepath` 等。
- 特点：考虑机器人运动学、支持倒车与曲率约束，计算量高于 NavFn。

#### 1.3.3 Theta*（`nav2_theta_star_planner::ThetaStarPlanner`）

- 路径：`nav2_theta_star_planner/`
- 在 A* 基础上允许在任意可见节点间连线（line-of-sight 优化），路径更短且更直；使用栅格视线检测与路径插值（支持 `how_many_corners`、`w_euc_cost`、`w_traversal_cost` 等参数）。
- 适合需要任意角度路径、且对运动学无严格约束的场景。

### 1.4 规划异常与错误码

插件通过抛出 `nav2_core::PlannerException` 家族异常上报失败：

| 异常 | 含义 |
| --- | --- |
| `StartOutsideMapBounds` / `GoalOutsideMapBounds` | 起点或终点超出代价地图范围 |
| `StartInCollision` / `GoalInCollision` / `GoalOccupied` | 起点/终点落入障碍或禁行区 |
| `NoValidPathCouldBeFound` | 搜索空间不可达或迭代耗尽 |
| `NoValidControl` / `PlannerException` | 其他失败（如控制集不可行） |

`PlannerServer` 捕获异常并映射为 `ComputePathToPose.Result.error_code`，同时可通过黑板上 `compute_path_to_pose_error_code` 传递给 `bt_navigator`。

## 2. nav2_controller：控制器服务器

### 2.1 节点与接口

- 可执行文件/组件：`controller_server` / `nav2_controller::ControllerServer`
- 源码：`nav2_controller/src/controller_server.cpp`
- Action：`follow_path`（`nav2_msgs/action/FollowPath`，可选字段 `controller_id`、`goal_checker_id`、`progress_checker_id`、`path_handler_id`）
- Topic：
  - 发布 `cmd_vel`（`Twist` 或 `TwistStamped`，由 `TwistPublisher` 兼容；bringup 中重映射为 `cmd_vel_nav`）
  - 发布 `transformed_global_plan`（`nav_msgs/msg/Path`，变换到局部代价地图坐标系并裁剪后的路径）
  - 发布 `tracking_feedback`（`nav2_msgs/msg/TrackingFeedback`）
  - 订阅 `speed_limit`（`nav2_msgs/msg/SpeedLimit`，动态限速；也可用 `SpeedLimit` 服务/参数）
- 参数：`controller_plugins`、`goal_checker_plugins`、`progress_checker_plugins`、`path_handler_plugins`；插件命名空间下 `plugin` 指定类型；`controller_frequency`、`failure_tolerance`、`min_x_velocity_threshold` 等。

### 2.2 控制循环执行流程

1. `on_configure`：加载控制器、目标检查器、进度检查器、路径处理器插件；创建 Action 服务器、发布/订阅接口与 `OdomSmoother`（用于获取 robot_velocity）。
2. `on_activate`：激活插件与动作服务器。
3. 接收 `FollowPath` 目标：记录当前路径、选择插件 ID，准备控制循环。
4. `controlLoop()`（周期 `controller_frequency`）：
   - 获取机器人当前位姿与速度（TF + `OdomSmoother`）；
   - 通过 `PathHandler` 的 `findPlanSegment()`/`transformLocalPlan()`/`getTransformedGoal()` 选取、裁剪并变换局部路径与目标，发布 `transformed_global_plan`；
   - 若路径为空则发布零速度并按情况结束/失败；
   - 调用 `progress_checker_->check(robot_pose)`，若判定未移动则累计失败次数，超过 `failure_tolerance` 失败；
   - 调用 `goal_checker_->isGoalReached(robot_pose, goal_pose, velocity, transformed_global_plan)`，到达则发布零速度并成功结束；
   - 调用 `controller_->computeVelocityCommands(robot_pose, velocity, goal_checker, transformed_global_plan, goal_pose)` 得到速度命令；
   - 应用速度限制（`SpeedLimit` 消息/服务）、限幅后发布；
   - 捕获 `ControllerException`：发布零速度、累计失败，超过容忍次数返回错误码；
   - 周期性发布 `tracking_feedback`。
5. 取消/抢占：`cancel()` 调用插件的 `cancel()`，停止输出。

### 2.3 控制器插件

#### 2.3.1 MPPI（`nav2_mppi_controller::MPPIController`，默认）

- 路径：`nav2_mppi_controller/`
- 核心：基于采样的模型预测路径积分控制（MPPI）。
  - `Optimizer`（`optimizer.hpp`）：生成 `N` 条带噪声轨迹（`NoiseGenerator`），前向仿真（`MotionModel`），计算总代价，取权重更新控制序列（`optimize`）。
  - `CriticManager` / `CriticFunction`：加载 critics 插件（`critics` 参数），如 `ObstaclesCritic`、`PathAlignCritic`、`PathFollowCritic`、`GoalCritic`、`GoalAngleCritic`、`PathAngleCritic`、`PreferForwardCritic`、`TwirlingCritic`、`ConstraintCritic`、`CostCritic`、`VelocityDeadbandCritic`。
  - `MotionModel`：`mppi::DiffDriveMotionModel`、`mppi::OmniMotionModel`、`mppi::AckermannMotionModel`（通过 `<model>.plugin` 配置）。
  - 轨迹验证：`TrajectoryValidator`（默认 `mppi::DefaultOptimalTrajectoryValidator`，可用 `collision_lookahead_time`、`consider_footprint` 等参数配置）。
  - 可视化：`visualize()` 发布候选轨迹与最优轨迹（`visualization_msgs`）。
- 关键参数：`time_steps`、`model_dt`、`batch_size`、`vx_max/vx_min/vy_max/wz_max`、`vx_std/vy_std/wz_std`、`temperature`、`gamma`、`motion_model`、`critics`、`ObstaclesCritic.cost_weight` 等。
- 特点：适合差速/全向/阿克曼，能处理复杂障碍与动力学约束，CPU 占用较高，默认使用 OpenMP 并行。

#### 2.3.2 DWB（`dwb_core::DWBLocalPlanner`）

- 路径：`nav2_dwb_controller/`（元包下 8 个子包）
- 流程：
  1. `dwb_plugins::StandardTrajectoryGenerator`（或 `LimitedAccelGenerator`、`KinematicTrajectoryGenerator`）按当前速度生成候选轨迹；
  2. 对每条轨迹用 `TrajectoryScorer`/多个 `Critic`（`dwb_critics`）打分：`BaseObstacleCritic`、`ObstacleFootprintCritic`、`GoalAlignCritic`、`GoalDistCritic`、`PathAlignCritic`、`PathDistCritic`、`RotateToGoalCritic`、`OscillationCritic`、`PreferForwardCritic`、`TwirlingCritic` 等；
  3. 选择最低代价轨迹，通过 `XYThetaIterator`/`dwb_plugins::KinematicParameters` 输出速度。
- 关键子包：
  - `costmap_queue`：基于 BFS 的代价地图距离传播（用于 `GoalDistCritic`、`PathDistCritic`）。
  - `nav_2d_msgs` / `nav_2d_utils`：2D 位姿/轨迹消息与转换工具。
  - `dwb_msgs`：`LocalPlanEvaluation`、`TrajectoryScore` 等调试消息。
- 关键参数：`critics`、`critic_names`、`trajectory_generator_name`、`goal_checker_name`、`vx_samples`、`vtheta_samples`、`sim_time`、`linear_granularity`、`angular_granularity`、`trans_stopped_velocity`。

#### 2.3.3 Regulated Pure Pursuit（`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`）

- 路径：`nav2_regulated_pure_pursuit_controller/`
- 流程：按前瞻距离选路径上的 carrot 点；计算纯跟踪角速度；根据曲率调节线速度；可基于代价地图做碰撞检测与速度调节；支持旋转对准路径/目标朝向、倒车（`use_reverse`? 当前版本存在 `use_rotate_to_heading`、`allow_reversing`）。
- 关键方法：`newPathReceived`、`computeVelocityCommands`、`getLookAheadDistance`、`shouldRotateToPath`、`shouldRotateToGoalHeading`、`rotateToHeading`、`applyConstraints`、`setSpeedLimit`、`cancel`、`reset`。
- 关键参数：`lookahead_dist`、`min_lookahead_dist`、`max_lookahead_dist`、`lookahead_time`、`use_velocity_scaled_lookahead_dist`、`min_approach_linear_velocity`、`approach_velocity_scaling_dist`、`use_collision_detection`、`max_allowed_time_to_collision_up_to_carrot`、`use_regulated_linear_velocity_scaling`、`use_cost_regulated_linear_velocity_scaling`、`use_rotate_to_heading`、`allow_reversing`。

#### 2.3.4 Graceful Controller（`nav2_graceful_controller::GracefulController`）

- 路径：`nav2_graceful_controller/`
- 采用 `SmoothControlLaw`（`smooth_control_law.hpp`）实现平滑减速与转向；支持初始旋转、运动方向切换（前进/倒车）与基于代价地图的碰撞检测；常作为平滑停靠的基础控制律，也被 `opennav_docking` 复用。
- 关键参数：`motion_target_speed`、`max_velocity`、`min_velocity`、`acceleration_limit`、`deceleration_limit`、`deceleration_radius`、`initial_rotation`、`allow_backward`、`k_phi`、`k_delta`、`lookahead_time`、`slowdown_radius` 等。

#### 2.3.5 Rotation Shim（`nav2_rotation_shim_controller::RotationShimController`）

- 路径：`nav2_rotation_shim_controller/`
- 在路径方向与机器人朝向偏差大于 `angular_dist_threshold` 时先原地旋转至路径切线方向，再委托给主控制器（`primary_controller` 参数，默认/常用 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`）执行跟踪。
- 关键参数：`primary_controller`、`angular_dist_threshold`、`rotate_to_heading_angular_velocity`、`max_angular_accel`、`rotate_to_goal_heading`、`simulate_ahead_time`。

### 2.4 目标检查器、进度检查器与路径处理器

| 类型 | 插件类 | 参数/语义 |
| --- | --- | --- |
| 目标检查 | `nav2_controller::SimpleGoalChecker` | `xy_goal_tolerance`、`yaw_goal_tolerance`、`path_length_tolerance`（新增）、`stateful` |
| 目标检查 | `nav2_controller::StoppedGoalChecker` | 在 Simple 基础上要求速度低于阈值（`trans_stopped_velocity`、`rot_stopped_velocity`） |
| 目标检查 | `nav2_controller::PositionGoalChecker` | 只检查位置（`xy_goal_tolerance`） |
| 目标检查 | `nav2_controller::AxisGoalChecker` | 按轴向设置不同容差（如前后/横向） |
| 目标检查 | `nav2_controller::AdaptiveToleranceGoalChecker` | 根据速度自适应放大容差 |
| 进度检查 | `nav2_controller::SimpleProgressChecker` | `required_movement_radius`、`movement_time_allowance`；超时未移动即失败 |
| 进度检查 | `nav2_controller::PoseProgressChecker` | 支持额外位姿/旋转进度维度 |
| 路径处理 | `nav2_controller::FeasiblePathHandler` | 实现 `PathHandler`：`findPlanSegment` 选取当前可行段、`transformLocalPlan` 变换/裁剪路径、`getTransformedGoal` 变换目标；支持 `prune_distance`、`enforce_path_inversion`、`enforce_path_rotation` 等 |

> 注意：插件参数所在命名空间为 `<plugin_id>`（如 `FollowPath`），而 GoalChecker/ProgressChecker/PathHandler 通常有独立插件 ID（如 `general_goal_checker`、`progress_checker`、`path_handler`）。

## 3. nav2_smoother：路径平滑服务器

### 3.1 节点与接口

- 可执行文件/组件：`smoother_server` / `nav2_smoother::SmootherServer`
- 源码：`nav2_smoother/src/nav2_smoother.cpp`
- Action：`smooth_path`（`nav2_msgs/action/SmoothPath`，请求字段：`path`、`smoother_id`、`max_smoothing_duration`、`check_for_collisions`）
- Topic：`plan_smoothed`（`nav_msgs/msg/Path`）
- 参数：`smoother_plugins`（如 `["simple_smoother", "route_smoother"]`）、插件子段 `plugin`、`do_refinement`、`refinement_num` 等。

### 3.2 处理流程

1. `on_configure`：加载平滑插件并创建 Action 服务器。
2. `smoothPlan` 回调：
   - 变换/校验输入路径；
   - 根据请求中的 `smoother_id` 选择插件并调用 `smooth(path, max_time)`；
   - 用局部代价地图做碰撞检查（`CostmapTopicCollisionChecker` / `FootprintCollisionChecker`），校验平滑后路径是否仍无碰撞；
   - 成功则发布 `plan_smoothed` 并返回；否则返回错误码（如 `FAILED_TO_SMOOTH_PATH`、`INVALID_PATH`、`NO_PATH`）。
3. 支持平滑过程中超时/取消检查。

### 3.3 平滑插件

| 插件类 | 源码 | 算法与参数 |
| --- | --- | --- |
| `nav2_smoother::SimpleSmoother` | `nav2_smoother/src/simple_smoother.cpp` | 基于栅格势场与迭代梯度更新（类似 `nav_2d` 平滑），参数 `tolerance`、`max_its`、`do_refinement`、`refinement_num`、`w_data`、`w_smooth` 等 |
| `nav2_smoother::SavitzkyGolaySmoother` | `nav2_smoother/src/savitzky_golay_smoother.cpp` | Savitzky-Golay 滤波器平滑，参数 `do_refinement`、`refinement_num`（窗口/阶数内置），计算快但可能不满足硬约束 |
| `nav2_constrained_smoother::ConstrainedSmoother` | `nav2_constrained_smoother/` | Ceres 非线性优化，支持曲率约束、障碍/代价地图软约束、cusp（倒车点）处理、路径上采样；参数 `w_smooth`、`w_data`、`w_costmap`、`w_curve`、`w_length`、`w_cusp`、`max_curvature`、`min_dist_to_obstacle`、`cusp_costmap_weight`、`path_upsampling_factor`、`optimizer_iterations` 等 |

## 4. 三个服务器协作关系

```mermaid
sequenceDiagram
    participant BT as BehaviorTree / 客户端
    participant P as planner_server
    participant S as smoother_server
    participant C as controller_server
    participant CM as costmap (global/local)

    BT->>P: ComputePathToPose
    P->>CM: 读取 global_costmap
    P-->>BT: Path + error_code
    BT->>S: SmoothPath (可选)
    S->>CM: 局部代价地图碰撞校验
    S-->>BT: smoothed Path
    BT->>C: FollowPath (path, controller_id, goal_checker_id...)
    C->>CM: 读取 local_costmap
    C-->>BT: cmd_vel_nav + 反馈/结果
```

- 规划器只依赖全局代价地图；控制器、平滑器依赖局部代价地图（也可配置为全局地图）。
- 若平滑失败/超时，行为树可回退使用原始路径或触发恢复。
- 路径数据在各服务器间传递时通过 TF 转换到相应地图坐标系，并保持 `frame_id`、`stamp` 一致。
- 错误码：`ComputePathToPose`、`SmoothPath`、`FollowPath` 的结果 `error_code` 会进入 BT 黑板并由 `bt_navigator` 汇总，最终体现在 `NavigateToPose` 结果中。
