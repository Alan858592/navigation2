# 12 测试、工具与 CI

## 1. 测试体系

Nav2 的测试分为四层：

1. **单元测试**：各包内部 `test/` 下的 gtest / pytest 用例，覆盖算法、工具与插件逻辑（例如 `nav2_costmap_2d/test`、`nav2_bt_navigator/test`、`nav2_route/test`）。
2. **组件/子系统测试**：`nav2_map_server`、`nav2_amcl`、`nav2_planner` 等包内的组件测试（如 `test/component/test_map_saver_node.cpp`）。
3. **系统集成测试**：`nav2_system_tests`，在 Gazebo / 仿真中启动整个栈或子栈完成端到端验证。
4. **静态检查与 CI**：lint、pre-commit、Semgrep、代码覆盖率、sanitizer 与文档校验。

### 1.1 运行单包测试

```bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select nav2_costmap_2d nav2_controller nav2_route
colcon test-result --verbose
```

- 单包只跑指定测试：`colcon test --packages-select <pkg> --pytest-args -k <pattern>` 或 `ctest -R <regex>`（在包 build 目录）。
- 并行/重试：`tools/ctest_retry.bash` 支持失败重试；`tools/run_test_suite.bash` 用于统一运行测试套件。
- 覆盖率：`tools/code_coverage_report.bash`（依赖 `lcov`）。
- Sanitizer：`tools/run_sanitizers` 支持在特定 sanitizer 配置下构建运行。

### 1.2 nav2_system_tests 测试类别

路径：`nav2_system_tests/src/`。

| 目录 | 覆盖内容 |
| --- | --- |
| `behavior_tree/` | 行为树节点与子树测试（`test_behavior_tree_node.cpp`） |
| `behaviors/{spin,backup,drive_on_heading,wait,assisted_teleop}/` | 各行为插件端到端测试（含碰撞、取消、超时） |
| `costmap_filters/` | keepout/speed zone 系统测试（`test_keepout_launch.py`、`test_speed_launch.py`） |
| `dummy_planner/`、`dummy_controller/` | 测试用假规划器/控制器及 dummy 插件 |
| `error_codes/{planner,controller,smoother}/` | 错误注入插件与错误码传播测试（`test_error_codes.py`） |
| `gps_navigation/` | GPS 航点导航（`robot_localization` FromLL） |
| `localization/` | AMCL 定位测试 |
| `planning/` | 规划器随机/代价地图/IsPathValid/插件综合测试 |
| `route/` | 路由图规划与跟踪测试 |
| `system/` | 完整导航：单机、多机、障碍物、错误初始位姿（`test_system_launch.py`、`test_multi_robot_launch.py`、`test_system_with_obstacle_launch.py`、`test_wrong_init_pose_launch.py`） |
| `system_failure/` | 系统故障注入与恢复测试 |
| `updown/` | 生命周期启停/上下电多次循环测试 |
| `waypoint_follower/` | 航点任务测试 |

`nav2_system_tests/CMakeLists.txt` 在 `BUILD_TESTING` 下额外构建：

- `local_controller` 插件库（错误码注入控制器）；
- `global_planner` 插件库（错误码注入规划器）；
- `smoother` 插件库（错误码注入平滑器）。

并安装 `maps`、`models` 测试资源。

### 1.3 运行系统测试（示例）

```bash
# 系统级测试（依赖仿真环境，按需选择）
colcon test --packages-select nav2_system_tests
colcon test-result --verbose

# 单独运行某个 launch 测试（需 source 工作区）
pytest -x nav2_system_tests/src/system/test_system_launch.py
```

> 系统测试依赖 `nav2_minimal_tb3_sim`、Gazebo/ros_gz 等，本地无 GPU/仿真环境时优先运行单包单元测试与 `tools` 脚本。

## 2. 工具（`tools/`）

| 工具 | 用途 |
| --- | --- |
| `bt2img.py` | 将 BehaviorTree XML 渲染为图片/Graphviz，辅助理解树结构 |
| `bt_nodes_validation/` | 校验所有 BT XML 中节点/端口合法性（`validate_bt_xml_nodes.py`、`test.sh`、`config.yml`），CI 中独立运行 |
| `update_bt_diagrams.bash` | 重新生成行为树文档中的图 |
| `update_readme_table.py` | 更新 README/文档中的包表、插件表 |
| `planner_benchmarking/` | 规划器基准测试：`planning_benchmark_bringup.py`、`process_data.py`、`metrics.py`，附带地图（100x100 等）与 README |
| `smoother_benchmarking/` | 平滑器基准测试：`smoother_benchmark_bringup.py`、`process_data.py`、`metrics.py` |
| `code_coverage_report.bash` | 生成覆盖率报告 |
| `ctest_retry.bash` / `run_test_suite.bash` | 测试重试与套件执行 |
| `run_sanitizers` | 在 ASan/UBSan/TSan 等模式下运行测试 |
| `distro.Dockerfile`、`source.Dockerfile`、`underlay*.repos` | 跨发行版 CI/Docker 构建基础 |
| `pyproject.toml` / `.codespell_ignore_words` | codespell / 工具配置 |

### 2.1 行为树校验示例

```bash
cd tools/bt_nodes_validation
pip install -r requirements.txt
./test.sh
# 或直接调用
python3 validate_bt_xml_nodes.py
```

### 2.2 规划器/平滑器 benchmark

参见 `tools/planner_benchmarking/README.md` 与 `tools/smoother_benchmarking/README.md`，通过 launch 启动 benchmark bringup，收集规划时间/成功率/路径质量指标并生成 CSV/图表。

## 3. CI 与代码质量

### 3.1 GitHub Actions

| Workflow | 作用 |
| --- | --- |
| `.github/workflows/build_main_against_distros.yml` | 在支持的 ROS 2 发行版（仓库 CI 覆盖 Humble/Jazzy/Lyrical 等）上构建与测试主分支 |
| `.github/workflows/lint.yml` | 运行 pre-commit（ament lint、codespell、格式检查等） |
| `.github/workflows/bt_nodes_validation.yml` | 行为树 XML 节点校验 |
| `.github/workflows/update_ci_image.yaml` | 更新 CI Docker 镜像 |

### 3.2 CircleCI

`.circleci/config.yml` 与 `defaults.yaml` 提供 CI 构建矩阵、缓存与测试任务（与 GitHub Actions 互为补充）。

### 3.3 pre-commit

`.pre-commit-config.yaml` 包含：

- 通用 hooks：检查大文件、AST、大小写冲突、合并冲突、符号链接、XML/YAML 语法、调试语句、行尾、空白、字节序等；
- `codespell`（拼写检查，配置见 `tools/pyproject.toml`）；
- `check-jsonschema`（校验 GitHub workflows/actions/dependabot 配置）；
- ROS 2 ament lints：`ament_lint_cmake`、`ament_cpplint`、`ament_uncrustify --reformat`、`ament_xmllint`、`ament_flake8`、`ament_pep257`。

安装与运行：

```bash
pip install pre-commit
pre-commit install
pre-commit run --all-files
```

### 3.4 Semgrep

仓库根目录 `.semgrep.yml` / `.semgrepignore` 定义静态安全/质量规则，CI 或本地可使用 Semgrep 对 C++/Python 进行模式扫描（如不安全的生命周期调用、空指针、异常处理模式等）。

### 3.5 Docker 开发环境

- `Dockerfile`：多阶段构建 `ros:<distro>` underlay + 本仓库 overlay，支持 `UNDERLAY_MIXINS` / `OVERLAY_MIXINS`（如 `debug ccache lld`）。
- `.devcontainer/`：VSCode Dev Container 配置，便于直接进入已编译环境开发。
- CI 镜像由 `tools/distro.Dockerfile` 与 `source.Dockerfile` 生成。

## 4. 调试与性能分析

- **日志**：各节点支持 `--log-level`、`RCLCPP_DEBUG`；可结合 `ros2 bag` 记录话题。
- **行为树调试**：Groot2 监控端口、`behavior_tree_log` 话题、`tools/bt2img.py`。
- **生命周期诊断**：`/diagnostics`、`is_active` 服务、各节点日志。
- **性能**：
  - MPPI 支持 OpenMP 并行；`nav2_costmap_2d` 的 `InflationLayer` 使用 `DistanceTransform`（OpenMP）。
  - `tools/planner_benchmarking`、`tools/smoother_benchmarking` 评估算法性能。
  - 使用 `ros2 topic hz`、`ros2 topic delay` 检查接口频率与延迟。
- **故障注入**：`nav2_system_tests` 中 dummy/error 插件可模拟控制器、规划器、平滑器失败，用于验证错误码与恢复链路。
