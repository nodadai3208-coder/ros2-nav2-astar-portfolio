# JetAcker 实车 A\* 路径规划与 Nav2 联调

基于 JetAcker 阿克曼小车完成二维激光 SLAM 建图，在真实占据栅格地图上运行自写 A\*，再通过 Nav2 `FollowPath` 将路径交给实车控制器跟踪。项目同时记录了底盘转向标定、雷达与地图错位，以及跟踪时突然打方向的排查过程。已完成可独立运行的 C++17 ROS 2 规划节点；Gazebo 用于算法对照与可复现验证。

**技术栈**：Python、C++17、ROS 2（实车 Humble / 本地验证 Jazzy）、Nav2、TF2、RViz、激光雷达、Gazebo。

## 实车 SLAM 地图与 A\* 路线

| JetAcker 实车 SLAM 地图 | 自写 A\* 在实车地图上的离线规划 |
| --- | --- |
| <img src="evidence/jetacker-slam-map.png" width="352" alt="JetAcker 实车采集的二维激光 SLAM 占据栅格地图" /> | <img src="runs_long_real/astar_route.png" width="352" alt="实车地图上自写 A 星规划的带转弯路径" /> |
| 分辨率 **5 cm/格**。由原始 PGM 等比例放大，未编辑占据格。 | 绿点为起点，红点为终点，蓝线为规划路径。当前 [CSV](runs_long_real/astar_path.csv) 共 **61 个栅格点、60 步、3.00 m**；不是实车行驶轨迹。 |

## 我做了什么

- **实车建图与定位接入**：用 JetAcker 采集二维激光数据，通过现有 SLAM 组件生成并保存 YAML/PGM 地图；加载地图启动 Nav2，在 RViz 初始化定位，对照固定墙体与激光回波，观察静止与运动时的地图对齐情况。
- **自写 A\* 与实车地图适配**：用 Python 实现四邻接 A\*、曼哈顿启发式、优先队列和路径回溯；实现世界坐标与栅格坐标互转、障碍余量检查和未知区域拦截，输出路径 CSV 和叠加图。用真实地图分别生成[短直线](runs_real/astar_route.png)和[带拐点路线](runs_long_real/astar_route.png)。
- **Nav2 与阿克曼底盘联调**：将自定义路径转换为 ROS 2 路径消息，调用 `FollowPath`，对照动作状态、现场行驶与终点误差。用[代价地图检查脚本](inspect_straight_blocker.py)区分保存地图中的占据格和 Nav2 运行时的代价值，分析通道内的停止与规划失败。四邻接 A\* 可找到栅格通路，但未约束阿克曼最小转弯半径，不能把直角折线直接当作实车可执行轨迹。
- **底盘转向与定位诊断**：核对舵机指令 `500` 对应的前轮物理中位，做过 `steering_offset` 的试调与回退复核；检查 IMU、里程计相关配置、`/scan` 的发布链路，以及雷达坐标与 URDF 固定外参。通过[直线跟踪测试](straight_route_test.py)和[带日志的诊断脚本](try_astar_test_02.py)，对照 `map`、`odom` 下的横偏、AMCL 更新和速度指令，区分底盘动作与地图定位变化。
- **C++ 工程化**：把 A\* 封装为已实现、可独立运行的 C++17 ROS 2 节点，订阅地图与目标，通过 TF 读取当前起点并发布 `nav_msgs/Path`；将搜索核心与 ROS 接口分离，分别做算法单元测试和消息链路测试。

建图、定位与控制器复用现有组件；自写部分是 A\* 搜索、地图与路径处理、C++ 规划节点，以及跟踪测试与诊断工具。

## 实车验证

| 验证项 | 结果与边界 |
| --- | --- |
| 自写 A\* 短直线跟踪 | [0.60 m、13 个点的规划路径](runs_real/astar_path.csv)交给实车 `FollowPath`，曾返回 `SUCCEEDED`。 |
| 真实地图带转弯规划 | [当前归档路线](runs_long_real/astar_path.csv)为 3.00 m、61 个栅格点。返回 `SUCCEEDED`。 |
| Nav2 原生长距离导航 | 试过让 `NavigateToPose` 处理长距离转向，动作曾中止（`ABORTED`）；这不是自写 A\* 的执行结果。 |

## 一次转向排查

**现象：** 在一轮独立的跟踪诊断中，目标路径没有转弯，但小车行进中出现了转向。以下是同一轮日志的节选，横偏均相对于该次测试直线：

| 测试时间 | 地图位姿横偏 | 里程计位姿横偏 | 控制角速度 `angular.z` |
| --- | ---: | ---: | ---: |
| 2.712 s | +0.32 cm | +0.32 cm | −0.007 rad/s |
| 2.802 s | −2.28 cm | +0.33 cm | −0.007 rad/s |
| 2.814 s | −2.28 cm | +0.33 cm | +0.016 rad/s |

**这次为什么会打方向：** 输入给 `FollowPath` 的直线没有变，变化的是控制器使用的当前位置。约 `2.8 s` 时，地图位姿估计的横偏变化了约 `2.6 cm`，同期里程计横偏基本不变；随后 Nav2 的 Regulated Pure Pursuit 控制器按新的估计位姿跟踪前视点，角速度指令从 `−0.007` 变为 `+0.016 rad/s`。日志支持这次转向是全局定位变化后的跟踪修正，而不是 A\* 把路径规划弯了，也不支持“前轮先自行打偏”是这次事件的起点。

**核对过的配置：** 沿厂家导航启动链确认 `nav2_params.yaml` 中的 AMCL 运动更新门槛为 `update_min_d: 0.25`（米）和 `update_min_a: 0.2`（弧度）。运动中出现离散定位更新符合这套机制，但门槛本身不能解释偏移方向。另核对了 `/scan` 的过滤节点和 `lidar_frame`，实时雷达偏航与厂家 URDF 的固定变换一致，没有把配置里的 `180°` 当成装反来改。

**已解决的子问题：舵机零位基准。** 现场确认舵机指令 `500` 对应前轮居中，将试调过的 `steering_offset` 恢复为 `0.0` 并在实车复核。由此建立了直线测试的转向基准，避免把临时偏置当作修正。零位复核已完成。


## C++17 ROS 2 A\* 规划节点

[`astar_grid_planner`](ros2/astar_grid_planner) 将 A\* 封装为可通过 `ros2 run astar_grid_planner astar_node` 独立启动的软件包。节点用四邻接 A\* 和曼哈顿启发式，收到目标后按需计算栅格路径。已在 ROS 2 Jazzy 编译并运行，通过合成地图的接口测试；上文的 `FollowPath` 实车跟踪记录来自 Python 规划版，不计作 C++ 节点的实车测试。

| 接口 | 用途 |
| --- | --- |
| `/map` (`nav_msgs/OccupancyGrid`) | 读取静态占据栅格，也支持带平面旋转的地图原点 |
| TF（地图坐标系到 `base_footprint`） | 读取当前起点，底盘坐标系可用 `base_frame` 指定 |
| `/astar/goal` (`geometry_msgs/PoseStamped`) | 接收地图坐标系下的目标位置 |
| `/astar/path` (`nav_msgs/Path`) | 发布栅格中心路径供 RViz 查看，同时在终端打印路径长度、展开格数和搜索耗时 |

未知格、占据格和越界都不通行；启动参数 `occupied_threshold` 默认 `1`（只走已知空闲格），`clearance_m` 默认 `0.25`（按栅格中心距离检查）。地图更新会使上一条路径失效。它不计算最小转弯半径，不匹配目标车头朝向，不避让动态障碍，**不调用 Nav2 动作或发布运动指令**。不要直接把折线作为阿克曼底盘的可执行轨迹。

在已安装 ROS 2、`colcon` 的 Ubuntu 终端编译。下面假设项目已经复制到 `~/ros2-nav2-astar-portfolio`；在 WSL 中也可使用 `/mnt/c/xiangmu/ros2-nav2-astar-portfolio/ros2` 作为 `--base-paths`：

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/astar_cpp_ws
cd ~/astar_cpp_ws
colcon build --base-paths ~/ros2-nav2-astar-portfolio/ros2 --packages-select astar_grid_planner
source install/setup.bash
ros2 run astar_grid_planner astar_node
```

启动地图与定位后，在 RViz 将 `Fixed Frame` 设成地图的坐标系（通常是 `map`），添加 `Path` 显示并选择 `/astar/path`（可将 Durability 设为 `Transient Local` 以接收已有路径）。另外开一个已加载 ROS 环境的终端，用下面的命令发目标；坐标是示例，请替换成地图上的空地坐标。使用仿真时可给 C++ 节点加 `--ros-args -p use_sim_time:=true`。

```bash
ros2 topic pub --once /astar/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}"
```

**验证：**从项目目录可独立测试 C++ 算法核心；测试包含坐标转换、障碍与未知格处理、安全距离，以及在 200 组固定随机栅格上与 BFS 最短路核对。

```bash
cmake -S ros2/astar_grid_planner -B /tmp/astar-core-build -DASTAR_CORE_ONLY=ON
cmake --build /tmp/astar-core-build
ctest --test-dir /tmp/astar-core-build --output-on-failure
```

ROS 接口冒烟测试使用合成地图和 TF，在隔离的本机 ROS 域中检查节点能输出绕障路线且拒绝占据格目标，不需要启动 Gazebo 或连接小车。在已加载 ROS 与工作空间环境的终端，从项目目录运行：

```bash
python3 ros2/astar_grid_planner/test/smoke_test_ros.py \
  "$(ros2 pkg prefix astar_grid_planner)/lib/astar_grid_planner/astar_node"
```

## 仿真对照与复现

仿真用于比较搜索算法和验证路径接口，不代替实车结果。TurtleBot3、Gazebo 场景与 Nav2 组件来自官方仿真包。

| 验证项目 | 结果 | 证据 |
| --- | --- | --- |
| A\* 栅格路径规划 | 76 步、3.80 m、77 个路径点 | [路线图](evidence/astar-route.png) · [路径 CSV](results/astar_path.csv) |
| Dijkstra 与 A\* | 同一地图、起终点和障碍设置下，路径等长；搜索展开格从 **4,222 降到 637（减少 84.9%）** | [对照截图](evidence/planner-comparison.png) |
| Nav2 跟踪自定义路径 | 接收 77 个路径点，返回 `SUCCEEDED`，错误码 `0` | [跟踪截图](evidence/followpath-success.png) · [Gazebo 场景](evidence/gazebo-scene.png) |

算法对照使用同一个合成禁行区和约 0.25 m 的障碍余量。84.9% 指搜索展开数量，不是运行时间提速；跟踪路线是事先规划的，没有用实体箱子验证在线重规划。另有一组独立的 [Nav2 原生仿真导航记录](results/nav_results.csv)，不计入 A\* 的表现。

**只跑算法（不需要 ROS）**：在 Ubuntu 终端进入仓库目录，依赖为 `python3-pil` 和 `python3-yaml`。新结果写入 `runs/`，不会覆盖 `evidence/` 或 `results/` 的记录。

```bash
python3 astar_plan.py
python3 compare_planners.py
```

**复跑 Gazebo 跟踪**：环境为 ROS 2 Jazzy、Nav2 和 TurtleBot3 Gazebo 仿真。在项目目录的第一个终端运行：

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False map:="$PWD/maps/indoor_map_v2.yaml"
```

在 RViz 用 **2D Pose Estimate** 标出机器人当前实际位置与朝向。等定位和导航变为 `active` 后，在第二个终端中进入项目目录：

```bash
source /opt/ros/jazzy/setup.bash
python3 send_goal.py 1.8214 -0.1311 --scene reset
# 等原生导航显示 SUCCEEDED、小车停稳后，再发送自定义路径：
python3 follow_astar.py
```
