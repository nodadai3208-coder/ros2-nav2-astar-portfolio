# ROS 2 小车导航：A* 路径规划与仿真跟踪

**项目目标：**在 TurtleBot3 仿真里采集室内地图，用自己实现的 A* 算出一条可走的路线，再把整条路线交给 Nav2 控制器跟踪。

**我的工作：**用 SLAM Toolbox 建图并保存 5 cm 分辨率的占据栅格地图；用 Python 实现地图坐标与栅格坐标转换、障碍安全区和四邻接 A*；用同一套搜索代码对比 Dijkstra；将路径点转换成 ROS 2 路径消息，调用 `/follow_path`。建图算法、定位和底层控制使用现有 ROS 2 组件；Gazebo 场景和小车模型来自官方仿真包。

## 结果与证据

| 验证项目 | 实测结果 | 证据 |
| --- | --- | --- |
| A* 栅格路径规划 | 76 步，约 3.80 m；导出 77 个路径点 | [路线图](evidence/astar-route.png) · [原始路径 CSV](results/astar_path.csv) |
| Dijkstra vs. A* | 两者路径同长；展开格子 **4,222 → 637**，少约 **84.9%** | [终端对照截图](evidence/planner-comparison.png) |
| Nav2 跟踪自定义 A* 路径 | 收到 77 个点，返回 `SUCCEEDED`，错误码 `0` | [跟踪成功截图](evidence/followpath-success.png) · [当次 Gazebo 场景](evidence/gazebo-scene.png) |

![A* 路线：绿点是起点，红点是终点，蓝线是绕行路线](evidence/astar-route.png)

算法对照使用同一张 `v2` 地图、同一起终点、同一合成禁行区和约 0.25 m 的障碍安全区；84.9% 是该场景中**搜索展开数量**的减少，不是运行时间的提速。路径跟踪时没有放实体箱子，弯路是 A* 根据合成禁行区事先算出的，不是在线重规划。终端截图为实测输出节选。

另有一组 **Nav2 原生仿真导航**实验：无箱 4/4 到达，平均 6.70 秒；放箱 3/3 到达，平均 17.75 秒。探索与回起点日志不纳入统计。见[原始导航日志](results/nav_results.csv)。这组数据不用于评价 A*，也不代表实车表现。

## 快速复现

**先跑算法（不用启动 ROS）：**在 Ubuntu 24.04 终端进入本文件夹；Windows 上如果沿用交付位置，输入 `cd /mnt/c/xiangmu/ros2-nav2-astar-portfolio`。若尚未安装 Python 依赖，先执行 `sudo apt install python3-pil python3-yaml`，然后运行：

```bash
python3 astar_plan.py
python3 compare_planners.py
```

新生成的路线图和坐标在 `runs/`，不会覆盖 `evidence/` 和 `results/` 中的原始材料。

**再跑仿真：**环境为 ROS 2 Jazzy、Nav2 和 TurtleBot3 Gazebo 仿真。若已安装这些包，不用重装；新环境需先添加 ROS 2 软件源，再安装 `ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim`。在项目目录的第一个 Ubuntu 终端运行：

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False map:="$PWD/maps/indoor_map_v2.yaml"
```

在 RViz 用 **2D Pose Estimate** 在地图上标出小车刚出生的实际位置与朝向，对齐激光点与地图；这一步**不是**把车放到起点 A。等 `Localization` 和 `Navigation` 都显示 `active` 后，在第二个 Ubuntu 终端进入同一项目目录，顺次运行：

```bash
source /opt/ros/jazzy/setup.bash
python3 send_goal.py 1.8214 -0.1311 --scene reset
# 等到显示 SUCCEEDED 且小车停稳后，再运行：
python3 follow_astar.py
```

`send_goal.py` 先用 Nav2 自带导航把车开到 A；`follow_astar.py` 才发送 Python 算出的完整路径。复现此轮时不放实体箱子。

## JetAcker 实车联调（Python 版）

`astar_plan_real.py` 和 `astar_plan_long.py` 将离线 A* 用于 JetAcker 的实车地图，输出路径图和 CSV。长路线离线约 4.5 m、91 个栅格点；另有约 0.6 m 的短直线路径做过 Nav2 `FollowPath` 实车联调。短线联调不等于精确到达，长距离带转弯尚未完成稳定实车验证。下面的 C++ 节点与这组实车记录相互独立。

## C++ ROS 2 A* 规划节点

[`astar_grid_planner`](ros2/astar_grid_planner) 把离线脚本的搜索流程封装为独立的 ROS 2 节点。节点用四邻接 A* 和曼哈顿启发式，收到目标后按需计算栅格路径。已在 ROS 2 Jazzy 编译并通过合成地图的接口测试；尚未在 JetAcker 的 Humble 环境验证。

| 接口 | 用途 |
| --- | --- |
| `/map` (`nav_msgs/OccupancyGrid`) | 读取静态占据栅格，也支持带平面旋转的地图原点 |
| TF（地图坐标系到 `base_footprint`） | 读取当前起点，底盘坐标系可用 `base_frame` 指定 |
| `/astar/goal` (`geometry_msgs/PoseStamped`) | 接收地图坐标系下的目标位置 |
| `/astar/path` (`nav_msgs/Path`) | 发布栅格中心路径供 RViz 查看，同时在终端打印路径长度、展开格数和搜索耗时 |

未知格、占据格和越界都不通行；启动参数 `occupied_threshold` 默认 `1`（只走已知空闲格），`clearance_m` 默认 `0.25`（按栅格中心距离检查）。地图更新会使上一条路径失效。它不计算最小转弯半径，不匹配目标车头朝向，不避让动态障碍，**不调用 Nav2 动作或发布运动指令**。不要直接把折线作为阿克曼底盘的可执行轨迹。

在已安装 ROS 2、`colcon` 的 Ubuntu 终端编译。下面假设项目已经复制到 `~/ros2-nav2-astar-portfolio`；在 WSL 中也可使用 `/mnt/c/xiangmu/ros2-nav2-astar-portfolio/ros2` 作为 `--base-paths`：

```bash
source /opt/ros/jazzy/setup.bash    # JetAcker 的 Humble 环境改为 humble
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
