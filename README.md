# 仿真导航任务（SMBU rmuc_2025）

> **提交人：周媛（学号：2607260147）**
>
> 说明：由于当前网络无法访问 GitHub，本仓库暂使用同学的 GitHub 账号代为上传；本仓库内容与提交作者均为本人（周媛），未改动同学账号中的其他仓库或资料。

本仓库完成 `git-alphabet/tasks` 的 `navigation/navigation.md` 三项任务：任务一单点导航、任务二停发非核心 TF、任务三路点导航。任务脚本与配置结构参考 `dyy7968/navigation`，并针对当前环境更新后的 SMBU 仿真 fork（`rmu_gazebo_simulator` / `gz2livox` / `imu_leveler`）做了适配。

## 1. 环境与版本

| 项目 | 值 |
| --- | --- |
| OS | Ubuntu 22.04.5 LTS (jammy) |
| ROS 2 | Humble（`ros-humble-ros-base 0.10.0-1jammy`） |
| Nav2 | `ros-humble-navigation2 1.1.20-1jammy`、`ros-humble-nav2-bringup 1.1.20-1jammy` |
| 仿真 | Ignition Gazebo Fortress 6.18.0；`ros-humble-ros-gz-bridge 0.244.27-1jammy` |
| 虚拟机 | VMware Workstation，2 vCPU / 3.8 GB，无 GPU，headless 软件渲染 |
| 工作区 | `~/ros2_ws`（`colcon build --symlink-install`） |
| 本仓库 | `~/navigation_task` |

上游仓库/提交：

- `rmu-gazebo-simulator`：`6cbda38`（SMBU `rmu_gazebo_simulator` 的本地 fork）
- `pb2025_sentry_nav`：`0db550c`（gitee `dlmu-cone/pb2025_sentry_nav`）
- `pb2025_robot_description`：`9afbce3`
- `rmoss_core`：`8209ec5`
- `rmoss_gazebo`：`7443ff0`
- 实际使用的子模块提交：`livox_ros_driver2@ded97ce`、`pb_omni_pid_pursuit_controller@c8ec049`、`pb_teleop_twist_joy@a165c90`、`point_lio@e85e795`、`small_gicp_relocalization@c673d0d`、`terrain_analysis@24ed97b`

## 2. 相对上游的改动

### 2.1 新增内容

- `config/task_config.yaml`：地图、出生位姿、初始定位先验、坐标系、容差、超时、任务一目标、任务三路点和 TF 停发清单。
- 任务脚本：`send_goal.py`、`follow_waypoints.py`、`export_tf.py`、`wait_for_localization.py`、`seed_initial_pose.py`、`diagnose_topics.py`、`check_map_goal.py`、`tf_utils.py`。
- 会话脚本：`run_task1_session.sh`、`run_task2_after_tf.sh`、`run_task3_session.sh`、`start_sim.sh`、`start_nav.sh`、`stop_stack.sh`。
- 记录与 TF 资料：`records/*.json`、`tf/before.txt`、`tf/after.txt`、`tf/before_marked.txt`、`tf/stop_list.md`、`tf/stop_camera_tf.patch`、模型快照。

### 2.2 仿真适配

- `rmu_gazebo_simulator/resource/worlds/rmuc_2025_world.sdf`：新增 `physics`（`max_step_size=0.004`，`real_time_update_rate=250`）；移除仅用于 GUI 的 `SceneBroadcaster`。
- `launch/gazebo.launch.py`：headless 使用 `-r -v 3 -s --render-engine ogre`（本机 ogre2/EGL headless 会段错误）。
- `launch/bringup_sim.launch.py`：关闭 `referee_system`、`bt_sim_source`、`target_source`/decoy 等与导航无关的节点；保留 gazebo、spawn、`gimbal_vel_relay`、`gz2livox`、`imu_leveler`。
- `resource/xmacro/simulation_robot.sdf.xmacro`：livox `5 Hz / 375`、rplidar `5 Hz / 200`、camera `5 Hz / 320×240`；任务一保留相机 `xmacro_block`（相机 TF 存在），任务二/三注释该块（相机 TF 停发）。
- `resource/models/industrial_camera/model.sdf.xmacro`、`resource/models/rplidar_a2/model.sdf.xmacro`：去掉渲染 `<sensor>` 元素，保留 link/joint/TF（降低无 GPU 虚拟机负载）；因此任务一“相机启用”指相机 link/TF 存在，而不是相机图像采集。
- 任务一/二的 TF 快照见 `tf/simulation_robot.before.sdf.xmacro` / `tf/simulation_robot.after.sdf.xmacro`。

### 2.3 导航适配

- `nav2_params.yaml`：
  - `namespace` 为空（新仿真 fork 发布顶层话题与 `/tf`），`robot_base_frame = gimbal_yaw`（不使用 fake 自旋系），`fake_vel_transform.spin_speed = 0.0`，`output_cmd_vel_topic = cmd_vel_base`，由 `gimbal_vel_relay` 转到 `cmd_vel`。
  - Point-LIO：`lid_topic = livox/lidar`（CustomMsg）、`lidar_type = 1`、`scan_line = 32`、`timestamp_unit = 2`、`gravity = [0, 0, -9.81]`、`extrinsic_T = [0,0,0]`、`filter_size_surf/map = 0.2`、`scan_bodyframe_pub_en = True`。
  - `general_goal_checker`：`xy_goal_tolerance = 0.15`、`yaw_goal_tolerance = 0.35`；`progress_checker`：`required_movement_radius = 0.15`、`movement_time_allowance = 20.0`；`FollowPath.v_linear_max = 0.5`、`min_approach_linear_velocity = 0.15`；`waypoint_follower.stop_on_failure = true`、`waypoint_pause_duration = 1000` ms。
  - BT/代价地图慢虚拟机适配：`bt_loop_duration = 50`、`default_server_timeout = 5000`、`wait_for_service_timeout = 15000`；局部/全局代价地图及控制器 `transform_tolerance = 1.0`；局部代价地图更新/发布 `5/2 Hz`，全局 `2/1 Hz`。
- `loam_interface`：新增 `transform_to_odom` 参数（默认 true），仿真置 false；关闭 base←lidar 的 30° 安装外参合成，并直接把 LIO 点云重标为 `odom`。
- `sensor_scan_generation`：新增 `force_level` 参数（默认 false），仿真置 true；将 `odom→base_footprint` / `odom→gimbal_yaw` 的 roll/pitch 投影为 0、z 置 0。
- `small_gicp_relocalization`：新增 `align_prior_to_odom`、`gicp_enable`、`register_period_ms` 参数；仿真置 `align_prior_to_odom=false`、`gicp_enable=false`、`register_period_ms=2000`、`max_dist_sq=3.0`、`num_threads=2`。即采用配套上游栈支持的**手动定位模式**：`/initialpose` 收到 `map (0,0,0)` 后直接建立 `map→odom`；关闭持续 GICP 是因为本机点云较稀/性能受限时 GICP 不收敛。
- `ign_sim_pointcloud_tool` 在导航 launch 中停用（Point-LIO 直接消费 `livox/lidar` CustomMsg）。

完整补丁：`config/upstream_changes.patch`（从 `~/ros2_ws/src` 执行 `patch -p1`）。补丁包含 `pb2025_sentry_nav`、`small_gicp_relocalization` 和 `rmu-gazebo-simulator` 三个仓库的改动；`pb2025_sentry_nav` 的子模块指针更新（`livox_ros_driver2`、`point_lio` 等）不在补丁内，按上面的实际提交即可。

### 2.4 与参考仓库 `dyy7968/navigation` 的差异

| 项 | 参考仓库 | 本环境 |
| --- | --- | --- |
| namespace | `red_standard_robot1` | 空（顶层话题/TF） |
| 导航机器人系 | `gimbal_yaw_fake` | `gimbal_yaw`（关闭 fake 自旋） |
| 点云链路 | `ign_sim_pointcloud_tool` → `velodyne_points` | `gz2livox` → `/livox/lidar` CustomMsg |
| 单点超时 | 60 s | **600 s**（2 vCPU/无 GPU 虚拟机实时率约 0.05–0.2） |
| 初始定位 | small_gicp 自动/持续 GICP | small_gicp 手动 `initialpose` 模式 |
| 相机 | 任务一启用、任务二注释 | 任务一保留相机 link/TF（sensor 去掉降负载），任务二注释 xmacro_block |
| 地图/目标/路点/容差 | rmuc_2025、(5,0)、(1.5,0)→(5,0)→(5,-2)→(2,-2)、0.15/0.35 | 相同 |

## 3. 启动命令

先应用补丁并重编译受影响包（只需一次）：

```bash
cd ~/ros2_ws/src
patch -p1 < ~/navigation_task/config/upstream_changes.patch
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select loam_interface sensor_scan_generation small_gicp_relocalization fake_vel_transform pb2025_nav_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

在同一个终端会话启动（DDS 通信要求同一会话或同一域）：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1

# 1) 仿真（headless；本仓库默认模型为任务二/三的“相机已停发”状态）
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py world:=rmuc_2025 headless:=True &

# 2) 导航栈
ros2 launch pb2025_nav_bringup rm_sentry_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False &

# 3) 初始位姿（map 原点、yaw=0）与等待定位
python3 ~/navigation_task/scripts/seed_initial_pose.py
python3 ~/navigation_task/scripts/wait_for_localization.py --timeout 180
```

> 任务一使用“修改前”模型：开始前把 `tf/simulation_robot.before.sdf.xmacro` 复制到 `~/ros2_ws/src/rmu-gazebo-simulator/rmu_gazebo_simulator/resource/xmacro/simulation_robot.sdf.xmacro`。任务二/三使用 `tf/simulation_robot.after.sdf.xmacro`。工作区需为 `--symlink-install`，否则复制到 src 后还需重编译/复制到 install。

## 4. 三项任务运行命令

任务一（目标 `map (5.0, 0.0, yaw 0.0)`）：

```bash
python3 ~/navigation_task/scripts/send_goal.py \
  --x 5.0 --y 0.0 --yaw 0.0 --timeout 600.0 \
  --output ~/navigation_task/records/task1_run1.json
```

任务二（相机 TF 停发后，用同一目标点）：

```bash
python3 ~/navigation_task/scripts/send_goal.py \
  --x 5.0 --y 0.0 --yaw 0.0 --timeout 600.0 \
  --output ~/navigation_task/records/task2_run1.json
```

任务三（4 个路点，按顺序）：

```bash
python3 ~/navigation_task/scripts/follow_waypoints.py \
  --timeout 600.0 \
  --waypoints 1.5 0.0 0.0 5.0 0.0 0.0 5.0 -2.0 0.0 2.0 -2.0 0.0 \
  --output ~/navigation_task/records/task3_run1.json
```

一键会话脚本（会先 `stop_stack.sh`、切换对应模型、启动仿真/导航、注入初始位姿并执行）：

```bash
bash ~/navigation_task/scripts/run_task1_session.sh   # 任务一（before 模型）
bash ~/navigation_task/scripts/run_task2_after_tf.sh  # 任务二（after 模型）
bash ~/navigation_task/scripts/run_task3_session.sh   # 任务三（after 模型）
```

> `seed_initial_pose.py` 是本环境必需的：`small_gicp` 采用手动定位模式，`/initialpose` 把 `map→odom` 设为 map 原点（配置中的 `localization_init_pose: [0,0,0,0,0,0]`）。

## 5. 配置原文

`config/task_config.yaml`：

```yaml
simulation:
  world: rmuc_2025
  map_yaml: rmuc_2025.yaml
  map_resolution: 0.05
  map_origin: [-3.58, -9.44, 0.0]
  occupied_thresh: 0.65
  free_thresh: 0.25
  spawn_pose:
    x: 3.4
    y: 9.5
    z: 0.2
    yaw: 0.0
  localization_init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

namespace: ""

frames:
  goal_frame: map
  robot_base_frame: gimbal_yaw
  odom_frame: odom
  lidar_frame: front_mid360

tolerance:
  xy_goal_tolerance_m: 0.15
  yaw_goal_tolerance_rad: 0.35

timeout:
  single_goal_timeout_s: 600.0

task1:
  goal: {x: 5.0, y: 0.0, yaw: 0.0}

task3:
  waypoint_pause_ms: 1000
  stop_on_failure: true
  waypoints:
    - {x: 1.5, y: 0.0, yaw: 0.0}
    - {x: 5.0, y: 0.0, yaw: 0.0}
    - {x: 5.0, y: -2.0, yaw: 0.0}
    - {x: 2.0, y: -2.0, yaw: 0.0}

tf_pruning:
  stopped_transforms:
    - {parent: gimbal_pitch, child: front_industrial_camera}
    - {parent: front_industrial_camera, child: front_industrial_camera_optical_frame}
  reason: "Nav2 只使用 front_mid360 作为障碍物/定位传感器，不使用 industrial_camera"
```

## 6. 任务一运行记录

`records/task1_run1.json`：

```json
{
  "target_xyyaw": [5.0, 0.0, 0.0],
  "goal_frame": "map",
  "measured_frame": "gimbal_yaw",
  "stop_pose": [4.88090809028881, -0.024583787048726685, 0.0009691959024507738],
  "position_error_m": 0.1216,
  "yaw_error_rad": 0.001,
  "elapsed_s": 200.709,
  "result": "SUCCEEDED"
}
```

目标点位于 `rmuc_2025.pgm` 的自由区域（目标像素值 254）；按 0.05 m 栅格计算，距最近占据单元约 1.08 m（机器人半径 0.2 m），满足“原仿真地图内空旷区域、与障碍物留出距离”的要求。复核：`python3 scripts/check_map_goal.py`（默认参数输出值 254、最近占据约 1.075 m）。

## 7. 任务二 TF 树与停发清单

- 修改前：`tf/before.txt`（26 条边，含两条相机边）
- 修改后：`tf/after.txt`（24 条边）
- 差异：`diff tf/before.txt tf/after.txt` 只删除下面两条边：
  - `gimbal_pitch -> front_industrial_camera static`
  - `front_industrial_camera -> front_industrial_camera_optical_frame static`
- 已标出导航实际查询的变换：`tf/before_marked.txt`（`[QUERIED]` / `[NOT_QUERIED]`；查询链与各模块使用的坐标系见 `tf/stop_list.md`）
- 停发清单与依据：`tf/stop_list.md`
- 模型改动：`tf/stop_camera_tf.patch`、`tf/simulation_robot.before.sdf.xmacro`、`tf/simulation_robot.after.sdf.xmacro`

`records/task2_run1.json`：

```json
{
  "target_xyyaw": [5.0, 0.0, 0.0],
  "goal_frame": "map",
  "measured_frame": "gimbal_yaw",
  "stop_pose": [4.878022520246948, -0.024999605851884765, 0.0008811207057869036],
  "position_error_m": 0.1245,
  "yaw_error_rad": 0.0009,
  "elapsed_s": 138.181,
  "result": "SUCCEEDED"
}
```

## 8. 任务三运行记录

`records/task3_run1.json`：`route_result = COMPLETED`，`failure_index = null`，总耗时 497.148 s，4/4 路点 `SUCCEEDED`：

| 序号 | 目标 (map, x/y/yaw) | 位置误差 (m) | 朝向误差 (rad) | 耗时 (s) | 结果 |
| --- | --- | --- | --- | --- | --- |
| 0 | (1.5, 0.0, 0.0) | 0.0729 | 0.0011 | 118.832 | SUCCEEDED |
| 1 | (5.0, 0.0, 0.0) | 0.0564 | 0.0011 | 77.217 | SUCCEEDED |
| 2 | (5.0, -2.0, 0.0) | 0.1420 | 0.0006 | 148.999 | SUCCEEDED |
| 3 | (2.0, -2.0, 0.0) | 0.1444 | 0.0006 | 152.097 | SUCCEEDED |

任务三使用上游 Nav2 `waypoint_follower` 的 `/follow_waypoints` action；路线第一个路点靠近 map 起点，途中在 `(5,0)→(5,-2)→(2,-2)` 转弯。`stop_on_failure=true`；若某点失败/超时，客户端取消目标并向 `/cmd_vel` 发布零速度，记录 `route_result=PARTIAL` 与 `failure_index`，机器人在失败位置停止。

**失败路径（代码已实现，本次主记录未触发）**：`follow_waypoints.py` 在某个路点超时或 `FollowWaypoints` 返回失败时，取消目标、向 `/cmd_vel` 发布零速度，并把该点记为 `TIMEOUT`/`FAILED`，记录其 `stop_pose`、`position_error_m`、`yaw_error_rad`、`elapsed_s`，整条路线标记 `route_result=PARTIAL`、`failure_index=<该点索引>`。本次 4/4 成功，主记录为 `COMPLETED`。

## 9. 样例输入与预期输出

| 任务 | 样例输入 | 预期输出 |
| --- | --- | --- |
| 任务一 | `send_goal (5.0, 0.0, 0.0)`，timeout 600 | `SUCCEEDED`；位置误差 ≤0.15 m、朝向误差 ≤0.35 rad、耗时 ≤600 s |
| 任务二 | 停发相机 TF 后，同一 `(5.0, 0.0, 0.0)` | TF 前后树只差两条相机边；`SUCCEEDED`，容差同任务一 |
| 任务三 | `1.5 0 0 5 0 0 5 -2 0 2 -2 0`，timeout 600 | `route_result=COMPLETED`，4/4 `SUCCEEDED`；各点误差/耗时写入 JSON；失败时 `PARTIAL` + `failure_index` |

## 10. 验收核对

- 任务一：动作结果 `SUCCEEDED`；停止位置误差 0.1216 m ≤ 0.15 m，朝向误差 0.001 rad ≤ 0.35 rad；耗时 200.709 s ≤ 600 s；目标点在自由区域（`rmuc_2025.pgm` 值 254，距最近占据单元约 1.08 m）。
- 任务二：修改后 TF 树与停发清单一致（只少两条相机边）；再次到达同一目标点，误差 0.1245 m / 0.0009 rad ≤ 0.15 / 0.35；TF 查询链已在 `tf/before_marked.txt` 标出；停发依据见 `tf/stop_list.md`。
- 任务三：使用 SMBU 上游 Nav2 路点导航，按顺序 4/4 成功；逐点误差均在 0.15 m 内（最大 0.1444 m）；总耗时 497.148 s；`stop_on_failure` 与失败记录逻辑已实现。
- 三项任务统一使用：`map` 目标系、`gimbal_yaw` 机器人测量系、0.15 m / 0.35 rad、600 s 单点超时。

## 11. 说明与限制

1. 本机是 2 vCPU / 无 GPU 的 VMware 虚拟机，仿真实时率约 0.05–0.2；为保证可复现，单点超时从参考仓库的 60 s 调为 600 s，并降低了传感器/代价地图频率、关闭了 headless 不需要的节点。容差 0.15 m / 0.35 rad、目标点、路点保持不变。
2. `small_gicp` 采用手动定位模式（`gicp_enable=false`），通过 `seed_initial_pose.py` 注入 `map (0,0,0)`；持续 GICP 在本机稀疏点云/性能条件下不收敛。配套上游栈同样提供该模式。
3. 记录中的 `stop_pose` 由 `/tf` 的 `map→gimbal_yaw` 在动作返回时测量；实际底盘控制会带来 cm 级波动（任务三第 2、3 点接近 0.15 m 边界）。
4. 参考仓库 `dyy7968/navigation` 使用 `red_standard_robot1`/`gimbal_yaw_fake`/60 s/`ign_sim_pointcloud_tool`；当前仿真 fork 的接口与参考环境不同，因此本仓库采用顶层话题、`gimbal_yaw`、无 fake 自旋、`gz2livox` CustomMsg 和 600 s 超时。二者在“地图、目标、路点、容差、停发相机 TF、任务脚本结构”上一致。
5. 相机/二维雷达的渲染 `<sensor>` 已移除（保留 link/TF），以减少无 GPU 虚拟机负载；任务二的“停发 TF”通过注释相机 `xmacro_block` 实现，模型补丁与快照均在 `tf/`。
