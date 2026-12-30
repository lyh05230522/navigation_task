# 停发 TF 清单（任务二）

## 停发的变换

| parent | child | 类型 | 停发方式 | 依据 |
| --- | --- | --- | --- | --- |
| `gimbal_pitch` | `front_industrial_camera` | static | 注释 `industrial_camera` 的 `xmacro_block` | Nav2 的定位、代价地图、规划器、控制器均不查询该相机坐标系 |
| `front_industrial_camera` | `front_industrial_camera_optical_frame` | static | 同上 | 相机的光学坐标系，Nav2 不查询 |

修改前/后的模型快照：

- `simulation_robot.before.sdf.xmacro`（相机 xmacro_block 启用）
- `simulation_robot.after.sdf.xmacro`（相机 xmacro_block 已注释）
- 模型补丁：`stop_camera_tf.patch`

## 修改前后 TF 树

- `before.txt`：26 条边
- `after.txt`：24 条边
- `diff before.txt after.txt` 只删除了下面两条边，与停发清单严格一致：

```text
front_industrial_camera -> front_industrial_camera_optical_frame static
gimbal_pitch -> front_industrial_camera static
```

## 导航实际查询的变换（已在 before 树中标出）

修改前 TF 树中实际被导航查询的边已在 `before_marked.txt` 中用 `[QUERIED]` 标出，其余为 `[NOT_QUERIED]`。查询链为：

- `map -> odom`（small_gicp/initialpose）
- `odom -> base_footprint`（sensor_scan_generation，定位输出）
- `base_footprint -> chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw`（robot_state_publisher；Nav2 的 robot_base_frame 为 `gimbal_yaw`）
- `chassis -> front_mid360`（Point-LIO / loam_interface / sensor_scan_generation 的 lidar_frame）

未查询的边包括：两条相机边、`chassis -> front_rplidar_a2`、armor/light_indicator/speed_monitor/wheels、`gimbal_yaw -> gimbal_pitch`、`gimbal_yaw -> gimbal_yaw_fake`（fake_vel_transform 发布，但导航使用 `gimbal_yaw`，不查询该 fake 系）。

## 导航实际查询的坐标系

| 模块 | 使用的坐标系 / 话题 |
| --- | --- |
| Point-LIO（定位里程计） | 雷达 `front_mid360`、IMU `front_mid360`、输出 `cloud_registered` / `aft_mapped_to_init` |
| loam_interface | `front_mid360` → `odom`，输出 `registered_scan`、`lidar_odometry` |
| sensor_scan_generation | `odom` → `base_footprint`，`robot_base_frame = gimbal_yaw`，输出 `odometry` |
| small_gicp（手动初始化） | `map`、`odom`、`base_footprint`、`robot_base_frame = gimbal_yaw`、`lidar_frame = front_mid360` |
| 局部代价地图 | 全局系 `odom`，机器人系 `gimbal_yaw`，障碍来源 `terrain_map` / `front_mid360` |
| 全局代价地图 | 全局系 `map`，机器人系 `gimbal_yaw` |
| 规划器（NavFn） | 全局代价地图 `map`，机器人系 `gimbal_yaw` |
| 控制器（OmniPidPursuit） | 局部代价地图 `odom`，`odom_topic = odometry`，机器人系 `gimbal_yaw` |
| 路点跟随（waypoint_follower） | 目标系 `map`，机器人系 `gimbal_yaw` |

相机链 `gimbal_pitch → front_industrial_camera → front_industrial_camera_optical_frame` 不在上述任何查询链中。它在任务一（修改前）存在，停发后任务二用同一目标点再次导航成功，说明它对导航是“非核心”的。

## 为什么选择相机 TF

1. Nav2 的障碍物来源是 `front_mid360` / `terrain_map`，不是工业相机。
2. 任务一与任务二的导航模块只用 `map`、`odom`、`base_footprint`、`gimbal_yaw`、`front_mid360`。
3. 工业相机属于视觉任务（装甲板识别、手眼标定），与导航链路解耦。
4. 停发相机链后，`map → odom → base_footprint → chassis → gimbal_yaw` 以及 `front_mid360` 链完整，任务二再次到达同一目标点。
