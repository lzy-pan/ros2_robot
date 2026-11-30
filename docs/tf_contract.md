# 话题 / TF 契约清单（阶段一任务 4）

> 本清单由 URDF 实际关节定义与 Gazebo 实测验证得出，作为后续 slam_toolbox / Nav2
> 接入的唯一契约来源。任何改动需同步更新本文件。

## 1. TF 树（REP-105）

```
map ──(AMCL，阶段四)──> odom ──(EKF)──> base_footprint ──(RSP 固定)──> base_link
                                                                          │
                     ┌────────────────────────────────────────────────────┼──────┐
                     │                                                    │      │
                left_wheel_link   right_wheel_link                  lidar_link  imu_link
                (连续, axis y)     (连续, axis y)                    (固定)      (固定)
```

| 帧变换 | 类型 | 发布者 | 频率 | 平移 / 旋转 |
|---|---|---|---|---|
| `odom → base_footprint` | 动态 | `ekf_filter_node` | 30 Hz | 由 `/odom` + `/imu` 融合 |
| `base_footprint → base_link` | 固定 | `robot_state_publisher` | — | `(0, 0, 0.063)` |
| `base_link → imu_link` | 固定 | `robot_state_publisher` | — | `(0, 0, 0.06025)` |
| `base_link → lidar_link` | 固定 | `robot_state_publisher` | — | `(0.18861, 0.010699, 0.27193)` |
| `base_link → left_wheel_link` | 连续 | `robot_state_publisher` | — | axis `y`，轮中心 `y=+0.2111` |
| `base_link → right_wheel_link` | 连续 | `robot_state_publisher` | — | axis `y`，轮中心 `y=-0.2111` |

关键约定：

- `base_link` 为底盘几何原点，`base_footprint` 为其在地面的投影（z 低 0.063 m）。
- 轮径 0.126 m、轮距 0.42164 m，`base_footprint` 位于轮轴中心正下方。
- `map → odom` 当前**不存在**（阶段四由 AMCL 发布），建图/导航时若报该 TF 缺失属预期。
- 差速插件已设 `publish_odom_tf=false`，`odom → base_footprint` 由 EKF 独占，禁止第二个节点重复发布。

## 2. 话题契约

| 话题 | 类型 | 方向 | 节点 | 频率 | 备注 |
|---|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | 发布 | `gazebo` | 100 Hz | `publish_rate` 已提至 100 |
| `/scan` | `sensor_msgs/LaserScan` | 发布 | `lidar_controller` | 10 Hz | 360 点，10 m |
| `/imu` | `sensor_msgs/Imu` | 发布 | `imu_plugin` | 100 Hz | `frame_id=imu_link`，协方差暂为 0 |
| `/odom` | `nav_msgs/Odometry` | 发布 | `diff_drive` | 50 Hz | 轮式里程计 |
| `/odometry/filtered` | `nav_msgs/Odometry` | 发布 | `ekf_filter_node` | 30 Hz | EKF 输出 |
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | `diff_drive` | — | 速度指令 |
| `/joint_states` | `sensor_msgs/JointState` | 发布 | `diff_drive` + `robot_state_publisher` | 50 Hz | 轮关节状态 |
| `/tf` `/tf_static` | `tf2_msgs/TFMessage` | 发布 | `robot_state_publisher` + `ekf_filter_node` | — | 见上表 |

## 3. 坐标与单位约定

- 坐标系遵循 REP-103 / REP-105：x 前、y 左、z 上，单位 SI。
- 所有含时间的节点以 `/clock`（仿真时间）为基准，`use_sim_time=true`。
- 2D 平面假设：`two_d_mode=true`，z / roll / pitch 锁死；地图与导航均按 2D 处理。
