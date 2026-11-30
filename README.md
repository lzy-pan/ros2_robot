# 餐厅送餐机器人：SLAM 建图与动态避障仿真

基于 **ROS 2 Humble + Gazebo Classic 11** 的餐厅送餐机器人仿真平台。包含自建两轮差速底盘、餐厅场景与动态行人、`slam_toolbox` 建图、Nav2 导航（AMCL + NavFn(A\*) + DWB），以及一套 L9 正交参数对比实验脚本。

## 功能特性

- **差速底盘**：SolidWorks 模型转 URDF，完成 ROS 1 → ROS 2 迁移；2D 激光（360 线 / 10 m）与 IMU
- **餐厅场景**：约 8 m × 10 m，含桌椅、吧台与 1.0–1.5 m 通道
- **动态行人**：3 名行人按固定路线往返；遇机器人时 1.5 m 内减速、0.85 m 停步（可配置）
- **建图**：`slam_toolbox` online_async，静态清场建图并保存
- **导航**：Nav2 全栈，局部避障为 6 × 6 m 滚动窗口 + DWB（DWA 类）规划器
- **实验**：Taguchi L9(3⁴) 正交表，9 组 × 5 次 × 3 类任务，自动采集成功率 / 最小安全距离 / 耗时 / 定位误差 / RTF

## 环境要求

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11（`gazebo_ros`）

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-nav2-bringup \
                 ros-humble-slam-toolbox ros-humble-robot-localization \
                 ros-humble-teleop-twist-keyboard ros-humble-rviz2
```

## 目录结构

```
ros2_robot/
├── diff_chassis/          # 底盘：URDF、网格、launch（sim / display / ekf）、config
├── restaurant_sim/        # 餐厅 world、行人模型与控制器、场景/任务配置
├── diff_chassis_nav/      # slam_toolbox 与 Nav2 配置、地图、slam/nav launch、baseline 脚本
├── experiments/           # L9 实验脚本：params / metrics / run_experiment
├── docs/                  # 任务规划书
└── README.md
```

## 编译

```bash
cd ~/ros2_robot
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 使用

### 1. 只看模型

```bash
ros2 launch diff_chassis display.launch.py
```

### 2. 建图（slam_toolbox）

```bash
ros2 launch diff_chassis_nav slam.launch.py use_rviz:=true
```

另开终端用键盘驾驶，走遍各通道：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

地图满意后在 RViz 的 `SlamToolboxPlugin` 里 Save Map，或用：

```bash
ros2 run nav2_map_server map_saver_cli -f $(ros2 pkg prefix diff_chassis_nav)/share/diff_chassis_nav/maps/restaurant
```

### 3. 导航（静态场景）

```bash
ros2 launch diff_chassis_nav nav.launch.py
```

发送目标（`map` 系）：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.2, y: 3.0}, orientation: {w: 1.0}}}}"
```

### 4. 导航（动态行人，阶段五场景）

```bash
ros2 launch diff_chassis_nav nav.launch.py enable_pedestrians:=true
```

- 行人礼让阈值在 `restaurant_sim/config/scenarios.yaml` 的 `pedestrian_yield` 下调整；
- 运行时也可 `ros2 param set /pedestrian_controller yield_stop_dist 0.9`。

### 5. 实验复现

需先启动第 4 步的仿真与 Nav2（不要关闭），再另开终端：

```bash
python3 experiments/run_experiment.py --all --repeats 5 --task straight_channel \
        --output experiments/results/l9_straight.csv
```

| 参数 | 说明 |
|---|---|
| `--all` / `--combo N` | 跑全部 9 组 L9，或只跑第 N 组 |
| `--repeats` | 每组合重复次数（默认 5） |
| `--task` | `straight_channel` / `corner` / `narrow_passage` |
| `--seed-base` | 行人随机化种子基数（可复现） |

采集指标：导航成功率、最小行人距离、任务耗时、定位误差（对比 Gazebo 真值）、重规划/振荡次数、RTF。

## 关键参数

| 项 | 取值 | 位置 |
|---|---|---|
| 机器人足印 | 0.44 × 0.4678 m | `nav2_params.yaml` |
| 最大线速度 | 0.3 m/s | `nav2_params.yaml`（DWB + velocity_smoother） |
| 膨胀半径 / 代价缩放 | 0.35 m / 3.0 | `nav2_params.yaml` |
| 局部代价地图 | 6 × 6 m | `nav2_params.yaml` |
| DWB `sim_time` / `BaseObstacle.scale` | 2.5 s / 0.10 | `nav2_params.yaml` |
| 行人礼让 | 1.5 m 减速 / 0.85 m 停步 | `scenarios.yaml` |
| map ↔ world 偏移 | world = map + (0, −3.0) | `experiments/params.py` |

## 已知局限

- 行人为圆柱 + 运动学刚体，无步态与真实接触动力学，礼让行为是脚本化规则；
- 仅一套餐厅布局，长直对称走廊下 AMCL 沿走廊有约 1.2 m 纵向漂移；
- L9 正交表只能估计主效应，每组 5 次不做显著性检验，结论为工程趋势；
- 碰撞用距离阈值判定（足迹与行人中心 < 0.44 m），未做物理接触仿真；
- 未做实车动力学标定。

## 文档

- [任务规划书](docs/任务规划书.md)：课题背景、指标定义、阶段任务、实验设计与系统局限
