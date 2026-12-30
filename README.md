# 餐厅送餐机器人：SLAM 建图与动态避障仿真

基于 **ROS 2 Humble + Gazebo Classic 11** 的餐厅送餐机器人仿真平台。包含自建两轮差速底盘、餐厅场景与动态行人、`slam_toolbox` 建图、Nav2 导航（AMCL + NavFn(A\*) + DWB），以及两层实验：L9 基线参数标定（用于冻结对照底配）与 **D0–D4 行为决策层阶梯消融实验**（论文主体）。

## 功能特性

- **差速底盘**：SolidWorks 模型转 URDF，完成 ROS 1 → ROS 2 迁移；2D 激光（360 线 / 10 m）与 IMU
- **餐厅场景**：约 9.4 m × 10 m，含桌椅、吧台与 1.65–2.5 m 通道
- **动态行人**：3 名行人按固定路线平行往返，速度 0.25 m/s（低于机器人 0.3 m/s），主通道 1 人、桌-吧台走廊 2 人，与本车道横向错开 0.95–1.5 m；礼让默认关闭（可配置）；另有横穿、对向两类冲突场景
- **建图**：`slam_toolbox` online_async，静态清场建图并保存
- **导航**：Nav2 全栈，局部避障为 6 × 6 m 滚动窗口 + DWB（DWA 类）规划器
- **行为决策层**：独立 Python 监督节点，四档决策（减速 / 停等 / 绕行 / 脱困），可逐档开关做消融；感知用激光聚类 + 曲线拟合识别行人
- **实验**：Taguchi L9(3⁴) 正交表做基线参数标定；D0–D4 阶梯消融分冲突类型统计成功率 / 最小安全间距 / 耗时 / 决策触发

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
├── experiments/           # 实验脚本：L9 标定（run_l9）、决策层（decision_supervisor）、阶梯消融（run_decision）、指标（metrics）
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

### 4.1 切换局部规划器（DWB / MPPI）

```bash
ros2 launch diff_chassis_nav nav.launch.py local_planner:=mppi   # MPPI（默认 dwb）
```

MPPI 配置在 `config/mppi_overrides.yaml`，启动时会深度合并进 `nav2_params.yaml`
（`FollowPath` 整体替换，其他节点不变），合并结果写到 `/tmp/nav2_params_mppi_merged.yaml` 便于核对。
注意 MPPI 没有 `sim_time` / `BaseObstacle.scale` 参数，阶段五的 `t_fwd`、`w_obs` 因子需按
`time_steps × model_dt`、`CostCritic.cost_weight` 重新映射后再用于实验。

### 4.2 自定义 TTC critic（迎面行人提前让行）

`diff_chassis_nav/src/ttc_critic.cpp` 是一个 DWB 评分插件，已默认加入 DWB 的 critics 列表：

- 订阅 `/scan`，取前向 ±75°、3.5 m 内、且横向偏移 ≤ 0.70 m（前向走廊）的最近点，用 `dr/dt` 估计其接近速度；
- 对每条候选轨迹计算“最近接近时间” `TTC = 间隙 / (机器人速度 + 接近速度)`；
- `TTC < 3.0 s` 时按 `(1 - TTC/3.0)²` 惩罚，轨迹穿过障碍直接判为无效。

与放大 `inflation_radius` 的区别：它只改变**评分**，不改变代价地图的膨胀圈，因此不会收窄通道。
参数在 `nav2_params.yaml` 的 `FollowPath.TTC.*` 下，`TTC.scale` 控制惩罚强度（默认 80）。
前向走廊过滤（`TTC.path_half_width`）用于排除通道两侧桌沿/墙，避免正前方空旷时被误压速。
局限：只跟踪单个最近障碍点，没有多目标关联与卡尔曼预测；`local_planner:=mppi` 时不生效。

### 5. 实验复现

一键运行（自动逐组重启 Nav2，结果写入 `results/l9.csv`）：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 experiments/run_l9.py --pilot          # 先验收：基线 3 任务 × 5 次
python3 experiments/run_l9.py --all            # L9 全量：9 组 × 3 任务 × 5 次
```

也可对已启动的仿真单独跑（不要关闭仿真）：

```bash
python3 experiments/run_experiment.py --all --repeats 5 --task straight_channel \
        --output results/l9_straight.csv
```

| 参数 | 说明 |
|---|---|
| `--all` / `--combo N` | 跑全部 9 组 L9，或只跑第 N 组 |
| `--repeats` | 每组合重复次数（默认 5） |
| `--task` | `straight_channel` / `corner` / `narrow_passage` |
| `--seed-base` | 行人随机化种子基数（可复现） |
| `--baseline` | 不套用因子，使用 `nav2_params.yaml` 当前参数（pilot） |

采集指标：导航成功率、最小行人距离（足印到行人中心 − 半径 0.22 m，取 `/model_states` 真值）、任务耗时、定位误差（AMCL 与真值对比）、振荡次数、RTF。

## 实验结果（L9，135 次）

- 总成功率 **88.1%**（119/135），碰撞 15 次；直通道 100% / 拐角 73.3% / 窄通道 91.1%
- 主效应排序：行人速度 `v_p`（R=0.222）> 前向仿真时长 `t_fwd`（0.156）> 障碍权重 `w_obs`（0.089）> 膨胀半径 `r_inf`（0.067）
- 组合 #4（100% 成功 / 平均最小间距 0.876 m / 平均 27.9 s）**冻结为消融实验的共同底配**：`v_p` 0.25 m/s、`r_inf` 0.40 m、`w_obs` 高、`t_fwd` 2.0 s，对应 `diff_chassis_nav/config/nav2_params_recommended.yaml`
- 明细见 [docs/任务规划书.md](docs/任务规划书.md) 阶段五、`results/l9.csv`；图表 `results/l9_heatmap.png`、`results/l9_tradeoff.png`

## 决策层阶梯消融（D0–D4）

| 档位 | 开启的决策 |
|---|---|
| D0 | 全关（仅保留监督节点链路，作对照） |
| D1 | + 减速 SLOW |
| D2 | + 停等 WAIT |
| D3 | + 绕行 SIDESTEP |
| D4 | + 脱困 ESCAPE |

复现：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
# 横穿冲突场景（3 行人）
python3 experiments/run_decision.py --scenario cross --tasks conflict_cross \
        --configs D0,D1,D2,D3,D4 --output results/decision_main.csv
# 对向冲突场景（1 行人占道；--scenario 会自动给文件名加后缀）
python3 experiments/run_decision.py --scenario headon --tasks conflict_headon \
        --configs D0,D2,D3,D4 --output results/decision.csv
```

结果（每档 5 次，种子 5020–5024）：

| 冲突类型 | D0 | D1 | D2 | D3 | D4 |
|---|---|---|---|---|---|
| 横穿（3 行人）成功率 | 40% | 20% | **60%** | 20% | 60% |
| 横穿 最小间距均值 (m) | 0.128 | 0.108 | **0.334** | 0.126 | 0.155 |
| 对向（1 行人）成功率 | 80% | — | **100%** | 60% | 60% |
| 对向 碰撞次数 | 1 | — | **0** | 2 | 2 |

结论：两类冲突的增益都来自"停等"（各 +20 个百分点），对向场景额外把碰撞降到 0；只减速有害
（通过窗口被拉长），绕行在两类冲突上均为负增益（行人随后会重新占道），脱困只在横穿场景救援
绕行造成的卡死。工程默认配置取 D2（减速 + 停等），D3/D4 保留为消融臂。详见
[docs/任务规划书.md](docs/任务规划书.md) 6.5 节。

## 算法臂消融（E1 / E1′ / E4）

在 D2 之上只替换**判据的算法结构**（参数不变），用于回答"提高判据的算法水平是否有用"：

| 臂 | 判据改造 |
|---|---|
| E1 | 停等解除改用外推窗口内最小净距（1.2 s + 接近速度） |
| E1′ | E1 + 限幅 0.25 m + 每冲突片段只否决一次 + 放行后锁定 1.5 s |
| E4 | 预测触发式侧向让行（TTC < 4 s 靠边，侧移量按安全间距解析求解，到位驻留到行人走过） |

```bash
python3 experiments/run_decision.py --scenario cross  --tasks conflict_cross  \
        --configs E1,E1B,E4 --output results/decision_e.csv
python3 experiments/run_decision.py --scenario headon --tasks conflict_headon \
        --configs E1,E1B,E4 --output results/decision_e.csv
```

| 臂 | 横穿 成功率 / 间距 / 耗时 | 对向 成功率 / 间距 / 耗时 |
|---|---|---|
| D2 | 3/5, 0.334 m, 49.5 s | 5/5, 0.095 m, 30.5 s |
| E1 | 2/5, 0.227 m, 50.3 s | 3/5, 0.065 m, 31.1 s |
| E1′ | 3/5, 0.301 m, **30.5 s** | 3/5, 0.098 m, 41.3 s |
| E4 | 1/5, 0.116 m, 63.7 s | 4/5, 0.103 m, 35.1 s |

结论：E1 负（只"否决不动作"会造成停—走—停抖动）；E1′ 在横穿场景以同等安全水平把耗时降 38%、
停等降 59%，是唯一正增益的算法改造；E4 仍不如 D2（行人会回到同一走廊，横向让行无法稳定占优）。
详见 [docs/任务规划书.md](docs/任务规划书.md) 6.6 节。

## 关键参数

| 项 | 取值 | 位置 |
|---|---|---|
| 机器人足印 | 0.44 × 0.4678 m | `nav2_params.yaml` |
| 最大线速度 | 0.3 m/s | `nav2_params.yaml`（DWB + velocity_smoother） |
| 膨胀半径 / 代价缩放 | 0.30 m / 3.0 | `nav2_params.yaml` |
| 局部代价地图 | 6 × 6 m | `nav2_params.yaml` |
| DWB `sim_time` / `BaseObstacle.scale` | 2.5 s / 0.30 | `nav2_params.yaml` |
| 行人速度 / 礼让 | 0.25 m/s / 默认关闭 | `scenarios.yaml` |
| 地图 | 184 × 196 px @ 0.05 m，9.20 × 9.80 m | `maps/restaurant.yaml` |
| map ↔ world 偏移 | world = map + (0, −3.0) | `experiments/params.py` |

## 已知局限

- 行人为圆柱 + 运动学刚体，无步态与真实接触动力学，礼让默认关闭；
- 2D 激光只覆盖前方，正后方行人不可观测，依赖行人路线与车道横向错开 0.95–1.5 m 规避追尾；
- 仅一套餐厅布局，长直对称走廊下 AMCL 沿走廊有约 1.2 m 纵向漂移；
- L9 正交表只能估计主效应，每组 5 次不做显著性检验，结论为工程趋势；
- 碰撞按足印多边形与行人半径（0.22 m）重叠判定（未做物理接触仿真），位姿优先取 `/model_states` 真值；
- 开阔场地下全局规划可能走对角线、斜穿主通道行人泳道，转弯时偶有 1–2 cm 轻擦（pilot 15 次中 2 次）；
- 未做实车动力学标定。

## 文档

- [任务规划书](docs/任务规划书.md)：课题背景、指标定义、阶段任务、实验设计与系统局限
