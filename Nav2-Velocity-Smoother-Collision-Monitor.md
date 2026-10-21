# Nav2 velocity_smoother 与 collision_monitor 技术说明

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 文档目的与适用范围](#nav2-section-01)
- [2. 在导航指令链中的位置与分工](#nav2-section-02)
- [3. velocity_smoother](#nav2-section-03)
  - [3.1 工作原理](#nav2-section-04)
  - [3.2 参数](#nav2-section-05)
  - [3.3 配置方法](#nav2-section-06)
- [4. collision_monitor](#nav2-section-07)
  - [4.1 工作原理](#nav2-section-08)
  - [4.2 参数](#nav2-section-09)
  - [4.3 配置方法](#nav2-section-10)
- [5. 设计边界与使用注意](#nav2-section-11)


<a name="nav2-section-01"></a>

## 1. 文档目的与适用范围

本文说明 Nav2（ROS 2 Humble 发行版）自带的两项速度指令链机制——`velocity_smoother` 与 `collision_monitor`——的设计目的、工作原理、参数含义与配置方法，作为参数整定与功能启用的技术参考。两机制均为上游 Nav2 组件，不依赖任何规划器/控制器插件的具体实现。

<a name="nav2-section-02"></a>

## 2. 在导航指令链中的位置与分工

速度指令自控制器产生后，至机器人控制器实际执行前，依次经过两级独立处理：

```
controller_server ──cmd_vel──▶ velocity_smoother ──cmd_vel_smoothed──▶ collision_monitor ──cmd_vel(最终)──▶ 底盘执行端
```

- `velocity_smoother` 面向**执行器的跟踪能力**：将控制器的目标速度阶跃整形成受运动学约束的连续指令序列，并提供指令超时保护。
- `collision_monitor` 面向**近场碰撞防护**：以原始传感器观测（激光/点云/测距）在指令链末端做最后一道硬保护，不依赖 costmap 表征与规划层状态。规划层及控制器自身的碰撞检查依赖环境表征的质量与时效，二者与 collision_monitor 构成分层防护，互为补充而非替代。

<a name="nav2-section-03"></a>

## 3. velocity_smoother

<a name="nav2-section-04"></a>

### 3.1 工作原理

生命周期节点，订阅控制器的速度指令，以 `smoothing_frequency` 的频率输出整形后的指令，处理过程分三步：

1. **限幅**：线速度 x/y 与角速度 θ 各轴分别钳位到 `[min_velocity, max_velocity]`；
2. **加减速约束**：与基准速度比较，单步变化限制在 `max_accel`（加速）与 `max_decel`（减速）内。基准取法由 `feedback` 决定：`OPEN_LOOP` 取本节点上次输出，`CLOSED_LOOP` 取里程计实测速度（由 `odom_topic` 提供），后者可消除执行误差累积；
3. **死区与超时**：绝对值小于 `deadband_velocity` 的轴置零；`velocity_timeout` 内未收到输入指令则持续发布零速，防止控制器异常退出后执行器保持末次速度。

节点启动时校验参数合法性，违反直接抛异常拒绝运行：`max_decel` 必须为负、`max_accel` 必须为正、`min_velocity` 不得大于 `max_velocity`。

<a name="nav2-section-05"></a>

### 3.2 参数

| 参数 | 类型 | 默认值 | 含义 |
|---|---|---|---|
| smoothing_frequency | double | 20.0 | 整形输出频率 Hz |
| feedback | string | OPEN_LOOP | OPEN_LOOP / CLOSED_LOOP，加减速基准来源 |
| scale_velocities | bool | false | 超限后是否按比例缩放保留方向 |
| max_velocity | double[3] | [0.50, 0.0, 2.5] | 各轴（x, y, θ）速度上限 |
| min_velocity | double[3] | [-0.50, 0.0, -2.5] | 各轴速度下限（负值允许倒退） |
| max_accel | double[3] | [2.5, 0.0, 3.2] | 各轴加速度上限，必须为正 |
| max_decel | double[3] | [-2.5, 0.0, -3.2] | 各轴减速度下限，必须为负 |
| deadband_velocity | double[3] | [0.0, 0.0, 0.0] | 各轴死区阈值，低于该值置零 |
| velocity_timeout | double | 1.0 | 输入超时发零速的时限 s |
| odom_topic | string | odom | 闭环反馈话题（开环模式不使用） |
| odom_duration | double | 0.1 | 里程计等待时长 s |

<a name="nav2-section-06"></a>

### 3.3 配置方法

Humble 的 `navigation_launch.py` 默认启动该节点并纳入 `lifecycle_manager` 管理，话题重映射为：控制器输出重映射至 `cmd_vel_nav`，smoother 输入 `cmd_vel_nav`、输出重映射回 `cmd_vel`。启用只需在导航参数文件中提供参数段：

```yaml
velocity_smoother:
  ros__parameters:
    use_sim_time: true
    smoothing_frequency: 20.0
    feedback: OPEN_LOOP
    max_velocity: [0.50, 0.0, 2.50]   # [x, y, theta]
    min_velocity: [-0.50, 0.0, -2.50]
    max_accel: [2.50, 0.0, 3.20]
    max_decel: [-2.50, 0.0, -3.20]
    deadband_velocity: [0.0, 0.0, 0.0]
    velocity_timeout: 1.0
```

整定原则：`max_velocity`/`max_accel`/`max_decel` 应与底盘实际能力一致而非高于之——高于实际能力的限幅不起约束作用，指令仍无法被跟踪。若控制器插件自身已做加减速约束，两级限幅取包容关系（外层不低于内层），避免外层先行截断控制器意图。

<a name="nav2-section-07"></a>

## 4. collision_monitor

<a name="nav2-section-08"></a>

### 4.1 工作原理

独立生命周期节点，串接在速度指令链末端。收到输入指令后：

1. **观测采集**：从各数据源（`scan`/`pointcloud`/`range`）读取最近一帧观测，经 TF 变换到 `base_frame_id` 坐标系；`base_shift_correction` 为 true 时，利用 odom→base 变换将 TF 滞后期间的机器人位移补偿到测点上，降低高速/大延迟下的判定误差。超出 `source_timeout` 的源不参与本轮判定。
2. **多边形判定**：对每个配置的多边形（`circle` 圆形或 `polygon` 多边形，可配置多个），统计落入其内的测点数，达到 `max_points` 即判定该多边形触发。多个多边形同时触发时取最严格的动作。
3. **动作执行**（Humble 版支持三种）：
   - `stop`：线、角速度置零。停止后在 `stop_pub_timeout` 时间内持续发布零速，此后停止发布，交由下游的超时机制接管；
   - `slowdown`：速度乘以 `slowdown_ratio`；
   - `approach`：以 `simulation_time_step` 为步长、按当前指令恒速前推 `time_before_collision` 秒仿真，预测发生碰撞则将速度降至恰好不发生碰撞的水平。

<a name="nav2-section-09"></a>

### 4.2 参数

**节点级**

| 参数 | 类型 | 默认值 | 含义 |
|---|---|---|---|
| cmd_vel_in_topic | string | cmd_vel_raw | 输入速度指令话题（参数配置，非重映射） |
| cmd_vel_out_topic | string | cmd_vel | 输出速度指令话题，须与输入错开 |
| base_frame_id | string | base_footprint | 测点变换目标坐标系 |
| odom_frame_id | string | odom | 位移补偿用里程计坐标系 |
| transform_tolerance | double | 0.1 | TF 等待容差 s |
| source_timeout | double | 2.0 | 观测源时效阈值 s |
| base_shift_correction | bool | true | TF 滞后位移补偿开关 |
| stop_pub_timeout | double | 1.0 | stop 动作后持续发布零速时长 s |

**多边形级**（每个多边形一组 `<名称>.*` 参数）

| 参数 | 类型 | 默认值 | 含义 |
|---|---|---|---|
| type | string | 必填 | circle / polygon |
| action_type | string | 必填 | stop / slowdown / approach |
| radius（circle） | double | 必填 | 圆半径 m |
| points（polygon） | double[] | 必填 | 顶点坐标序列（base 系，m） |
| max_points | int | 3 | 触发所需落入测点数 |
| enabled | bool | true | 多边形开关 |
| slowdown_ratio | double | 0.5 | slowdown 动作速度缩放系数 |
| time_before_collision | double | 2.0 | approach 动作前推时长 s |
| simulation_time_step | double | 0.1 | approach 动作仿真步长 s |
| visualize | bool | false | 多边形可视化发布开关 |
| polygon_pub_topic | string | 同多边形名 | 可视化话题名 |

**数据源级**（每个源一组 `<名称>.*` 参数）

| 参数 | 类型 | 默认值 | 含义 |
|---|---|---|---|
| type | string | scan | scan（LaserScan）/ pointcloud（PointCloud2）/ range（Range） |
| topic | string | scan | 观测话题 |
| enabled | bool | true | 源开关 |
| min_height / max_height | double | 0.05 / 0.5 | 高度过滤窗口 m，仅 pointcloud 源有效 |
| obstacles_angle | double | 1° | 扇区合并角，仅 range 源有效 |

<a name="nav2-section-10"></a>

### 4.3 配置方法

Humble 的 `navigation_launch.py` 不启动该节点，需显式追加：以 `nav2_collision_monitor` 包的 `collision_monitor` 可执行文件启动节点（加载下述参数段），并纳入 lifecycle 管理（加入现有 `lifecycle_manager` 的 `node_names`，或单独配置一个 manager 完成 configure→activate）。输入话题接上游（smoother 或控制器）输出，输出话题接入底盘执行端；二者必须错开，否则形成自环。

```yaml
collision_monitor:
  ros__parameters:
    use_sim_time: true
    base_frame_id: base_link
    odom_frame_id: odom
    cmd_vel_in_topic: cmd_vel_smoothed   # 上游 smoother 的输出
    cmd_vel_out_topic: cmd_vel_final     # 底盘执行端订阅该话题
    transform_tolerance: 0.1
    source_timeout: 2.0
    base_shift_correction: true
    stop_pub_timeout: 1.0
    polygons: ["SlowDownPolygon", "StopPolygon"]
    StopPolygon:
      type: circle
      radius: 0.5
      action_type: stop
      max_points: 3
    SlowDownPolygon:
      type: circle
      radius: 1.5
      action_type: slowdown
      max_points: 3
      slowdown_ratio: 0.5
    observation_sources: ["scan"]
    scan:
      type: scan
      topic: scan
      enabled: true
```

整定原则：多边形半径应覆盖"当前速度下制动距离 + 处理与传感延迟行程"，逐级外扩形成减速→停止的梯度；`max_points` 用于抑制单点噪声，密集线数的激光对近距实体目标回波点数极大，阈值主要防误触发而非漏触发。

<a name="nav2-section-11"></a>

## 5. 设计边界与使用注意

- velocity_smoother 为对称限幅整形，不含环境感知，不能提供任何安全性保证。
- collision_monitor 的 `scan` 源不做高度过滤；若激光扇面内存在地面、水面回波或载体自击点，将直接计入多边形判定，此类场景应改用 `pointcloud` 源并设置高度窗口。
- `approach` 动作基于恒速前推模型，未建模动力学约束，适用于响应迅速的载体；大惯性平台应优先使用 `slowdown`/`stop` 的梯度组合。
- 两机制处理频率与链路层级会引入固定的指令延迟（各约一个周期），在整定上游控制参数时应计入。
