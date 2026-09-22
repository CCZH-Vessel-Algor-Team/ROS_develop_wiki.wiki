# Nav2目标到达、运动进展与导航反馈

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 引言](#nav2-section-01)
  - [1.1 本文涉及的主要组件及职责](#nav2-section-02)
  - [1.2 文档组织](#nav2-section-03)
- [2. 工作流](#nav2-section-04)
- [3. Goal Checker](#nav2-section-05)
  - [3.1 判定对象与调用位置](#nav2-section-06)
  - [3.2 内置 Goal Checker 插件](#nav2-section-07)
  - [3.3 能力边界](#nav2-section-08)
- [4. Progress Checker](#nav2-section-09)
  - [4.1 SimpleProgressChecker](#nav2-section-10)
  - [4.2 PoseProgressChecker](#nav2-section-11)
  - [4.3 失败传播与 recovery 边界](#nav2-section-12)
  - [4.4 能力边界](#nav2-section-13)
- [5. 任务过程反馈](#nav2-section-14)
  - [5.1 FollowPath feedback](#nav2-section-15)
  - [5.2 NavigateToPose feedback](#nav2-section-16)
  - [5.3 RViz Nav2 Panel](#nav2-section-17)
- [6. 结论](#nav2-section-18)
- [附录 A：概念辨析](#nav2-section-19)
- [附录 B：参数速查](#nav2-section-20)

<a name="nav2-section-01"></a>

## 1. 引言

本文旨在辨析 Navigation2 导航任务中目标到达、运动进展和导航过程反馈所涉及的组件，并阐明组件的工作机制及接口。报告覆盖以下内容：

- `FollowPath` 过程中的目标到达判定机制；
- `FollowPath` 过程中的运动进展检测机制；
- `FollowPath`、`NavigateToPose` 与 `NavigateThroughPoses` 的过程反馈接口；

<strong>源码索引均由 AI 根据 20260813 Jazzy 分支补充，已经过交叉核验，但实际源码行可能存在后续变动，仅供参考。</strong>

<strong>TLDR：终点判断逻辑和参数关注 Goal Checker 插件，任务进展关注 BT Navigator 的对应 Action Feedback。</strong>

<a name="nav2-section-02"></a>

### 1.1 本文涉及的主要组件及职责

<strong>Progress Checker 一般来说仅用于判断机器人是否需要 Recovery，其 Progress 并不反应任务中的实际进展（及进展比例）。</strong>

| 组件 | 职责 | 输入 | 输出或结果 | 源码依据 |
|---|---|---|---|---|
| Goal Checker | 判断当前状态是否满足路径终点容差 | 当前 pose、路径终点 pose、当前速度 | `bool` | `nav2_core/include/nav2_core/goal_checker.hpp:52-88` |
| Progress Checker | 判断机器人在时间窗口内是否产生足够运动 | 当前 pose 与内部 baseline | `bool` | `nav2_core/include/nav2_core/progress_checker.hpp:41-58`；`nav2_controller/plugins/simple_progress_checker.cpp:55-93` |
| Controller Server | 执行 `FollowPath`，选择并调用三类插件 | `FollowPath` goal、TF、odometry、local costmap | 速度指令、`FollowPath` feedback/result | `nav2_controller/src/controller_server.cpp:461-503`、`646-721` |
| BT Navigator | 执行导航 BT 并管理顶层导航 action | 导航 goal、BT blackboard、TF、odometry | Navigate action feedback/result | `nav2_bt_navigator/src/navigators/navigate_to_pose.cpp:121-193`；`nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp:315-353` |
| RViz Nav2 Panel | 发送导航 goal，并显示状态与过程反馈 | Navigate action feedback/status | 界面文本 | `nav2_rviz_plugins/src/nav2_panel.cpp:566-577`、`776-817`、`1444-1472` |

Goal Checker 和 Progress Checker 均实现 `nav2_core` 插件接口。Goal Checker 接口接收两个同坐标系 pose 和当前速度；Progress Checker 接口仅接收当前 pose（`nav2_core/include/nav2_core/goal_checker.hpp:52-88`；`nav2_core/include/nav2_core/progress_checker.hpp:41-58`）。

<a name="nav2-section-03"></a>

### 1.2 文档组织

本文依次分析 Goal Checker 的判定对象与阈值参数配置、Progress Checker 的运动检测与 Recovery 传播机制、action feedback 的字段来源，以及 RViz Panel 的信息链路。

具体地，第 2 章综述导航请求、控制执行、任务反馈与界面展示之间的链路关系。第 3 章说明 Goal Checker 的判定对象、插件参数和当前 COLREGS 配置。第 4 章说明 Progress Checker 的检测机制及其与 recovery 的边界。第 5 章说明两层 action feedback、ETA 计算和 RViz 展示，并记录各机制对应的循迹观测边界。第 6 章归纳主要结论，附录提供概念和参数速查。

---

<a name="nav2-section-04"></a>

## 2. 工作流

```mermaid
sequenceDiagram
    participant Client as Navigation Client / RViz Panel
    participant BTN as BT Navigator
    participant BT as FollowPath BT Node
    participant CS as Controller Server
    participant PC as Progress Checker
    participant CTRL as Controller Plugin
    participant GC as Goal Checker

    Client->>BTN: NavigateToPose goal
    loop BT 执行周期
        BTN->>BT: tick FollowPath(path, plugin IDs)
        opt 首次发送或路径及插件选择更新
            BT->>CS: FollowPath goal
        end
        alt FollowPath 进展检测失败
            CS->>PC: check(current_pose)
            PC-->>CS: false
            CS->>CS: throw / catch FailedToMakeProgress
            CS->>CS: publishZeroVelocity()
            CS-->>BT: terminate FollowPath<br/>FAILED_TO_MAKE_PROGRESS
            Note over CS,BT: computeControl() return
        else FollowPath 正常执行
            loop controller_frequency
                CS->>PC: check(current_pose)
                PC-->>CS: true
                CS->>CTRL: computeVelocityCommands(...)
                CTRL-->>CS: cmd_vel
                CS-->>BT: FollowPath feedback
                CS->>GC: isGoalReached(current, path_end, velocity)
                GC-->>CS: true / false
            end
            CS-->>BT: FollowPath succeeded result
        end
        BTN-->>Client: Navigate action feedback
    end
    BTN-->>Client: Navigate action result
```

Controller Server 从 `FollowPath` goal 中选择 Controller、Goal Checker 和 Progress Checker，设置路径并重置进展检测 baseline（`nav2_controller/src/controller_server.cpp:461-503`）。每个控制周期先处理路径更新，再执行 Progress Checker；检测通过后才调用 Controller Plugin 和 Goal Checker，检测失败则终止 `FollowPath`（`controller_server.cpp:500-579`、`646-721`）。Goal Checker 返回成功后，Controller Server 调用 `publishZeroVelocity()` 并将 `FollowPath` 标记为成功。该函数在 `publish_zero_velocity=true` 时构造零速度命令；命令仅在速度 publisher 已激活且存在订阅者时由 `publishVelocity()` 发出（`controller_server.cpp:65-68`、`615-622`、`771-798`）。

`FollowPath` 成功只使对应 BT action 节点返回成功。BT Navigator 在整棵树结束后，根据 BT 根状态将顶层 Navigate action 标记为 `SUCCEEDED`、`ABORTED` 或 `CANCELED`（`nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp:315-353`）。因此，<strong>目标到达判定与导航任务完成判定处于不同层级</strong>。

BT 执行期间，Navigator 的循环回调独立生成 <strong>Navigate action feedback</strong>；RViz Panel 订阅该 action feedback 并更新界面。该反馈链路不依赖 `FollowPath` feedback 的字段转发，详见第 5 章。

---

<a name="nav2-section-05"></a>

## 3. Goal Checker

<a name="nav2-section-06"></a>

### 3.1 判定对象与调用位置

Goal Checker 为 Controller Server 持有的一种插件，用于判定当前控制任务是否完成。

具体地，Controller Server 在设置路径时将最后一个 path pose 保存为 `end_pose_`，并重置 Goal Checker（`nav2_controller/src/controller_server.cpp:625-643`）。`isGoalReached()` 获取机器人 pose 和阈值过滤后的 odometry velocity，将 `end_pose_` 变换到 local costmap global frame，再调用当前 Goal Checker（`controller_server.cpp:801-820`）。

因此，Controller Server 直接判定的是“当前机器人状态是否达到当前 `FollowPath` 路径终点”。规划器通常令路径终点对应导航目标，但两者属于不同接口对象；路径更新也会更新 `end_pose_` 并重置 Goal Checker（`controller_server.cpp:724-768`）。

<a name="nav2-section-07"></a>

### 3.2 内置 Goal Checker 插件

| 插件 | 位置条件 | 姿态条件 | 速度条件 | 主要参数 | 源码依据 |
|---|---|---|---|---|---|
| `SimpleGoalChecker` | XY 欧氏距离 | yaw 最短角距离 | 无 | `xy_goal_tolerance`、`yaw_goal_tolerance`、`stateful`、`symmetric_yaw_tolerance` | `nav2_controller/plugins/simple_goal_checker.cpp:55-135` |
| `PositionGoalChecker` | XY 欧氏距离 | 无 | 无 | `xy_goal_tolerance`、`stateful` | `nav2_controller/plugins/position_goal_checker.cpp:28-87` |
| `StoppedGoalChecker` | 继承 Simple | 继承 Simple | 平移及旋转速度 | Simple 参数、`trans_stopped_velocity`、`rot_stopped_velocity` | `nav2_controller/plugins/stopped_goal_checker.cpp:53-94` |

 三种插件的机制如下：

`SimpleGoalChecker` 默认使用 `0.25 m` XY 容差、`0.25 rad` yaw 容差和 `stateful=true`。位置判定为 `dx^2 + dy^2 <= xy_goal_tolerance^2`，姿态判定为最短 yaw 角距离不大于容差；`symmetric_yaw_tolerance=true` 时同时接受目标 yaw 与目标 yaw 加 `pi`（`nav2_controller/plugins/simple_goal_checker.cpp:55-91`、`103-135`）。`stateful=true` 时，`SimpleGoalChecker` 首次进入 XY 容差后锁存位置阶段，后续只检查 yaw；新路径触发 `reset()` 后重新检查 XY（`simple_goal_checker.cpp:98-118`；`controller_server.cpp:633-637`）。

`PositionGoalChecker` 仅检查 XY，且 stateful 模式会锁存已到达状态（`nav2_controller/plugins/position_goal_checker.cpp:28-58`、`61-87`）。

`StoppedGoalChecker` 先执行 Simple 判定，再要求 `abs(angular.z) <= rot_stopped_velocity` 且 `hypot(linear.x, linear.y) <= trans_stopped_velocity`。两个速度阈值默认均为 `0.25`，单位分别为 `rad/s` 与 `m/s`（`nav2_controller/plugins/stopped_goal_checker.cpp:53-76`、`83-94`）。

特别地，Controller Server 在调用 Goal Checker 前会应用 `min_x_velocity_threshold`、`min_y_velocity_threshold` 和 `min_theta_velocity_threshold`，因此这些过滤参数会影响 Stopped 类型的速度判定。

<a name="nav2-section-08"></a>

### 3.3 能力边界

- <strong>Goal Checker 插件接口只给出当前周期的到达布尔值，不包含误差量、到达概率或稳定持续时间字段</strong>（`nav2_core/include/nav2_core/goal_checker.hpp:79-102`）。
- `SimpleGoalChecker` 和 `PositionGoalChecker` 不要求机器人停稳；需要速度条件时应选择 `StoppedGoalChecker` 或实现定制插件。
- `stateful` 会改变离开容差后的行为，参数调节需与船舶惯性和终点姿态控制策略共同评估。
- Controller Server 的 `controller_frequency` 设定 Goal Checker 的目标调用频率，不改变位置、姿态和速度容差；实际调用间隔还受 costmap 等待、插件耗时与循环超期影响（`controller_server.cpp:52`、`124-128`、`502-550`）。

---

<a name="nav2-section-09"></a>

## 4. Progress Checker

Progress Checker 亦为 Controller Server 持有的一种插件。<strong>其作用主要为，判定机器人是否仍在/可以运动，从而使 BT Navigator 知晓，是否需要调用 Recovery  子树以帮助机器人脱困。Progress Checker 并不反馈 ETA 等任务进展指标。</strong>

<a name="nav2-section-10"></a>

### 4.1 SimpleProgressChecker

`SimpleProgressChecker` 维护 baseline pose 与 baseline time。首次检查或机器人相对 baseline 的平移距离严格大于 `required_movement_radius` 时，插件更新 baseline 并返回成功；否则在 `movement_time_allowance` 内继续返回成功，超过时间窗口后返回失败（`nav2_controller/plugins/simple_progress_checker.cpp:55-93`）。

默认参数为：

| 参数 | 默认值 | 单位 | 语义 | 源码依据 |
|---|---:|---|---|---|
| `required_movement_radius` | `0.5` | m | 触发 baseline 更新的平移距离 | `nav2_controller/plugins/simple_progress_checker.cpp:40-48` |
| `movement_time_allowance` | `10.0` | s | 未达到所需位移时的允许时长 | `simple_progress_checker.cpp:40-48` |

参数由插件命名空间声明，并支持动态更新（`simple_progress_checker.cpp:30-52`、`96-113`）。

<a name="nav2-section-11"></a>

### 4.2 PoseProgressChecker

`PoseProgressChecker` 继承平移与时间参数，并增加默认 `0.5 rad` 的 `required_movement_angle`。平移距离或最短姿态角距离任一超过阈值即更新 baseline，适用于需要把原地转向计为进展的场景（`nav2_controller/plugins/pose_progress_checker.cpp:33-74`）。

<a name="nav2-section-12"></a>

### 4.3 失败传播与 recovery 边界

Controller Server 在计算速度前调用 Progress Checker。返回失败时抛出 `FailedToMakeProgress`，调用 `publishZeroVelocity()`，并将 `FollowPath` result 的错误码设为 `FAILED_TO_MAKE_PROGRESS`。零速度命令的构造受 `publish_zero_velocity` 参数控制，发送还要求速度 publisher 已激活且存在订阅者（`nav2_controller/src/controller_server.cpp:573-579`、`646-658`、`771-792`；`nav2_msgs/action/FollowPath.action:9-23`）。

Progress Checker 不执行 recovery。是否清除 costmap、旋转、等待、后退或重试由上层 BT 的错误处理与 RecoveryNode 编排决定；当前 COLREGS BT 将 `FollowPath`、局部 costmap 清理和系统级恢复动作组织在 RecoveryNode 中（`nav2_colregs_bringup/behavior_trees/navigate_w_colregs_local_planner_server.xml:9-51`）。

<a name="nav2-section-13"></a>

### 4.4 能力边界

- Simple 类型只比较相对 baseline 的平移距离，不判断运动方向、目标距离变化或沿路径推进量。
- Pose 类型把平移或转角视为进展，同样不衡量循迹质量。
- Progress Checker 插件接口仅返回 `bool`，不包含 baseline、剩余允许时间或实时状态字段（`nav2_core/include/nav2_core/progress_checker.hpp:41-58`）。
- 横向偏离路径的运动也可能满足位移阈值，因此 Progress Checker 不能替代 cross-track error 或路径完成度统计。

---

<a name="nav2-section-14"></a>

## 5. 任务过程反馈

<a name="nav2-section-15"></a>

### 5.1 FollowPath feedback

<strong>`FollowPath` action feedback 只有 `distance_to_goal` 和 `speed`（`nav2_msgs/action/FollowPath.action:25-27`）。Controller Server 每次成功计算控制命令后：</strong>

- 将命令速度的平面幅值 `hypot(cmd_vel.linear.x, cmd_vel.linear.y)` 写入 `speed`；
- 找到当前路径中距离机器人最近的离散 pose，从该索引累加至路径终点，写入 `distance_to_goal`；
- 通过 `FollowPath` action server 发布 feedback（`nav2_controller/src/controller_server.cpp:696-721`）。

该 `speed` 表示命令速度，与 odometry 实测速度含义不同。路径替换或最近离散 pose 索引变化时，`distance_to_goal` 可能增加，因此不应作为严格单调的完成百分比使用（`controller_server.cpp:699-718`、`724-768`）。ControllerServer` 类通过 `FollowPath` action feedback 提供这些字段，未另行建立 progress topic publisher（`controller_server.cpp:225-257`、`696-718`）。

<a name="nav2-section-16"></a>

### 5.2 NavigateToPose feedback

<strong>`NavigateToPose` feedback 包含：</strong>

| 字段 | 生成方式 | 源码依据 |
|---|---|---|
| `current_pose` | 通过 TF 获取 global frame 中的机器人 pose | `nav2_bt_navigator/src/navigators/navigate_to_pose.cpp:127-135`、`187-193` |
| `navigation_time` | 当前时钟减去该导航 goal 的开始时刻 | `navigate_to_pose.cpp:187-193`、`252-263` |
| `estimated_time_remaining` | 剩余路径长度除以平滑 odometry 线速度 | `navigate_to_pose.cpp:163-182` |
| `number_of_recoveries` | BT blackboard 中的 recovery 计数 | `navigate_to_pose.cpp:187-193` |
| `distance_remaining` | 当前 BT blackboard 路径的剩余长度 | `navigate_to_pose.cpp:137-165`、`181-182` |

字段定义见 `nav2_msgs/action/NavigateToPose.action:14-19`，生成逻辑见 `nav2_bt_navigator/src/navigators/navigate_to_pose.cpp:121-193`。新 goal 开始时，Navigator 重置起始时刻和 blackboard recovery 计数（`navigate_to_pose.cpp:252-263`）。Clear Costmap service 以及 BackUp、Wait、配置为 recovery 的 Spin 等 BT 节点在开始一次新的 action 执行或 service 请求时递增该值；它记录这些节点的执行次数，不直接等同于 `RecoveryNode` 重试次数（`nav2_behavior_tree/plugins/action/clear_costmap_service.cpp:23-72`；`nav2_behavior_tree/plugins/action/back_up_action.cpp:48-55`；`nav2_behavior_tree/plugins/action/wait_action.cpp:46-53`；`nav2_behavior_tree/plugins/action/spin_action.cpp:39-47`）。`NavigateThroughPoses` 具有相同字段，并增加 blackboard 中的 `number_of_poses_remaining`（`nav2_msgs/action/NavigateThroughPoses.action:15-21`；`nav2_bt_navigator/src/navigators/navigate_through_poses.cpp:108-191`）。

**ETA** 使用以下规则：

```text
speed = hypot(smoothed_odom.linear.x, smoothed_odom.linear.y)
if speed > 0.01 m/s and distance_remaining > 0.1 m:
    ETA = distance_remaining / speed
else:
    ETA = 0 s
```

BT Navigator 创建 `OdomSmoother` 时使用 `0.3 s` 窗口（`nav2_bt_navigator/src/bt_navigator.cpp:85-93`）。ETA 是基于当前速度不变的外推，不纳入后续转向、加减速、等待、recovery、障碍变化和重规划耗时。blackboard 路径不可用、速度不足或剩余距离不大于 `0.1 m` 时，ETA 保持默认 `0 s`，因此零值不能单独作为到达状态依据（`nav2_bt_navigator/src/navigators/navigate_to_pose.cpp:139-185`）。

Navigate feedback 由 BT Navigator 基于 TF、BT blackboard 路径和 odometry 独立生成。`FollowPathAction` 的 feedback callback 保存 Controller Server feedback，但节点等待逻辑只处理路径和插件选择更新，没有把 `distance_to_goal` 或 `speed` 写入 Navigate feedback（`nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp:393-398`；`nav2_behavior_tree/plugins/action/follow_path_action.cpp:58-94`）。

<a name="nav2-section-17"></a>

### 5.3 RViz Nav2 Panel

Nav2 Panel 创建 `navigate_to_pose` 和 `navigate_through_poses` action client（`nav2_rviz_plugins/src/nav2_panel.cpp:566-577`），并订阅 action 的底层 feedback topic：

```text
navigate_to_pose/_action/feedback
navigate_through_poses/_action/feedback
```

订阅与界面更新见 `nav2_panel.cpp:776-817`。字段映射如下（`nav2_panel.cpp:1444-1472`）：

| 界面标签 | Action feedback 字段 | 源码依据 |
|---|---|---|
| ETA | `estimated_time_remaining` | `nav2_rviz_plugins/src/nav2_panel.cpp:1464-1465` |
| Distance remaining | `distance_remaining` | `nav2_panel.cpp:1466-1467` |
| Time taken | `navigation_time` | `nav2_panel.cpp:1468-1469` |
| Recoveries | `number_of_recoveries` | `nav2_panel.cpp:1470-1471` |
| Poses remaining | `number_of_poses_remaining`，仅 ThroughPoses | `nav2_panel.cpp:1451-1457` |

<strong>`FollowPath`、`NavigateToPose` 与 `NavigateThroughPoses` action feedback 能提供剩余路径长度、命令速度、当前 pose、导航耗时、ETA 和 recovery 次数，但未定义累计行驶距离、路径完成百分比等过程字段</strong>（`nav2_msgs/action/FollowPath.action:25-27`；`nav2_msgs/action/NavigateToPose.action:14-19`；`nav2_msgs/action/NavigateThroughPoses.action:15-21`）。

---

<a name="nav2-section-18"></a>

## 6. 结论

1. Controller Server 通过 Goal Checker plugin 判定当前状态是否达到 `FollowPath` 路径终点；位置、姿态、速度条件由具体插件及其参数决定。
2. Progress Checker 检测时间窗口内的平移或转角变化。检测失败形成 `FollowPath::FAILED_TO_MAKE_PROGRESS`，后续 recovery 由 BT 编排。
3. Controller Server 通过 `FollowPath` action feedback 提供剩余路径长度和命令速度；BT Navigator 通过顶层 Navigate action feedback 独立提供当前 pose、导航时间、ETA、recovery 次数和剩余距离。
4. RViz Nav2 Panel 仅显示 Navigate action feedback，不承担 ETA 和剩余距离计算。

---

<a name="nav2-section-19"></a>

## 附录 A：概念辨析

| 概念 | 准确定义 | 常见混淆 | 正文出处 |
|---|---|---|---|
| Goal Checker | 判断当前状态是否满足路径终点容差 | 不等同于 Controller Plugin；后者生成速度 | 3.1、3.2 |
| Progress Checker | 判断时间窗口内是否产生足够运动 | 不判断是否沿路径前进，也不直接执行 recovery | 4.1～4.4 |
| `FollowPath` 成功 | Controller Server 的 Goal Checker 判定成功 | 不等同于任意 BT 均已完成 | 第 2 章、3.1 |
| Navigate 成功 | 整棵导航 BT 返回成功 | BT Navigator 不再次执行独立的物理到达检查 | 第 2 章 |
| `distance_to_goal` | Controller Server 计算的 FollowPath 剩余路径长度 | 不直接转发为 Navigate feedback | 5.1、5.2 |
| `distance_remaining` | BT Navigator 基于 blackboard 路径计算的剩余长度 | 与 `distance_to_goal` 算法相似，但生成层级和数据源不同 | 5.2 |
| ETA | BT Navigator 计算的恒速外推值 | RViz Panel 只显示该字段 | 5.2、5.3 |

<a name="nav2-section-20"></a>

## 附录 B：参数速查

| 插件 | 参数 | 默认值 | 单位 | 源码依据 |
|---|---|---:|---|---|
| SimpleGoalChecker | `xy_goal_tolerance` | `0.25` | m | `nav2_controller/plugins/simple_goal_checker.cpp:55-89` |
| SimpleGoalChecker | `yaw_goal_tolerance` | `0.25` | rad | `simple_goal_checker.cpp:55-89` |
| SimpleGoalChecker | `stateful` | `true` | — | `simple_goal_checker.cpp:55-89` |
| SimpleGoalChecker | `symmetric_yaw_tolerance` | `false` | — | `simple_goal_checker.cpp:55-89` |
| PositionGoalChecker | `xy_goal_tolerance` | `0.25` | m | `nav2_controller/plugins/position_goal_checker.cpp:28-54` |
| PositionGoalChecker | `stateful` | `true` | — | `position_goal_checker.cpp:28-54` |
| StoppedGoalChecker | `trans_stopped_velocity` | `0.25` | m/s | `nav2_controller/plugins/stopped_goal_checker.cpp:53-76` |
| StoppedGoalChecker | `rot_stopped_velocity` | `0.25` | rad/s | `stopped_goal_checker.cpp:53-76` |
| SimpleProgressChecker | `required_movement_radius` | `0.5` | m | `nav2_controller/plugins/simple_progress_checker.cpp:30-48` |
| SimpleProgressChecker | `movement_time_allowance` | `10.0` | s | `simple_progress_checker.cpp:30-48` |
| PoseProgressChecker | `required_movement_angle` | `0.5` | rad | `nav2_controller/plugins/pose_progress_checker.cpp:33-43` |
