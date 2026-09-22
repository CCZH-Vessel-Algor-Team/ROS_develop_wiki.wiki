# Nav2多路点导航机制

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 引言](#nav2-section-01)
  - [1.1 术语约定](#nav2-section-02)
  - [1.2 关键技术问题](#nav2-section-03)
- [2. 分层对象模型与数据接口](#nav2-section-04)
  - [2.1 对象关系与功能层级](#nav2-section-05)
  - [2.2 数据接口](#nav2-section-06)
- [3 Navigate Through Poses 实现细节](#nav2-section-07)
  - [3.1 端到端数据流](#nav2-section-08)
  - [3.2 Planner Server 工作流程](#nav2-section-09)
  - [3.3 BT 层目标推进与动态目标替换机制](#nav2-section-10)
- [4. 结论](#nav2-section-13)
- [参考源码](#nav2-section-14)

<a name="nav2-section-01"></a>

## 1. 引言

本文旨在梳理 Nav2 Navigate Through Poses（多路点导航）的实现机制。在 Navigation2 中，与单 pose goal 不同，<strong>多路点导航的功能并非全部由底层插件完成，而是解耦由多个层级共同实现</strong>：BT 调度层负责目标管理与推进；planner server 负责分段规划与路径拼接；planner plugin 仅负责单段 `createPlan(start, goal)`，不携带多路点序列上下文。

目标读者为本项目开发人员，应熟悉 ROS 2 action、Nav2 lifecycle 与 Behavior Tree 基本概念。

<a name="nav2-section-02"></a>

### 1.1 术语约定

- 通过点（viapoint）：NavigateThroughPoses goal 中的目标位姿序列成员；序列末位成员同时充当最终目标。
- 通过（passed）：机器人与某前导目标位姿的欧氏距离不超过配置半径；该判定不含方向性越界检测。
- 目标推进（goal progression）：机器人通过前导目标后，剩余目标集合收缩的过程；本机制中不存在显式目标索引游标。
- 拼接路径（concatenated path）：planner server 将各分段规划结果顺序串联得到的单条 `nav_msgs/Path`。
- 分段规划（segment-wise planning）：以相邻两点为一组 start/goal 逐段调用 planner plugin 的规划方式。
- 动态目标替换（dynamic goal replacement）：在途 NavigateThroughPoses 被新 action goal 抢占后，目标数组整体重写的机制。

<a name="nav2-section-03"></a>

### 1.2 关键技术问题

本文围绕以下技术问题展开：

1. 多路点处理的分层职责划分；
2. 目标数组到单条路径的转换规则；
3. BT 层目标推进与动态目标替换的实现机制；

<a name="nav2-section-04"></a>

## 2. 分层对象模型与数据接口

<a name="nav2-section-05"></a>

### 2.1 对象关系与功能层级

Navigate through poses 涉及的所有主要对象，其类关系如图所示。

```mermaid
classDiagram
    class BtNavigator {
        持有两个 navigator 与一个 NavigatorMuxer
    }
    class NavigatorMuxer {
        +isNavigating() 双 navigator 互斥
    }
    class NavigateThroughPosesNavigator {
        +goalReceived() 加载 BT XML
        +initializeGoalPoses() 写 blackboard "goals"
    }
    class NavigateToPoseNavigator {
        +goalReceived() 加载 BT XML
        +initializeGoalPose() 写 blackboard "goal"
    }
    class BtActionServer {
        +executeCallback() BT 主循环
    }
    class RemovePassedGoals {
        +tick() 收缩 goals 数组
    }
    class ComputePathThroughPosesAction {
        +on_tick() goals 写入 goal_
        +on_success() path 写回 blackboard
    }
    class PlannerServer {
        +computePlanThroughPoses() 分段规划与拼接
        +getPlan() 单段 plugin 调用
    }
    class GlobalPlanner {
        <<interface>>
        +createPlan(start, goal) Path
    }
    class FollowPathAction {
        +on_wait_for_result() 检测 path 变化
    }
    class ControllerServer {
        +computeControl() 消费单条 path
    }
    class WaypointFollower {
        +followWaypoints() 逐点循环 NavigateToPose
    }

    BtNavigator *-- NavigateThroughPosesNavigator
    BtNavigator *-- NavigateToPoseNavigator
    BtNavigator *-- NavigatorMuxer
    NavigateThroughPosesNavigator --> NavigatorMuxer : 互斥查询
    NavigateToPoseNavigator --> NavigatorMuxer : 互斥查询
    NavigateThroughPosesNavigator *-- BtActionServer
    BtActionServer ..> RemovePassedGoals : tick
    BtActionServer ..> ComputePathThroughPosesAction : tick
    BtActionServer ..> FollowPathAction : tick
    ComputePathThroughPosesAction ..> PlannerServer : action 调用
    PlannerServer --> GlobalPlanner : 每段一次 createPlan
    FollowPathAction ..> ControllerServer : action 调用
    WaypointFollower ..> NavigateToPoseNavigator : 逐点 NavigateToPose
```

其中，`BtNavigator` 同时创建两个 navigator 实例并各自持有 `BtActionServer`；navigator 经 muxer 指针做互斥查询（同文件 249-275）。planner server 侧 action server 名为 `compute_path_through_poses`；`ControllerServer` 侧同名 server 为 `follow_path`。两台 server 与 navigator 之间不存在直接持有关系，耦合只发生在 BT 节点的 action 调用上。

所涉及的各功能层级职责与对应源码位置见下表：

| 功能层级 | 职责 | 对应源码 |
|---|---|---|
| BT 调度层（bt_navigator + BT XML + BT plugins） | 目标管理与推进（goals 数组收缩）、周期重规划、动态目标替换、恢复行为 | `src/navigation2/nav2_bt_navigator/src/navigators/navigate_through_poses.cpp`、`src/navigation2/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml` |
| Planner server（nav2_planner） | 分段规划与拼接：逐段单段规划，结果顺序串联为一条路径 | `src/navigation2/nav2_planner/src/planner_server.cpp:366-446` |
| Planner plugin（nav2_core::GlobalPlanner） | 单段规划，接口仅有 `createPlan(start, goal)` | `src/navigation2/nav2_core/include/nav2_core/global_planner.hpp:70-78` |
| Waypoint follower（独立能力） | 独立 action `follow_waypoints`，内部逐点发送 NavigateToPose，不参与 through-poses 流程 | `src/navigation2/nav2_waypoint_follower/src/waypoint_follower.cpp:67-79、150-207、258-272` |

<a name="nav2-section-06"></a>

### 2.2 数据接口

Navigate through poses 功能主要涉及三个 action 接口（`src/navigation2/nav2_msgs/action/`），其中多目标数组只存在于前两级 action 的 goal 中；FollowPath 与 planner plugin 一样只负责单段路径的生成：

| Action |  | 字段 | 位置 |
|---|---|---|---|
| NavigateThroughPoses | goal | `geometry_msgs/PoseStamped[] poses`；`string behavior_tree` | `NavigateThroughPoses.action:2-3` |
| / | feedback | `current_pose`、`navigation_time`、`estimated_time_remaining`、`number_of_recoveries`、`distance_remaining`、`number_of_poses_remaining` | 同文件 8-14 |
| ComputePathThroughPoses | goal | `geometry_msgs/PoseStamped[] goals`；`geometry_msgs/PoseStamped start`；`string planner_id`；`bool use_start` | `ComputePathThroughPoses.action:2-5` |
| / | result | `nav_msgs/Path path`；`builtin_interfaces/Duration planning_time` | 同文件 8-9 |
| FollowPath | goal | `nav_msgs/Path path`（单条）；`string controller_id`；`string goal_checker_id` | `FollowPath.action:2-5` |
| / | feedback / result | 逐周期速度指令统计 / `std_msgs/Empty` | 同文件 7-11 |

<a name="nav2-section-07"></a>

## 3 Navigate Through Poses 实现细节

<a name="nav2-section-08"></a>

### 3.1 端到端数据流

```mermaid
sequenceDiagram
    participant C as 客户端
    participant BTN as NavigateThroughPosesNavigator
    participant BB as Blackboard
    participant RPG as RemovePassedGoals
    participant CPT as ComputePathThroughPoses BT 节点
    participant PS as PlannerServer
    participant PL as GlobalPlanner plugin
    participant FP as FollowPath BT 节点
    participant CS as ControllerServer

    C->>BTN: NavigateThroughPoses goal {poses[], behavior_tree}
    BTN->>BB: set("goals", goal.poses)
    loop BT 主循环（RateController 0.333 Hz 触发规划子树）
        RPG->>BB: 读 "goals"，剔除已通过前导点后写回
        CPT->>PS: action goal {goals, planner_id}
        PS->>PS: start = 机器人实时位姿（默认 BT 下 use_start=false）
        loop 每个剩余目标 i
            PS->>PL: createPlan(curr_start, goals[i])
            PL-->>PS: curr_path
            PS->>PS: concat_path 顺序串联
        end
        PS-->>CPT: result.path = 拼接路径
        CPT->>BB: set("path", result.path)
        FP->>CS: FollowPath goal {path}
        CS-->>FP: 执行中新 path 到达即被抢占替换
    end
    CS-->>FP: 到达当前拼接路径末端，goal checker 判定成功
    FP-->>BTN: BT 返回 SUCCEEDED
    BTN-->>C: NavigateThroughPoses 成功
```

其中有以下关键细节：

1. **默认 BT 以机器人实时位姿为规划起点**。默认 BT XML 未连接 `start` 端口，BT 节点仅在 `start` 端口读取成功时才置 `use_start=true`；planner server 在 `use_start=false` 时调用 `costmap_ros_->getRobotPose()`。自定义 BT 连接 `start` 端口时该行为改变。
2. **FollowPath 在等待结果期间感知 path 变化**。`on_wait_for_result` 每轮重读 blackboard `path`，与在途 goal 不同且非空时置 `goal_updated_`，下一循环以新路径重新发送；controller server 侧接受 pending goal 并以新路径调用 `setPlannerPath()` 完成在途替换。
3. **成功链路以 FollowPath action 成功为结束条件**。ControllerServer 依据当前拼接路径末端位姿与 goal checker 判定到达；`GlobalPlanner` 接口不保证规划路径末端与原始目标位姿严格相等，判定基准是路径末端而非 goals 数组元素。

路径末端的容差与 Goal Checker 插件选择见 [Goal Checker](Nav2-Goal-Progress-Feedback#nav2-section-05)，用于区分通过点推进与最终到达判定。

<a name="nav2-section-09"></a>

### 3.2 Planner Server 工作流程

Planner Server 在多目标处理中，其主接口为 `computePlanThroughPoses`，其工作本质上是将多目标看做连续的单段规划问题，并将单段规划结果依次拼接形成通过每个目标的连续 path，流程如图所示：

```mermaid
flowchart TD
    A[收到 goals 数组] --> B{goals 为空?}
    B -- 是 --> C[警告并 terminate_current，无 return]
    B -- 否 --> D[start = use_start ? goal.start : 机器人位姿]
    C --> D
    D --> E[i = 0]
    E --> F{存在第 i 个目标?}
    F -- 是 --> G[curr_start = i==0 ? start : 上一段拼接路径末位姿]
    G --> H[起点与目标变换到 global frame]
    H --> I[getPlan: plugin createPlan 单段规划]
    I --> J{该段路径非空?}
    J -- 否 --> K[整个 action abort]
    J -- 是 --> L[concat_path 顺序 insert 该段全部位姿]
    L --> M[i = i + 1]
    M --> F
    F -- 否 --> N[publish 拼接路径并 succeed]
```

流程中有以下关键细节：

1. **分段调用次数以 N 为上界**。成功完成全部分段时，N 个目标产生 N 次 `createPlan` 调用（第一段为"起点→goals[0]"）；某段变换、规划或校验失败时，调用在该段终止，后续目标不再规划。
2. **段间起点复用规划终点**。段 i>0 的起点取上一段**拼接路径的末位姿**（即上一段的规划终点，而非原始通过点），源码注释说明该选择用于容忍路径偏差。
3. **拼接不做段边界去重**。各段位姿顺序 `insert` 串联，无段边界去重后处理。若 planner 返回的后段路径首位姿等于传入 start，则段边界出现重复位姿；`GlobalPlanner` 接口不保证该条件，重复是否发生取决于具体 plugin 的端点行为。
4. **逐段校验、整体失败**。校验仅检查该段路径是否为空（同文件 340-363）；任一段返回空路径即终止整个 action，不产生部分路径（结果赋值与发布仅在循环全部完成后执行，同文件 432-446）。

plugin 侧接口为单一两参数方法：

```cpp
virtual nav_msgs::msg::Path createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) = 0;
```

plugin 在每次调用中只收到一段的起点与终点参数，接口不携带多路点序列上下文。

<a name="nav2-section-10"></a>

### 3.3 BT 层目标推进与动态目标替换机制

Navigate through poses 的功能实现中，BT 调度层主要负责通过点的到达判定，并根据到达情况削减剩余目标点。

<a name="nav2-section-11"></a>

#### 3.3.1 到达判定与目标点削减逻辑

默认 BT XML 的规划子树为：

```text
RateController hz="1"
  RecoveryNode(1) "ComputePathThroughPoses"
    ReactiveSequence
      RemovePassedGoals goals→goals radius=0.7     （:13）
      ComputePathThroughPoses goals→path           （:14）
```

`RemovePassedGoals`在每次规划 tick 前执行：空数组直接直通返回；非空时自前向后剔除与机器人当前位姿距离不超过 `radius` 的前导目标，循环条件 `goal_poses.size() > 1` 保证非空数组收缩后至少保留一个目标。目标推进由此实现为 **goals 数组的原地收缩**，剩余目标数经 action feedback 的 `number_of_poses_remaining` 对外可见。

<a name="nav2-section-12"></a>

#### 3.3.2 action 抢占逻辑

正在运行中的 NavigateThroughPoses 被新的 action goal 抢占时，navigator 的 preempt 处理仅在新旧 BT XML 同源时接受，随后 `initializeGoalPoses` 以新 `poses` **整体重写** blackboard `goals`。后续传播链路为：

1. 恢复子树中的 `GoalUpdated` 条件在首次 tick 保存 `goals` 快照，此后每次 tick 比较 blackboard 当前值与快照，变化即返回 SUCCESS，使进行中的 Spin/Wait/BackUp 恢复行为立即让位；
2. 下一次规划 tick 以新 goals 分段规划；
3. `FollowPathAction::on_wait_for_result` 感知 path 变化并经 controller server 抢占替换。

<a name="nav2-section-13"></a>

## 4. 结论

Navigate Through Poses 的多路点处理分布在两层：

* BT 调度层通过 goals 数组收缩实现目标推进，通过 action 抢占实现动态目标整体替换；
* planner server 通过"至多 N 次单段规划 + 规划终点起点复用 + 无段边界去重的串联"把目标数组转换成单条路径。

作为 server 的一部分，planner plugin 接口只有单段 `createPlan`，不携带多路点序列上下文。FollowPath 消费单条拼接路径并支持在途替换，到达判定基于路径末端与 goal checker。

<a name="nav2-section-14"></a>

## 参考源码

- `src/navigation2/nav2_bt_navigator/src/navigators/navigate_through_poses.cpp`
- `src/navigation2/nav2_bt_navigator/src/navigators/navigate_to_pose.cpp`
- `src/navigation2/nav2_bt_navigator/include/nav2_bt_navigator/navigator.hpp`
- `src/navigation2/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml`
- `src/navigation2/nav2_behavior_tree/plugins/action/remove_passed_goals_action.cpp`
- `src/navigation2/nav2_behavior_tree/plugins/action/compute_path_through_poses_action.cpp`
- `src/navigation2/nav2_behavior_tree/plugins/action/follow_path_action.cpp`
- `src/navigation2/nav2_behavior_tree/plugins/condition/goal_updated_condition.cpp`
- `src/navigation2/nav2_planner/src/planner_server.cpp`
- `src/navigation2/nav2_core/include/nav2_core/global_planner.hpp`
- `src/navigation2/nav2_controller/src/controller_server.cpp`
- `src/navigation2/nav2_msgs/action/NavigateThroughPoses.action`
- `src/navigation2/nav2_msgs/action/ComputePathThroughPoses.action`
- `src/navigation2/nav2_msgs/action/FollowPath.action`
- `src/navigation2/nav2_waypoint_follower/src/waypoint_follower.cpp`
