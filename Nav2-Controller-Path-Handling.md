# Nav2 Controller体系与路径处理

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 概述](#nav2-section-01)
- [2. Controller Server](#nav2-section-02)
  - [2.1 Plugin](#nav2-section-03)
  - [2.2 主循环时序](#nav2-section-04)
  - [2.3 `computeAndPublishVelocity` 时序](#nav2-section-05)
  - [2.4 输入数据的获取与处理](#nav2-section-06)
- [3. Controller Plugin 接口](#nav2-section-09)
  - [3.1 接口方法](#nav2-section-10)
  - [3.2 与 Behavior Plugin 的差异](#nav2-section-11)
  - [3.3 常见设计模式](#nav2-section-12)
- [4. Controller 中的 path 处理](#nav2-section-13)
  - [4.1 数据流](#nav2-section-14)
  - [4.2 Planner 输出的 path 特征](#nav2-section-15)
  - [4.3 PathHandler — 路径裁剪与帧转换详解](#nav2-section-16)
  - [4.4 碰撞检测集成](#nav2-section-17)
- [5. 参考文件](#nav2-section-18)

<a name="nav2-section-01"></a>

### 1. 概述

Nav2 中，以 Controller Server + Plugin 的形式，对控制算法进行管理和应用。具体地，Controller Server 运行 `follow_path` action 循环，按 `controller_frequency` 周期计算并发布速度，Controller Server 的主循环时序见本报告 2.2。

与 Planner Server 不同，Controller Server 职能更为复杂，因此 Nav2 对其不同职能也进行了解耦，其内部加载共三种插件，详见 2.1。

在开发控制算法，并集成至 Nav2 的过程中，一般主要关注 Controller Plugin 的实现。Controller Plugin 承载具体的控制算法，一般地，其以全局路径（`path`）作为输入，以速度指令（`/cmd_vel_nav`）作为输出。

<a name="nav2-section-02"></a>

### 2. Controller Server

<a name="nav2-section-03"></a>

#### 2.1 Plugin

ControllerServer 不仅加载 Controller 插件，还通过 pluginlib 管理另外两类辅助插件：

| 插件                 | 基类                         | 职责                                                         | 典型实现                |
| -------------------- | ---------------------------- | ------------------------------------------------------------ | ----------------------- |
| **Controller**       | `nav2_core::Controller`      | 控制（路径跟踪）算法                                         | RPP, DWB, MPPI, TEB     |
| **Goal Checker**     | `nav2_core::GoalChecker`     | 判定目标是否到达，不同任务可能有不同的到达条件               | `SimpleGoalChecker`     |
| **Progress Checker** | `nav2_core::ProgressChecker` | 检测机器人是否卡住， 触发 action fail （一般后续由上层行为树进行 recovery） | `SimpleProgressChecker` |

ControllerServer 在 `on_configure()` 中分别通过四个独立的 `pluginlib::ClassLoader` 加载它们，在 YAML 中并列配置，一种典型配置如下：

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    goal_checker_plugins: ["general_goal_checker"]
    progress_checker_plugins: ["progress_checker"]
    path_handler_plugins: ["PathHandler"]
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    general_goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
    PathHandler:
      plugin: "nav2_controller::FeasiblePathHandler"
```

<a name="nav2-section-04"></a>

#### 2.2 主循环时序

```mermaid
sequenceDiagram
    participant BT as BT Navigator
    participant CS as ControllerServer
    participant CM as Costmap2DROS(local)
    participant GC as GoalChecker Plugin
    participant CAV as computeAndPublishVelocity()

    BT->>CS: 发送 FollowPath Goal
    CS->>CS: computeControl() 选择 controller/goal_checker/progress_checker/path_handler
    CS->>CS: setPlannerPath(path) + progress_checker.reset()

    loop 控制周期 (controller_frequency)
        CS->>CM: waitForCostmap() / waitUntilCurrent()
        Note right of CM: Costmap 由 mapUpdateLoop 后台线程更新

        CS->>CS: updateGlobalPath() (处理 preemption / path 更新)
        CS->>CAV: computeAndPublishVelocity()
        CAV-->>CS: success / throw exception

        CS->>GC: isGoalReached(pose, goal, velocity, transformed_plan)
        GC-->>CS: true / false

        alt goal reached
            CS-->>BT: succeeded_current()
        end
    end
```

<a name="nav2-section-05"></a>

#### 2.3 `computeAndPublishVelocity` 时序

```mermaid
sequenceDiagram
    participant CS as ControllerServer
    participant PC as ProgressChecker Plugin
    participant PH as PathHandler Plugin
    participant CTRL as Controller Plugin
    participant CMD as /cmd_vel Publisher

    CS->>CS: getRobotPose()
    CS->>PC: check(pose)
    PC-->>CS: pass / fail

    alt progress check fail
        CS-->>CS: throw FailedToMakeProgress
    else progress check pass
        CS->>PH: findPlanSegment() + transformLocalPlan() + getTransformedGoal()
        PH-->>CS: transformed_global_plan + goal
        CS->>CTRL: computeVelocityCommands(...)
        CTRL-->>CS: cmd_vel
        CS->>CMD: publishVelocity(cmd_vel)
    end
```

<a name="nav2-section-06"></a>

#### 2.4 输入数据的获取与处理

<a name="nav2-section-07"></a>

##### 2.4.1 局部地图

local costmap 的更新不在 Controller Server 循环中主动触发，而由 `Costmap2DROS` 后台线程周期更新；`controller_server` 仅等待 costmap 处于 current 状态。

<a name="nav2-section-08"></a>

##### 2.4.2 机器人状态

对于机器人的状态，一般来说控制算法仅关心当前位姿和当前速度。在 Nav2 设计中，Controller 每帧收到的 `pose` 和 `velocity` 来自**两条独立路径**，不经滤波。其中 `pose` 一般来源为 `TF lookup` ，而 `velocity` 来源于 Controller Server 订阅的最新 `/odom` ，其流程如下：

```
/odom (nav_msgs/Odometry)
  │
  ▼
OdomSubscriber::odomCallback()                          ← ControllerServer 自身的回调
  │ 提取 msg->twist.twist.linear.x/y, angular.z
  │ 存入 odom_vel_ (Twist2DStamped, mutex 保护)
  ▼
odom_sub_->getTwist()                                   ← 主循环取最新缓存值（不检查 timestamp）
  │
  ▼
getThresholdedTwist()                                   ← 低于阈值归零（消除静态噪声）
  │
  ▼
twist2Dto3D()                                           ← Twist2D → geometry_msgs::Twist
  │
  ▼
controller->computeVelocityCommands(pose, velocity, goal_checker)
                                     ▲       ▲
                              TF lookup       odom topic
                               (位姿来源)      (速度来源)
```

特性：

- **pose 和 velocity 解耦**——pose 从 TF 查，velocity 从 odom topic 读（同一周期内两者时间戳可能不一致）。
- **不作滤波**——仅阈值归零消除静态噪声。
- **不保证数据时效**——`getTwist()` 返回 odom 回调最近写入的值，不检查 stamp，odom 掉帧时 controller 可能拿到旧数据。
- **线程安全**——`odomCallback` 写入和 `getTwist()` 读取通过 `std::mutex` 保护。
- **回调归属**——`OdomSubscriber` 是 ControllerServer 内部用 `node->create_subscription` 创建的工具对象。在 composition 模式下回调由容器 executor 调度。

<a name="nav2-section-09"></a>

### 3. Controller Plugin 接口

<a name="nav2-section-10"></a>

#### 3.1 接口方法

Controller Plugin 规定了7个虚方法，均必须在具体的类中予以实现。

```cpp
class Controller {
public:
  // 生命周期 — 初始化，读参数，创建 PathHandler/CollisionChecker
  virtual void configure(LifecycleNode::WeakPtr parent, std::string name,
                         shared_ptr<TF Buffer>, shared_ptr<Costmap2DROS>) = 0;

  virtual void activate() = 0;
  virtual void deactivate() = 0;
  virtual void cleanup() = 0;

  // 接收全局路径（map 系，所有中间点 orientation 为单位四元数）
  virtual void setPlan(const nav_msgs::msg::Path & path) = 0;

  // ★ 核心：给定当前位姿和速度，返回 TwistStamped
  //     pose = 机器人当前位姿（costmap global frame 系，local costmap 下为 odom）
  //     velocity = 滤波后的 odometry 速度
  //     goal_checker = 用于获取容忍度 + 可选的状态判定
  virtual geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    GoalChecker * goal_checker) = 0;

  // 动态速度限制
  virtual void setSpeedLimit(const double & speed_limit, const bool & percentage) = 0;
};
```

<a name="nav2-section-11"></a>

#### 3.2 与 Behavior Plugin 的差异

| 维度     | Behavior Plugin                | Controller Plugin                                        |
| -------- | ------------------------------ | -------------------------------------------------------- |
| 宿主     | `behavior_server`              | `controller_server`                                      |
| 基类     | `TimedBehavior<Action>`        | `nav2_core::Controller`                                  |
| 执行模式 | `onRun` + `onCycleUpdate` 循环 | 每帧 `computeVelocityCommands` 一次                      |
| 输出     | Action Result（含 error_code） | `TwistStamped`（cmd_vel）                                |
| 输入     | 自定义 Action Goal             | pose + velocity + goal_checker（path 通过 setPlan 注入） |
| 注册方式 | pluginlib → BehaviorServer     | pluginlib → ControllerServer                             |

Behavior侧的宿主生命周期、BT包装与插件注册见 [Nav2 Behavior机制与插件开发](Nav2-Behavior-Plugins)，可用于比较两种扩展接口的职责边界。

<a name="nav2-section-12"></a>

#### 3.3 常见设计模式

| 模式           | 场景                                          | 代表实现                   |
| -------------- | --------------------------------------------- | -------------------------- |
| **直接跟踪**   | 标准路径跟踪算法                              | RPP, DWB, MPPI             |
| **装饰器**     | 在现有 controller 前加前处理，不改 path       | RotationShimController     |
| **路径预处理** | 需要修改/优化 global path 后再交给 controller | （可参考 Smoother 的做法） |

<a name="nav2-section-13"></a>

### 4. Controller 中的 path 处理

<a name="nav2-section-14"></a>

#### 4.1 数据流

`path` 在 Controller 内经处理，最终输出 `/cmd_vel` 的典型流程如下：

```
setPlan(path)                                            ← frame_id = "map"，无朝向信息
  │  PathHandler::setPlan(path)                          〛 存储到内部 global_plan_
  ▼
PathHandler::transformGlobalPlan()                       ← 内部三步转换：
  │   ① pose (odom) → robot_pose (map)                  〛 用于找路径最近点
  │   ② 找最近段 + 裁剪超出 local costmap 的部分
  │   ③ plan points (map) → local (base_link)           〛 输出给 controller
  │     同时从 global_plan_ 中删除已走过的点（pruning）
  ▼
Carrot 点查找（仅部分控制算法需要）                         ← 沿 transformed_plan 前看 lookahead_distance
  │                                                       （transformed_plan 已在 base_link 系）
  ▼
Controller 算法                                          ← 曲率控制 / 纯追踪 / ALOS / MPPI ...
  │
  ▼
CollisionChecker::isCollisionFree()                     ← footprint 碰撞检测
  │
  ▼
TwistStamped 输出                                        ← 发布 /cmd_vel
```

**参考系：**

| 参数                                 | 参考系                         | 说明                                   |
| ------------------------------------ | ------------------------------ | -------------------------------------- |
| `setPlan(path)`                      | `map`                          | 全局规划器输出，`path.header.frame_id` |
| `computeVelocityCommands(pose, ...)` | `odom`（costmap global frame） | `costmap_ros_->getRobotPose()` 返回    |
| `transformGlobalPlan()` 返回值       | `base_link`                    | PathHandler 内部从 map 转系            |
| `cmd_vel` 发布                       | `base_link`                    | `cmd_vel.header.frame_id`              |

**典型控制算法（RPP）运行时序图如下：**

```mermaid
sequenceDiagram
    participant CS as ControllerServer
    participant CTRL as Controller Plugin
    participant PH as PathHandler
    participant CC as CollisionChecker
    participant PUB as /cmd_vel

    CS->>CTRL: setPlan(path) (map 系)
    CTRL->>PH: setPlan(path)
    PH-->>PH: 存储到 global_plan_

    loop 每周期 (20Hz)
        CS->>CTRL: computeVelocityCommands(pose, speed, goal_checker)
        Note over CTRL,PH: pose 在 odom 系

        CTRL->>PH: transformGlobalPlan(pose, search_dist)
        PH->>PH: ① pose(odom) → robot_pose(map)
        PH->>PH: ② 找最近段 + 裁剪超出 costmap
        PH->>PH: ③ plan points(map) → local(base_link)
        PH->>PH: ④ pruning: 删除已走过点
        PH-->>CTRL: transformed_plan (base_link 系)

        rect rgb(240, 248, 255)
            Note over CTRL,CC: ★ computeVelocityCommands 实际控制算法 ★
            CTRL->>CTRL: ⑤ 找 carrot 点 (lookahead)
            CTRL->>CTRL: ⑥ curvature → linear_vel + angular_vel → TwistStamped
            Note over CTRL: 产生 /cmd_vel
        end

        CTRL->>CC: ⑦ isCollisionFree(cmd_vel)
        CC-->>CTRL: pass / throw NoValidControl
        CTRL-->>CS: TwistStamped (cmd_vel)
        CS->>PUB: publish /cmd_vel
    end
```

<a name="nav2-section-15"></a>

#### 4.2 Planner 输出的 path 特征

| 属性              | 惯例值                                                       |
| ----------------- | ------------------------------------------------------------ |
| `header.frame_id` | `map`                                                        |
| 点密度            | costmap 分辨率（一般为~0.05m），**不做抽稀**                 |
| 中间点朝向        | 全部单位四元数 `(0,0,0,1)`，无朝向信息                       |
| 最后一个点朝向    | 由 planner 的 `smoothApproachToGoal()` + `use_final_approach_orientation_` 设置 |
| 朝向插值          | **完全由 Controller 负责**                                   |

<a name="nav2-section-16"></a>

#### 4.3 PathHandler — 路径裁剪与帧转换详解

PathHandler **不是** Nav2 的 pluginlib 插件，而是每个 controller 内部用 `make_unique` 直接创建的本地工具类。其作用一般为：

* 裁减 `path` ：去除机器人已经走过的部分（一般靠求取最近点），以及超出 local costmap 范围的部分；
* 转换坐标：将 `path` 由 map 坐标转为 baselink 坐标（即转换为以机器人为原点的坐标）。

**不同 controller 各有其 PathHandler 实现**，API 也不一定统一：

| Controller         | PathHandler 来源                                          | 关键 API                                                     |
| ------------------ | --------------------------------------------------------- | ------------------------------------------------------------ |
| RPP                | `nav2_regulated_pure_pursuit_controller/path_handler.hpp` | `setPlan(path)` → `transformGlobalPlan(pose, search_dist)`   |
| MPPI               | `nav2_mppi_controller/tools/path_handler.hpp`             | `setPath(path)` → `transformPath(pose)` 返回 `PathRange` 迭代器对 |
| GracefulController | `nav2_graceful_controller/path_handler.hpp`               | 独立实现                                                     |

以下以 RPP 的 `PathHandler` 为例（`src/navigation2/nav2_regulated_pure_pursuit_controller/src/path_handler.cpp`），说明其工作原理。

**setPlan：接收并存储**

```cpp
// path_handler.hpp:80
void setPlan(const nav_msgs::msg::Path & path) { global_plan_ = path; }
```

仅做赋值。`global_plan_` 是 PathHandler 的私有成员，在 `transformGlobalPlan()` 中逐步 Consumption（pruning）。

**transformGlobalPlan：裁剪 + 转系**

```cpp
nav_msgs::msg::Path PathHandler::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose,   // 当前 robot pose（odom 系）
  double max_robot_pose_search_dist,               // 沿路径最大搜索距离（默认 10m）
  bool reject_unit_path = false);
```

**步骤：**

|      | 操作                          | 代码位置  | 说明                                                        |
| ---- | ----------------------------- | --------- | ----------------------------------------------------------- |
| 1    | 空路径检测                    | `:53`     | `global_plan_.poses.empty()` → 抛 `InvalidPath`             |
| 2    | 单点路径检测                  | `:57`     | `poses.size() == 1` → 抛 `InvalidPath`                      |
| 3    | **pose 转至 path 所在坐标系** | `:63`     | `pose (odom) → robot_pose (map)`                            |
| 4    | 找路径最近点                  | `:67-79`  | 沿路径前搜 `max_robot_pose_search_dist` m，取欧氏距离最小点 |
| 5    | 保证至少剩余 2 点             | `:84-88`  | 避免剪到只剩 1 点（无法插值切线方向）                       |
| 6    | **裁剪超出 costmap 的点**     | `:91-96`  | 距 robot 超过 `max_costmap_extent` 的点不转换               |
| 7    | **逐点从 map → base_link**    | `:98-109` | Lambda `transformGlobalPoseToLocal`，每点做 TF transform    |
| 8    | **路径 pruning**              | `:122`    | 从 `global_plan_` 删除已走过的点（下次调用不再搜索）        |

<a name="nav2-section-17"></a>

#### 4.4 碰撞检测集成

Controller 输出 `cmd_vel` 后，由 ControllerServer 发布到 `/cmd_vel`。但 Controller 内部在输出前通常自检碰撞：

```cpp
// RPP 风格：用 FootprintCollisionChecker 仿真前瞻时间内的运动
if (!collision_checker_->isCollisionFree(
      footprint, pose_x, pose_y, target_yaw,
      costmap_ros_->getLayeredCostmap(), base_frame_id)) {
    throw nav2_core::NoValidControl("collision ahead");
}
```

- `FootprintCollisionChecker` 在 `configure()` 中创建，`costmap->footprintCost(x, y, yaw)` 核心为查表操作（O(footprint_cells)），在 20Hz 内可行。
- 如果碰撞检测失败，抛 `NoValidControl` → ControllerServer 会按 `failure_tolerance_`（默认 0.3s）重试，超限则 action failed。

<a name="nav2-section-18"></a>

### 5. 参考文件

| 组件                   | 路径                                                         |
| ---------------------- | ------------------------------------------------------------ |
| ControllerServer 实现  | `src/navigation2/nav2_controller/src/controller_server.cpp`  |
| Controller 接口        | `src/navigation2/nav2_core/include/nav2_core/controller.hpp` |
| RPP Controller         | `src/navigation2/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp` |
| RotationShimController | `src/navigation2/nav2_rotation_shim_controller/src/nav2_rotation_shim_controller.cpp` |
| RPP PathHandler        | `src/navigation2/nav2_regulated_pure_pursuit_controller/src/path_handler.cpp` |
| GoalChecker 接口       | `src/navigation2/nav2_core/include/nav2_core/goal_checker.hpp` |
| ProgressChecker 接口   | `src/navigation2/nav2_core/include/nav2_core/progress_checker.hpp` |
