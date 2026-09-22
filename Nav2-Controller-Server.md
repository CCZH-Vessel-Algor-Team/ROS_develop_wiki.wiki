# Nav2 Controller Server执行流程

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 概述](#nav2-section-01)
- [2. 主循环时序](#nav2-section-02)
  - [`computeAndPublishVelocity()` 子流程](#nav2-section-03)

<a name="nav2-section-01"></a>

## 1. 概述

- `controller_server` 运行 `follow_path` action 循环，按 `controller_frequency` 周期计算并发布速度。
- 其内部会加载并使用四类插件：
  - **Controller**：控制算法
  - **Goal Checker**：目标到达检查，比如某些任务要求位置/朝向均满足目标，某些任务只要求到达位置
  - **Progress Checker**：一般用于检查机器人是否卡住（停滞）
  - **Path Handler**：一般用于对planner生成的轨迹再处理，使其更适宜作为 controller 的输入
- local/global costmap 的更新不在本循环中主动触发，而由 `Costmap2DROS` 后台线程周期更新；`controller_server` 仅等待 costmap 处于 current 状态。

<a name="nav2-section-02"></a>

## 2. 主循环时序

`controller_server` 的主循环逻辑如下，其中 goal checker 决定何时退出控制流程，返回 `success` ，而 progress checker 决定何时退出控制流程，返回 `failure` 让 revovery 子树介入。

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

<a name="nav2-section-03"></a>

### `computeAndPublishVelocity()` 子流程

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

路径裁剪、坐标转换和插件内部处理的具体展开见 [Controller中的path处理](Nav2-Controller-Path-Handling#nav2-section-13)。
