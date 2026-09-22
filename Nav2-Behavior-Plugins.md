# Nav2 Behavior机制与插件开发

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 概述](#nav2-section-01)
  - [1.1 类关系图](#nav2-section-02)
- [2. 调用栈](#nav2-section-03)
  - [2.1 初始化过程](#nav2-section-04)
  - [2.2 运行时过程（以Spin为例）](#nav2-section-05)
- [3. 设计细节（该章图表由AI基于源码生成，未经完全核实）](#nav2-section-06)
  - [3.1 TimedBehavior execute()](#nav2-section-07)
  - [3.2 服务端内部调用关系](#nav2-section-08)
  - [3.3 BT Action Node 状态机](#nav2-section-09)
  - [3.4 协议层设计](#nav2-section-10)
- [4. Behavior 开发简明指南](#nav2-section-14)
  - [4.1 包依赖](#nav2-section-15)
  - [4.2 文件清单](#nav2-section-16)
  - [4.3 各文件要点](#nav2-section-17)
  - [4.4 验证](#nav2-section-27)
- [5. 参考文件](#nav2-section-28)

<a name="nav2-section-01"></a>

## 1. 概述

类似 planner 和 controller ，对于一般意义上的 Nav2 Behavior ，Nav2也是采用了**双线并行/解耦**的设计。即 BT 客户端（Behavior Tree Plugin）和服务端（Behavior Plugin）进行解耦，调度由 BT navigator 负责，而具体行为通过具体 `.action` 接口调用服务端进行执行。

| 线         | 基类                  | 模板/中间层              | 具体类                              | 所在包                    |
| ---------- | --------------------- | ------------------------ | ----------------------------------- | ------------------------- |
| BT 客户端  | `BT::ActionNodeBase`  | `BtActionNode<ActionT>`  | `SpinAction`, `WaitAction`          | `nav2_behavior_tree`      |
| 服务端插件 | `nav2_core::Behavior` | `TimedBehavior<ActionT>` | `Spin`, `Wait`, `BackUp`, `SendSms` | `nav2_behaviors` 或自定包 |

**Behavior plugin**：<strong>跑在 `behavior_server` 里的插件，可以看作某种封装了具体动作逻辑的，可插拔的 Action Server。</strong>

* 从代码形态上看：

  * 是一个通过 `pluginlib` 导出的 C++ 插件类；
  * 一般继承自 `nav2_core::Behavior` 或 `nav2_behaviors::TimedBehavior`。

* 从系统结构和功能上看：

  * 与 planner/controller 插件不同，有自己独立的 ROS 2 Action 接口；
  * 本质仍然是 Action Server ，一般通过行为树节点调取，但也可以直接通过 `ros2 action send_goal` 等方式直接调取。



**Behavior Tree Plugin**：<strong>给 Nav2 行为树使用的，自定义的 BT 节点插件；本质上是 Behavior.CPP 的自定义节点（且大多数情况下为 Action Node）。</strong>

* 从代码形态上看：
  * 是一个继承自 BehaviorTree.CPP 节点基类的 C++ 类；
  * 若为 Action Node ，一般继承 `nav2_behavior_tree::BtActionNode<YourAction>` ，并封装 `BT::ActionNodeBase` 和一个 ROS2 Action Client；
  * 也可以是普通的 `BT::ControlNode` 或 `BT::DecoratorNode`；
  * 通过 `BT_REGISTER_NODES(factory)` 宏注册到 BT 工厂。
* 从系统结构和功能上看：
  * 为 `bt_navigator` 所加载，运行时作为行为树 XML 中的一个节点使用；
  * Action 型 BT Plugin（即 `BtActionNode` ）作为一个行为树节点，内部持有一个 ROS2 Action Client ，负责调用某个 Action Server 以实现特定功能。

<a name="nav2-section-02"></a>

### 1.1 类关系图

Behavior 二次开发涉及的常见类及类关系如下图所示。其中**实线三角**为继承，**实线菱形**为拥有，**虚线**为 ROS2 Action 通信。如需拓展新的 behavior ，一般情况下开发者仅需在图中具体类层增加**客户端/服务端**新子类即可（SpinAction / Spin ，SendSMSAction / SendSMS 等）

```mermaid
classDiagram
    direction TB

    %% ========== BT 客户端侧 ==========
    class BT_ActionNodeBase {
        BehaviorTree.CPP 框架
        +tick()* NodeStatus
        +halt()*
    }

    class BtActionNode~ActionT~ {
        nav2_behavior_tree
        +tick() NodeStatus
        +on_tick()
        +on_success() NodeStatus
        +on_aborted() NodeStatus
        +on_cancelled() NodeStatus
        +on_timeout()
        +increment_recovery_count()
        -action_client_ Client~ActionT~
        -goal_ ActionT.Goal
        -result_ WrappedResult
        +createActionClient(action_name)
    }

    class SpinAction {
        +initialize()
        +on_tick()
        goal_.target_yaw
        goal_.time_allowance
    }

    class SendSmsAction {
        +initialize()
        +on_tick()
        goal_.message
    }

    class ActionClient {
        rclcpp_action Client ActionT
        +async_send_goal(goal)
        +async_get_result(handle)
        +wait_for_action_server()
    }

    %% ========== 服务端侧 ==========
    class Behavior {
        nav2_core 接口
        +configure(parent, name, tf, local_cc, global_cc)*
        +activate()*
        +deactivate()*
        +cleanup()*
        +getResourceInfo()* CostmapInfoType
    }

    class TimedBehavior~ActionT~ {
        nav2_behaviors
        +configure(...)
        +execute()
        +onRun(goal)* ResultStatus
        +onCycleUpdate()* ResultStatus
        +onConfigure()
        +onCleanup()
        -action_server_ SimpleActionServer~ActionT~
        -vel_pub_ TwistPublisher
        Status enum: SUCCEEDED FAILED RUNNING
    }

    class Spin {
        +onRun(goal) ResultStatus
        +onCycleUpdate() ResultStatus
        getResourceInfo() → LOCAL
    }

    class BackUp {
        +onRun(goal) ResultStatus
        +onCycleUpdate() ResultStatus
        getResourceInfo() → LOCAL
    }

    class SendSms {
        +onRun(goal) ResultStatus
        +onCycleUpdate() ResultStatus
        getResourceInfo() → NONE
    }

    class SimpleActionServer {
        nav2_ros_common
        +succeeded_current(result)
        +terminate_current(result)
        +terminate_all(result)
        +get_current_goal() Goal
        +activate() / deactivate()
    }

    class BehaviorServer {
        nav2_behaviors
        LifecycleNode
        -behaviors_ vector BehaviorPtr
        -plugin_loader_ ClassLoader
        +loadBehaviorPlugins()
        +configureBehaviorPlugins()
    }

    %% ========== 关系 ==========
    BT_ActionNodeBase <|-- BtActionNode : 继承
    BtActionNode <|-- SpinAction : ActionT=Spin
    BtActionNode <|-- SendSmsAction : ActionT=SendSms
    BtActionNode *-- ActionClient : owns action_client_

    Behavior <|-- TimedBehavior : 实现接口
    TimedBehavior <|-- Spin : ActionT=Spin
    TimedBehavior <|-- BackUp : ActionT=BackUp
    TimedBehavior <|-- SendSms : ActionT=SendSms
    TimedBehavior *-- SimpleActionServer : owns action_server_

    BehaviorServer *-- Behavior : pluginlib 加载并持有

    SpinAction ..> Spin : ROS2 Action<br/>同 ActionT 通信
    SendSmsAction ..> SendSms : ROS2 Action
    ActionClient ..> SimpleActionServer : DDS 通信
```

<a name="nav2-section-03"></a>

## 2. 调用栈

<a name="nav2-section-04"></a>

### 2.1 初始化过程

虽然设计上解耦，但初始化过程仍分为两个阶段，服务端（Behavior Server）的初始化和客户端（Action Node）的初始化。具体而言，action_server_ 和 action_client_ 并非同时创建，而是分别在 BehaviorServer 的 configure（Phase 1）和 BT Engine 解析 XML（Phase 2）两个时刻完成，且 action_client_ 会同步阻塞等待 action_server_ 上线。因此系统启动必须保证 BehaviorServer 先完成 activate，否则 BT navigator 在构造时就会崩溃。

**服务端**：`pluginlib` 是一种工厂实现，其通过反射机制帮助 BehaviorServer 创建和持有不同 behavior 对应的 TimedBehavior 对象；进一步地，TimedBehavior 各自创建和持有相应的 action_server_ ，通过 `.action` 提供具体服务。

**关键时序点：**

- **plugin 实例**在 `BehaviorServer::on_configure()` 中通过 pluginlib 加载（行 90）
- **action_server_** 在 `TimedBehavior::configure()` 中创建（行 139-142），绑定 `execute()` 回调，但在 `activate()` 前不可用
- **action_client_** 在 `BtActionNode` 构造函数中创建（行 80, 99），同步等待 server 上线（行 103）

```mermaid
sequenceDiagram
    participant LC as LifecycleManager
    participant BS as BehaviorServer<br/>LifecycleNode
    participant PL as pluginlib<br/>ClassLoader
    participant TB as TimedBehavior<br/>Spin
    participant AS as SimpleActionServer<br/>Spin

    participant BE as BT Engine
    participant BTN as SpinAction<br/>BtActionNode
    participant AC as action_client_<br/>rclcpp_action Client

    rect rgb(253, 245, 230)
        Note over LC,AS: Phase 1: 服务端加载 (BehaviorServer on_configure)
        LC->>BS: configure()
        BS->>BS: 读 behavior_plugins: ["spin","backup","wait"]
        loop 每个 behavior ID
            BS->>BS: behavior_types_[i] = get_plugin_type_param("spin")
            Note over BS: 解析为 "nav2_behaviors Spin"
            BS->>PL: createUniqueInstance("nav2_behaviors Spin")
            PL-->>BS: UniquePtr~Spin~ (new Spin)
        end
        BS->>BS: setupResourcesForBehaviorPlugins()
        Note over BS: 根据 getResourceInfo() 创建 costmap subscriber, collision checker
        BS->>TB: configure(parent=BehaviorServer, name="spin", tf, local_cc, global_cc)
        TB->>TB: 读 cycle_frequency, local_frame 等参数
        TB->>AS: node->create_action_server~Spin~("spin", &TimedBehavior execute)
        AS-->>TB: SimpleActionServer 创建完成, 绑定 execute() 回调
        TB->>TB: vel_pub_ = TwistPublisher("cmd_vel")
        TB->>TB: onConfigure() (子类钩子)
        Note over TB: action_server_ 已创建但未 activate
        LC->>BS: activate()
        BS->>TB: activate()
        TB->>TB: vel_pub_->on_activate()
        TB->>AS: action_server_->activate()
        Note over AS: action_server 开始接受 goal 请求
    end

    rect rgb(230, 245, 253)
        Note over BE,AC: Phase 2: 客户端创建 (BT Engine 解析 XML)
        BE->>BE: 解析 <Spin spin_dist="1.57"/>
        BE->>BTN: new SpinAction("Spin", "spin", conf)
        BTN->>BTN: 从 blackboard 读取 node, bt_loop_duration
        BTN->>BTN: createActionClient("spin")
        BTN->>AC: node->create_action_client~Spin~("spin")
        Note over AC: action_client_ 创建完成
        BTN->>AC: wait_for_action_server(timeout)
        Note over AC: 等待 BehaviorServer 侧的 action_server_ 上线
        BTN->>BTN: goal_ = Spin Goal(), result_ = {}
        Note over BTN: 构造函数结束, action_client_ 就绪但 goal 未发送
    end
```

<a name="nav2-section-05"></a>

### 2.2 运行时过程（以Spin为例）

以 Spin 为例，从第一次 BT tick 到最终 result 返回的完整调用如下图所示：

```mermaid
sequenceDiagram
    participant BE as BT Engine
    participant BTN as SpinAction<br/>BtActionNode~Spin~
    participant AC as action_client_<br/>rclcpp_action Client
    participant DDS as DDS
    participant AS as action_server_<br/>SimpleActionServer
    participant TB as TimedBehavior~Spin~
    participant SP as Spin<br/>插件实现
    participant ROBOT as /cmd_vel

    rect rgb(230, 245, 230)
        Note over BE,SP: Tick 1: 首次进入
        BE->>BTN: tick()
        BTN->>BTN: isStatusActive() = false
        BTN->>BTN: on_tick() → initialize()
        Note over BTN: 读 BT port spin_dist → goal_.target_yaw=1.57
        BTN->>BTN: increment_recovery_count()
        BTN->>BTN: send_new_goal()
        BTN->>AC: action_client_->async_send_goal(goal_)
        AC->>DDS: ROS2 Action Goal 消息
        DDS->>AS: goal 到达
        AS->>TB: execute() 回调触发
        TB->>TB: enabled_ 检查
        TB->>TB: result = make_shared~BackUp Result~()
        TB->>SP: onRun(goal_)
        SP-->>TB: ResultStatus{SUCCEEDED}
        Note over TB: onRun SUCCEEDED, 进入循环
        TB->>SP: onCycleUpdate()
        SP->>SP: 读取当前 yaw, 计算剩余转角
        SP->>SP: isCollisionFree() 碰撞检测
        SP->>ROBOT: vel_pub_->publish(angular_cmd_vel)
        SP-->>TB: ResultStatus{RUNNING}
        TB->>TB: loop_rate.sleep()
        Note over BTN: 服务器尚未返回 result
        BTN->>BTN: is_future_goal_handle_complete() → false
        BTN-->>BE: NodeStatus RUNNING
    end

    rect rgb(245, 245, 230)
        Note over BE,SP: Tick 2..N: 等待中 (RUNNING)
        loop 每 10ms BT tick (和行为循环并行)
            BE->>BTN: tick()
            BTN->>BTN: goal_result_available_ = false
            BTN->>BTN: on_wait_for_result(feedback)
            BTN->>BTN: callback_group_executor_.spin_some()
            Note over BTN: 仍未收到 result
            BTN-->>BE: NodeStatus RUNNING
        end
        Note over SP,TB: 同时, 在 BehaviorServer 进程:
        loop 10 Hz (cycle_frequency_)
            TB->>SP: onCycleUpdate()
            SP->>ROBOT: vel_pub_->publish(angular_cmd_vel)
            SP-->>TB: ResultStatus{RUNNING}
            TB->>TB: loop_rate.sleep()
        end
    end

    rect rgb(245, 230, 230)
        Note over BE,SP: Tick N: 行为完成
        TB->>SP: onCycleUpdate()
        SP->>SP: remaining_yaw < 1e-6
        SP-->>TB: ResultStatus{SUCCEEDED}
        TB->>AS: action_server_->succeeded_current(result)
        AS->>DDS: ROS2 Action Result (ResultCode SUCCEEDED)
        DDS->>AC: result 到达
        AC->>BTN: result_callback → goal_result_available_=true, result_.code=SUCCEEDED

        BE->>BTN: tick()
        BTN->>BTN: goal_result_available_ = true
        BTN->>BTN: switch(result_.code) → case SUCCEEDED
        BTN->>BTN: on_success()
        Note over BTN: setOutput error_code, error_msg
        BTN-->>BE: NodeStatus SUCCESS
    end
```

<a name="nav2-section-06"></a>

## 3. 设计细节（该章图表由AI基于源码生成，未经完全核实）

<a name="nav2-section-07"></a>

### 3.1 TimedBehavior execute()

`TimedBehavior` 对象在 `execute()` 内部的函数控制流决定插件的返回值如何处理，并最终导向三个出口 API：`succeeded_current`（成功）、`terminate_current`（失败/异常）、或继续睡眠循环（RUNNING）。下图为控制流的完整展示，供开发/调试参考：

```mermaid
stateDiagram-v2
    [*] --> onRun : execute() 回调触发

    state onRun {
        [*] --> CheckEnabled : 检查 enabled_
        CheckEnabled --> CallOnRun : set result = Result()
        CallOnRun --> Success : onRun → SUCCEEDED
        CallOnRun --> FailRun : onRun → FAILED
        FailRun --> TerminateRun : terminate_current(result)
    }

    Success --> LoopStart : 进入循环

    state LoopStart {
        [*] --> PreemptCheck : 检查 preempt 请求
        PreemptCheck --> CancelCheck : 检查 cancel 请求
        CancelCheck --> CallOnCycle : onCycleUpdate()

        CallOnCycle --> succeeded : status == SUCCEEDED
        CallOnCycle --> failed : status == FAILED
        CallOnCycle --> running : status == RUNNING

        succeeded --> SucceedCurrent : succeeded_current(result)
        failed --> TerminateCurrent : terminate_current(result)
        running --> Sleep : loop_rate.sleep()
        Sleep --> PreemptCheck : 下一循环

        PreemptCheck --> PreemptDetected : is_preempt_requested()
        PreemptDetected --> TerminatePreempt : terminate_current()

        CancelCheck --> CancelDetected : is_cancel_requested()
        CancelDetected --> TerminateAll : terminate_all()
    }

    SucceedCurrent --> [*]
    TerminateRun --> [*]
    TerminateCurrent --> [*]
    TerminatePreempt --> [*]
    TerminateAll --> [*]
```

**下表提供了各级状态的映射（服务端 ResultStatus → rclcpp_action::ResultCode → BT NodeStatus）**：

| 插件返回              | `action_server_` 调用       | `ResultCode` | `BtActionNode` tick() | BT 状态   |
| --------------------- | --------------------------- | ------------ | --------------------- | --------- |
| `{SUCCEEDED}`         | `succeeded_current(result)` | `SUCCEEDED`  | `on_success()`        | `SUCCESS` |
| `{FAILED, code, msg}` | `terminate_current(result)` | `ABORTED`    | `on_aborted()`        | `FAILURE` |
| `{RUNNING}`           | （不调用）                  | 尚未发送     | （result 未到）       | `RUNNING` |
| cancel 请求           | `terminate_all(result)`     | `CANCELED`   | `on_cancelled()`      | `SUCCESS` |
| preempt 请求          | `terminate_current(result)` | `ABORTED`    | `on_aborted()`        | `FAILURE` |
| onRun FAILED          | `terminate_current(result)` | `ABORTED`    | `on_aborted()`        | `FAILURE` |
| goal 发送超时         | —                           | —            | `on_timeout()`        | `FAILURE` |

<a name="nav2-section-08"></a>

### 3.2 服务端内部调用关系

本节以流程图形式，完整呈现 Action Server 内部，创建流程和执行流程中，完整的调用（函数）关系及不同返回状态的分支情况，作为第二章时序图的补充。

```mermaid
flowchart TD
    A["ROS2 Action Goal 到达<br/>ActionT=Spin, action_name='spin'"] --> B["SimpleActionServer~Spin~<br/>内部 DDS subscription"]
    B -->|"execute 回调"| C["TimedBehavior~Spin~ execute()"]
    C --> D["Spin onRun(goal)"]
    D -->|"SUCCEEDED"| E{"进入循环"}
    D -->|"FAILED"| F["terminate_current(result)<br/>→ ResultCode ABORTED"]
    E --> G["Spin onCycleUpdate()"]
    G -->|"RUNNING"| H["sleep(1/10s)"]
    G -->|"SUCCEEDED"| I["succeeded_current(result)<br/>→ ResultCode SUCCEEDED"]
    G -->|"FAILED"| F
    H --> E

    subgraph "创建链路"
        J["BehaviorServer on_configure()"] --> K["plugin_loader_.createUniqueInstance(Spin)"]
        K --> L["behaviors_[i]->configure(...)"]
        L --> M["node->create_action_server~Spin~(spin, &TimedBehavior execute)"]
    end
```

<a name="nav2-section-09"></a>

### 3.3 BT Action Node 状态机

本节对 `BtActionNode::tick()` 内部的阶段/阶段间转换，以及阶段到出口状态的分支逻辑进行呈现，供开发/调试参考。

```mermaid
stateDiagram-v2
    [*] --> IDLE : 构造完成, tick() 首次调用

    state IDLE {
        [*] --> OnTick : on_tick() → initialize()
        OnTick --> SendGoal : send_new_goal()
        OnTick --> FailImmediate : should_send_goal_ = false
    }

    SendGoal --> WAIT_ACK : async_send_goal(goal_)
    FailImmediate --> [*] : FAILURE

    state WAIT_ACK {
        [*] --> CheckFuture : 检查 future_goal_handle_
        CheckFuture --> AckRunning : 超时前 → RUNNING
        CheckFuture --> AckTimeout : 超时 → FAILURE
        AckRunning --> HandleAck : future_goal_handle 完成
    }

    HandleAck --> WAIT_RESULT : goal_handle_ 获取, goal_result_available_=false

    state WAIT_RESULT {
        [*] --> SpinLoop : on_wait_for_result(feedback), spin_some()
        SpinLoop --> StillWaiting : result 未到 → RUNNING
        SpinLoop --> GotResult : result 到达
        StillWaiting --> SpinLoop : 下一 tick
    }

    GotResult --> DISPATCH : goal_result_available_=true

    state DISPATCH {
        [*] --> CheckCode : switch(result_.code)
        CheckCode --> Success : ResultCode SUCCEEDED
        CheckCode --> Aborted : ResultCode ABORTED
        CheckCode --> Canceled : ResultCode CANCELED
    }

    Success --> [*] : on_success() → SUCCESS
    Aborted --> [*] : on_aborted() → FAILURE
    Canceled --> [*] : on_cancelled() → SUCCESS
```

<a name="nav2-section-10"></a>

### 3.4 协议层设计

本节澄清一个极易混淆的概念——`.action` 文件只定义 Goal/Result/Feedback 应用数据结构，SUCCESS/FAILURE/RUNNING 是 ROS2 Action 协议层的内建 `ResultCode`，并非业务字段。`error_code` 的作用是"告诉下游为什么失败"（供 `WouldAXRecoveryHelp` 等条件节点使用），而非"判定是否失败"。

<a name="nav2-section-11"></a>

#### 3.4.1 .action 文件的职责

以 `BackUp.action` 为例（`nav2_msgs/action/BackUp.action`）：

```
# Goal
float32 target_x
float32 target_y
float32 speed
---
# Result
uint16 NONE=0
uint16 UNKNOWN=51110
uint16 TIMEOUT=51111
builtin_interfaces/Duration total_elapsed_time
uint16 error_code
string error_msg
---
# Feedback
float32 distance_traveled
```

Nav2 中的 `.action` 接口只定义应用层数据结构，<strong>其设计与 ROS2 中惯例基本一致，但 `TimedBehavior` 强制要求 `error_code`， `error_msg` 字段</strong>：

- **Goal**: 调用方要传给执行方的参数
- **Result**: 执行完毕后返回的数据（不是"成功/失败"本身）
- **Feedback**: 执行过程中的进度

<a name="nav2-section-12"></a>

#### 3.4.2 ResultCode

`ResultCode` 是 ROS2 rclcpp_action 库的内建枚举，其定义在 ROS2 框架源码中，并附加 `.action` 接口返回的 result 数据，形成`WrappedResult` ：

```cpp
// ROS2 内置
namespace rclcpp_action {
  enum class ResultCode : uint8_t {
    UNKNOWN = 0,
    SUCCEEDED = 1,
    CANCELED = 2,
    ABORTED = 3,
  };
}
```

而 Nav2 在 BtActionNode::tick() 里利用该机制做桥接，通过不同回调函数将 `ResultCode` 映射为 BehaviorTree.CPP 的 `BT::NodeStatus` ：

```cpp
switch (result_.code) {
    case rclcpp_action::ResultCode::SUCCEEDED: ... on_success();   break;
    case rclcpp_action::ResultCode::ABORTED:   ... on_aborted();   break;
    case rclcpp_action::ResultCode::CANCELED:  ... on_cancelled(); break;
}
```

<a name="nav2-section-13"></a>

#### 3.4.3 error_code 的作用

`error_code` 写在 `.action` 的 Result 段中，<strong>是 `TimedBehavior` 模板决定的硬性要求，作为**补充语义元数据**，供 BT 下游节点使用</strong>：

```
action 失败 → ResultCode::ABORTED → BtActionNode::on_aborted()
  → setOutput("error_code_id", result_.result->error_code)
  → 下游 WouldAControllerRecoveryHelp 检查此 error_code
  → 决定跳过/执行特定恢复
```

该强制性体现在 `execute()` 的源码：

```cpp
// timed_behavior.hpp:216-225
auto result = std::make_shared<typename ActionT::Result>();
ResultStatus on_run_result = onRun(action_server_->get_current_goal());
if (on_run_result.status != Status::SUCCEEDED) {
    result->error_code = on_run_result.error_code;    // ← 直接赋值
    result->error_msg  = on_run_result.error_msg;
    action_server_->terminate_current(result);
    return;
}
```

以及 `onCycleUpdate` 的 FAILED 分支：

```cpp
case Status::FAILED:
    result->error_code = on_cycle_update_result.error_code;
    result->error_msg = ...;
    action_server_->terminate_current(result);
```

`ResultCode` 决定 "是成功还是失败"； `error_code` **不决定**成功/失败——其作用只是告诉 BT "为什么失败"。这个约束是 TimedBehavior 模板的设计选择：框架需要统一机制将插件返回的失败语义传递给 BT 层，所以把所有 error 信息塞进 Result 结构体，让 DDS 原封不动送到 BtActionNode 的 result_.result->error_code。

PS： `nav2_core::Behavior` 接口本身没有要求 `error_code` —它的 5 个纯虚函数不涉及 action 类型。

<a name="nav2-section-14"></a>

## 4. Behavior 开发简明指南

新增 behavior 必须同时覆盖两个独立层级，原因已在 §1 阐明——BT Plugin 负责发起与编排，Behavior Plugin 负责执行与反馈，任一缺失都无法在行为树中工作。

| 层级           | 工作内容                       | 产物                          | 注册方式                                         |
| -------------- | ------------------------------ | ----------------------------- | ------------------------------------------------ |
| Behavior 插件  | 写 `.action`、插件 `.hpp/.cpp` | `.so` 动态库                  | `PLUGINLIB_EXPORT_CLASS` + `behavior_plugin.xml` |
| BT Action Node | 写 BT 节点 `.hpp/.cpp`         | `.so` 动态库（可与 A 同一库） | `BT_REGISTER_NODES` + `nav2_tree_nodes.xml`      |

<a name="nav2-section-15"></a>

### 4.1 包依赖

必须包含以下依赖：

```xml
<member_of_group>rosidl_interface_packages</member_of_group>
<depend>nav2_core</depend>
<depend>nav2_behaviors</depend>
<depend>nav2_behavior_tree</depend>
<depend>pluginlib</depend>
<depend>rclcpp_action</depend>
<depend>builtin_interfaces</depend>
<export>
  <nav2_core plugin="${prefix}/behavior_plugin.xml" />
</export>
```

> 参考：`reference/navigation2_tutorials/nav2_sms_behavior/package.xml`

<a name="nav2-section-16"></a>

### 4.2 文件清单

| #    | 文件                                  | 新建/修改 | 作用                                                         | 参考模板                                                    |
| ---- | ------------------------------------- | --------- | ------------------------------------------------------------ | ----------------------------------------------------------- |
| 1    | `action/Your.action`                  | 新建      | 定义 Goal/Result/Feedback 类型契约                           | `nav2_sms_behavior/action/SendSms.action`                   |
| 2    | `include/your_pkg/your_behavior.hpp`  | 新建      | Behavior 插件类声明（继承 `TimedBehavior`）                  | `nav2_sms_behavior/.../send_sms.hpp`                        |
| 3    | `src/your_behavior.cpp`               | 新建      | Behavior 插件实现（`onRun`/`onCycleUpdate`）+ `PLUGINLIB_EXPORT_CLASS` | `nav2_sms_behavior/src/send_sms.cpp`                        |
| 4    | `behavior_plugin.xml`                 | 新建      | pluginlib 类注册描述                                         | `nav2_sms_behavior/behavior_plugin.xml`                     |
| 5    | `include/your_pkg/your_bt_action.hpp` | 新建      | BT Action Node 类声明（继承 `BtActionNode`）                 | `nav2_behavior_tree/.../spin_action.hpp`                    |
| 6    | `src/your_bt_action.cpp`              | 新建      | BT Action Node 实现 + `BT_REGISTER_NODES`                    | `nav2_behavior_tree/plugins/action/spin_action.cpp`         |
| 7    | `CMakeLists.txt`                      | 修改      | 编译 action + plugin 库 + BT 节点库                          | `nav2_sms_behavior/CMakeLists.txt`                          |
| 8    | `package.xml`                         | 修改      | 加依赖 + export nav2_core plugin                             | `nav2_sms_behavior/package.xml`                             |
| 9    | behavior_server params YAML           | 修改      | `behavior_plugins` 追加新 ID 及其 `plugin` 类型              | `nav2_bringup/params/nav2_params.yaml` (behavior_server 段) |
| 10   | `nav2_tree_nodes.xml`                 | 修改      | 注册 BT 节点端口元数据                                       | `nav2_behavior_tree/nav2_tree_nodes.xml` (Spin 段)          |
| 11   | 行为树 XML（如 `navigate_...xml`）    | 修改      | 在树中插入 `<YourBehavior .../>`                             | `behavior_trees/navigate_w_recovery_...xml`                 |

<a name="nav2-section-17"></a>

### 4.3 各文件要点

<a name="nav2-section-18"></a>

#### 4.3.1 `action/Your.action`

```text
float64 goal_value               # Goal （仅作示例，应以实际项目为准）
---
uint16 NONE=0
uint16 UNKNOWN=51110
builtin_interfaces/Duration total_elapsed_time
uint16 error_code                  # ← TimedBehavior 强制要求
string error_msg                   # ← TimedBehavior 强制要求 （取决于navigation2版本，亦可能不强制要求）
---
float64 progress                   # Feedback（可选）（仅作示例，应以实际项目为准）
```

<strong>**要点**：`total_elapsed_time`、`error_code`、`error_msg` 缺一不可，否则 `TimedBehavior<ActionT>` 编译失败。错误码 `NONE=0 / UNKNOWN=51110 / TIMEOUT=51111` 是 Nav2 约定。</strong>

<a name="nav2-section-19"></a>

#### 4.3.2 Behavior 插件实现（`.hpp` + `.cpp`）

**必须重写**的 3 个方法：

| 方法              | 返回值         | 作用                                                  |
| ----------------- | -------------- | ----------------------------------------------------- |
| `onRun(goal)`     | `ResultStatus` | 一次性校验。`SUCCEEDED`→进入循环，`FAILED`→立即终止   |
| `onCycleUpdate()` | `ResultStatus` | 循环执行体。`RUNNING`→继续，`SUCCEEDED`/`FAILED`→终止 |

**可选重写**：

- `onConfigure()` — 读取自定义参数（`node_->declare_parameter("my_param", ...)`）

**可以使用的基类成员**：`node_`（获取参数）、`vel_pub_`（发布 cmd_vel）、`local_collision_checker_`（碰撞检测）、`tf_`（TF 查询）、`action_server_`（操作 action 状态）、`logger_`（日志）。

**两种模式**：

- **一次性**（如 SendSms）：`onRun()` 直接完成工作，`onCycleUpdate()` 返回 `{SUCCEEDED}`
- **持续性**（如 Spin）：`onRun()` 做初始化，`onCycleUpdate()` 循环中返回 `{RUNNING}`，条件满足后返回 `{SUCCEEDED}`

**底部必须加**：`PLUGINLIB_EXPORT_CLASS(your_pkg::YourBehavior, nav2_core::Behavior)`

> 参考：`reference/navigation2_tutorials/nav2_sms_behavior/src/send_sms.cpp`
> 参考：`reference/navigation2/nav2_behaviors/plugins/spin.cpp`

<a name="nav2-section-20"></a>

#### 4.3.3 `behavior_plugin.xml`

```xml
<library path="your_pkg_plugin">
  <class type="your_pkg::YourBehavior" base_class_type="nav2_core::Behavior">
    <description>...</description>
  </class>
</library>
```

`path` = CMakeLists 中 `add_library` 的目标名（不含 `lib` 前缀和 `.so` 后缀）。`base_class_type` 固定为 `nav2_core::Behavior`。

> 参考：`reference/navigation2_tutorials/nav2_sms_behavior/behavior_plugin.xml`

<a name="nav2-section-21"></a>

#### 4.3.4 BT Action Node 实现（`.hpp` + `.cpp`）

**继承**：`BtActionNode<your_pkg::action::YourBehavior>`

**必须实现**：

| 方法                                               | 作用                                                         |
| -------------------------------------------------- | ------------------------------------------------------------ |
| `initialize()`                                     | 从 BT port 读取参数，填充 `goal_`                            |
| `on_tick()`                                        | 首次 tick 时调用 `initialize()`；可选 `increment_recovery_count()` |
| `on_success()` / `on_aborted()` / `on_cancelled()` | 映射 action result 到 BT 状态，写入 `error_code_id` 输出     |
| `on_timeout()`                                     | 设置超时错误码                                               |
| `providedPorts()`                                  | 声明输入输出端口，调用 `providedBasicPorts({...})`           |

**构造函数第二个参数 `action_name`** 必须与 behavior_server YAML 中该插件的 ID 一致，这是 ROS2 Action 路由的关键。

**底部必须加**：`BT_REGISTER_NODES(factory) { factory.registerBuilder<YourBtAction>("YourBehavior", builder); }`，其中字符串 `"YourBehavior"` 是 BT XML 中使用的标签名。

> 参考：`reference/navigation2/nav2_behavior_tree/plugins/action/spin_action.cpp`

<a name="nav2-section-22"></a>

#### 4.3.5 `CMakeLists.txt` 关键段

```cmake
# 1. 生成 action 类型
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Your.action" DEPENDENCIES builtin_interfaces)

# 2. 编译
add_library(your_pkg_plugin SHARED
  src/your_behavior.cpp src/your_bt_action.cpp)
target_compile_definitions(your_pkg_plugin PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

# 3. 链接
rosidl_get_typesupport_target(cpp_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(your_pkg_plugin PUBLIC
  ${cpp_ts} nav2_behaviors::behavior_server_core nav2_core::nav2_core
  rclcpp::rclcpp rclcpp_action::rclcpp_action pluginlib::pluginlib)

# 4. 导出 pluginlib
pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)

# 5. 安装
install(TARGETS your_pkg_plugin ...)
install(FILES behavior_plugin.xml DESTINATION share/${PROJECT_NAME})
```

> 参考：`reference/navigation2_tutorials/nav2_sms_behavior/CMakeLists.txt`

<a name="nav2-section-23"></a>

#### 4.3.6 behavior_server 参数 YAML

```yaml
behavior_server:
  ros__parameters:
    behavior_plugins: ["spin", "backup", "wait", "your_behavior"]
    your_behavior:
      plugin: "your_pkg::YourBehavior"
      # 自定义参数...
```

<a name="nav2-section-24"></a>

#### 4.3.7 `nav2_tree_nodes.xml`

```xml
<Action ID="YourBehavior">
  <input_port name="goal_value">...</input_port>
  <input_port name="is_recovery">...</input_port>
  <input_port name="server_name">Action server name</input_port>
  <input_port name="server_timeout">Server timeout</input_port>
  <output_port name="error_code_id">...</output_port>
  <output_port name="error_msg">...</output_port>
</Action>
```

<a name="nav2-section-25"></a>

#### 4.3.8 行为树 XML

```xml
<YourBehavior goal_value="foobar" is_recovery="false"/>
```

<a name="nav2-section-26"></a>

#### 4.3.9 注意事项

以下项目必须确保设置一致：

| 项目           | 位置                                                         | 值                                                    |
| -------------- | ------------------------------------------------------------ | ----------------------------------------------------- |
| Action 服务名  | `YourBtAction(name, "your_behavior", conf)` 第二个参数       | behavior_server YAML 的插件 ID                        |
| BT Node 标签名 | `BT_REGISTER_NODES` 中的 `registerBuilder<...>("YourBehavior")` | `nav2_tree_nodes.xml` 的 `<Action ID="YourBehavior">` |
| plugin 类名    | `behavior_plugin.xml` 的 `<class type="your_pkg::YourBehavior">` | YAML 中的 `plugin: "your_pkg::YourBehavior"`          |

<a name="nav2-section-27"></a>

### 4.4 验证

```bash
# 1. 编译
colcon build --packages-select your_pkg

# 2. 检查 action server 可发现
ros2 action list | grep your_behavior

# 3. 手动调测（无需走 BT）
ros2 action send_goal /your_behavior your_pkg/action/YourBehavior "{goal_value: foobar}"

# 4. 检查 BT 识别（启动后日志无 "Unknown node type"）
```

<a name="nav2-section-28"></a>

## 5. 参考文件

| 组件               | 路径                                                         |
| ------------------ | ------------------------------------------------------------ |
| Behavior 接口      | `nav2_core/include/nav2_core/behavior.hpp`                   |
| TimedBehavior 模板 | `nav2_behaviors/include/nav2_behaviors/timed_behavior.hpp`   |
| BehaviorServer     | `nav2_behaviors/src/behavior_server.cpp`                     |
| BtActionNode 模板  | `nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp` |
| SpinAction BT 节点 | `nav2_behavior_tree/plugins/action/spin_action.cpp`          |
| Spin 行为插件      | `nav2_behaviors/plugins/spin.cpp`                            |
| BackUp 行为插件    | `nav2_behaviors/plugins/back_up.cpp`                         |
| SMS 行为示例       | `navigation2_tutorials/nav2_sms_behavior/`                   |
| BackUp.action      | `nav2_msgs/action/BackUp.action`                             |
| Spin.action        | `nav2_msgs/action/Spin.action`                               |
