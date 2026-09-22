# Nav2 Costmap对象模型与运行机制

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

**摘要**

本文以 Navigation 2 Jazzy 版本源码为基线，力图详细分析 Nav2 代价地图（costmap）的对象模型、生命周期管理与数据通路，用于指导后续自定义 Server 开发工作， Nav2 调试工作等。本文主要内容包括：

1. `Costmap2D`、`LayeredCostmap` 与 `Costmap2DROS` 三个核心对象的职责与组合关系；
2. controller/planner server 对 costmap 的持有方式与生命周期驱动机制；
3. 周期更新的线程入口与两阶段融合流程；规划与控制算法访问代价数据时的共享、复制与互斥同步机制。

文中所有代码位置均以 `文件:行号` 标注。

## 目录

- [1. 引言](#nav2-section-01)
  - [1.1 文档目的与范围](#nav2-section-02)
  - [1.2 核心问题](#nav2-section-03)
  - [1.3 文档组织结构](#nav2-section-04)
- [2. Costmap 对象模型与职责分层](#nav2-section-05)
  - [2.1 Costmap2D 的栅格存储与并发访问机制](#nav2-section-06)
  - [2.2 LayeredCostmap 的图层组织与融合职责](#nav2-section-07)
  - [2.3 Costmap2DROS 的节点封装与生命周期职责](#nav2-section-08)
  - [2.4 核心对象的组合与继承关系](#nav2-section-09)
- [3. 服务器集成与生命周期管理](#nav2-section-10)
  - [3.1 对象持有与进程部署模式](#nav2-section-11)
  - [3.2 生命周期转换过程](#nav2-section-12)
- [4. 周期更新与并发执行机制](#nav2-section-13)
  - [4.1 基于 std::thread 与 WallRate 的周期调度机制](#nav2-section-14)
  - [4.2 Costmap2DROS::updateMap 的执行过程](#nav2-section-15)
  - [4.3 LayeredCostmap::updateMap 的两阶段更新模型](#nav2-section-16)
  - [4.4 Costmap2DROS 的线程模型与回调分工](#nav2-section-18)
- [5. 代价地图数据的算法访问与同步机制](#nav2-section-19)
  - [5.1 进程内共享对象与指针访问机制](#nav2-section-20)
  - [5.2 控制器的数据就绪检查与持锁访问](#nav2-section-21)
  - [5.3 规划器的快照复制与持锁直接访问](#nav2-section-22)
  - [5.4 数据访问通路汇总](#nav2-section-23)
- [6. 典型数据通路与扩展案例](#nav2-section-24)
  - [6.1 LaserScan 观测数据的代价栅格生成](#nav2-section-25)
  - [6.2 Keepout Filter 的后处理机制与动态更新](#nav2-section-26)
- [7. 结论](#nav2-section-27)
- [附录 A：常见技术误解及澄清](#nav2-section-28)
- [参考文献与源码索引](#nav2-section-29)

---

<a name="nav2-section-01"></a>

## 1. 引言

<a name="nav2-section-02"></a>

### 1.1 文档目的与范围

本文面向已具备 Navigation 2 基础使用/开发经验的开发者，旨在阐明 costmap 的内部运行机理。

读者应熟悉 ROS 2 节点与话题的基本概念，了解 Nav2 中 planner_server 与 controller_server 的角色。

<strong>注意，本文的架构图等主要由 AI 生成，可能包含错漏，仅供参考。</strong>

<strong>注意，本文的分析均基于 20260803 的 Jazzy 版本，未来具体源码细节（由其行号索引）可能存在变动。</strong>

<a name="nav2-section-03"></a>

### 1.2 核心问题

本文围绕以下四项核心技术问题展开：

1. Costmap 核心对象的类型、职责及组合关系；
2. controller server 与 planner server 对 Costmap2DROS 的持有方式及生命周期管理机制；
3. 代价地图周期更新的线程入口、调度频率和内部执行流程；
4. 更新结果向规划与控制算法提供时的数据访问方式、复制策略与并发同步机制。

<a name="nav2-section-04"></a>

### 1.3 文档组织结构

本文组织结构如下。第 2 章建立 Costmap 的对象模型，说明 `Costmap2D`、`LayeredCostmap` 与 `Costmap2DROS` 的职责及组合关系。第 3 章分析 controller server 和 planner server 对 costmap 的持有方式与生命周期管理。第 4 章说明周期更新入口、两阶段融合流程以及线程与回调组的分工。第 5 章讨论规划与控制算法访问代价地图时的数据共享、复制和同步机制。第 6 章通过 LaserScan、Keepout Filter 与 Vector Object Server 三类案例说明上述机制的具体应用。第 7 章总结主要结论。常见技术误解及澄清、参考文献与源码索引分别列于附录 A 与文末。

---

<a name="nav2-section-05"></a>

## 2. Costmap 对象模型与职责分层

"costmap" 在源码中对应三个不同层级的对象，其职责边界如下表所示。

| 对象 | 位置 | 角色 | 是否属于 ROS 执行实体 |
|---|---|---|---|
| `Costmap2D` | `nav2_costmap_2d/costmap_2d.hpp:67` | 数据本体：栅格数组与互斥锁 | 否（仅编译期依赖消息类型头文件） |
| `LayeredCostmap` | `nav2_costmap_2d/layered_costmap.hpp:57` | 编排者：持有图层/过滤器插件并执行融合 | 否（持有的 `Layer` 具 ROS 类型，自身仅编译期依赖） |
| `Costmap2DROS` | `nav2_costmap_2d/costmap_2d_ros.hpp:75` | 节点封装：生命周期节点（lifecycle node），管理线程、TF、插件加载与发布 | 是 |

三者分别承担栅格数据存储、图层融合编排与 ROS 生命周期管理职责。

<a name="nav2-section-06"></a>

### 2.1 Costmap2D 的栅格存储与并发访问机制

```cpp
class Costmap2D
{
public:
  unsigned char getCost(unsigned int mx, unsigned int my) const;
  void setCost(unsigned int mx, unsigned int my, unsigned char cost);
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const;
  unsigned char * getCharMap() const;
  typedef std::recursive_mutex mutex_t;
  mutex_t * getMutex() { return access_; }
  ...
protected:
  unsigned int size_x_, size_y_;
  double resolution_, origin_x_, origin_y_;
  unsigned char * costmap_;   // 代价数据的一维存储区
  mutex_t * access_;          // 并发访问控制的递归互斥锁
};
```

`Costmap2D` 是普通 C++ 数据对象，不具备订阅、发布与 executor 执行能力（仅头文件引用消息类型，属编译期依赖）。其核心要素包括：

- **栅格存储**：代价数据存放在连续内存 `unsigned char * costmap_` 中，每格一个 0~255 的字节：0 表示空闲，253 表示内切膨胀障碍，254 表示致命障碍，255 表示未知，其余中间值为膨胀代价梯度（cost_values.hpp:70-74）。按 `my * size_x_ + mx` 索引（`getIndex()`，costmap_2d.hpp:221）。
- **并发访问控制**：对象自带 `std::recursive_mutex` 锁（costmap_2d.hpp:371-375），用于协调代价地图融合写入与算法读取，相关同步机制见第 5 章。
- **坐标换算**：世界坐标与栅格坐标的换算（`worldToMap` / `mapToWorld`）由本类提供。

<a name="nav2-section-07"></a>

### 2.2 LayeredCostmap 的图层组织与融合职责

`LayeredCostmap` 持有两张 `Costmap2D`（layered_costmap.hpp:215-220）与两个插件向量：

```cpp
Costmap2D primary_costmap_, combined_costmap_;   // 两张图
std::vector<std::shared_ptr<Layer>> plugins_;
std::vector<std::shared_ptr<Layer>> filters_;
```

- **`combined_costmap_`（本文简称"主图"，即最终图，上游文档称 master costmap）**：保存融合后的最终结果，`getCostmap()` 返回该图（layered_costmap.hpp:107-112）。算法读取与话题发布均针对此图。
- **`primary_costmap_`（插件底图）**：仅在配置过滤器（filters）时参与处理——图层先写底图，整窗拷入主图，过滤器再于主图上后处理（layered_costmap.cpp:229-256）。该分离设计可避免过滤结果影响下一更新周期的图层计算。
- 未配置过滤器时，图层直接写入主图（layered_costmap.cpp:221-228）。

<a name="nav2-section-08"></a>

### 2.3 Costmap2DROS 的节点封装与生命周期职责

```cpp
class Costmap2DROS : public nav2_util::LifecycleNode   // costmap_2d_ros.hpp:75
```

`Costmap2DROS` 是 `nav2_util::LifecycleNode`（继承自 `rclcpp_lifecycle::LifecycleNode`）的派生类，承担以下职责：

- `on_configure`：读取参数、创建 `LayeredCostmap`、经 pluginlib 加载所有插件、创建 TF 缓冲与监听、创建发布器与服务（costmap_2d_ros.cpp:143-271）。
- `on_activate`：等待 TF 就绪、激活发布器、创建周期更新线程，并在 `start()` 中激活各插件（costmap_2d_ros.cpp:274-337、603-624）。
- 对外提供 `getCostmap()` 返回主图指针（costmap_2d_ros.hpp:229-237）。

<a name="nav2-section-09"></a>

### 2.4 核心对象的组合与继承关系

```mermaid
classDiagram
    class Costmap2D {
        +getCost(mx,my) : unsigned char
        +setCost(mx,my,cost)
        +getCharMap() : unsigned char*
        +getMutex() : mutex_t*
        #costmap_ : unsigned char*
        #size_x_ : unsigned int
        #size_y_ : unsigned int
        #resolution_ : double
        #origin_x_ : double
        #origin_y_ : double
        #access_ : mutex_t*
    }
    class CostmapLayer {
        <<Layer 与 Costmap2D 多重继承>>
    }
    class LayeredCostmap {
        -primary_costmap_ : Costmap2D
        -combined_costmap_ : Costmap2D
        -plugins_ : vector~Layer~
        -filters_ : vector~Layer~
        +updateMap(x, y, yaw)
        +getCostmap() : Costmap2D*
        +isCurrent() : bool
    }
    class Costmap2DROS {
        -layered_costmap_ : unique_ptr~LayeredCostmap~
        -map_update_thread_ : unique_ptr~thread~
        +mapUpdateLoop(frequency)
        +updateMap()
        +getCostmap() : Costmap2D*
    }
    class Layer {
        <<插件基类>>
        +updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y)
        +updateCosts(master : Costmap2D&, x0, y0, xn, yn)
    }
    class CostmapFilter
    class StaticLayer
    class ObstacleLayer
    class VoxelLayer
    class InflationLayer
    class KeepoutFilter

    Costmap2DROS *--> LayeredCostmap
    LayeredCostmap *--> "2" Costmap2D
    LayeredCostmap o--> "plugins" Layer
    LayeredCostmap o--> "filters" Layer
    Layer <|-- CostmapLayer
    Layer <|-- CostmapFilter
    CostmapLayer <|-- StaticLayer
    CostmapLayer <|-- ObstacleLayer
    CostmapLayer <|-- VoxelLayer
    CostmapLayer <|-- InflationLayer
    CostmapFilter <|-- KeepoutFilter
    Costmap2DROS ..> LayeredCostmap : getCostmap() 委托返回主图指针
```

可见性说明：`Costmap2D` 的数据成员为 protected（costmap_2d.hpp:529-536），`LayeredCostmap` 的成员为 private（layered_costmap.hpp:214-230）。图层插件经中间基类继承：`CostmapLayer : public Layer, public Costmap2D`（costmap_layer.hpp:54）承担栅格层职责，`CostmapFilter : public Layer`（costmap_filter.hpp:60）承担过滤器职责。

---

<a name="nav2-section-10"></a>

## 3. 服务器集成与生命周期管理

<a name="nav2-section-11"></a>

### 3.1 对象持有与进程部署模式

controller_server 的成员声明如下（controller_server.hpp:228-229）：

```cpp
// The controller needs a costmap node
std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
std::unique_ptr<nav2_util::NodeThread> costmap_thread_;
```

costmap 对象在 server 构造函数中创建（controller_server.cpp:70-73）：

```cpp
costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
  "local_costmap", std::string{get_namespace()}, "local_costmap",
  get_parameter("use_sim_time").as_bool());
```

`planner_server` 采用相同的持有模式，其子节点名称为 `global_costmap`（planner_server.cpp:66-69）。

该架构具有以下特征：

1. **进程内部署**：在 controller/planner server 的标准嵌入架构中，`Costmap2DROS` 由 server 构造函数直接创建，与 server 共享进程地址空间。该方式属于普通对象嵌入，不采用 `rclcpp_components` 组件容器机制。从 ROS graph 观察，`/local_costmap`、`/global_costmap` 是真实存在的节点名，但其生命周期状态机由父 server 的代码推进；<strong>`lifecycle_manager` 仅直接管理 `controller_server`、`planner_server` 等顶层节点</strong>。Nav2 另提供独立部署形态的 `costmap_2d_node`（costmap_2d_node.cpp:43-48）。
2. **执行线程配置**：`costmap_thread_`（`nav2_util::NodeThread`，node_thread.hpp）在 costmap 节点的默认 executor 上持续 spin，处理默认回调组内容（footprint 订阅、get_cost/clear_costmap 等服务）。传感器订阅回调挂载于 costmap 自建的专用回调组，由第 4.4 节所述的线程 B 处理。
3. **指针共享**：planner_server 在 configure 阶段保存裸指针 `costmap_ = costmap_ros_->getCostmap()`（planner_server.cpp:88）用于 footprint 碰撞检查；各规划器插件也分别保存该指针（见第 5 章）。

<a name="nav2-section-12"></a>

### 3.2 生命周期转换过程

在标准嵌入部署模式下，`Costmap2DROS` 的生命周期转换由父 server 的回调显式调用，时序如下：

```mermaid
sequenceDiagram
    participant LM as lifecycle_manager
    participant S as planner/controller_server
    participant CM as Costmap2DROS 子节点
    participant TH as map_update_thread_

    LM->>S: configure (service)
    S->>CM: costmap_ros_->configure()
    Note over CM: 读取参数、创建 LayeredCostmap、<br/>加载并初始化插件、创建 TF 缓冲/监听、<br/>创建专用 executor 线程<br/>（此阶段传感器订阅尚未建立）
    S->>S: NodeThread(costmap_ros_) 持续 spin<br/>（默认回调组：footprint 订阅、服务等）
    S-->>LM: SUCCESS

    LM->>S: activate (service)
    S->>CM: costmap_ros_->activate()
    Note over CM: 等待 map→base_link TF 就绪
    CM->>TH: 创建 std::thread(mapUpdateLoop)
    Note over CM: start() 激活各插件（建立 /scan 订阅），<br/>并阻塞等待首轮更新完成<br/>（costmap_2d_ros.cpp:628-633）
    S-->>LM: SUCCESS

    Note over S,TH: 运行期间：更新线程独立执行周期更新，<br/>不依赖 action 或服务调用
```

各转换对应的源码位置如下：

| 父 server 回调 | 对 costmap 的调用 | 关键源码 |
|---|---|---|
| `on_configure` | `costmap_ros_->configure()` | controller_server.cpp:135 |
| `on_configure` | `costmap_thread_ = NodeThread(costmap_ros_)` | controller_server.cpp:137 |
| `on_activate` | `costmap_ros_->activate()` | controller_server.cpp:267 |
| `on_deactivate` | `costmap_ros_->deactivate()` | controller_server.cpp:307 |
| `on_cleanup` | `costmap_ros_->cleanup()` | controller_server.cpp:347 |

`Costmap2DROS` 的 `is_lifecycle_follower_` 标志（costmap_2d_ros.hpp:420）进一步反映了该从属关系：作为子节点创建时保持默认值 `true`，进程关闭时的收尾交由父节点处理；独立部署（`costmap_2d_node`）时置为 `false`，由 costmap 节点自行执行终止处理。

---

<a name="nav2-section-13"></a>

## 4. 周期更新与并发执行机制

<a name="nav2-section-14"></a>

### 4.1 基于 std::thread 与 WallRate 的周期调度机制

周期更新由 `on_activate` 中创建的 `std::thread` 承担，不属于 rclcpp 定时器机制（costmap_2d_ros.cpp:327-328）：

```cpp
map_update_thread_ = std::make_unique<std::thread>(
  std::bind(&Costmap2DROS::mapUpdateLoop, this, map_update_frequency_));
```

`mapUpdateLoop`（costmap_2d_ros.cpp:509-575）是显式 while 循环，以 `rclcpp::WallRate` 控制节拍：

```cpp
rclcpp::WallRate r(frequency);      // 默认 5 Hz，即 200 ms
while (rclcpp::ok() && !map_update_thread_shutdown_) {
  if (!stopped_) {
    std::scoped_lock<std::mutex> lock(_dynamic_parameter_mutex);
    updateMap();                    // 核心：更新代价
    if (publish_cycle_ > 0 && layered_costmap_->isInitialized()) {
      costmap_publisher_->updateBounds(...);
      if (last_publish_ + publish_cycle_ < current_time) {
        costmap_publisher_->publishCostmap();   // 默认 1 Hz 发布
      }
    }
  }
  r.sleep();
}
```

主要参数与约束如下：

| 参数 | 默认值 | 作用 |
|---|---|---|
| `update_frequency` | 5.0 Hz | 周期更新循环的节拍（costmap_2d_ros.cpp:135） |
| `publish_frequency` | 1.0 Hz | 话题发布节拍（costmap_2d_ros.cpp:125、441-446） |
| 发布时机 | 更新循环内 | 发布判断位于更新循环内部，实际发布频率受更新频率上限约束 |
| 发布话题 | `/local_costmap/costmap`（或 `/global_costmap/costmap`） | 由 `Costmap2DPublisher` 发布 |

<a name="nav2-section-15"></a>

### 4.2 Costmap2DROS::updateMap 的执行过程

```cpp
// costmap_2d_ros.cpp:578-600
void Costmap2DROS::updateMap()
{
  if (!stop_updates_) {
    geometry_msgs::msg::PoseStamped pose;
    if (getRobotPose(pose)) {          // TF: global_frame ← robot_base_frame
      layered_costmap_->updateMap(x, y, yaw);   // 核心调用：融合各图层
      // 同时发布机器人足迹多边形
    }
  }
}
```

<a name="nav2-section-16"></a>

### 4.3 LayeredCostmap::updateMap 的两阶段更新模型

`LayeredCostmap::updateMap`（layered_costmap.cpp:137-264）构成图层融合的主要执行框架：

1. **加锁**：获取主图递归互斥锁（layered_costmap.cpp:137-141），更新期间遵循该锁协议的并发读取将被阻塞。
2. **滚动窗口平移**（可选）：配置 `rolling_window` 时，将两图原点平移到机器人附近（layered_costmap.cpp:145-150）。
3. **阶段一 `updateBounds`**：各插件报告本周期可能修改的最小矩形边界（世界坐标），取所有插件窗口的并集（layered_costmap.cpp:167-202）。
4. **窗口裁剪**：将世界坐标窗口转换为栅格窗口并夹到地图边界内（layered_costmap.cpp:204-211）。
5. **阶段二 `updateCosts`**：先对窗口内主图执行 `resetMap` 清零，再按插件顺序将代价写回主图（layered_costmap.cpp:221-228）。多插件叠加同一格时，按各层融合策略（TrueOverwrite / Overwrite / Max）决定取值（costmap_layer.hpp:103-129）。
6. **过滤器分支**：配置过滤器时，图层先写插件底图 `primary_costmap_`，整窗拷入主图，过滤器再于主图上后处理（layered_costmap.cpp:229-256）。

`updateBounds()` 除计算更新边界外，还允许图层执行私有栅格更新。以 `ObstacleLayer` 为例，其在 `updateBounds()` 中执行私有栅格的射线清空与命中标记（obstacle_layer.cpp:422-530），`updateCosts()` 随后将该栅格融合至主图（obstacle_layer.cpp:552-584）。

```mermaid
flowchart TD
    ACT[on_activate] --> T[创建 map_update_thread_<br/>std::thread]
    T --> L[mapUpdateLoop<br/>WallRate 5 Hz]
    L --> C{stopped_ ?}
    C -- no --> U[updateMap]
    U --> P[getRobotPose<br/>TF 取机器人位姿]
    P --> M[LayeredCostmap::updateMap<br/>加主图互斥锁]
    M --> B1[阶段一<br/>各插件 updateBounds<br/>聚合更新边界]
    B1 --> B2[阶段二<br/>resetMap 窗口后<br/>各插件 updateCosts 写主图]
    B2 --> PUB{距上次发布超过<br/>publish_cycle_ ?}
    PUB -- yes --> PB[发布 /local_costmap/costmap<br/>默认 1 Hz]
    C -- yes --> SL[WallRate sleep]
    PUB -- no --> SL
    PB --> SL
    SL --> L
```

<a name="nav2-section-17"></a>

#### 4.3.1 两阶段更新模型的设计目的

栅格地图更新以单元代价值修改为基本操作。在多图层、大地图场景下，若每轮全图重算，实时性难以保证。两阶段模型通过聚合更新边界降低全图重算开销，并为各插件提供统一的融合窗口。该接口允许插件报告全图范围，因此部分周期仍可能执行全图更新。此外，若插件未在 `updateBounds()` 中纳入旧位置范围，旧障碍区域将无法被后续更新清除——此为该模型的主要约束之一。

<a name="nav2-section-18"></a>

### 4.4 Costmap2DROS 的线程模型与回调分工

与 Costmap2DROS 直接相关的有四类执行线程：

| 线程 | 创建时机 | 职责 |
|---|---|---|
| 线程 A：父 server 的 `costmap_thread_`（NodeThread） | server on_configure | spin costmap 节点默认回调组：footprint 订阅、get_cost/clear_costmap 等服务 |
| 线程 B：`executor_thread_`（Costmap2DROS 自建 SingleThreadedExecutor，costmap_2d_ros.cpp:268-270） | costmap on_configure | spin 专用回调组 `callback_group_`（costmap_2d_ros.cpp:155-156）：传感器订阅回调（/scan 等）与 message_filter 定时器 |
| TF 监听线程（`TransformListener` 自建，transform_listener.hpp:94、:203） | costmap on_configure | 订阅 `/tf`、`/tf_static`，自带独立 executor 线程持续 spin |
| 线程 C：`map_update_thread_`（std::thread） | costmap on_activate | 周期更新（WallRate 循环） |

回调归属的关键代码路径如下。插件初始化时，Costmap2DROS 将 `callback_group_` 传给每个插件（costmap_2d_ros.cpp:191，插件经 `Layer::initialize` 保存，layer.cpp:59）；ObstacleLayer 建订阅时将该组指定为订阅的回调组（obstacle_layer.cpp:131-133 `sub_opt.callback_group = callback_group_;`）。该回调组创建时以 `automatically_add_to_executor_with_node=false` 声明（costmap_2d_ros.cpp:156），由专用 executor 管理，因此线程 A 不负责处理该组内的传感器数据。TF 消息则由 `TransformListener` 的独立线程处理（其默认构造参数 `spin_thread=true`，costmap_2d_ros.cpp:175）。

同步关系分为两级：

- **回调与更新线程之间**：传感器回调仅锁定 `ObservationBuffer`（obstacle_layer.cpp:361-364），更新线程从 buffer 取数据时也锁定 buffer（obstacle_layer.cpp:612-637）。
- **融合与算法读取之间**：主图递归锁保护 LayeredCostmap 融合写入与算法读取的互斥（详见第 5 章）。

---

<a name="nav2-section-19"></a>

## 5. 代价地图数据的算法访问与同步机制

<a name="nav2-section-20"></a>

### 5.1 进程内共享对象与指针访问机制

```cpp
// Costmap2DROS::getCostmap()  costmap_2d_ros.hpp:229-237
Costmap2D * getCostmap() { return layered_costmap_->getCostmap(); }
// LayeredCostmap::getCostmap()  layered_costmap.hpp:107-112
Costmap2D * getCostmap() { return &combined_costmap_; }
```

costmap 与 server 处于同一进程，`getCostmap()` 返回<strong>主图对象地址，指针获取过程不复制栅格数据</strong>，算法通过该指针访问共享主图的实时状态。此处的零拷贝仅指指针获取过程；算法内部可自行选择复制策略（见 5.2、5.3 节：DWB 持锁直接读取，NavFn 持锁复制整图后离线计算）。

主图互斥锁的获取由各算法自行决定：更新线程在融合写入前加锁（4.3 节第 1 步），算法在其读取阶段按自身访问模式获取该锁。内置规划与控制插件通过共享主图访问数据；costmap 话题主要服务于可视化和外部调试，发布频率可配置。

<a name="nav2-section-21"></a>

### 5.2 控制器的数据就绪检查与持锁访问

controller_server 的控制循环（controller_server.cpp:504-536）在每个控制周期内依次执行：

1. **数据就绪检查**：通过轮询等待 `while (!costmap_ros_->isCurrent())`。`isCurrent()` 检查所有插件是否处于"数据新鲜"状态（layered_costmap.cpp:266-280）；等待超过 `costmap_update_timeout_`（默认 300 ms，controller_server.cpp:68）则报告 `ControllerTimedOut`。
2. **控制计算**：调用控制算法插件的 `computeVelocityCommands()`。

DWB（默认局部规划器）在评分阶段显式获取主图锁（dwb_local_planner.cpp:318-319）：

```cpp
nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
// 此后所有评分函数直接读主图格子，持锁至选出最优轨迹
```

在算法与更新线程均遵循该锁协议的前提下，读取与写入互斥，可避免读取处于部分更新状态的主图。

<a name="nav2-section-22"></a>

### 5.3 规划器的快照复制与持锁直接访问

- **NavFn**（默认全局规划器）：configure 阶段保存裸指针 `costmap_ = costmap_ros->getCostmap()`（navfn_planner.cpp:70）；每次 `createPlan` **持锁**调用 `planner_->setCostmap(costmap_->getCharMap(), ...)`（navfn_planner.cpp:244-253），将整张栅格图复制进算法内部代价数组，并把 0~252 的代价映射为波前算法所需数值（navfn.cpp:247-271），随后**解锁离线计算**。后续规划基于该快照执行，不受规划期间主图更新的影响。
- **Smac** 系列：同样保存裸指针（smac_planner_2d.cpp:57），经 `FootprintCollisionChecker` 按格查询；规划期间持有主图锁（smac_planner_2d.cpp:207-215）。
- **planner_server 自身**：configure 阶段保存 `costmap_` 指针，用于起点/终点足迹碰撞检查（planner_server.cpp:88-94）。

<a name="nav2-section-23"></a>

### 5.4 数据访问通路汇总

```mermaid
flowchart LR
    subgraph 更新侧 [更新侧 - map_update_thread_ 每 200 ms]
        L[LayeredCostmap::updateMap<br/>加锁 → 两阶段融合] --> M[(combined_costmap_<br/>主图 Costmap2D<br/>+ recursive_mutex)]
    end

    subgraph 消费侧 [消费侧 - 控制循环 20 Hz]
        CS[ControllerServer] --> W{isCurrent?<br/>≤300 ms}
        W -- 是 --> DWB[DWB<br/>getCostmap 裸指针<br/>加锁评分选最优轨迹]
    end

    subgraph 规划侧 [规划侧 - 按需触发]
        NF[NavFn<br/>持锁整图拷入内部数组<br/>解锁后离线计算]
        SM[Smac<br/>裸指针 + 碰撞检查器<br/>规划期间持锁]
    end

    M -. 裸指针 + 互斥锁 .-> DWB
    M -. 裸指针 .-> NF
    M -. 裸指针 .-> SM
    M --> PUB[Costmap2DPublisher<br/>1 Hz] --> TOP[costmap 话题<br/>仅可视化/调试]
```

综合以上分析：更新线程在持锁状态下写入主图；规划与控制算法通过持锁直接读取或复制快照的方式访问数据；话题发布仅构成面向可视化与调试的旁路。

---

<a name="nav2-section-24"></a>

## 6. 典型数据通路与扩展案例

本章以三类案例验证前述对象模型、更新窗口与访问通路机制。

<a name="nav2-section-25"></a>

### 6.1 LaserScan 观测数据的代价栅格生成

传感器数据采用"回调写入缓冲区、更新周期读取缓冲区"的分离处理模型：

```mermaid
flowchart LR
    SCAN[scan 话题] -->|线程B: 传感器回调| PROJ[LaserScan 投影为 PointCloud2]
    PROJ --> BUF[ObservationBuffer<br/>带范围/时效参数]
    BUF -->|updateBounds 内<br/>raytrace 清空 + 命中标记| OBS[ObstacleLayer 私有栅格<br/>LETHAL_OBSTACLE / 空闲]
    OBS -->|updateCosts 融合| MASTER[(主图 combined_costmap_)]
    MASTER -->|InflationLayer::updateCosts<br/>对障碍膨胀| INF[膨胀代价梯度]
    INF --> MASTER
```

处理过程具有以下特征：

- **缓冲分离**：回调线程（线程 B，见 4.4 节）仅将原始观测写入 `ObservationBuffer`（obstacle_layer.cpp:334-364）；代价计算在更新线程（线程 C）的周期内完成。传感器频率为 10 Hz、costmap 更新频率为 5 Hz 时，缓冲机制仍可保留最近的有效观测。
- **阶段归属**：射线清空（`raytraceFreespace`）与致命标记（`LETHAL_OBSTACLE`）均发生在 `ObstacleLayer::updateBounds()` 内，作用于该层私有栅格（obstacle_layer.cpp:422-530）；`updateCosts()` 仅将私有栅格融合进主图（obstacle_layer.cpp:552-584）。膨胀由 `InflationLayer::updateCosts()` 在主图上完成。
- **观测源参数**：每个 `observation_sources` 条目对应一个 buffer，参数包括 `topic`、`data_type`、`marking/clearing`、`obstacle_max/min_range`、`raytrace_max/min_range`。`obstacle_max_range` 之外的命中点不标记，`raytrace_max_range` 决定清空射线长度。
- **范围参数配合**：默认 `obstacle_max_range` 为 2.5 m、`raytrace_max_range` 为 3.0 m（obstacle_layer.cpp:154-157）。二者不要求相等，但应避免标记距离大于清空距离，否则可能产生无法通过常规射线清空机制消除的远场残留标记（见 AGENTS.md 相关配置风险说明）。

<a name="nav2-section-26"></a>

### 6.2 Keepout Filter 的后处理机制与动态更新

Keepout Filter 通过修改 costmap 代价实现区域约束，无须调整规划器算法。其数据流为：`keepout_filter_mask_server`（或 `vector_object_server`）发布 `/keepout_filter_mask` 与 `/keepout_costmap_filter_info` → `KeepoutFilter` 消费并改写主图 → 规划与控制算法基于高代价区域生成规避路径。

要点：

- Keepout Filter 位于 filters 后处理链；plugins 链负责生成环境代价，filters 链负责施加策略约束。
- 由于 filters 在 plugins 之后执行（4.3 节第 6 步），当 `InflationLayer` 配置于 plugins 链时，其不会处理随后写入的 Keepout 代价，这解释了 Keepout 区域未被再次膨胀的现象。
- **历史缺陷与修复状态**：早期版本中 `KeepoutFilter::updateBounds()` 以 costmap 的 `mapToWorld` 换算 mask 像素坐标，导致更新窗口与实际 mask 位置错开、动态 keepout 在 global costmap 上不刷新。当前源码已修复——`keepout_filter.cpp:173-175` 直接使用 mask 自身 origin，并累积旧位置范围（:152-155、:207）。

---

<a name="nav2-section-27"></a>

## 7. 结论

本文基于源码梳理了 Nav2 costmap 的核心机制，主要结论如下：

1. **对象模型**：costmap 由数据层（`Costmap2D`）、编排层（`LayeredCostmap`，含主图与插件底图两张栅格）与节点封装层（`Costmap2DROS`）组成。
2. **生命周期**：标准嵌入架构中，costmap 作为 server 进程内的子节点对象创建，其生命周期转换由父 server 回调显式驱动，不经 `lifecycle_manager`。
3. **更新机制**：周期更新由 `on_activate` 创建的 `std::thread` 以 `rclcpp::WallRate` 执行（默认 5 Hz），核心流程为两阶段更新模型（`updateBounds` 聚合窗口、`updateCosts` 融合代价）；costmap 内共存四类执行线程，同步关系分两级（buffer 锁与主图锁）。
4. **数据通路**：算法与 costmap 同进程，经 `getCostmap()` 裸指针访问主图；控制器持锁直接读取，NavFn 持锁复制快照，话题发布仅为可视化旁路。

---

<a name="nav2-section-28"></a>

## 附录 A：常见技术误解及澄清

下表按正文章节索引，澄清若干常见技术误解。

| # | 常见误解 | 事实 | 正文出处 |
|---|---|---|---|
| 1 | costmap 是一个独立运行的节点进程 | 在 controller/planner server 标准架构中，costmap 是嵌在 server 进程里的子节点对象；graph 中可见节点名，但生命周期由父 server 代码驱动（另有独立的 `costmap_2d_node` 部署形态） | 3.1 |
| 2 | costmap 由 lifecycle_manager 管理 | 标准嵌入架构中，顶层 server 才被 manager 管理；costmap 的 configure/activate 由 server 回调显式调用 | 3.2 |
| 3 | 周期更新是 rclcpp 定时器 | 周期更新由 `on_activate` 创建的 `std::thread` 以 `rclcpp::WallRate` 驱动（默认 5 Hz） | 4.1 |
| 4 | 算法通过订阅 /costmap 话题获取数据 | 内置算法经裸指针直读主图（`getCostmap()`），以互斥锁同步；话题是可视化/调试旁路，频率可配置 | 5.1 |
| 5 | costmap 只有一张图 | `LayeredCostmap` 持有两张：primary（插件底图）与 combined（主图），配置 filters 时使用底图 | 2.2 |
| 6 | 每轮更新重算全图 | 两阶段模型以聚合窗口作为主图更新范围；接口允许插件报告全图范围，个别周期仍可能全图更新 | 4.3 |
| 7 | 传感器数据直接写主图 | 回调先写入 ObservationBuffer（buffer 自锁），更新周期内才转换为清空/标记动作 | 6.1 |
| 8 | 算法读取主图无需加锁 | DWB/Smac 持锁直接读取，NavFn 持锁复制快照；无锁读取可能观察到部分更新状态 | 5.2、5.3 |
| 9 | `update_frequency` 决定话题刷新快慢 | 该参数决定周期更新频率（默认 5 Hz）；话题发布由 `publish_frequency` 决定（默认 1 Hz），且发布判断位于更新循环内部，实际发布频率受更新频率上限约束 | 4.1 |
| 10 | rolling window 是简单整图平移复制 | 每周期将两图原点平移到机器人附近（layered_costmap.cpp:145-150）；`updateOrigin` 保留重叠区域、重置非重叠区域 | 4.3 |
| 11 | `obstacle_max_range` 与 `raytrace_max_range` 必须相等 | 默认值分别为 2.5 m 与 3.0 m；仅需避免标记距离大于清空距离 | 6.1 |
| 12 | keepout 是"图层" | Keepout Filter 位于 filters 后处理链，在 plugins 之后执行；当 InflationLayer 在 plugins 链时，keepout 区域不会被其再次膨胀 | 6.2 |

---

<a name="nav2-section-29"></a>

## 参考文献与源码索引

- `src/navigation2/nav2_costmap_2d/include/nav2_costmap_2d/costmap_2d.hpp` / `src/costmap_2d.cpp`
- `src/navigation2/nav2_costmap_2d/include/nav2_costmap_2d/layered_costmap.hpp` / `src/layered_costmap.cpp`
- `src/navigation2/nav2_costmap_2d/include/nav2_costmap_2d/costmap_2d_ros.hpp` / `src/costmap_2d_ros.cpp`
- `src/navigation2/nav2_costmap_2d/plugins/obstacle_layer.cpp`（第 131-133、334-364、422-530、552-584 行附近）
- `src/navigation2/nav2_costmap_2d/plugins/costmap_filters/keepout_filter.cpp`（第 152-216 行附近）
- `src/navigation2/nav2_controller/src/controller_server.cpp`（第 70-73、135、137、267、504 行附近）
- `src/navigation2/nav2_planner/src/planner_server.cpp`（第 66-69、87-97 行附近）
- `src/navigation2/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp`（第 318 行附近）
- `src/navigation2/nav2_navfn_planner/src/navfn_planner.cpp`（第 70、244-253 行附近）
- `src/navigation2/nav2_smac_planner/src/smac_planner_2d.cpp`（第 57、207-215 行附近）
