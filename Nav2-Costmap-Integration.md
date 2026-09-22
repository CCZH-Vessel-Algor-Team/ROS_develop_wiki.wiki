# Nav2 Costmap基础与工程接入

**作者：vectorwang**

[Wiki 首页](Home) · [Navigation2 目录](Home#navigation2)

## 目录

- [1. 文档目的与适用范围](#nav2-section-01)
- [2. Costmap 在 Nav2 中的系统角色与边界](#nav2-section-02)
- [3. 核心组件（概念）](#nav2-section-03)
  - [3.1 `Costmap2DROS`](#nav2-section-04)
  - [3.2 `LayeredCostmap`](#nav2-section-05)
  - [3.3 Layer/Filter 插件](#nav2-section-06)
  - [3.4 Observation 相关对象](#nav2-section-07)
- [4. 核心更新机理与观测融合](#nav2-section-08)
  - [4.1 更新生命周期与调用链](#nav2-section-09)
  - [4.2 两阶段更新模型：`updateBounds()` 与 `updateCosts()`](#nav2-section-10)
  - [4.3 Observation Source 抽象与 Buffer 机制](#nav2-section-11)
  - [4.4 Layer 职责分工与融合策略](#nav2-section-12)
- [5. 案例：LaserScan 到 local/global costmap](#nav2-section-13)
  - [5.1 概览](#nav2-section-14)
  - [5.2 典型参数](#nav2-section-15)
  - [5.3 关键算法动作](#nav2-section-16)
- [6. 案例：Keepout Filter接入](#nav2-section-17)
  - [6.1 概览](#nav2-section-18)
  - [6.2 工作链路与数据流](#nav2-section-19)
  - [6.3 配置指南（对比原始 bringup 配置）](#nav2-section-20)
- [7. 案例：Vector Object Server](#nav2-section-21)
  - [7.1 概览](#nav2-section-22)
  - [7.2 工作链路与数据流](#nav2-section-23)
- [8. 自定义 Costmap Layer （待补充）](#nav2-section-24)
- [9. 参考资料](#nav2-section-25)

<a name="nav2-section-01"></a>

## 1. 文档目的与适用范围

本文用于系统性说明 Nav2 Costmap 的运行机理与设计边界，作为后续模块可行性验证与算法开发的技术参考。文档重点覆盖：

- Costmap 在 Nav2 系统中的角色与对象关系。
- Costmap 的周期更新机制、层融合策略。
- 观测源（以 LaserScan 为例）如何形成栅格障碍代价。

<a name="nav2-section-02"></a>

## 2. Costmap 在 Nav2 中的系统角色与边界

在运行时，Nav2 可抽象为三层：

- 决策层：`bt_navigator`（行为树驱动任务流）。
- 行为层：`planner_server`、`controller_server`。
- 环境表征层：`Costmap2DROS`（local/global）及其插件链。

决策层本质是行为树驱动的调度器。

行为层一般来说是以`lifecycle node`的形式运行的各种server，独立执行；并为`bt_navigator`（action node）所调用（ROS2 action形式），提供长时间任务的执行和进度跟踪服务。

而 Costmap 的核心职责是提供持续刷新的环境代价场（occupancy/cost），供规划器与控制器查询；<strong>其更新不依赖行为树 action 触发，而由后台周期线程独立执行</strong>。

以`/scan`数据源为例，Costmap的整体调用栈如图所示（<strong>流程图部分内容为AI生成，暂未核实</strong>）：
```mermaid
flowchart TD
  A[BT Navigator<br/>行为树Tick] --> B[planner_server / controller_server]
  B --> C[读取当前Costmap状态]

  D[Costmap2DROS<br/>local/global] --> E[mapUpdateLoop 周期线程]
  E --> F[updateMap]
  F --> G[LayeredCostmap::updateMap]

  G --> H1[各插件 updateBounds]
  H1 --> I[合并脏区域窗口<br/>min/max x/y]
  I --> H2[各插件 updateCosts]

  H2 --> J1[StaticLayer]
  H2 --> J2[Obstacle/VoxelLayer]
  H2 --> J3[InflationLayer]

  K[/scan/] --> L[Obstacle/VoxelLayer 回调]
  L --> M[LaserScan -> PointCloud2]
  M --> N[ObservationBuffer]
  N --> O[clearing: raytraceFreespace]
  N --> P[marking: LETHAL_OBSTACLE]
  O --> J2
  P --> J2

  J1 --> Q[master costmap]
  J2 --> Q
  J3 --> Q

  Q --> R[//local_costmap/costmap<br/>/global_costmap/costmap/]
  R --> C
```

<a name="nav2-section-03"></a>

## 3. 核心组件（概念）

<a name="nav2-section-04"></a>

### 3.1 `Costmap2DROS`

- local/global costmap 生命周期节点的主要业务对象。
- 负责线程更新、TF 取姿、插件启动/停用、代价图发布。

<a name="nav2-section-05"></a>

### 3.2 `LayeredCostmap`

- 维护插件集合（Layers）与过滤器集合（Filters）。

<a name="nav2-section-06"></a>

### 3.3 Layer/Filter 插件

- 常用 Layer：`StaticLayer`、`ObstacleLayer` 、 `VoxelLayer`、`InflationLayer`等。
- Layer（Plugin） 负责代价的创建与修改；Filter 负责策略性后处理（类似mask，如 keepout/speed zone）。
- Layer（Plugin） 与 Filter 有明确的承继（先后关系），Filter 后处理一定在 Layer 之后。

**举例而言：**在 Nav2 常见配置中，`InflationLayer` 位于 costmap `plugins` 阶段，而 `KeepoutFilter` 位于 `filters` 阶段（后处理）。因此通常是先做 obstacle/static 等层的膨胀，再应用 keepout 过滤；结果上 keepout 区域往往不会再被 inflation 二次膨胀，这就是“看起来 inflation 不作用于 keepout”的常见原因。

<a name="nav2-section-07"></a>

### 3.4 Observation 相关对象

- `ObservationBuffer`：缓冲传感器观测，携带时效与范围参数。
- `ObstacleLayer`/`VoxelLayer`：将观测转为清空与标记操作。

<a name="nav2-section-08"></a>

## 4. 核心更新机理与观测融合

对象持有关系、线程分工与读写加锁的完整展开见 [Costmap周期更新与并发执行机制](Nav2-Costmap-Architecture#nav2-section-13)。

<a name="nav2-section-09"></a>

### 4.1 更新生命周期与调用链

- `Costmap2DROS::mapUpdateLoop()` 按一定周期调用 `updateMap()`。
- `updateMap()` 获取机器人位姿后调用 `LayeredCostmap::updateMap(x, y, yaw)`。
- `LayeredCostmap` 对插件执行两阶段流程：
  1. `updateBounds()`：聚合脏区域窗口。
  2. `updateCosts()`：在统一窗口内执行代价融合。

<a name="nav2-section-10"></a>

### 4.2 两阶段更新模型：`updateBounds()` 与 `updateCosts()`

costmap本质是一种栅格地图，更新即更改每个cell（raster）的数值。但是在多图层，大地图的情况下，需要大面积的逐格更新cost，实时性很难得到保证。针对这一问题，`Nav2`采用了确认局部更新区域+集中更改cost的思路，各图层（layer）实现两个核心方法：

- `updateBounds()`：计算本轮可能变化的最小影响区域（`min/max x,y`）。
- `updateCosts()`：在该区域内逐栅格写入/融合代价。

优势：

- 避免每周期全图重算，满足实时性。
- 保证多插件在同一更新窗口内融合，避免范围不一致。
- 支持局部更新发布，降低通信开销。

<a name="nav2-section-11"></a>

### 4.3 Observation Source 抽象与 Buffer 机制

`Nav2`将每种可能影响Costmap的数据源抽象为`Observation Source`，并对于常见传感器的`msg`，内置实现了处理方法。

对于每个 `observation_sources` 条目，系统创建对应 `ObservationBuffer`。并按照计算需更新的cost。

以 激光雷达的`LaserScan`数据为例：

1. 回调接收 scan；
2. 投影为 `PointCloud2`；
3. 写入 buffer；
4. 更新时按 clearing （射线路径的栅格为clear）与 marking 分别参与代价计算。

<a name="nav2-section-12"></a>

### 4.4 Layer 职责分工与融合策略

- `StaticLayer`：静态地图代价。
- `ObstacleLayer`：2D 障碍标记与射线清空。
- `VoxelLayer`：3D 体素标记后投影到 2D 栅格。
- `InflationLayer`：对障碍栅格进行膨胀，生成不可通行边界与梯度代价。

融合阶段按配置策略（如 Overwrite/Max）写入主 costmap。

<a name="nav2-section-13"></a>

## 5. 案例：LaserScan 到 local/global costmap

<a name="nav2-section-14"></a>

### 5.1 概览

`/scan` -> `Obstacle/VoxelLayer` 回调 -> `ObservationBuffer` ->
`raytraceFreespace` + obstacle marking -> `updateCosts` 融合 ->
`/local_costmap/costmap` 或 `/global_costmap/costmap`。

<a name="nav2-section-15"></a>

### 5.2 典型参数

- `obstacle_max_range`：超过该范围的点不参与障碍标记。
- `obstacle_min_range`：过近点被忽略（抑制贴身噪声）。
- `raytrace_max_range`：清空射线最大长度。
- `marking/clearing`：控制该 source 是否参与标记或清空。

<a name="nav2-section-16"></a>

### 5.3 关键算法动作

- **clearing**：沿传感器原点到命中点的射线路径将栅格清为空闲。
- **marking**：对满足高度/距离约束的点所在栅格，设置 `LETHAL_OBSTACLE`。
- **inflation**：将致命（lethal）栅格向周边膨胀，标注一定代价，形成安全边界。

<a name="nav2-section-17"></a>

## 6. 案例：Keepout Filter接入

<a name="nav2-section-18"></a>

### 6.1 概览

动机：存在电子围栏，虚拟障碍物等需求，但同时希望不改变规划器算法，仅通过 costmap 过滤器将指定区域直接提升为高代价/不可通行区域，使全局与局部路径在代价层面自然绕行。

Nav2官方推荐采用 Keepout Filter 进行此类功能实现：

- Keepout 属于 **Filter**，应接入 `filters` 链路，而不是 `plugins` 层集合。
- `plugins` 负责“生成环境代价”（静态层、障碍层、膨胀层），`filters` 负责“策略性再约束”（keepout/speed zone）。
- Keepout 生效后，`local/global costmap` 的输出代价场均包含禁行约束（<strong>需配置</strong>），规划器与控制器读取该代价场后会表现为对禁行区的回避。

<a name="nav2-section-19"></a>

### 6.2 工作链路与数据流

```mermaid
flowchart LR
  A[keepout_map.yaml/pgm] --> B[keepout_filter_mask_server]
  B -->|/keepout_filter_mask| C[KeepoutFilter local_costmap]
  B -->|/keepout_filter_mask| D[KeepoutFilter global_costmap]

  E[keepout_costmap_filter_info_server] -->|/keepout_costmap_filter_info| C
  E -->|/keepout_costmap_filter_info| D

  F[lifecycle_manager_keepout_zone] --> B
  F --> E

  C --> G[/local_costmap/costmap/]
  D --> H[/global_costmap/costmap/]
```

输入：

- keepout mask 元数据：`*.yaml`（一般在项目/map文件夹下）
- keepout mask 栅格图：`*.pgm`（一般在项目/map文件夹下）

涉及节点：

- `keepout_filter_mask_server`：加载 mask 地图并发布 `OccupancyGrid`。
- `keepout_costmap_filter_info_server`：发布`CostmapFilterInfo`，包括filter 类型、mask topic、缩放参数等元信息。（<strong>仅配置和解释入口，并不实际转换`OccupancyGrid`</strong>）
- `lifecycle_manager_keepout_zone`：管理上述两个 lifecycle 节点状态。
- `local/global costmap` 中的 `KeepoutFilter`：订阅 filter info 与 mask，写入过滤后代价。(<strong>负责 mask -> costmap 的实际转换</strong>)

数据流：

`keepout_map.yaml/pgm`
-> `keepout_filter_mask_server` 发布 `/keepout_filter_mask`
-> `keepout_costmap_filter_info_server` 发布 `/keepout_costmap_filter_info`
-> `KeepoutFilter` 消费 info + mask
-> 输出到 `local/global costmap` 主代价图
-> 规划/控制读取后绕行禁行区。

<a name="nav2-section-20"></a>

### 6.3 配置指南（对比原始 bringup 配置）

| 文件                                       | 改动类型      | 作用                                                         |
| ------------------------------------------ | ------------- | ------------------------------------------------------------ |
| `params/nav2_params*.yaml`                 | 修改          | 在 `local/global costmap` 增加 `filters: ["keepout_filter"]`，并配置 `keepout_filter.filter_info_topic`；新增 `keepout_filter_mask_server` 与 `keepout_costmap_filter_info_server` 参数段。 |
| `launch/*simulation*.py` 或 `bringup` 入口 | 修改          | 透传 `keepout_mask`、`use_keepout_zones`（可选 `use_speed_zones`）；确保 keepout 子系统可按开关启动。 |
| `launch`（必要时）                         | 新增/补充节点 | 若当前发行版 `bringup_launch.py` 未内建 keepout 子启动链路，则需显式启动 `keepout_filter_mask_server`、`keepout_costmap_filter_info_server`、`lifecycle_manager_keepout_zone`。 |
| `maps/keepout*.yaml`                       | 新增          | 提供 mask 地图元数据（分辨率、原点、阈值等）。参考全局地图进行配置。 |
| `maps/keepout*.pgm`                        | 新增          | 提供 keepout 区域像素栅格。可基于全局地图 pgm 修改。         |

<a name="nav2-section-21"></a>

## 7. 案例：Vector Object Server

<a name="nav2-section-22"></a>

### 7.1 概览

动机：

- `pgm` 本质为栅格地图，但实践中往往想基于矢量图形划定多边形/圆形管制区域。
- 静态 keepout mask 适合固定禁行区，但不具备运行时快速增删几何障碍的能力。
- 需要在不修改规划器核心算法的前提下，以服务接口动态更新 keepout 形状。

Vector Object Server 从架构上替换 `keepout_filter_mask_server` 作为 `OccupancyGrid` 数据源，并对外暴露矢量图形的增删查服务，以实现动态的/矢量图形为接口的 keepout mask 配置服务。

局限：

* 目前 `navigation2` （测试基于 `robostack` `jazzy` 版本）<strong>二进制发行版可能不包括该项功能</strong>，需要手动编译最新源码，或者采用二进制发行版 + 额外移植。
* 移殖开发后的测试结果显示，`keepout filter` 针对相对低频/静态的虚拟围栏设计，基于 Vector Object Server 的服务，<strong>响应可能不及时（测试发现从调用服务到实际 RVIZ 观察到障碍物有肉眼可见延迟）</strong>。
* 此外，测试结果显示，基于与上一条相同的原因， Vector Object Server 更新后的 `keepout filter` ，<strong>其内容更改后大概率并不及时更新到 `global costmap` ，而有很大可能以 `local costmap` 为视野域进行刷新</strong>。

<a name="nav2-section-23"></a>

### 7.2 工作链路与数据流

```mermaid
flowchart LR
  A[Add/Remove/GetShapes Client] -->|services| B[vector_object_server]
  B --> C[Shape Store
Circle/Polygon]
  C --> D[Rasterize to OccupancyGrid]
  D -->|/keepout_filter_mask| E[KeepoutFilter local_costmap]
  D -->|/keepout_filter_mask| F[KeepoutFilter global_costmap]

  G[keepout_costmap_filter_info_server] -->|/keepout_costmap_filter_info| E
  G -->|/keepout_costmap_filter_info| F

  H[lifecycle_manager_keepout_zone] --> B
  H --> G

  E --> I[/local_costmap/costmap/]
  F --> J[/global_costmap/costmap/]
```

与 Keeout Filter 节点结构类似，由 `vector_object_server` 对外暴露 Add, Remove, Get Shape 服务，并将现有矢量图形转换为 `OccupancyGrid` 并进行发布。

- 节点：`vector_object_server`、`keepout_costmap_filter_info_server`、`lifecycle_manager_keepout_zone`。
- 服务：`/vector_object_server/add_shapes`、`/vector_object_server/remove_shapes`、`/vector_object_server/get_shapes`。
- 话题：`/keepout_filter_mask`、`/keepout_costmap_filter_info`。
- 数据流：
  `Add/Remove/GetShapes` -> `vector_object_server` 形状管理与栅格化 -> 发布 keepout mask ->
  `KeepoutFilter` 消费 info+mask -> local/global costmap 更新。

<a name="nav2-section-24"></a>

## 8. 自定义 Costmap Layer （待补充）

<strong>待补充</strong>

<a name="nav2-section-25"></a>

## 9. 参考资料

navigation2官方库源码：

- `navigation2/nav2_costmap_2d/src/costmap_2d_ros.cpp`
- `navigation2/nav2_costmap_2d/src/layered_costmap.cpp`
- `navigation2/nav2_costmap_2d/plugins/obstacle_layer.cpp`
- `navigation2/nav2_costmap_2d/plugins/voxel_layer.cpp`
- `navigation2/nav2_bringup/params/nav2_params.yaml`

针对点云噪声引发的假障碍物问题，参考：https://docs.nav2.org/tutorials/docs/filtering_of_noise-induced_obstacles.html

Keepout Filter，参考：https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html#navigation2-with-keepout-filter

针对虚拟障碍物的注入，`nav2`还有一种思路是利用`Vector Object Server`，参考：https://docs.nav2.org/tutorials/docs/navigation2_with_vector_objects.html
