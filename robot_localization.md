## 1. 设计背景与基本思想

robot_localization 采用**分层状态估计架构**，其核心思想是：

> **连续运动估计（里程计）与绝对位置观测（如 GPS）必须解耦处理。**

- 连续性由**滤波器节点（UKF/EKF）**保证
- GPS（全局信息）以**观测形式**引入，而非直接作为状态

在该框架中：

- 滤波器节点（EKF/UKF）负责状态估计，即通过融合多来源信息，形成位姿状态预估
- navsat_transform_node 负责GPS坐标转换，即将GPS消息转为局部ENU坐标（同样也是odometry）

常见设计：

* navsat + 双滤波器，一个负责局部融合（不引入`/odometry/gps`），一个负责全局（将前述局部信息融合GPS）
* **navsat + 单滤波器，由于船舶没有轮传感器，也往往没有有效特征点进行SLAM，所以只能融合GPS+IMU，做单滤波器设计**

------

## 2. 滤波器节点（ukf_node / ekf_node）

### 2.1 设计意图

滤波器节点的目标是估计机器人在某一参考坐标系下的**连续状态**：

> **提供一个平滑、连续、可预测的位姿估计，作为系统的运动骨架（motion backbone）。**

它并不保证全局绝对准确，而优先保证：

- 连续性（no jumps）
- 高频输出
- 对控制与规划友好

------

### 2.2 输入（Inputs）

滤波器可融合多种传感器，典型包括：

- `sensor_msgs/Imu`
  - 角速度、加速度、姿态（或部分量）
  - 用于**状态传播（prediction）**
- `nav_msgs/Odometry`（可选一至数个）
  - 来自轮速、视觉里程计、GPS 转换后的观测
  - 用于**状态校正（correction）**
- `/clock`（仿真或 rosbag 场景）

> 这些输入在滤波器中被建模为**运动约束或观测量**，并参与状态更新。

------

### 2.3 输出（Outputs）

- `nav_msgs/Odometry`
  - 通常为 `/odometry/filtered`
  - 表示当前估计的**机器人状态**
- `tf`
  - 发布 `world_frame → base_link` 的实时变换

## 3. navsat_transform_node

### 3.1 设计意图

navsat_transform_node **不是滤波器**，其设计目标是：

> **将 GPS 的地理坐标观测，转换为可在机器人本地坐标体系中使用的一次位置测量。**

其解决**坐标语义与全局参考系对齐问题**

------

### 3.2 输入（Inputs）

- `sensor_msgs/NavSatFix`（`/gps/fix`）
  - WGS84 经纬度 + 协方差
- `sensor_msgs/Imu` 或 `/odometry/filtered`
  - 用于获取航向（yaw）或姿态参考
- `/odometry/filtered`
  - 用于定义 world frame 的参考与连续性
- `tf` / `tf_static`
  - 传感器与机体的几何关系

------

### 3.3 输出（Outputs）

- `nav_msgs/Odometry`（通常为 `/odometry/gps`）

该输出的语义是：

> **“在当前 world frame 下表达的一次 GPS 位置观测。”**

### 3.4 Datum Maintenance（基准维护）

navsat_transform同时还负责基准维护的工作。

在 navsat_transform 语义中，datum 被定义为一个从地理坐标系（WGS84 / UTM）到机器人内部坐标系（map / odom）的**固定刚体变换**。而所谓 datum maintenance，并非对该变换进行在线估计或更新，而是在系统运行期间保持该变换的有效性与一致性，具体体现在以下方面：

1. 坐标语义一致性（Semantic Consistency）
保证所有 GPS 观测始终通过同一个地理→机器人坐标变换进行解释，避免在运行过程中隐式改变坐标原点或方向定义。

2. 时间一致性（Temporal Consistency）
确保 GPS、odometry 与 TF 查询在时间上对应同一参考状态，防止因时间错配导致的坐标跳变或观测失效。

3. 防止隐式重初始化（Implicit Re-initialization Prevention）
严格限制 datum 仅在系统初始化或显式用户触发时设定，避免每次 GPS 更新都重新定义世界坐标基准。

4. 坐标拓扑稳定性（TF Topology Stability）
维持地理坐标系与机器人坐标系之间的变换关系在整个运行期间保持连续、可用，避免 TF 树结构发生跳变。

-----

## 4. Frame 体系

### 4.1 base_link

- 机器人/船体自身坐标系
- 所有传感器通过 TF 挂载于其下

------

### 4.2 odom

- 局部连续坐标系
- 特点：
  - 连续
  - 不跳变
  - 允许长期漂移
- 典型来源：IMU 积分、轮速、视觉里程计

------

### 4.3 map

- 全局一致坐标系
- 特点：
  - 不漂移
  - 允许跳变（校正）
- 典型来源：GPS、SLAM、外部定位系统

------

### 4.4 world_frame（robot_localization 内部概念，可在节点配置中看到）

- world_frame 决定：

  > **滤波器在哪个坐标系下进行状态估计**

- 通常取值为：

  - `odom`：滤波器只负责连续性
  - `map`：滤波器同时承担全局一致性

------

### 4.5 常见 Frame 关系

```
map
 └── odom
      └── base_link
           └── sensors...
```

- `odom → base_link`：由滤波器发布（连续）
- `map → odom`：由全局修正产生（可能跳）
- `map → base_link`：组合结果
