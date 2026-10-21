# ROS 开发 Wiki

ROS 2 开发、定位与姿态处理，以及 Navigation2 机制与工程接入资料。

<a name="ros2"></a>

## 一、ROS2 开发与调试

- [ROS2 跨机通信配置](ROS-2-跨机通信配置)：DDS 发现与数据传输、ROS 环境变量、网络与防火墙、虚拟机桥接排障。
- [ROS2 Bag 回放与格式转换](ROS2-bag)：虚拟时钟与循环回放参数，以及 SQLite Bag 转 MCAP 的示例。

<a name="localization"></a>

## 二、定位、姿态与传感器

- [robot_localization](robot_localization)：EKF/UKF、navsat_transform、datum，以及 map/odom/base_link 坐标体系。
- [姿态与旋转](姿态与旋转)：RPY 内禀/外禀旋转、旋转矩阵、Heading 与 Yaw；四元数章节待补充。
- [姿态传感器校准](姿态传感器校准)：Windows 上位机下的时间、加速度计、磁场、高度与陀螺仪校准操作记录。

<a name="navigation2"></a>

## 三、Navigation2

<a name="nav2-costmap"></a>

### Costmap

- [Nav2 Costmap基础与工程接入](Nav2-Costmap-Integration)：基础概念、LaserScan、Keepout Filter 与 Vector Object Server 接入。
- [Nav2 Costmap对象模型与运行机制](Nav2-Costmap-Architecture)：核心对象持有关系、生命周期、更新线程和算法读写同步。

<a name="nav2-controller"></a>

### Controller

- [Nav2 Controller Server执行流程](Nav2-Controller-Server)：FollowPath 主循环与 computeAndPublishVelocity 子流程的时序速览。
- [Nav2 Controller体系与路径处理](Nav2-Controller-Path-Handling)：插件接口、机器人状态输入、路径裁剪、坐标变换与碰撞检测。

<a name="nav2-velocity"></a>

### 速度指令链

- [Nav2速度平滑与碰撞监测机制](Nav2-Velocity-Smoother-Collision-Monitor)：velocity_smoother 与 collision_monitor 的工作原理、参数和配置方法。

<a name="nav2-behavior"></a>

### Behavior 与导航任务

- [Nav2 Behavior机制与插件开发](Nav2-Behavior-Plugins)：BT 客户端与 Behavior 服务端解耦、状态传播和插件开发文件清单。
- [Nav2目标到达、运动进展与导航反馈](Nav2-Goal-Progress-Feedback)：Goal Checker、Progress Checker、两层 action feedback 与 RViz 显示。
- [Nav2多路点导航机制](Nav2-Multi-Pose-Navigation)：目标数组推进、分段规划、路径拼接与动态目标替换。
