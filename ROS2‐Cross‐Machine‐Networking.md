# ROS 2 跨机通信配置

## 1. 概述

### 1.1 ROS2 跨机通信原理

ROS2 为分布式架构，无中心节点，基于 **DDS（Data Distribution Service）**。中间件功能包括：

- 节点发现（Discovery）
- 话题 / 服务 / Action 元数据交换
- 实际消息数据传输

> ROS2 的跨机通信问题即 **DDS 在当前网络环境下的互相发现与数据传输问题**。

### 1.2 DDS 的两个通信阶段

| 阶段      | 作用            | 常见问题         |
| --------- | --------------- | ------------------- |
| Discovery | 节点 / 话题发现 | UDP 多播被阻断      |
| Data      | 实际消息传输    | 防火墙 / QoS 不匹配 |

ROS 2 默认依赖 **UDP 多播**完成 Discovery。

### 1.3 推荐调试顺序

1. 检查 IP 与 `ping`
2. 对齐 `ROS_DOMAIN_ID`
3. 对齐 `RMW_IMPLEMENTATION`
4. 临时关闭防火墙
5. 官方 demo 验证
6. 调试业务节点
7. 若多播不稳定，切换单播发现方案（本笔记暂不展开阐述）

## 2. ROS 层面配置

### 2.1 ROS_DOMAIN_ID

ROS2 使用 `ROS_DOMAIN_ID` 进行逻辑隔离。不同 Domain 的节点 **互相不可见**，虽然 ROS2 默认值一般为 0 ，但跨机项目中应当约定并手动配置。

示例配置代码：
```
export ROS_DOMAIN_ID=10
```

示例查看代码：
```
echo $ROS_DOMAIN_ID
```

### 2.2 RMW_IMPLEMENTATION

RMW 是 ROS2 对 DDS 的抽象层，此项参数决定了 ROS2 使用何种中间层进行通信。不同 ROS2 版本，其默认 RMW 可能不一致，不同 DDS 中间层实现的发现与通信行为不同，不能相互通信。

常见 RMW ：

- `rmw_fastrtps_cpp`（Fast DDS，主流默认）
- `rmw_cyclonedds_cpp`（Cyclone DDS，对复杂网络更友好）

统一设置示例：

```
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

### 2.3 ROS_LOCALHOST_ONLY

该项参数决定了ROS2是否工作在本机模式。

参考配置：

```
export ROS_LOCALHOST_ONLY=0
```

- 若为 `1`，节点仅在本机通信
- 跨机通信必须显式设为 `0`

### 2.4 其它问题

#### 2.4.1 不同版本 ROS2 兼容性

一般来说，跨机设备采用不同版本的 ROS2 可以兼容（如 Jazzy ↔ Humble），但需满足：

- RMW 实现一致
- 消息定义完全一致
- QoS 不冲突

#### 2.4.2 最小验证方式

建议所有项目优先使用官方示例进行测试：

```
ros2 run demo_nodes_cpp listener
ros2 run demo_nodes_cpp talker
```
#### 2.4.3 工作空间配置

上述配置需要对每一个terminal窗口（运行的ROS2工作空间）都进行配置。比如当前工作机上需要跑ROS launch + ROS bag，则两个终端窗口均需要设置 RMW ，domain_id，以及ROS_LOCALHOST_ONLY=0。

## 3. 系统层面配置（网络 / 防火墙）

### 3.1 网络前提条件

- A、B 位于同一网段（如 `192.168.2.0/24`）
- A ↔ B 互通 `ping`
- 网络未经过 NAT，或 NAT 已正确配置

### 3.2 Linux 防火墙（ufw）

测试阶段建议直接关闭：

```
sudo ufw disable
```

若需开启防火墙，需要在防火墙的规则中允许：

- UDP 流量
- 多播地址
- DDS 相关端口范围

### 3.3 DDS 常见端口范围

- Discovery / 元数据：UDP 7400–7500
- 实际端口会随 Domain / Participant 数变化

## 4. 虚拟化与宿主机层问题

在开发调试中，Windows宿主机 + Ubuntu虚拟机是常见配置，这一组合可能导致特殊的跨机问题。

## 4.1 虚拟机网络模式

虚拟机必须使用 **Bridged（桥接）模式**。

含义：

- 虚拟机作为局域网中的独立主机
- 拥有独立 IP / MAC
- 可被其他设备直接访问

以 VMware 为例，在 VMware **虚拟网络编辑器**中，需要明确指定桥接对象。默认的”自动“在多网卡/VPN/Docker环境中容易导致问题，需要明确制定对应的物理或虚拟网卡。

## 4.2 Windows 宿主机防火墙

Windows Defender 防火墙 **拦截 DDS 的 UDP 入站流量**。

排障建议：

1. 临时关闭防火墙验证问题归因
2. 或放行：
   - 虚拟机软件网络
   - UDP 7400–7600
   - ROS / DDS 相关进程

## 4.3 Wi-Fi + 虚拟机的其它问题

- AP 不转发多播
- 无线网卡限制多 MAC
- 桥接链路对 UDP 多播不稳定
