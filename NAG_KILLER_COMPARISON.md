# Nag Killer 架构对比：Tesla-P4CAN-Ultra 与 flipper-tesla-fsd

本文从模块职责、架构、门控类别和工程演进角度比较两个项目。它不提供可直接用于车辆控制或绕过驾驶员提醒的操作步骤。

## 概览

两个项目都将 Nag 处理视为一个有条件运行的车辆状态处理功能：读取辅助驾驶与驾驶员状态，在允许的情况下采取反馈策略，并在状态不适合时保持静默。

主要区别是：`hypery11/flipper-tesla-fsd` 以共享协议核心和平台适配为中心；`Tesla-P4CAN-Ultra` 则进一步按车型拓扑、方法、状态策略、发送协调和诊断拆分。

## 架构对比

| 维度 | flipper-tesla-fsd | Tesla-P4CAN-Ultra |
|---|---|---|
| 平台组织 | Flipper 与 ESP32 复用共享协议逻辑 | 面向 ESP32-P4 多 CAN 控制器的集中式运行时 |
| 方法划分 | 以 EPAS 状态反馈为主，另有 EPAS-faithful 实验策略 | 将 Torque 类策略与 TSL9 类 DAS 状态策略分开，并按车型能力选择 |
| 状态策略 | 传统反馈与 Mode-C 类状态模型 | A/B/C/H 多种策略，H 使用独立事件状态机 |
| 车型适配 | 按硬件版本选择状态来源与解析方式 | 按车型档案和 CAN 拓扑做能力裁剪与路由 |
| 门控重点 | DAS 需求、AP 状态、驾驶员干预、异常状态和数据新鲜度 | 除上述类别外，还着重处理变道、主动转向、停车、总线就绪与跨总线同步 |
| 诊断 | 运行状态、计数及捕获/黑盒能力 | 细粒度跳过原因、发送状态、通道与会话诊断 |

## flipper-tesla-fsd 的实现方向

该项目的实现围绕共享 Nag 状态处理核心组织：平台侧接收车辆状态并更新 DAS、EPAS 和 Autopilot 上下文；共享逻辑根据当前上下文决定保持静默、使用传统反馈策略，或进入 EPAS-faithful 实验策略。

从版本记录可以看到，演进重点包括：逐步加入 DAS 感知、修正不同硬件上的状态解析、增加对驾驶员实际操作和 Autopilot 异常状态的保护，以及降低过期接收数据影响输出的风险。

可核对来源：

- [README：功能概述](https://github.com/hypery11/flipper-tesla-fsd/blob/main/README.md)
- [共享状态处理核心](https://github.com/hypery11/flipper-tesla-fsd/blob/main/fsd_logic/fsd_handler.c)
- [共享状态定义](https://github.com/hypery11/flipper-tesla-fsd/blob/main/fsd_logic/fsd_state.h)
- [发送新鲜度与驾驶员干预保护](https://github.com/hypery11/flipper-tesla-fsd/blob/main/fsd_logic/fsd_freshness.h)
- [版本演进记录](https://github.com/hypery11/flipper-tesla-fsd/blob/main/changelog.md)

## Tesla-P4CAN-Ultra 的实现方向

### 多种方法与状态策略

你的项目不把 Nag 看成单一算法，而是区分不同方法和策略：Torque 类策略由多个模式承载；TSL9 类策略则是独立的 DAS 状态处理路径。Mode H 采用自己的事件状态机，因此它与单纯切换一个固定扭矩模式不同。

源码入口：

- [方法、模式与运行时配置](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/can_core.h)
- [Mode H 事件状态机](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/mode_h_pure.h)
- [TSL9 状态处理](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/tsl9_hands_on_0x399_pure.h)

### 车型拓扑与发送协调

P4 项目把车型和 CAN 拓扑作为运行条件的一部分：功能是否可用由当前配置和收到的状态决定；不同接收任务之间也需要协调，避免使用过期或不一致的状态。相较共享核心加平台适配的组织方式，这使 P4 项目的拓扑管理和运行时调度更突出。

可核对来源：

- [车型能力与拓扑配置](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/vehicle_profile.h)
- [CAN 控制器与总线路由](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/p4_can.h)
- [运行门控与诊断类别](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/runtime_gate_pure.h)

### 门控与故障静默

两者都包含“条件不明确时不要继续处理”的门控。公共项目主要强调辅助驾驶需求、驾驶员干预、异常状态和输入数据新鲜度；P4 项目还把车辆变道/转向活动、停车状态、各 CAN 控制器就绪情况及发送协调纳入显式判定。

因此，P4 的复杂度主要体现在门控来源更多、状态协调范围更广，而不是简单地增加了更多反馈模式。

### 诊断与可维护性

公共项目偏向共享逻辑一致性和跨平台复用。P4 项目则更强调显示“为什么没有运行”：例如功能开关状态、状态数据是否有效、当前是否被车辆状态门控、发送任务是否就绪，以及发送通道是否成功。

可核对来源：

- [Nag 状态与诊断实现](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/can_core.h)
- [项目变更记录](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/CHANGELOG.md)

## 工程风险提示

P4 仓库的 [SECURITY-REVIEW.md](https://github.com/TW100x/Tesla-P4CAN-Ultra/blob/main/SECURITY-REVIEW.md) 记录了特定车型拓扑下状态来源可能不一致的问题。其架构层面的启示是：门控依赖的状态应由明确、统一且可验证的来源提供；状态缺失时应保持 fail-closed，而不是绕过门控。

## 总结

`flipper-tesla-fsd` 的重点是共享协议核心、跨平台复用，以及围绕 DAS/EPAS 状态不断增加保护；`Tesla-P4CAN-Ultra` 的重点是多方法与多状态策略、车型拓扑感知、并发 CAN 调度和细粒度运行诊断。前者更像跨平台的协议功能模块，后者更像集成在多总线实时固件中的 Nag 子系统。
