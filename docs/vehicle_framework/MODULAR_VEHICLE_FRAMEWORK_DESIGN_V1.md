# MODULAR_VEHICLE_FRAMEWORK_DESIGN_V1

阶段 1 交付物之一。目标不是"把 MH-6 飞控改成通用飞控"，而是**在不动现有飞行链的前提下**，
定义一个可以描述"任意可驾驶载具"的组合式框架。本文回答"框架长什么样、数据怎么流、
谁拥有刚体、档位怎么分"，字段级定义见 `VEHICLE_MODULE_CONTRACTS_V1.md`。

标注约定：**(已确认)** = 有文件/行号依据；**(设计决定)** = 本阶段的取舍；
**(推断)** = 有依据但未验证；**(建议)** = 未来阶段可做。

---

## 1. 方向与范围

### 1.1 与 Phase 0 的关系

Phase 0 审查（`GENERIC_VEHICLE_ARCHITECTURE_AUDIT_V1.md`）得出的五个 P0 是**通用化的障碍**，
新框架的每一层都要正面回答它们，而不是绕开：

| Phase 0 问题 | 本框架的应对 | 本阶段是否落地 |
|---|---|---|
| P0-1 飞控直接读机型执行机构（`mmt_fcs_tail.gd:33-40`、`mmt_fcs_velocity.gd:96-99`） | 控制模块只读 `VehicleMotionState` 与模块上报的**能力**，不读任何执行机构节点 | 契约层落地；MH-6 链不动 |
| P0-2 控制分配层缺位（真正映射在 `mmt_rotor_component.gd:236-239`） | 新增"模块输出通道"概念：控制层写**语义通道**，动力/升力模块自己解释 | 契约层落地 |
| P0-3 输入状态混装鼠标飞行策略字段 | `VehicleCommand` 只保留"意图"，策略参数进 `ControlProfile`/`HandlingProfile` | 落地 |
| P0-4 输入层反向读飞控门限（`_pitch_gate_deg()`） | 输入层只产出意图；门限由控制器/校验器以**只读查询**形式提供（`get_command_limits()`，Phase 3 才实现） | 契约层留位，不实现 |
| P0-5 参数对象 = 门面节点（87 个 `@export`） | 参数拆成 6 个 Resource，按职责分文件 | 落地 |

**关键立场**：本阶段允许新契约"不被现有链调用"。要求的是**结构正确、字段完整、可校验**，
而不是"已经跑起来"。把 MH-6 接到新链上是 Phase 4 的事（见 §9）。

### 1.2 目标载具谱系

| 载具类型 | 动力 | 升力/推力 | 控制语义 | 档位 |
|---|---|---|---|---|
| 直升机（MH-6 之外） | 涡轴 | 单旋翼 + 尾桨 | 总距 + 周期变距 + 尾桨 | Detailed Lite |
| 多旋翼 | 电机 ×4 | 各桨独立推力 | 混控（roll/pitch/yaw/throttle） | Assisted |
| 固定翼 | 活塞/涡桨/电 | 机翼升力 + 螺旋桨推力 | 舵面 + 油门 | Assisted |
| 倾转旋翼（V-22 类） | 涡轴 | 可倾转旋翼 | 前飞/悬停过渡 | Assisted |
| 共轴反桨 | 涡轴 | 双层反转旋翼 | 总距差 + 周期变距 | Detailed Lite |
| 科幻悬浮 / 飞行摩托 | 虚构动力核心 | 反重力/定向推力 | 六轴意图 | Arcade |

结论：**没有任何单一执行机构语义能覆盖全谱系**，所以框架的核心不是"统一的执行机构接口"，
而是"统一的意图接口 + 可组合的能力声明"。

---

## 2. 视觉层与动力层的边界

### 2.1 单向数据流（设计决定）

```
动力/控制模块 (物理权威)
        │  rpm / thrust_ratio / glow / door_state   (只读输出)
        ▼
VisualRigMap (语义绑定表)
        │  rotor.main.spin → MainRotor_Bone
        ▼
视觉节点/骨骼 (纯表现)
```

规则（每条都可校验）：

1. 视觉层**不得**写任何物理量。禁止视觉脚本调用 `apply_force`/`apply_torque`/改 `mass`。
2. 物理层**不得**读视觉节点的 transform 做控制决策。唯一例外：`VisualAnchors` 里的
   **静态挂点**在初始化时读一次世界位置（如 `CameraTarget`、`Thruster_01` 的朝向），之后缓存。
3. 视觉节点缺失 → 只警告，不改变物理。缺 `MainRotor` 视觉节点时旋翼物理照常工作。
4. 骨骼动画只驱动视觉；根运动（root motion）不得作用于刚体。

### 2.2 为什么不做"视觉即物理"

用高精度视觉网格做碰撞、用骨骼位置推算重心、用动画驱动旋翼转速，在原型期看起来省事，
但会导致：同一模型换贴图就变飞行手感（网格精度变化）、物理结果无法复现（动画帧率相关）、
Blender 里挪一个顶点就改变配平。Phase 1 明确禁止。**(设计决定)**

---

## 3. 模块分类

模块 = **编辑期组合的单位**，不是运行时热插拔的插件（不做 ECS、不做运行时注册表）。

| 类别 | 枚举 | 职责 | 输出 | 示例 |
|---|---|---|---|---|
| 动力 | `PROPULSION` | 产生功率/扭矩，有启动停止与响应 | 轴功率、RPM、能耗 | `turboshaft`、`electric_motor`、`jet_engine`、`fictional_core` |
| 升力/推力 | `LIFT` / `THRUST` | 把动力转成世界系的力 | `ForceContribution` | `rotor_lift`、`wing_lift`、`multirotor_thrust`、`vector_thrust`、`anti_gravity_lift`、`directional_thruster` |
| 控制 | `CONTROL` | 意图 → 执行语义 | 通道值（`collective`、`cyclic_pitch`、`motor_mix[4]`…） | `rotorcraft`、`fixed_wing`、`multirotor_arcade`、`scifi_hover`、`vector_vtol` |
| 辅助 | `ASSIST` | 不改变操纵权，只改善手感/安全 | 意图修正 | `stability`、`hover_assist`、`alt_hold`、`heading_hold`、`speed_hold`、`boost`、`emergency_brake`、`energy_management`、`auto_landing` |
| 通用 | `UTILITY` | 不参与控制 | 状态/表现 | 起落架、舱门、灯光、配平显示 |

### 3.1 控制模块与执行语义的分离

控制模块**不允许**直接写"总距"这种机型专属量。它写的是**通道**，通道名由升力/推力模块
声明自己消费什么：

| 控制模块 | 写出的通道 | 消费方 |
|---|---|---|
| `rotorcraft` | `collective`, `cyclic_pitch`, `cyclic_roll`, `tail_collective` | `rotor_lift`（主/尾） |
| `multirotor_arcade` | `motor_mix_0..3` | `multirotor_thrust` |
| `fixed_wing` | `elevator`, `aileron`, `rudder`, `throttle` | `wing_lift` + `directional_thruster` |
| `scifi_hover` | `lift_bias`, `tilt_x`, `tilt_z`, `yaw_torque` | `anti_gravity_lift` |

**"总距"、"多旋翼总推力"、"反重力升力"是三种不同的执行语义**，框架用"通道名 + 消费声明"
而不是"统一成一个机械参数"来表达它们。**(设计决定)**

### 3.2 能力声明（Provides / Requires / Conflicts）

模块在 `VehicleModuleSpec` 里声明能力字符串，加载期做静态检查（§6）。命名用
`<域>.<对象>[.<限定>]`：

```
lift.vertical          propulsion.forward        control.pitch
control.roll           control.yaw               control.collective
energy.electric        energy.fuel               power.electric
power.mechanical       motion_state.orientation  motion_state.velocity
force.apply_world      visual.binding.rotor
```

冲突示例：`lift.collective_rotor` 与 `lift.multirotor_mix` 同时声明 `control.collective` 的
消费权 → 冲突（同一通道被两个模块写）。

---

## 4. 每物理帧的数据流

```
[1] PilotSource (键盘/鼠标/手柄/AI)
        │ 采样 → VehicleCommand{translate[-1,1]³, rotate[-1,1]³, mode_request, precision}
        ▼
[2] ControlModule (每载具一个"主控")
        │ 读 Command + VehicleMotionState + AssistModule 修正
        │ 写 ChannelFrame{collective, cyclic_pitch, ...}  (命名通道，按能力声明)
        ▼
[3] Propulsion/Lift Modules
        │ 读 ChannelFrame + 自身状态(RPM/温度/能量)
        │ 每模块产出 0..N 个 ForceContribution{force_world, torque_world, apply_pos_world}
        ▼
[4] VehicleForceAccumulator (每实例一个，每帧 clear)
        │ total_force / total_torque / contributions[]
        ▼
[5] BodyOwner._integrate_forces(state)   ← 唯一刚体归属
        │ state.apply_force / state.apply_torque  (汇总后一次写入)
        ▼
[6] VehicleMotionState.sample_from(body)  (物理步进后采样，供下一帧用)
        ▼
[7] VisualRigMap → 骨骼/材质/发光 (只读)
```

### 4.1 三条硬约束

1. **唯一刚体归属**：一个载具在其生命周期内只有一个节点可以在 `_integrate_forces` 里写该
   `RigidBody3D`。第三方插件、模块、根节点都不得竞争。**(设计决定)**
2. **每帧不建临时容器**：`ChannelFrame` 与 `VehicleForceAccumulator` 都是**每实例复用**的
   对象，每帧只 `clear()` 不 `new()`。Phase 0 已确认现有链的每帧分配主要来自 `_dbg_*` 字典
   （`mmt_heli_input_filter.gd:688-755`），新框架不复制这个模式。
3. **状态只增量更新**：模块的运行时状态（RPM、能量）是 `float` 字段，不是 Dictionary。

### 4.2 为什么不合并 [2] 与 [3]

控制模块知道"我要多大的俯仰力矩"，动力模块知道"我能给多大的力"。两者合并就退化成
MH-6 现在的样子：`MMTMH6ControlAllocator` 只会等比缩放，真正的映射藏在
`mmt_rotor_component.gd:236-239` 里。分离后才能用**同一套控制模块**驱动不同执行机构。

---

## 5. 运行时生命周期

```
编辑期:  VehicleDefinition(组合清单) ─┐
         PhysicalProfile / HandlingProfile / ControlProfile / CameraProfile
         VehicleModuleSpec × N        ─┴→ [静态校验] → 通过 / 明确失败原因
运行期:  ① create: 实例化 visual_scene (仅视觉)
         ② create: 实例化每个 module_scene (仅逻辑节点，无刚体)
         ③ bind:  VisualRigMap 语义名 → 实际节点/骨骼，缺失只警告
         ④ init:  模块按 definition 顺序初始化，读 profile 参数
         ⑤ tick:  §4 数据流，每物理帧
         ⑥ free:  按逆序释放，模块先于视觉
```

生命周期状态机：`DEFINED → VALIDATED → INSTANTIATED → RUNNING → STOPPED`。
非法转移（如未 VALIDATED 直接 RUNNING）由运行时断言拦截。本阶段只实现 `DEFINED → VALIDATED`，
其余留接口。

### 5.1 组合发生在编辑期

`VehicleDefinition` 是一张**清单**：它引用 `VehicleModuleSpec`，不引用模块的运行时实例。
运行时状态（当前 RPM、已消耗能量）**不得**写回 `VehicleDefinition` 或任何 `@export` 资源，
因为同一份 Resource 可能被多个实例共享（Godot 的 Resource 是引用计数的）。**(设计决定)**

---

## 6. 校验体系

校验分两级，都在**加载期**，都不静默：

| 级别 | 触发 | 检查内容 | 失败表现 |
|---|---|---|---|
| 结构校验 | 每次 `VehicleDefinition.validate()` 与每个 `VehicleModuleSpec.validate_spec()` | 必填字段非空、id 唯一、枚举合法、引用路径存在、模块类别与所属数组一致 | 返回 `Array[Dictionary]`，`severity=ERROR` |
| 能力校验 | 校验器遍历全部模块 | 必需能力无提供方、能力冲突、控制模块无对应动力来源、通道无人写或无人读、VisualRigMap 必需绑定缺失、精度档位不支持 | 同上，附明确文字 |

**框架自带能力（ambient）**：`motion_state.orientation / .velocity / .altitude`、
`measure.ground_contact`、`measure.airspeed` 由运行时（`VehicleMotionState`）直接提供，
不需要任何模块 `provides`。否则每个载具都得挂一个"状态提供模块"，只是把常识变成配置噪音。
`measure.airspeed` 是唯一带条件的：没有空速模型的载具会报 `airspeed_valid = false`，
需要它的升力模块必须检查该标志（对应"不存在的测量值不能伪造"）。

失败信息的形态（必须可读，不能是错误码）：

```
Tail Anti-Torque requires yaw torque actuator, but no compatible actuator was found.
module 'rotor_lift' provides 'lift.vertical' but no 'propulsion.*' module supplies shaft power.
visual binding 'rotor.main.spin' -> 'MainRotor_Bone' was not found in the visual scene.
```

不允许"检查失败但继续加载"。

---

## 7. 三档模拟精度

档位是**配置概念**，决定实例化哪些模块与用什么参数，不是运行时可切换的模式。

| 档位 | 动力 | 升力/推力 | 控制 | 适用 |
|---|---|---|---|---|
| `ARCADE` | 抽象（推力直接给，不建 RPM 状态） | 意图 → 力，无气动 | 六轴意图 + 阻尼 | 科幻悬浮、飞行摩托 |
| `ASSISTED` | 有启动/响应，但不建完整传动 | 升力/阻力/空速反馈 | 意图 → 姿态 → 角速度 | 固定翼、多旋翼、简化 VTOL |
| `DETAILED_LITE` | 涡轴 + 传动 + 转速依赖升力 | 旋翼转速-总距-周期变距、简化气动 | 输入整形 → 目标姿态 → 角速度 → 通道 | MH-6 同类直升机 |

档位由 `VehicleDefinition.simulation_tier` 指定；模块在 `VehicleModuleSpec.supported_tiers`
里声明支持范围，校验器检查"所需模块是否支持所选档位"。

**跨档混用是允许的但必须显式**：例如 `ASSISTED` 的机身阻尼 + `DETAILED_LITE` 的旋翼。
校验器只在"模块声明不支持该档位"时报错，不在"混用"时报错。**(设计决定)**

---

## 8. 与现有 MH-6 链的兼容策略

### 8.1 不动的部分（红线）

```
MMTHeliPlayerController → MMTHeliInputState → MMTHeliBody
   → MMTHeliInputFilterComponent (FCS 10 模块) → MMTRotorComponent / TailRotor
   → MH-6 动力学 (mmt_heli_body.gd:191-242)
```

本阶段新增的框架脚本**不被上述任何文件引用**。验收方式：`git diff` 不出现上述文件，
且 `verify_regression`/`verify_config`/`verify_camera*`/`verify_pitch_limit` 数值不变。

### 8.2 未来的接入路径（Phase 4，不在本阶段）

| 框架概念 | MH-6 现有对应物 | 接入动作 |
|---|---|---|
| `VehicleCommand` | `MMTHeliInputState`（意图 + 策略混装） | 保留 `MMTHeliInputState` 作适配器，内部由 `VehicleCommand` 填充 |
| `ChannelFrame.collective/cyclic_*` | `current_collective/current_cyclic_*` | 直接映射，语义一致（已确认：均为归一化量，非桨距角） |
| `ForceContribution` | `mmt_rotor_component.gd:336` 的 `apply_force` | 旋翼改为产出 contribution，由 BodyOwner 汇总 |
| `VehicleMotionState` | `MMTCFSFrame`（含 `heli` 节点引用） | 去掉节点引用，改为纯状态 |
| `ControlModule` | `MMTHeliInputFilterComponent`（856 行门面 + 10 个 RefCounted 模块） | 拆成 `rotorcraft` 控制模块 + 3 个 assist 模块 |

阻碍项（Phase 0 已确认，Phase 4 必须先解决）：`mmt_fcs_tail.gd:33-40` 与
`mmt_fcs_velocity.gd:96-99` 直接读执行机构；`mmt_heli_input_filter.gd:744` 反向读旋翼 debug；
`mmt_heli_transmission_component.gd:281-282` 在旋翼自己积分后改写 `spin_vel`。

---

## 9. 本阶段明确不做

ECS、运行时热插拔、自动物理模型推导、AI 飞控、自动识别模型结构、自动推断质量/重心、
自动生成骨骼动画、通用矩阵分配器、拖放式组装器、第二架完整载具、集成第三方物理
（Addmix/JSBSim/BEM/VPM/CFD）。理由：这些都需要**已有稳定契约**作为前提，而契约正是本阶段
的产出。

---

## 10. 验收对应表

| 任务书 §15 条目 | 本阶段的证据 |
|---|---|
| MH-6 四轨迹可重复 | `tests/vehicle_framework/golden/*.csv` + `verify_golden.gd`（逐位一致） |
| 原有飞控数值无意外变化 | 全量回归 §7 章（Phase 1 报告） |
| `VehicleDefinition` 能表达组合 | `vehicle/framework/resources/vehicle_definition.gd` + 契约测试 |
| 模块能表达能力/依赖/冲突 | `vehicle_module_spec.gd` + `module_compatibility_validator.gd` |
| `VehicleCommand` 不含机型语义 | 字段表 + 契约测试（无 `collective` 类字段） |
| `VehicleMotionState` 纯状态 | 契约测试（不含 `Node`） |
| 力贡献能表达世界系力/力矩/作用点 | `force_contribution.gd` |
| `VisualRigMap` 能绑定不同模型 | `visual_rig_map.gd` + 缺失绑定校验 |
| 静态/动态分离 | 资源只读约定 + 校验器不写状态 |
| 兼容检查能测缺失与冲突 | `verify_compatibility.gd` 用例表 |
| 三档精度明确 | §7 + `MODULE_COMPATIBILITY_MATRIX_V1.md` |
| Blender 规范成文档 | `BLENDER_VEHICLE_IMPORT_CONVENTION_V1.md` |
| MH-6 仍用原链 | `git diff` + 回归数值 |
| 无多余每帧分配 | 复用 accumulator / channel frame 的设计说明 |
| 无新增强制物理插件 | 本阶段零新增插件与零新增依赖 |

---

## 11. Phase 1.1 修订（契约一致性）

Phase 1 交付后收到七项审查意见，Phase 1.1 逐条修正。本节只记录**改变了设计**的部分；
字段级细节见 `VEHICLE_MODULE_CONTRACTS_V1.md`，能力与模块见 `MODULE_COMPATIBILITY_MATRIX_V1.md`。

### 11.1 力与力矩的归属

原设计让累加器在 `add_force()` 里直接算 `(pos − com) × F`，但 `add_force` 拿不到可信的重心，
而 `begin_frame(com)` 与 `apply_to(com)` 又构成两个真相源。改为：**每条 contribution 只记录
自己的作用点，力臂在读取/施加时按当前重心求**。收益是重心变化（投弹、燃油消耗、挂载）
之后力矩自动正确，不需要重放；代价是读取时才做乘法（缓存后仍是 O(n)，且 n 是模块数）。

### 11.2 能力依赖需要 OR

`requires: Array[StringName]` 只能表达 AND。像 `energy.none | energy.electric`（科幻核心或电池）
这种"二者其一"的依赖，逐项检查会误判。新增 `requires_any` 表达**单一 OR 组**；需要两个 OR 组
说明这个模块该拆成两个。校验器相应新增 `CAP_ANY_UNMET`（ERROR）与 `CAP_UNKNOWN`（WARNING）。

### 11.3 `LIFT` 与 `THRUST` 合并到一个数组

`VehicleDefinition` 原来有 `lift_modules` 没有 `thrust_modules`，而 `Category.THRUST` 存在——
倾转旋翼这类模块同时属于两边，按类别分数组会强迫作者猜。改为 `force_modules` 同时接受
`LIFT` 与 `THRUST`；类别仍保留在 `module_spec.category` 供校验与工具筛选。

### 11.4 状态与策略分离

`VehicleMotionState.flight_mode` 有两个写者（BodyOwner 采样、控制模块写策略）。拆成
`VehicleMotionState`（纯物理事实，BodyOwner 唯一写者）与 `ControlRuntimeState`
（`flight_mode`、`control_module_id`、`assist_states`，控制模块唯一写者，按变化写不按帧写）。

### 11.5 视觉绑定要能落在骨骼上

`get_node_or_null()` 拿不到 `Skeleton3D` 里的骨骼，而带骨骼模型的旋翼/舵面/起落架往往就是骨骼。
`VisualRigMap` 因此支持两种互斥绑定：节点路径（相对视觉根）与 `{skeleton, bone}` 骨骼名。
`resolve()` 统一返回 `{kind, node, bone_index, bone_name, path}`，上层不关心视觉资产的技术形态。

### 11.6 能源、辅助、参数字典的三个决定

- **能源不绝对互斥**：混合动力（涡轴 + 电池）是合理配置，互斥只由模块显式 `conflicts` 声明；
- **辅助按 `assist_priority` 升序**，`channel.*` 覆盖、`bias.*` 叠加，同通道同优先级不同模块报
  `ASSIST_PRIORITY_AMBIGUOUS`；
- **`ControlProfile.parameters: Dictionary` 只是过渡通道**，模块专属参数优先写成独立 Resource
  挂到 `VehicleModuleSpec.module_config`。

### 11.7 基线覆盖：DIRECT 与 ALT_HOLD 两条

Phase 1 的悬停基线跑在 ALT_HOLD 下（`mouse_uses_direct_collective = false`），因为游戏默认的
DIRECT 总距在杆位停在配平值时实测稳定下沉 −15 m/s，无法构成"稳定悬停"。这带来一个盲点：
**玩家实际使用的 DIRECT 路径没有被基线覆盖**。Phase 1.1 增加 `hover_direct` 轨迹，用一个
脚本飞行员（级联 P/P：高度误差 → 垂直速度需求 → 总距杆）配平 DIRECT 总距，
实测 10 s 内高度保持在 399.02–400.49 m、最大下沉 1.13 m/s。两条基线并存，且都记录在
CSV 头部的初始化约定里。

---

## 12. Phase 1.1.1 修订（契约补丁）

Phase 1.1 的审查把问题分成"能自洽的契约"与"接得进物理的契约"两类，后者才是 Phase 2 的前提。
这一节记录 Phase 1.1.1 补上的六处。

### 12.1 合力必须作用在质心（P0）

`VehicleForceAccumulator.apply_to(state)` 原实现是 `state.apply_force(force_sum)`——不带位置参数，
在 Godot 里等于"作用在刚体原点"。而累加器同时又把 `(pos − com) × F` 加进了力矩，于是非零质心
的载具会得到**方向正确、大小错误**的力矩（我们算的是绕质心的力臂，引擎施加的却是绕原点的力）。

修法：`state.apply_central_force(force_sum)` + `state.apply_torque(torque_sum)`。这不是"换个 API"，
而是把"力"与"力臂"两件事分开：中心力不产生力矩，偏心力矩由累加器算一次并显式施加。
配套约束写进契约：`begin_frame(com)` / `set_center_of_mass()` / `apply_to()` 必须用同一个质心来源，
`apply_to()` 默认取当前物理帧的 `state.get_center_of_mass()`。

### 12.2 视觉可选、碰撞独立（P1）

`visual_scene == null` 必须合法——玩家可以没有模型先飞物理。但 `collision_profile` 原来是
"指向视觉场景内 CollisionProxy 组的 StringName"，视觉缺失时碰撞就没有来源。于是新增
`CollisionProfile` 资源（`shapes` + `transforms` + 可选 `proxy_scene`），碰撞成为**载具属性**，
不再依赖视觉。规则：`visual_scene == null` 合法；`visual_scene != null` 必须带 `visual_rig_map`
（空绑定表可以）；`collision_profile` 必填。

### 12.3 视觉语义集中化（P1）

词表原来只活在文档里，代码只认"任意 StringName + NodePath"。现在 `VisualSemantics` 是唯一来源，
`VisualRigMap.bind_all()` 与校验器都查它，未知语义产出 `VISUAL_SEMANTIC_UNKNOWN`。
同时把 Required/Optional 的级别统一（required 解析失败 = ERROR，optional = WARNING），
并新增骨骼绑定（`{skeleton, bone}`）与"同语义两处声明 = ERROR"。

### 12.4 通道分两类（P1）

`channel.*` 是**覆盖**（后写覆盖前写，同一时刻只能有一个写者），`bias.*` 是**叠加**（多个辅助层
共存）。这个区分必须进类型系统，否则"同优先级两个 Assist 都改 pitch"会被误判成冲突。于是：

- `provides_channels` / `requires_channels` 只接受 `channel.*`；
- `modifies_channels` 接受 `channel.*` 或 `bias.*`；
- 未知名字 → `CHANNEL_UNKNOWN`；类别不符 → `CHANNEL_KIND_INVALID`；
- `ASSIST_PRIORITY_AMBIGUOUS` 只对 `channel.*` 生效。

### 12.5 模块场景不得包含刚体（P1）

原来只查根节点。模块是"一段可插入的能力"，它的场景里如果嵌了第二个 `RigidBody3D`，
就违反了"每个载具只有一个刚体归属"。现在递归整棵树，报错带节点路径；
`StaticBody3D` / `Area3D` / `CollisionShape3D` 不算（它们是静态装饰或触发器）。

### 12.6 DIRECT 基线的跨帧率结论（如实）

`hover_direct`（玩家默认 DIRECT 总距 + 脚本飞行员配平）在 30/60/120 Hz 下**没有**达到
§3 那套为 ALT_HOLD 轨迹写的容差：高度差最大 0.37 m、垂直速度差最大 0.40 m/s、杆位行程差 0.03。
机制是外部采样控制器 + 旋翼响应滞后造成的低相位裕度，不是飞机发散（姿态与转速三条完全一致）。

因此：`hover_direct` 的 Golden 只作 **60 Hz 参考轨迹**，不作跨帧率收敛基线；
跨帧率结论只对另外四条成立。详细数据与飞行员版本演进见
`GOLDEN_AND_FRAMERATE_ACCEPTANCE_V1.md` §6。