# VEHICLE_MODULE_CONTRACTS_V1

阶段 1 交付物之一。本文是**字段级**契约：每个类型的职责、字段名、类型、单位、坐标系、
默认值、可选性、生命周期、所有权、创建方与读取方。配套脚本在 `vehicle/framework/`。
设计意图见 `MODULAR_VEHICLE_FRAMEWORK_DESIGN_V1.md`。

**本阶段这些类型不被 MH-6 生产链引用**（任务书 §11）。它们是"可校验的结构"，不是"已接线
的运行系统"。

---

## 0. 全局约定

### 0.1 单位与坐标系

| 量 | 单位 | 坐标系 | 备注 |
|---|---|---|---|
| 位置 / 作用点 | m | 世界系（Godot：+Y 上，模型局部 -Z 前） | `_world` 后缀 |
| 速度 | m/s | 世界系 | |
| 加速度 | m/s² | 世界系 | |
| 角速度 | rad/s | 世界系（Godot `angular_velocity`） | 不是局部系，除非字段名带 `_local` |
| 角度（字段名带 `_deg`） | 度 | — | 编辑器友好；内部计算用 rad |
| 角度（无后缀） | rad | — | |
| 力 | N | 世界系 | |
| 力矩 | N·m | 世界系 | |
| 质量 | kg | — | |
| 惯量 | kg·m² | 主轴 | |
| 时间 | s | — | |
| 归一化意图 | 无量纲 [-1, 1] | 机体局部系 | 见 §2.1 |

坐标系约定（机体局部）：**+X = 右，+Y = 上，-Z = 前**（与 Godot 相机/模型朝向一致）。
`VehicleCommand.translation` 与 `.rotation` 都在机体局部系表达，原因：玩家说的"向前"始终是
"机头方向"。世界系表达会让同一个输入在机头朝天时含义改变。

### 0.2 三种值的分离（任务书 §8.2.6 / §2.5）

P0 里最容易被做错的一点，这里显式定义三个**不同的**量，永不混用：

| 概念 | 谁产生 | 字段示例 |
|---|---|---|
| 控制层要求的值 | 控制模块 | `ChannelFrame.collective`（0..1 需求） |
| 执行机构实际能达到的值 | 执行机构模块，只读 | `RotorRuntimeState.current_collective`、`rotor_rpm` |
| 最终产生的力/力矩 | 升力模块，只读 | `ForceContribution.force_world` |

`ChannelFrame` 是"要求"，`RotorRuntimeState` 是"实际"，`ForceContribution` 是"结果"。
三者不得用同一个变量表达（MH-6 现在 `current_collective` 同时被当作要求与实际值，是 Phase 0
记录的 P0-2 的一部分）。

### 0.3 静态与动态分离

| 类别 | 存放位置 | 可变性 | 多实例共享 |
|---|---|---|---|
| 组合清单、参数、绑定表 | `Resource`（`VehicleDefinition` 及其 profile） | 只读 | 允许共享 |
| 每帧意图 | `VehicleCommand`（RefCounted） | 每帧可变 | 每实例一个 |
| 每帧状态 | `VehicleMotionState`（RefCounted） | 每帧刷新 | 每实例一个 |
| 每帧力的汇总 | `VehicleForceAccumulator`（RefCounted） | 每帧清零 | 每实例一个 |
| 模块运行时状态（RPM/温度） | 模块节点内的普通 `float` 字段 | 每帧可变 | 每实例一个 |

**禁止把运行时值写回 `@export` 变量或 Resource**，因为 Godot 的 Resource 按引用共享，
同一份 `VehicleDefinition` 被两个实例引用时会被互相污染。

---

## 1. `VehicleDefinition`（Resource）

职责：**组合清单**。声明"这架载具由哪些模块、哪些 profile、哪个视觉场景组成"。
不负责计算、不拥有运行时状态、不含任何机型专属字段（不出现 `tail_rotor_gain` 之类）。

| 字段 | 类型 | 默认 | 必填 | 说明 |
|---|---|---|---|---|
| `vehicle_id` | `StringName` | `&""` | 是 | 唯一标识；校验器查重 |
| `display_name` | `String` | `""` | 是 | 界面显示 |
| `version` | `int` | `1` | 是 | 配置版本，进 Golden 头 |
| `simulation_tier` | `int` enum `Tier{ARCADE, ASSISTED, DETAILED_LITE}` | `ASSISTED` | 是 | §设计文档 7 |
| `visual_scene` | `PackedScene` | `null` | 是 | 只含视觉，不含刚体与逻辑 |
| `visual_rig_map` | `VisualRigMap` | `null` | 是 | 语义绑定表 |
| `collision_profile` | `CollisionProfile` | `null` | 否（必填） | 碰撞几何契约；**不依赖视觉场景**（Phase 1.1.1）。图层/掩码仍在 `PhysicalProfile` |
| `physical_profile` | `PhysicalProfile` | `null` | 是 | 质量/重心/惯量/阻尼 |
| `handling_profile` | `HandlingProfile` | `null` | 是 | 灵敏度/曲线/平滑 |
| `control_profile` | `ControlProfile` | `null` | 是 | 主控模块 + 辅助模块 |
| `camera_profile` | `CameraProfile` | `null` | 否 | 缺省用全局默认 |
| `propulsion_modules` | `Array[VehicleModuleSpec]` | `[]` | 见注 | 动力 |
| `force_modules` | `Array[VehicleModuleSpec]` | `[]` | 见注 | 升力 + 推力（`LIFT` 与 `THRUST` 同类） |
| `control_modules` | `Array[VehicleModuleSpec]` | `[]` | 是 | 至少一个主控 |
| `assist_modules` | `Array[VehicleModuleSpec]` | `[]` | 否 | 辅助 |
| `utility_modules` | `Array[VehicleModuleSpec]` | `[]` | 否 | 通用 |
| `notes` | `String` | `""` | 否 | 备注 |

注：`propulsion_modules` 与 `force_modules` 至少要有一类非空——**纯滑翔机**也要有一个
`lift.wing` 模块；**纯火箭**可以用 `force_modules` 里的 `thrust.forward`。校验器把它们合并成
"必须存在至少一个能产生力的模块"检查。

**为什么 `LIFT` 与 `THRUST` 共用一个数组（Phase 1.1 修正）**：能力已经在模块上声明了
（`lift.vertical` / `thrust.forward`），再用"升力数组 / 推力数组"区分职责就是第二套真相，
而倾转旋翼这类模块（巡航时是推力、悬停时是升力）**同时**属于两边——按类别分数组会强迫作者
猜它该进哪一个。分类信息保留在 `VehicleModuleSpec.category` 里供校验与工具筛选，数组只表达
"这辆车装了它"。`force_modules` 只接受 `Category.LIFT` 与 `Category.THRUST`。

方法（只有组合与结构检查，没有物理）：

| 方法 | 返回 | 说明 |
|---|---|---|
| `all_modules()` | `Array[VehicleModuleSpec]` | 五类数组拼接（去重后） |
| `module_ids()` | `Array[StringName]` | 用于查重 |
| `validate_structure()` | `Array[Dictionary]` | 结构性检查，见下表 |

`validate_structure()` 的检查项（每条返回 `{severity, code, subject, message}`）：

| code | 条件 |
|---|---|
| `DEF_MISSING_ID` | `vehicle_id` 为空 |
| `DEF_DUPLICATE_MODULE_ID` | 同一 id 出现多次 |
| `DEF_NO_CONTROL_MODULE` | `control_modules` 为空 |
| `DEF_NO_FORCE_SOURCE` | `propulsion_modules` 与 `force_modules` 同时为空 |
| `DEF_MISSING_PROFILE` | 四个必填 profile 任一为 null |
| `DEF_MISSING_RIG_MAP` | `visual_scene != null` 但 `visual_rig_map == null`（视觉场景必带绑定表；`visual_scene` 本身可为 null） |
| `DEF_MISSING_COLLISION` | `collision_profile == null` |
| `COLL_*` | 由 `CollisionProfile.validate_collision()` 产出并转发：`COLL_MISSING_ID` / `COLL_NO_SHAPES` / `COLL_SHAPE_TRANSFORM_MISMATCH` / `COLL_NULL_SHAPE` |
| `DEF_MODULE_CATEGORY_MISMATCH` | 模块 `category` 与其所在数组不匹配 |

---

## 2. `VehicleCommand`（RefCounted）

职责：**玩家（或其他来源）的意图**。每帧由输入层填充，由控制层读取。
一条铁律：**这里不出现任何执行机构机械量**。没有 `collective`、没有 `rotor_rpm`、
没有"目标俯仰角 12 度"这种机型专属字段。

### 2.1 方案比较（任务书 §1B 要求）

| | 方案 A：标准化三轴平移 + 三轴旋转意图 | 方案 B：命名命令通道 |
|---|---|---|
| 形态 | `translation: Vector3`、`rotation: Vector3`，各 [-1,1] | `channels: {collective:0.6, cyclic_pitch:0.1, ...}` |
| 优点 | 设备无关；固定翼/多旋翼/悬浮共用；AI 可直接产出 | 语义精确；控制模块可写任意机型通道 |
| 缺点 | 表达不了"模式/开关类"意图（需额外字段）；通道语义被推后 | 玩家层被机型污染；每种载具要新的输入映射；AI 难写 |
| 结论 | **采用**，另加 `mode_request` / `assists` / `precision` 补足开关类意图 | 只作为**控制层内部**的 `ChannelFrame`，不进玩家层 |

理由：玩家意图与执行机构位置在 MH-6 里已经混装（Phase 0 P0-3），继续用命名通道会让
"鼠标目标俯仰角"变成所有机型都必备的字段——这正是任务书点名要避免的。

### 2.2 字段

| 字段 | 类型 | 单位/范围 | 默认 | 说明 |
|---|---|---|---|---|
| `translation` | `Vector3` | [-1,1]³，机体局部（+X 右 / +Y 上 / -Z 前） | `Vector3.ZERO` | x=横移，y=升降，z=前后（负 = 向前，与 -Z 前一致） |
| `rotation` | `Vector3` | [-1,1]³，机体局部 | `Vector3.ZERO` | x=俯仰（**正 = 抬头**），y=偏航（**正 = 机头向右**），z=滚转（**正 = 右翼下压**） |
| `mode_request` | `StringName` | `&""` 或模块已声明模式名 | `&""` | 一次性请求；`&""` = 无请求 |
| `assists` | `Array[StringName]` | 能力名 | `[]` | 例如 `&"assist.alt_hold"`；每帧重填，不用时 `clear()` |
| `precision` | `float` | [0.05, 1.0] | `1.0` | 精度档（Shift 之类），控制模块自行解释 |
| `source` | `int` enum `Source{KEYBOARD, MOUSE, GAMEPAD, AI, SCRIPT}` | — | `KEYBOARD` | 便于调试与回放 |
| `sequence` | `int` | 单调递增 | `0` | 陈旧检测：控制层可比较上一帧 |
| `is_valid` | `bool` | — | `false` | 未填充的命令必须为 false，控制层据此保持中立 |

### 2.3 方法

| 方法 | 说明 |
|---|---|
| `clear()` | 全字段归零/复位，`is_valid=false`；不重新分配数组（`assists.clear()`） |
| `set_axes(t, r)` | 写入并 clamp 到 [-1,1] |
| `is_neutral(eps := 0.02)` | 六轴绝对值都 < eps 且无 mode/assist 请求 |
| `validate() -> Array[String]` | 返回越界/非法枚举的描述列表；空数组 = 合法 |

### 2.4 生命周期与所有权

创建方：输入层（每实例一个，`new()` 一次）。读取方：控制模块、调试 HUD。写入方：输入层、
测试脚本、未来 AI。**不得**被模块修改（模块只能读），避免"模块顺手改玩家意图"。

---

## 3. `VehicleMotionState`（RefCounted）

职责：**纯物理状态快照**。控制模块的唯一输入源。**不含任何节点引用**——不存在
`state.heli`、`state.main_rotor`（MH-6 现用 `MMTCFSFrame.heli` 正是要消除的形态）。

| 字段 | 类型 | 单位 | 说明 |
|---|---|---|---|
| `position` | `Vector3` | m（世界） | |
| `orientation` | `Quaternion` | — | 世界朝向；用四元数避免 Basis 的万向锁表达问题 |
| `linear_velocity` | `Vector3` | m/s（世界） | |
| `angular_velocity` | `Vector3` | rad/s（世界） | |
| `speed` | `float` | m/s | `linear_velocity.length()`，缓存避免重复开方 |
| `altitude` | `float` | m | 世界 Y；`altitude_valid=false` 时无意义 |
| `altitude_valid` | `bool` | — | 悬空/无地面参考的科幻载具可为 false |
| `vertical_velocity` | `float` | m/s（+上） | |
| `airspeed` | `float` | m/s | 无气动模型的载具为 0 且 `airspeed_valid=false` |
| `airspeed_valid` | `bool` | — | 不伪造测量值（任务书要求） |
| `ground_contact` | `bool` | — | |
| `tick` | `int` | — | 物理帧序号，用于陈旧检测 |

方法：

| 方法 | 说明 |
|---|---|
| `sample_from(body: RigidBody3D)` | 只调用 `RigidBody3D` 通用 API（`global_position`、`global_transform.basis.get_rotation_quaternion()`、`linear_velocity`、`angular_velocity`）；不访问任何机型字段 |
| `clear()` | 全部归零，`*_valid=false`，`tick=0` |
| `speed_mps()`、`is_moving(eps)` | 便捷读取 |

**为什么不放执行机构状态**：旋翼 RPM、电机推力、舵面角度属于执行机构反馈，任务书要求
"执行机构状态走单独反馈契约"。`ground_contact` 是刚体与世界接触的**物理事实**，因此留在这里；
`flight_mode` 是控制层的**策略**（谁在飞、用哪种模式、哪个辅助在起作用），**不在这里**——
见 §3.2。真正的执行机构反馈留到 Phase 2 的 `ActuatorFeedbackFrame`。

### 3.2 `ControlRuntimeState`（RefCounted，Phase 1.1 新增）

职责：**控制层的运行时策略状态**。与 `VehicleMotionState` 的分界线是"这是物理事实，还是
飞行策略"：姿态、速度、接触是事实；`&"hover_assist"`、`&"engaged"` 是策略。

| 字段 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `flight_mode` | `StringName` | `&""` | 当前主控模块声明的模式名（`&"alt_hold"`、`&"hover_assist"`） |
| `control_module_id` | `StringName` | `&""` | 写这个模式的主控模块，用于诊断"谁在飞" |
| `assist_states` | `Dictionary` | `{}` | `assist_id -> StringName`（`&"engaged"` / `&"standby"` / `&"suppressed"`） |
| `tick` | `int` | `0` | 最后一次写入的物理帧号 |

| 方法 | 说明 |
|---|---|
| `set_mode(mode, module_id, frame)` | 由主控模块写；值未变时不动 `tick` |
| `set_assist(assist_id, state, frame)` | 由辅助模块或主控模块写 |
| `assist_state(assist_id)` / `is_assist_engaged(assist_id)` | 读取；未登记的辅助返回 `&""` / false |
| `active_assists()` | 当前 engaged 的 id 数组（按插入顺序） |
| `clear()` / `describe()` | |

**所有权**：唯一写者是控制模块，**按变化写、不按帧写**；BodyOwner 只读、不写、不清零。
它不是 `VehicleMotionState` 的一部分，因为状态对象由 BodyOwner 采样并广播给所有模块，
若让它同时承载"谁在飞"的写权，就出现了两个写者（Phase 1.1 审查第 4 项指出的冲突）。

---

## 4. `ForceContribution` 与 `VehicleForceAccumulator`（RefCounted）

### 4.1 `ForceContribution`

一条"某个模块本帧贡献的力"。可复用对象，字段就地覆盖，不每帧 new。

| 字段 | 类型 | 单位 | 说明 |
|---|---|---|---|
| `force_world` | `Vector3` | N | 世界系力 |
| `torque_world` | `Vector3` | N·m | 世界系力矩（纯力矩，与作用点无关的部分） |
| `application_position` | `Vector3` | m（世界） | 力的作用点 |
| `at_center_of_mass` | `bool` | — | true 时忽略 `application_position`，只加力矩 |
| `source_id` | `StringName` | — | 产出者，调试与冲突定位用 |

方法：`set_values(force, torque, pos, source)`、`clear()`、`is_zero(eps)`。

**为什么作用点必须显式**：MH-6 的尾桨把作用点搬到重心 X/Y 上只留 Z 力臂
（`mmt_rotor_component.gd:324-334`），这个"搬移"是机型特化处理。契约层必须能表达"力作用在
真实位置"，由具体模块决定是否做搬移。

### 4.2 `VehicleForceAccumulator`

每实例一个，跨帧复用。

| 成员 | 类型 | 说明 |
|---|---|---|
| `_pool` | `Array[ForceContribution]` | 预分配，需要时扩容，永不随帧重建 |
| `_used` | `int` | 本帧已用条数 |
| `_center_of_mass` | `Vector3` | 重心（世界）；`begin_frame(com)` 设置 |
| `_cache_force` / `_cache_torque` / `_cache_valid` | — | 惰性求值的合量缓存，`add_*` 或 COM 变化时失效 |

| 方法 | 说明 |
|---|---|
| `begin_frame(com)` | `_used = 0`；记下重心；缓存失效；**不分配** |
| `set_center_of_mass(com)` | 运行期重心变化（如投弹/燃油消耗）时重设 |
| `add_force(force, torque, pos, source, at_com := false)` | 取 `_pool[_used]` 写入；**只记录，不算力臂**（此时还不知道可信的 COM） |
| `add_contribution(c)` | 复制一条外部 contribution 进池 |
| `count()` / `get_contribution(i)` | 本帧条数 / 只读访问 |
| `total_force_world()` | 读取时求 `Σ F`（缓存） |
| `total_torque_world()` | 读取时求 `Σ τ + Σ (pos − com) × F`（缓存） |
| `torque_about(point)` | **绕任意点**的合力矩：`Σ τ + Σ (pos − point) × F`；用于"某模块绕自身轴产生的力矩"这类诊断 |
| `apply_to(state, com_world := Vector3.INF)` | **唯一的施加入口**：`state.apply_central_force(total_force_world())` + `state.apply_torque(total_torque_world())`；传 `INF` 表示由 `com_world_of(state)` 取当前帧世界重心 |

**力矩归属（Phase 1.1 修正）**：早期草案让 `add_force` 直接算 `(pos − com) × F`，但 `add_force`
拿不到可靠的重心（重心来自 `PhysicalProfile`/`RigidBody3D.center_of_mass`，可能在
`begin_frame` 之后才刷新），而 `begin_frame(com)` 又与 `apply_to(com)` 构成两个真相源。
现在统一为：**每条 contribution 只保留自己的作用点，力臂在读取/施加时按当前重心求**。
因此重心变了以后力矩自动正确，不需要重放数据。`AT_COM` 的 contribution 用
`at_com=true` 标记，其 `application_position` 不参与力臂计算。

**重心坐标空间（Phase 1.1.1 修正，实测结论）**：`PhysicsDirectBodyState3D.get_center_of_mass()`
返回的是**相对刚体原点的偏移量**，只是用世界轴表示——它不是世界位置。实测（Godot 4.7.2，刚体位于
(100,10,50)、绕 Y 旋转 +90°、局部重心偏移 (0.5,0,0)）：

| 调用 | 返回值 |
|---|---|
| `state.get_center_of_mass()` | `(0, 0, -0.5)` ← 旋转后的**偏移** |
| `state.get_center_of_mass_local()` | `(0.5, 0, 0)` ← 局部偏移 |
| `state.transform * com_local` | `(100, 10, 49.5)` ← **真正的世界位置** |

因此 `apply_to()` 的默认重心一律走 `VehicleForceAccumulator.com_world_of(state)`
（= `state.transform * state.get_center_of_mass_local()`），显式传入的 `center_of_mass_world`
也**必须是世界位置**。直接拿 `get_center_of_mass()` 当世界位置，只有在刚体位于世界原点时才碰巧正确
——这正是 1.1.1 之前所有 COM 测试都没抓到这个错误的原因（探针机体放在 x=0、z=0，y 方向的偏移又与
施力方向平行，不产生力矩）。

**唯一刚体归属**：`apply_to` 只能由 BodyOwner 在 `_integrate_forces` 里调用一次。
框架不提供任何其他施加路径（没有公开的 `apply_force` 包装）。

---

## 5. `VehicleModuleSpec`（Resource）

职责：**模块描述**。一个模块=一份 spec + 一个运行时场景 + 一份模块专属配置。
spec 是静态的，可被多个载具共享；运行时实例由框架按 spec 创建。

| 字段 | 类型 | 默认 | 必填 | 说明 |
|---|---|---|---|---|
| `module_id` | `StringName` | `&""` | 是 | 唯一 |
| `display_name` | `String` | `""` | 是 | |
| `category` | `int` enum `Category{PROPULSION, LIFT, THRUST, CONTROL, ASSIST, UTILITY}` | `UTILITY` | 是 | 必须与所在数组一致 |
| `version` | `int` | `1` | 是 | |
| `provides` | `Array[StringName]` | `[]` | 否 | 能力 |
| `requires` | `Array[StringName]` | `[]` | 否 | 能力，**逐项都必须被满足**（AND） |
| `requires_any` | `Array[StringName]` | `[]` | 否 | 能力，**整组只要有一项满足**即可（OR）；空数组表示不要求 |
| `conflicts` | `Array[StringName]` | `[]` | 否 | 能力级冲突声明 |
| `provides_channels` | `Array[StringName]` | `[]` | 否 | 写出的通道（控制模块） |
| `requires_channels` | `Array[StringName]` | `[]` | 否 | 消费的通道（升力/推力模块） |
| `modifies_channels` | `Array[StringName]` | `[]` | 否 | 辅助模块改写的通道（`channel.*` 覆盖、`bias.*` 叠加） |
| `assist_priority` | `int` | `0` | 否 | 辅助模块执行顺序，小者先；同通道不同优先级即确定顺序 |
| `supported_tiers` | `Array[int]` | `[]` | 是 | 空 = 全档支持（显式约定，不是省略） |
| `module_scene` | `PackedScene` | `null` | 是 | 运行时节点；不可是刚体 |
| `module_config` | `Resource` | `null` | 否 | 模块专属参数资源 |

能力字符串规范：`<域>.<对象>[.<限定>]`，全小写点分。唯一词汇表在
`vehicle/framework/validation/vehicle_capabilities.gd` 的常量里（文档 `MODULE_COMPATIBILITY_MATRIX_V1.md`
是它的可读镜像）。

**AND / OR 两种依赖（Phase 1.1 修正）**：`requires` 是逐项 AND，`requires_any` 是**单一 OR 组**。
需要两个互不相关的 OR 组，说明该拆成两个模块——多组 OR 会让"为什么这条依赖没满足"无法用
一句话说清。`energy.none | energy.electric` 这类可选依赖写成 `requires_any = [energy.none, energy.electric]`；
校验器对未满足的 OR 组报 `CAP_ANY_UNMET`（ERROR），对整组缺失报 `CAP_REQUIRED_MISSING`。

**未知能力**：校验器报 `CAP_UNKNOWN`（WARNING，不阻断），因为能力词汇表会随模块增加；
但拼错的能力永远不会被满足，所以必须让它可见——既不假装合法，也不当作硬错误。

---

## 6. `VisualRigMap`（Resource）

职责：**语义名 → 视觉节点/骨骼**。只做映射，不做物理。

| 字段 | 类型 | 说明 |
|---|---|---|
| `bindings` | `Dictionary[StringName, NodePath]` | 节点绑定：语义名 → **相对视觉根**的 NodePath，例如 `&"rotor.main.spin" -> ^"MainRotor"` |
| `bone_bindings` | `Dictionary[StringName, Dictionary]` | 骨骼绑定：`{ "skeleton": ^"Armature", "bone": &"RotorBone" }` |
| `transforms` | `Dictionary[StringName, StringName]` | 可选：语义名 → 变换类型（`spin` / `tilt` / `glow` / `visibility`） |
| `required_bindings` | `Array[StringName]` | 必须存在的绑定；缺失 → 校验 ERROR |
| `optional_bindings` | `Array[StringName]` | 缺失 → 只警告 |

**两种绑定类型（Phase 1.1 修正）**：`get_node_or_null()` 只能拿到 `Node3D`，拿不到
`Skeleton3D` 里的骨骼——而旋翼、舵面、起落架这类可动件在带骨骼的模型里往往就是骨骼。
因此同一语义名有两种合法绑定方式：`bindings[semantic]`（节点）**或**
`bone_bindings[semantic] = {"skeleton": 路径, "bone": 骨名}`（骨骼），**二者互斥**；
同时出现在两处报 `VISUAL_BINDING_DUPLICATE`。`resolve(semantic, root)` 统一返回
`{kind, node, bone_index, bone_name, path}`，上层不需要知道视觉资产用的是什么技术。

**路径基准**：所有路径相对 `bind_all(root)` 传入的视觉根（即 `VehicleVisualRoot` 本身），
写 `MainRotor` 而不是 `VehicleVisualRoot/MainRotor`——否则视觉场景被换到另一个父节点下就全断。

语义名规范（唯一词表，定义在 `vehicle/framework/validation/visual_semantics.gd` 的 `VisualSemantics` 常量里，与 Blender 规范 §4 完全一致；`VisualRigMap.bind_all()` 与兼容性校验器都调用它，未知语义产出 `VISUAL_SEMANTIC_UNKNOWN`）：
`rotor.main.spin`、`rotor.tail.spin`、`surfaces.aileron_left`、`surfaces.aileron_right`、
`surfaces.elevator`、`surfaces.rudder`、`thruster.main.output`、`thruster.<name>.output`、
`anchor.camera_target`、`anchor.seat`、`anchor.weapon_mount`、`anchor.exhaust`、
`anchor.rotor_hub_main`、`anchor.rotor_hub_tail`、`anchor.landing_gear`。
**不在词表里的语义名不是保留字，是错误**——需要新语义时先在 `VisualSemantics` 里加常量。Phase 1.1.1 已从本文档删除了 `gear.retract` 与 `light.nav`（它们从未进入实现）。

### 6.4 Required / Optional 的统一规则（Phase 1.1.1）

| 情况 | 级别 |
|---|---|
| Required 语义未声明 | ERROR（`VISUAL_REQUIRED_MISSING`） |
| Required 节点不可解析 | ERROR（`VISUAL_BINDING_UNRESOLVED`） |
| Required 骨架不存在 / 骨骼不存在 | ERROR（`VISUAL_SKELETON_MISSING` / `VISUAL_BONE_NOT_FOUND`） |
| Optional 未声明 | WARNING（`VISUAL_OPTIONAL_MISSING`） |
| Optional 不可解析 | WARNING（`VISUAL_BINDING_UNRESOLVED`，`severity=WARNING`） |
| 同一语义同时出现在 `bindings` 与 `bone_bindings` | ERROR（`VISUAL_BINDING_DUPLICATE`） |
| 未知语义（两个字典都按词表检查） | ERROR（required）/ WARNING（optional），code 统一 `VISUAL_SEMANTIC_UNKNOWN` |

| 方法 | 说明 |
|---|---|
| `has_binding(semantic)` | 节点或骨骼任一存在即为 true |
| `kind_of(semantic)` | `KIND_NODE` / `KIND_BONE` / `""` |
| `target_of(semantic) -> NodePath` | 节点绑定的路径；骨骼绑定返回骨架路径 |
| `resolve(semantic, root)` | 统一解析，见上；解析不到返回空 Dictionary |
| `bind_all(root: Node3D) -> Array[Dictionary]` | 逐条解析并返回 `{severity, code, subject, message}`；**不抛异常、不中断**；code 为 `VISUAL_BINDING_UNRESOLVED` / `VISUAL_BINDING_MISSING` / `VISUAL_OPTIONAL_MISSING` / `VISUAL_SKELETON_MISSING` / `VISUAL_BONE_NOT_FOUND` / `VISUAL_BONE_NAME_MISSING` / `VISUAL_BINDING_DUPLICATE`。这些 code 由 `bind_all()` 产出，**不在校验器里**（校验器只检查"声明了必需绑定却没有槽位"） |

---

## 7. 四个 profile

### 7.1 `PhysicalProfile`

| 字段 | 类型 | 单位 | 默认 | 说明 |
|---|---|---|---|---|
| `mass` | `float` | kg | `0.0` | 0 = 从刚体读取，不覆盖 |
| `center_of_mass_offset` | `Vector3` | m（机体局部） | `Vector3.ZERO` | |
| `inertia` | `Vector3` | kg·m² | `Vector3.ZERO` | 零 = 自动；MH-6 的 `custom_inertia` 全仓未生效（Phase 0 已确认），新框架不复制该缺陷 |
| `linear_damp` | `float` | 1/s | `0.0` | |
| `angular_damp` | `float` | 1/s | `0.0` | |
| `gravity_scale` | `float` | — | `1.0` | |
| `collision_layer` | `int` | 位掩码 | `1` | |
| `collision_mask` | `int` | 位掩码 | `1` | |

### 7.2 `HandlingProfile`

| 字段 | 类型 | 单位 | 默认 | 说明 |
|---|---|---|---|---|
| `look_sensitivity` | `Vector2` | 度/千像素 | `Vector2(1.0, 1.0)` | 与 MH-6 的 `mouse_*_sensitivity` 同语义，便于对照 |
| `input_smoothing_s` | `float` | s | `0.04` | 一阶平滑时间常数 |
| `response_curve` | `Curve` | — | `null` | 缺省=线性；null 合法 |
| `max_rate_deg` | `Vector3` | 度/s | `Vector3(60, 60, 90)` | x=俯仰 y=偏航 z=滚转 |
| `precision_scale` | `float` | — | `0.5` | 精度档系数 |
| `neutral_eps` | `float` | — | `0.02` | 回中判定 |

### 7.3 `ControlProfile`

| 字段 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `control_module_id` | `StringName` | `&""` | 必须能在 `control_modules` 中找到 |
| `assist_module_ids` | `Array[StringName]` | `[]` | 必须能在 `assist_modules` 中找到 |
| `initial_mode` | `StringName` | `&""` | 空 = 模块自定 |
| `parameters` | `Dictionary` | `{}` | **过渡用**，见下 |

**关于 `parameters: Dictionary`（Phase 1.1 决定）**：模块专属参数**优先**写成独立的
`Resource` 子类并挂到 `VehicleModuleSpec.module_config`（有类型、有默认值、在检查器里能编辑、
能被多载具共享）。`ControlProfile.parameters` 只是给"还没有专属资源的原型模块"留的过渡通道：
校验器只检查它是 Dictionary、不解释内容——**它就是配置黑洞的入口**，因此约定
"`parameters` 里出现第三个键时，就该升级成专属 Resource"。本阶段不删该字段，
因为删了会让原型模块无处放参数；但模块目录 `vehicle/framework/catalog/module_catalog.gd`
里所有参考模块都已使用专属配置或空字典，没有往这里堆参数。

### 7.4 `CameraProfile`

| 字段 | 类型 | 单位 | 默认 |
|---|---|---|---|
| `distance` | `float` | m | `8.0` |
| `elevation_deg` | `float` | 度 | `18.0` |
| `position_follow_speed` | `float` | 1/s | `10.0` |
| `heading_follow_speed` | `float` | 1/s | `6.0` |
| `free_look_pitch_min_deg` | `float` | 度 | `-80.0` |
| `free_look_pitch_max_deg` | `float` | 度 | `80.0` |

（数值取自已交付的视角升级 V1 实测可用值，便于未来复用同一套相机行为。）

---

## 8. 所有权一览

| 对象 | 创建方 | 唯一写入方 | 读取方 | 生命周期 |
|---|---|---|---|---|
| `VehicleDefinition` | 美术/策划 | 编辑器 | 校验器、运行时装配器 | 资源，跨场景 |
| `VehicleModuleSpec` | 模块作者 | 编辑器 | 校验器、装配器 | 资源，跨载具共享 |
| `VehicleCommand` | 输入层 | 输入层 | 控制模块、HUD | 每实例一份，随实例 |
| `VehicleMotionState` | BodyOwner | BodyOwner（每帧 `sample_from`） | 控制模块、辅助模块、HUD | 每实例一份 |
| `VehicleForceAccumulator` | BodyOwner | 各升力/推力模块（`add`） | BodyOwner（`apply_to`） | 每实例一份 |
| `VisualRigMap` | 美术/策划 | 编辑器 | 视觉绑定器 | 资源 |
| `ChannelFrame` | 控制模块 | 控制模块 | 升力/推力模块 | 每实例一份，每帧复用 |

---

## 9. 与任务书 §1B 六契约的对照

| 任务书要求 | 本文件实现 | 差异说明 |
|---|---|---|
| `VehicleDefinition` | §1 | ~~未加 `collision_profile` 子资源，改用 `StringName`~~ → **Phase 1.1.1 已改为 `CollisionProfile` 资源**：`StringName` 只能指向视觉场景内的代理组，视觉缺失时碰撞就没有来源，与"视觉可选、碰撞独立"直接冲突 |
| `VehicleModuleSpec` | §5 | 增加 `provides_channels` / `requires_channels`（通道契约需要它才能被校验） |
| `VehicleCommand` | §2 | 采用方案 A；命名通道下沉到控制层的 `ChannelFrame` |
| `VehicleMotionState` | §3 | 增加 `*_valid` 标志，避免伪造测量值 |
| `ForceContribution` / 累加器 | §4 | 累加器提供唯一 `apply_to` 入口，强制唯一刚体归属 |
| `VisualRigMap` | §6 | 增加 `required_bindings` / `optional_bindings` 以便分级报告 |

`ChannelFrame` 不是任务书六契约之一，但 §2.1 的方案 B 被下沉到这里后必须存在，
否则"控制模块写通道、升力模块读通道"这条链路没有载体。它是控制层内部对象，
不暴露给输入层。字段按控制模块能力动态声明，实现见 Phase 2。
