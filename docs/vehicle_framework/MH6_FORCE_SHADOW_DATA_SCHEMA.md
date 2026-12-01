# MH-6 Force Shadow 数据结构说明（Phase 2B-02）

**范围**：`vehicle/adapters/mh6/force_shadow/` 产出的两份 CSV 与它们背后的数据结构。
**不在范围**：任何施力代码。本阶段记录器只读，从不调用 `apply_to()` / `apply_force()` / `apply_torque()`。

---

## 1. 采集时刻（决定了这一列数值的物理含义）

记录发生在 `MMTHeliBody._integrate_forces()` 内部，**不是** `_physics_process()` 里：

```
_physics_process()  输入 → FCS → 执行器命令（MMTHeliInputFilter.apply_to_rotors）
        ↓
物理步进开始
        ↓
_integrate_forces()  ├─ recorder.begin_frame(tick, origin, COM, basis)
                     ├─ 主旋翼 apply_custom_forces()   → 采集 F1、F2
                     ├─ project_velocities()           （只改 spin_vel，不产生刚体力）
                     ├─ 机身阻力                       → 采集 F4
                     ├─ recorder.end_frame()           （此处定格本帧影子合计）
                     ├─ F5a/F5b/F5c、F6                （故意不采集）
                     └─ 物理引擎积分 + 求解器
```

两条由此推出的事实（容易被误读）：

1. **`force_world` 是本帧刚体即将受到的值**，不是在“上一帧结束后观察到”的值。它与同一帧 `apply_force()` 的实参逐位相同（测试 `F1_MATCHES_ROTOR`、`F2_MAGNITUDE_MATCHES_ROTOR` 直接比对记录值与旋翼自身字段）。
2. **`aero_drag_torque_magnitude` 是上一帧的值**（D2 耦合），所以 F2 记录的是“用上一帧阻力矩算出的本帧反作用力矩”。这是原代码的既有行为，记录器不修正它，只把它记下来。

`evaluation_stage` 因此只有两个取值：

| 值 | 含义 | 该阶段记录的源 |
|---|---|---|
| `ROTOR_STEP` | 主旋翼 `apply_custom_forces()` 内 | F1 主旋翼推力、F2 反作用力矩、F3 尾旋翼推力 |
| `BODY_AERO_STEP` | 机身气动段 | F4 机身阻力 |

---

## 2. 坐标系与三种位置值的区分

全部向量为 **世界坐标（world space）**，单位 **米 / 牛顿 / 牛顿·米 / 秒**。

这是 Phase 1.1.1 用探针实测过的结论，不是约定：`RigidBody3D.angular_velocity` 是世界系；`state.apply_force(f, offset)` 的 `offset` 是**相对刚体原点**的世界向量；`RigidBody3D.center_of_mass` 是**相对刚体原点、用世界轴表示**的偏移，真实世界重心必须算成 `state.transform * state.get_center_of_mass_local()`（即 `VehicleForceAccumulator.com_world_of()`）。

三种值在表里分别占三列，**不得互相顶替**：

| 列 | 含义 | 计算 |
|---|---|---|
| `application_position_world` | 力在世界系里的**绝对作用点** | 主旋翼 = `hub_pos`；尾旋翼 = 虚拟毂 `state.transform * (com.x, com.y, rotor.z)`；F4 = `center_of_mass_world`（`apply_central_force` 的实现语义） |
| `center_of_mass_world` | 本帧重心的**绝对世界位置** | `state.transform * state.get_center_of_mass_local()` |
| `lever_arm_world` | 作用点相对重心的**力臂** | `application_position_world - center_of_mass_world`；`at_center_of_mass = true` 时为 0 |

派生列 `torque_from_force` = `lever_arm_world × force_world`（`at_center_of_mass = true` 时恒为 0，因为力臂本来就是 0）。
**纯力矩**（F2）的 `force_world` 为 0、`lever_arm_world` 为 0，力矩只出现在 `torque_world` 里。

> 一个陷阱：尾旋翼的 `application_position_world` 不是视觉毂。视觉毂在机体局部 `(-0.339, 1.793, 3.955)`，而动力学作用点被搬到 `(com.x, com.y, 3.955)`，两者在 X/Y 上相差 **1.412 m**（实测 `F3_NOT_VISUAL_HUB gap=1.412 m`）。若用真实毂，同样的推力会多出 **402.8 N·m** 的滚转/俯仰力矩（实测 `F3_REAL_HUB_WOULD_DIFFER`）。

---

## 3. `_rows.csv`：每个贡献一行

一份文件 = 一个工况。每帧 4 行（F1/F2/F3/F4），跳过或拒绝的源也各占一行（`status` 区分），以保证“没有力”和“没有采集”可区分。

### 3.1 公共列（1–25）

| # | 列 | 单位/取值 | 说明 |
|---|---|---|---|
| 1 | `physics_tick` | int | `Engine.get_physics_frames()`，同一帧 4 行共享同一值 |
| 2 | `evaluation_stage` | `ROTOR_STEP` / `BODY_AERO_STEP` | 见 §1 |
| 3 | `source_id` | `F1_MAIN_ROTOR_THRUST` / `F2_MAIN_ROTOR_REACTION` / `F3_TAIL_ROTOR_THRUST` / `F4_FUSELAGE_DRAG` | 审计编号 |
| 4 | `status` | `VALID` / `SKIPPED` / `REJECTED` | 见 §5 |
| 5 | `note` | 文本 | `SKIPPED`/`REJECTED` 的原因，如 `below_force_threshold` |
| 6–8 | `force_world_x/y/z` | N | 世界系力；`SKIPPED` 时为 0 |
| 9–11 | `torque_world_x/y/z` | N·m | 该源**独立施加**的纯力矩（目前只有 F2 非零） |
| 12–14 | `application_position_world_x/y/z` | m | 绝对作用点；`at_center_of_mass = true` 的源**记录的就是 COM 本身**（不是刚体原点） |
| 15–17 | `center_of_mass_world_x/y/z` | m | 绝对重心 |
| 18–20 | `lever_arm_world_x/y/z` | m | 作用点 − 重心 |
| 21–23 | `torque_from_force_x/y/z` | N·m | `lever × force` |
| 24 | `at_center_of_mass` | bool | 力是否施加在重心（F4 为 true，其余 false） |
| 25 | `is_valid` | bool | `status == VALID` 且数值有限 |
| 26 | `fcs_drag_torque_source_tick` | int | **D2**：产生本帧 FCS 所读 `aero_drag_torque_magnitude` 的物理帧；第一帧为 −1 |
| 27 | `f2_capture_tick` | int | **D2**：本帧 F2 的实际采集帧号（= 本帧 `physics_tick`）；未采集到 F2 时为 −1 |
| 28 | `drag_torque_consumed` | N·m | **D2**：FCS 在本帧 `_physics_process` 中实际消费的阻力矩值 |

> 26–28 每行都重复写，便于只用 `_rows.csv` 就能验证 D2，不必与 summary 联表。两列 tick 的关系是判据：`fcs_drag_torque_source_tick == f2_capture_tick - 1`（实测 299/299 对成立），且 `drag_torque_consumed(t) == F2(t−1).drag_torque`（实测 299/299 对，误差 0）。

### 3.2 源专属列（29–48）

| # | 列 | 单位 | 适用源 | 说明 |
|---|---|---|---|---|
| 29 | `rpm` | rpm | F1/F3 | 用该转速算出的推力 |
| 30 | `reference_rpm` | rpm | F1/F3 | 悬停参考转速 |
| 31 | `collective` | 0–1 | F1/F3 | **归一化推力分数，不是桨距角** |
| 32 | `rpm_factor` | — | F1/F3 | `(rpm / reference_rpm)²` |
| 33 | `base_lift` | N | F1/F3 | 诱导损失与 ETL 之前的推力 |
| 34 | `induced_loss` | N | F1/F3 | 轴向流造成的损失量 |
| 35 | `inflow_eff` | 0–1 | F1/F3 | 入流效率；MH-6 关闭入流模型，恒 1 |
| 36 | `etl_factor` | — | F1/F3 | 平移升力增益；尾旋翼恒 1 |
| 37–39 | `lift_dir_x/y/z` | 单位向量 | F1/F3 | 推力方向；主旋翼含桨盘倾斜 |
| 40 | `spin_direction` | ±1 | F1/F3 | 旋翼转向 |
| 41 | `drag_torque` | N·m | F1/F3 | 本帧刚算出的气动阻力矩（注意：FCS 消费的是它的**上一帧**值，见 D2） |
| 42 | `reaction_sign` | ±1 | F2 | `-spin_direction` |
| 43–45 | `up_dir_x/y/z` | 单位向量 | F2 | 反作用力矩轴 = 机体 +Y |
| 46 | `tail_eff` | 0–1 | F3 | 尾桨边流效率 |
| 47 | `air_speed` | m/s | F4 | 用于阻力的**空速**（已扣风） |
| 48 | `drag_coeff` | N·s²/m² | F4 | 运行时值 1.0（脚本默认 0.35 被场景覆盖） |

不适用的列为 0。

---

## 4. `_summary.csv`：每帧一行

| 列 | 说明 |
|---|---|
| `physics_tick` | 帧号 |
| `contribution_count` / `valid_count` / `skipped_count` / `rejected_count` | 本帧记录条数分布 |
| `missing_count` / `missing_sources` | 未出现任何记录的源（`F1|F4` 这种格式） |
| `force_sum_*` | **累加器**输出的合力 |
| `torque_sum_*` | **累加器**输出的总力矩（F2 纯力矩 + F1/F3 力臂 + F4 零） |
| `pure_torque_*` | 平铺求和：只把 `torque_world` 相加 |
| `torque_from_forces_*` | 平铺求和：只把 `lever × force` 相加 |
| `force_from_forces_*` | 平铺求和：只把 `force_world` 相加 |
| `accumulator_torque_error` | 累加器总力矩 − (`pure_torque + torque_from_forces`)，**一致性自检** |
| `center_of_mass_*` / `body_origin_*` | 本帧 COM 与刚体原点（世界） |
| `is_complete` | 四个源都出现过记录 |
| `fcs_drag_torque_source_tick` | **D2**：产生 FCS 所读阻力矩的物理帧 |
| `drag_torque_consumed` | **D2**：FCS 本帧消费的阻力矩值 |
| `f2_capture_tick` | **D2**：本帧 F2 的采集帧号 |
| `stage_order` | **D3**：本帧各源的实际采集顺序（实测值；因含逗号，文件里带引号写成 `"F2,F1,F3,F4"`） |
| `spin_vel_before_integrate` | **D3**：本帧旋翼积分开始前的角速度（= 上一帧投影结果） |
| `spin_vel_after_integrate` | **D3**：本帧积分结束后的角速度（F1 推力用的就是它） |
| `spin_vel_after_projection` | **D3**：传动 `project_velocities()` 改写后的角速度（下一帧从它开始） |
| `rpm_used_for_f1` / `rpm_used_for_f2` / `rpm_used_for_f3` | **D3**：三个力各自实际使用的转速 |

### 4.1 D3 的真实执行顺序（实测，不是推断）

`verify_timing_evidence.gd` 在 60 帧真实悬停里逐帧比对，得到唯一顺序：

```
FCS _physics_process 读上一帧 aero_drag_torque_magnitude      (D2)
  -> 旋翼 apply_custom_forces():
       spin_vel 积分 -> rotor_rpm 重写 -> F2 采集(用积分前 rpm 算出的阻力矩)
                                      -> F1/F3 采集(用积分后 rpm 算出的推力)
  -> transmission.project_velocities() 改写 spin_vel            (D3)
  -> 机身段: F4 采集 -> F5/F6 -> end_frame()
```

据此两条结论必须同时写清，缺一即错：
1. **F1/F3 用的是投影前的积分后转速**（`rpm_used_for_f1 == |spin_vel_after_integrate| * 9.5493`，60/60 帧，误差 0）；
2. **下一帧的积分才从投影后的转速开始**（`spin_vel_before_integrate(t) == spin_vel_after_projection(t−1)`，59/59 对，误差 0），投影的实际改写量实测最大 **0.5566 rad/s**。

早先审计/交付报告里“F1/F2 使用投影后的 RPM”的说法**是错的**，已按实测改正；生产代码未为此改动。

### 4.2 CSV 编码与字段转义

两份 CSV 都是 **RFC 4180** 格式，UTF-8，`\n` 行尾，文件开头有若干 `#` 注释行（审计记录，不是数据）。

字段转义规则（`MH6ForceShadowExporter.csv_field()`）：字段值包含 `,`、`"`、`\r` 或 `\n` 时，整个字段用双引号包起来，字段内部的双引号写成两个（`""`）。因此 `stage_order` 在文件里实际写作 `"F2,F1,F3,F4"`，是一个字段而不是四个。

这条规则是 **Phase 2B-02.2 补的**：在此之前 `_summary_line()` 直接 `",".join(parts)`，`stage_order` 里的三个逗号没有被转义，导致每行 43 个字段、表头 40 个，标准解析器把 `stage_order` 读成 `F2`，其后的 `spin_vel_*` / `rpm_used_*` 全部错位。**物理数值没有受影响的可能**（内存里的帧数据不含字符串），但交付文件不可被标准工具读取。

当前字段数：`_rows.csv` 表头 **48** 列，`_summary.csv` 表头 **40** 列，每个数据行的字段数与表头严格相等。验证手段有三层：`verify_csv_format.gd`（23/23，自带严格 RFC 4180 解析器）、.NET `Microsoft.VisualBasic.FileIO.TextFieldParser`（标准解析器，三份 summary 240/240/300 行、每行 40 字段，`stage_order` 完整读回）、以及 `ConvertFrom-Csv`。

`force_sum` / `torque_sum` 是 **F1–F4 子系统的和**，不是整机受力：不含 F5a/b/c 稳定器、F6 陀螺、重力、碰撞。把它当“物理总力”会得出错误结论。

---

## 5. 失效与空值约定

| 情况 | 表现 | 为什么这样设计 |
|---|---|---|
| 力低于阈值（主/尾旋翼 `|final_lift| <= 1.0 N`） | 写一行 `SKIPPED` + `note=below_force_threshold`，`force=0`，`application_position_world = COM`，`is_valid=false` | 否则“力为 0”与“根本没跑到这里”无法区分 |
| 速度低于 0.2 m/s（F4） | `SKIPPED` + `below_speed_threshold` | 同上 |
| 同一源在一帧里被记录两次 | 第二条写 `REJECTED`，计入 `rejected_count` | D1 证据：反作用力矩只能记一次 |
| CSV 打开/写入失败 | `exporter.last_error` 记录，记录器继续跑；**绝不抛进飞行链** | 日志问题不得影响物理 |
| 浮点为 NaN/Inf | 写 `nan` | 便于事后 grep |

已知限制：`SKIPPED` 行的 `lever_arm` 恒为 0（因为作用点按契约取 COM），**不要**用它算几何；需要几何时用同帧 `VALID` 行的 `application_position_world`。

同理，`SKIPPED` 行没有源专属数值（`mark_skipped()` 不写 aux），因此如果某一帧某个源被跳过，对应的摘要列 `rpm_used_for_fN` 就是 `0`。三份 CSV 里只有 hover 的第 1 帧（`physics_tick=243`）出现这种情况：尾桨推力低于 `1 N` 阈值被记为 `SKIPPED`，所以 `rpm_used_for_f3 = 0`，而同帧 `rpm_used_for_f1 = 464.1511`、`rpm_used_for_f2 = 470.0` 正常。统计时应把 `0` 当作"该源本帧无数据"，不要当成真实转速。

---

## 6. 三个工况的参数与规模

| 文件 | 工况 | 输入 | 帧数 | 数据行 |
|---|---|---|---|---|
| `mh6_force_shadow_hover_*` | 稳定悬停 | 无 | 240 | 960 / 240 |
| `mh6_force_shadow_attitude_*` | 俯仰 + 滚转 | `pitch_fwd` 90–120，`roll_right` 160–200 | 240 | 960 / 240 |
| `mh6_force_shadow_forward_*` | 稳定前飞 | `pitch_fwd` 90–300 | 300 | 1200 / 300 |

三份工况共用同一场景、同一初始位置 `(10.56204, 400.0, 16.764647)`、同一初始姿态、同一 60 Hz 物理频率、同样的发动机启动方式（`request_start()` + `RUNNING` + 预旋到 `reference_hover_rpm`）。输入按秒定义、按 `PXS_PER_SECOND / fps` 换算，与 Golden 基线同一口径。
