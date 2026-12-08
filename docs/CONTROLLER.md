# orbitx-controller 设计文档

航天器控制策略 crate 的权威设计文档。crate 模块地图见 [`../crates/orbitx-controller/README.md`](../crates/orbitx-controller/README.md)；产品闭环顶层架构见 [`ARCHITECTURE.md`](ARCHITECTURE.md)；排期见 [`ROADMAP.md`](ROADMAP.md) P4.1。

**图编排（主节点 / 飞控·分离口 / 条件·延时 / 激活驱动）**权威见 [`WORKFLOW.md`](WORKFLOW.md)；排期 [`ROADMAP_WORKFLOW.md`](ROADMAP_WORKFLOW.md)。本文仍描述 Base / Target / 现行线性 WorkFlow 骨架。

## 目标与边界

落地四档控制（a/b/c/d）与类层次（Base / Target / WorkFlow）。Controller 只负责控制逻辑：写执行器、解析工作流、驱动目标导向算法。真正响应控制在 `orbitx-vessel`；controller 不重写物理、不重写查询、不存遥测副本。

依赖单向：`orbitx-controller → orbitx-vessel`（+ `orbitx-math`、`serde`、`toml`），不反向依赖 Runtime。cli 不动（`orbitx-cli` 暂留旧 `control.rs`，P4.3 切 Zenoh 时退役）。

**栅格翼展收：** `deploy` / `deploy_rate` 已在火箭气动路径限速（见 [`AERO.md`](AERO.md)）；由 Controller 改写 `deploy_target`（起飞收翼 / 再入展翼）**本轮不做**，排期见 [`ROADMAP_AERO.md`](ROADMAP_AERO.md)。

## 分层

```text
BaseController（vessel 唯一全功能门面：读遥测 + 写执行器，持 &mut Assembly + &caps）
  ▲
  │ 只经 base 读 + 写
  ├── TargetController（模式 b，控制算法，不 own caps，只 own 算法状态）
  │     ▲
  │     │ 按阶段条件设目标配置
  │     ├── TargetWorkFlow（模式 c，own 1 TargetController + 主 caps）
  │
  └── SuperWorkFlow（模式 d，own 子控制器舰队 + 各 body caps，编排 + 分离派生，入轨自动驾驶）

模式 a：客户端实时轴/开关 → BaseController 直接调方法（不经 Controller trait）
```

`TargetController` / `WorkFlow` 都不直接碰 `Assembly`，必经 `BaseController`。

## BaseController：vessel 唯一全功能门面

唯一直接操作 `Assembly` 的单元——**既读遥测也写执行器**。持有 `&mut Assembly + &caps`，读方法取 `&self`、写方法取 `&mut self`，分离的方法调用无借用冲突。

```rust
pub struct BaseController<'a> { asm: &'a mut Assembly, caps: &'a ControlCapability }

impl<'a> BaseController<'a> {
    // 读遥测（委托 Assembly 的 telemetry trait impl；Base 是控制器侧唯一出口）
    fn attitude_errors(&self) -> (f64, f64);
    fn pitch_yaw_angles(&self) -> (f64, f64);
    fn tip_angle(&self) -> f64;
    fn roll_angle(&self) -> f64;
    fn omega(&self) -> Vec3;
    fn velocity(&self) -> Vec3;
    fn position(&self) -> Vec3;
    fn speed(&self) -> f64;
    fn total_mass(&self) -> f64;
    fn fuel_mass(&self) -> f64; // 罐池总和 API（非标量字段）
    fn fuel_percent(&self) -> f64;
    fn lit_thrusting_indices(&self) -> impl Iterator<Item = usize> + '_;
    fn primary_thrust_sum(&self) -> f64;

    // 写执行器
    fn set_throttle(&mut self, policy: ThrottlePolicy, level: f64);
    fn apply_tvc(&mut self, group_id: &str, pitch_target: f64, yaw_target: f64, dt: f64);
    fn apply_tvc_stack(&mut self, pitch_target: f64, yaw_target: f64, dt: f64);
    fn set_rcs(&mut self, group_id: &str, axis: RotAxis, level: f64);
    fn separate(&mut self, point_id: &str) -> Vec<usize>;  // 透传 undock 的 detached 下标
    fn should_auto_separate(&self) -> bool;

    fn caps(&self) -> &ControlCapability;
}
```

**`apply_tvc_stack`（2026-10-29 新增，TargetController 主路径）**：TVC 控制当前级 +
侧挂的**全部引擎**——范围 = `ThrustReadout::lit_thrusting_indices()`（active ∪ 侧挂叶，
全部主推在册，固定与矢量皆在册），其中 `max_gimbal>0` 者执行 slew（固定引擎在册
但不偏转）。旧 `tvc_groups.first()` 口径恒命中会话启动首组（S1），分离后舵写进已
分离船 → 新主级无 TVC（yaw 不收敛/喷管无动画实锤）。workflow 显式组指定走原
`apply_tvc(group_id, ...)` 不变。回归：`tvc::tests::tvc_stack_covers_active_and_strap_on`、
`tvc_stack_follows_active_after_separation`、`session::tests::focus_thrust_dir_tracks_gimbal_after_separation`。

模式 a：客户端实时轴/开关 → 直接调 `BaseController` 方法（不经 `Controller` trait）。

## 四档

| 模式 | 客户端下发 | Orbitx 侧 |
|------|------------|-----------|
| **a** | 实时轴/开关 | **BaseController** → 控制 API（直接调方法） |
| **b** | 飞行目标（方向、节流目标、分离等） | **TargetController**（控制算法；经 BaseController 读+写；类现 cli） |
| **c** | 简易目标导向工作流 | **TargetWorkFlow** → TargetController（图编排见 [`WORKFLOW.md`](WORKFLOW.md)；现行线性 phases 为过渡） |
| **d** | 复杂自动控制工作流 | **SuperWorkFlow** → BaseController（图编排见 [`WORKFLOW.md`](WORKFLOW.md)；现行线性 steps 为过渡） |

## 类层次与 trait

```rust
// 叶控制器统一 tick 入口（TargetController 等）。BaseController 不 impl。
pub trait Controller {
    fn tick(&mut self, base: &mut BaseController, dt: f64);
}

// 顶层编排，tick 取 &mut Assembly 以便为多 body 构造 BaseController。
pub trait WorkFlow {
    fn tick(&mut self, asm: &mut Assembly, dt: f64);
    fn is_done(&self) -> bool;
}
```

- **BaseController**：vessel 唯一全功能门面，不 impl `Controller`（模式 a 由外部直接调方法）。
- **TargetController**：目标导向控制算法，只经 `BaseController` 改执行器。**不 own caps**，只 own 算法状态（`TargetMode`、重力转向进度等）。
- **TargetWorkFlow**：own 1 个 `TargetController`（主 body）+ 主 body caps；tick 按阶段条件设目标配置，构造主 body `BaseController` 调 `target.tick`。
- **SuperWorkFlow**：own 子控制器舰队（各 body caps + 子 `TargetController` / 直接 `BaseController`）+ toml 编排状态；tick 按编排为每 body 构造 `BaseController`、经 base 读遥测/姿态、精确命令各部件；分离时按编排重建 caps + 派生子控制器。

## TargetController（模式 b）

目标导向控制器——用户期望航天器朝哪飞、推力多大（即现 cli 控制能力）。内部根据目标 + 当前姿态/状态 + 部分遥测，经 `BaseController` 控制本步怎么飞。`TargetMode` 枚举：

- `VerticalHold { throttle }` → apply_tvc(0, 0)
- `PitchTo { pitch, yaw, roll, throttle }` → apply_tvc(pitch, yaw)；`roll` 仅作目标记录（RCS 关或无组时为遥测值，见下「RCS 参与」）
- `ProgradeHold { throttle }` → 由速度方向反解 pitch/yaw 目标
- `RetrogradeHold { throttle }` → 反向
- `NoseTo { azimuth, elevation, roll, throttle }` → 罗盘机头指向（场景手动控制新语义）：`azimuth` 方位角 0=北顺时针 [rad]（随星球自转每 tick 重投影当地罗盘架 east=unit(−z,0,x) / north=cross(east,up)）、`elevation` 仰角 [rad]（+90°=天顶、−90°=天底；精确 ±90° 方位不适定，塌缩就近极竖直）。每 tick 经 `nose_dir_from_az_el` 构造当地惯性系期望方向 d̂，再经 `nose_target_angles_body`（**体架相位对齐**解析逆：目标体架机头=d̂、bz* 取当前体 +Z 的垂直 d̂ 分量保持滚转相位）反解 (pitch, yaw) 喂 `apply_tvc`；派生 d̂ 经 `nose_cmd()` 上行切片（顶层 `nose_target`，惯性系单位向量）。`roll` 仅为目标记录（TVC 无滚转执行机构）。**滚转对齐（2026-11-09 修复）**：目标读数随当前滚转共轭旋转，保证「机头 = d̂ ⇔ PD 误差 = 0」对任意滚转——旧实现用 `nose_target_angles`（固定罗盘架参考）与体架读数相减，滚转 ψ 直接漏进稳态误差（黑匣子 rocket_8562 实测：滚转 ~104° 时机头锁死在罗盘方位差 −70°/俯仰差 −53° 的伪平衡点，PD 读零不再纠偏）。固定罗盘架版 `nose_target_angles` 保留给 HUD 目标显示与罗盘几何测试，控制路径禁用。拓扑限制（与 `PitchTo`/`RetrogradeHold` 同类）：d̂ ≈ −机头（180° 反指）时相位保持构造只能表达部分误差，闭环大翻转不收敛。
- `GravityTurn { throttle, kick_pitch, kick_yaw, kick_rate, min_alt, min_speed }` → 标准重力转向。质心高度低于 `min_alt` 或地面速度低于 `min_speed` 时保竖直，播种量不累计。过门槛后按 `kick_rate` 把姿态指令沿 `(kick_pitch, kick_yaw)` 爬升，播种段用原来的 `apply_tvc` 跟随该爬升指令。机头接近播种角且地速在播种方向上的倾角为正（水平地速在该方向的投影对垂直地速的 `atan2`，同侧为正）时结束播种，其后仍用 `apply_tvc` 让推力∥地面速度（无风时即空速，α≈0），直到箭体接近水平；工作流若仍停在该阶段则继续跟地速。倾角不必达到播种角的大小。默认 `kick_pitch` 0、`kick_yaw` 约 +5°（默认赤道台上朝当地向东）、`kick_rate` 0.05 rad/s、`min_alt` 500 m、`min_speed` 50 m/s。

`TargetController` 不 own caps（caps 由 Runtime/WorkFlow 拥有，避免 tick 时 `&mut self` 与 `base.caps()` 借用冲突），只 own 算法状态。caps 变化由拥有者换，`TargetController` 经 `base` 观察新 caps，算法状态保留。

### RCS 参与（TargetController，Godot R 键开关）——反指大角机动（2026-12-08）

**反指大角翻转机动**：机头-目标夹角 > 150°（`nose_dir_error` 反指邻域病态——误差方向随滚转 1:1 旋转 + 逐轴 clamp 方向塌缩 = 持续摆动，2026-12-08 真机载荷级实锤：目标/机头夹角 178° 时环路永不收敛）进入**单通道梯形剖面翻转**：速率 `min(RCS_FLIP_W_MAX=0.3 rad/s, K·angle_remaining)`——远段恒速 0.3（plant 横向 α 支撑，178° ~15 s）、近段比例减速（<5° 退出时残速 ≈ K×5° 与常规环匹配 = **无过冲回摆**）；通道 = 世界系最小旋转轴 `cross(nose, d̂)`（≈180° 退化回退 d̂ 垂直分量 → 再退化体 +X，同 π 分支约定）的**体架分量最大通道**，**其余两通道速率制动**（wd=0）；退出 < 5° 交回常规级联。单轴旋转 = 主轴旋转（对称惯量欧拉耦合为零）+ 制动轴阻尼 = 稳定；世界系轴 + 体架单通道 = 无漂移互相喂送（多通道跟踪世界轴实测离轴翻滚，已弃）。

**左手运动学 Sense 修正（同日，三重机器实证）**：RCS 兜底 need 的 ep/ey（`nose_dir_error` 右手分解约定）相对实际左手旋转 Sense **反号**——实证：①翻转 ω.x>0 使夹角 180→4.9 收敛 ②退出后按旧符号 ω.x<0 发散（pitch_now −4.9→−34）③线性化 d(pitch)/dt=−ω.x。dir 路径取 **(−ep,−ey)**（与 TVC `apply_tvc_stack_dir` 同款——旧注「只服务万向节符号」系误诊，实为运动学 Sense 修正，TVC/GD 两路径同需）；roll 同修（机器验证 d(roll_angle)/dt=−ω.y ⇒ 闭合需 ω.y=−K·err）。None 路径（PitchTo CLI）的 −(pitch_t−p_cur) 已是修正后符号（保持）。滚转误差**连续化锁存**（roll_err_cont）：wrap(±180) 边界符号歧义防抖——本帧连续误差 = 上帧连续误差 + wrap(本帧原始差)，翻转后滚转读数恰落 ±180 的长路径续航不换向。

### RCS 参与（TargetController，Godot R 键开关）

`TargetController.set_rcs_enabled(bool)`（`InputCmd::SetRcsEnabled`）控制叠加的 RCS 姿态通道。**2026-12-07 语义定稿（级联位置→速率环 + 比例电平 + TVC 主仲裁，重写三轮收敛史：纯角度 bang-bang 死极限环 → 相平面+手工符号正反馈发散（实测 ROL +412/−285°/s）→ 现版运行端符号自校准）**：

- **仲裁（TVC 主，RCS 专滚转 + 兜底）**：`tvc::stack_has_authority`（lit 集内存在 `max_gimbal>0` 且推力>0 引擎，与 TVC 执行链同口径）为真 → pitch/yaw 两轴归 TVC，RCS 仅驱动滚转（Yaw 通道 = 绕体 +Y，TVC 无滚转执行机构）；TVC 不可用（熄火/无矢量/无组）→ RCS 三轴兜底。
- **级联环**：need = 体轴剩余旋转分量（pitch/yaw 取 `nose_dir_error` 原值 / roll 取 ±π wrap 差）；`ω_des = clamp(K·need, ±W_MAX)`（K=0.8 /s、W_MAX=0.15 rad/s ≈8.6°/s）；速率死区 0.01 rad/s；**比例电平** `level = t_sign(axis)·clamp(w_err/W_SAT, ±1)`（W_SAT=0.25 rad/s）——替换旧 ±1 满档 bang-bang（死区边缘全档脉冲互咬 = 抖振根源）。
- **符号自校准**：`t_sign = killrot::axis_pos_level_torque_sign(gv, axis)` 按组所属体实测组净力矩投影符号（Pitch→X、Yaw→Y、Bank→Z，通道名=力矩轴口径），声明布局变化零重推导。注意 **2026-12-07 RCS 喷口装载 z 翻转**（`add_declared_rcs` 边界，dock 同待遇）：组物理力矩符号相对声明系翻转，由自校准吸收；slice 回显符号相应镜像（03 §2.2 已按翻转后机器定值重冻结）。
- **开关关或无组时三轴全 0**——每 tick 显式清零（旧版 skip 会让末次电平锁存喷口持续点火，已修）。
- 手动 RCS **无平移（lin）通道**：协议无 lin 命令、键位未绑（Orbiter 数值键盘平移无对应物；物理层 6 lin 组完备但无消费者）。

### 发射门禁（预发射 hold，Godot「发射」按钮/空格）

`RuntimeService` 持 `gate_open` / `gate_stepped_once` 双标志（纯函数 `gate_allows`）：ClientStep 驱动下 **Launch 前只放行首步**——出初始切片后步进被丢弃（切片 `stepping=false` 回显，客户端据此停发 Step）；`SessionCmd::Launch` 置 `gate_open=true` 开始正常步进（切片回 `stepping=true`）；`Reset` 重置回预发射态。客户端在 `launch()` 时本地乐观置位（切片回显依赖「先有 Step 发出去」，只等回显会鸡生蛋死锁）。self-paced（cli）不受 gate 影响。

## 能力契约 ControlCapability

controller 能控制什么，由航天器抽象决定，不靠 introspect vessel 字段。契约类型在 controller crate（消费者拥有契约），数据由 `for_primary` / `for_detached` 从 `Assembly` 投影（vessel 是物理真相源），按需构建。controller 按稳定 group id 命令执行器，不硬编码索引。

```rust
pub enum BodyRef { Primary, Detached(usize) }  // 可控体标识

pub struct ControlCapability {
    pub body: BodyRef,
    pub throttle_groups: Vec<ThrottleGroup>,
    pub tvc_groups: Vec<TvcGroup>,
    pub dock_ports: Vec<DockPortRef>,
    pub rcs_groups: Vec<RcsGroupRef>,
    pub separation_points: Vec<SeparationPoint>,
}

impl ControlCapability {
    pub fn for_primary(asm: &Assembly) -> Self;       // 主组合体执行器
    pub fn for_detached(asm: &Assembly, idx: usize) -> Self;  // 某分离船执行器
}
```

- **生命周期**：按需（事件驱动）重建——会话开始建主 caps，分离/对接事件点重建。稳态 tick 不重建、不指纹轮询。
- **归属**：手动模式 → Runtime own；WorkFlow 模式 → WorkFlow own。**控制器不 own caps**；caps 由拥有者换，控制器经 `base` 观察新 caps，算法状态保留。无 `update_caps` 方法。
- **BodyRef**：`Primary` / `Detached(usize)`，标识控制器绑定的可控体；分离出的独立体可按场景派生自己的控制器。

## Runtime 顶层 Control enum（P4.2 接线）

Runtime 持单一顶层枚举约定控制器类型，二选一闭集：

```rust
pub enum Control {
    Controller(Map<BodyRef, Box<dyn Controller>>),  // 手动模式：多控制器按 BodyRef 索引 + 焦点
    WorkFlow(Box<dyn WorkFlow>),                    // WorkFlow 模式：单一编排
}
```

- **手动模式（`Controller` 变体）**：Runtime 持 `Control::Controller(map)` + 焦点 `BodyRef`；输入路由到焦点控制器。caps 由 Runtime 并行持有（`Map<BodyRef, ControlCapability>`，事件驱动重建、不每 tick）；tick 时为焦点 body 构造 `BaseController { asm, caps }` 调 `controller.tick`。分离时 Runtime 重建主 caps（`for_primary`）+ 按场景 `ControllerAssignment` 为新 detached vessel 派生子控制器（`for_detached`）并入 map。
- **WorkFlow 模式（`WorkFlow` 变体）**：Runtime 持 `Control::WorkFlow(box)` 一个；WorkFlow 内部 own 子控制器 + 各 body caps，分离时 WorkFlow 自己重建 caps + 派生子控制器。Runtime 不直接持子控制器。
- 叶控制器（`Box<dyn Controller>`）与 workflow（`Box<dyn WorkFlow>`）仍用 trait 对象；`Control` 枚举只在顶层把两模式收敛为闭集，穷尽 match、无顶层 vtable 间接。
- **归属**：`Control` 定义在 controller crate（紧邻 `factory`，`build_control` 返回 `Control`）；Runtime 持有并驱动。

## 遥测上行（不经 Controller）

显示遥测/姿态由 Runtime **直接经 `orbitx_vessel::telemetry` 读 `Assembly`** → 切片 → zenoh → 客户端。Controller/WorkFlow 不在这条路径上。

`telemetry` trait（在 `orbitx-vessel::telemetry`，纯读、无 mutation、无 copy）两个消费者：
- `BaseController`（控制环读，经 base 方法暴露给控制器）
- Runtime（显示切片读，直读 Assembly）

两者都直读 `Assembly`，不经彼此。

### 控制面回显（`throttle_cmd` / 姿态目标）

与显示遥测不同：**「最近下发了什么指令」属于控制状态，只有执行器自己知道**，故经
`WorkFlow::throttle_cmd()` / `attitude_targets_opt()` 上行，Runtime 汇入切片。

`throttle_cmd` 口径（2026-11-21 定形）：

- **语义** = 最近一次下发给执行器的油门指令（0..1），**引导与直驱共用同一锁存位**，按执行
  序最后写入者胜出（= 真实执行器的写入序）。
- **锁存而非每拍重算**：`BaseController` 写入 vessel 的油门无自动衰减，条件转假后执行器仍推；
  每拍清零会让 HUD 在「引擎仍在推」时报 0。
- **归零点**：`shutdown_controls = true` 的停机锁存后、级间分离后、`reset_state`。注意
  「Halt 但 `shutdown_controls = false`」**不清零**——控制没关、引擎仍推，回显应保持。
- **与 `attitude_targets_opt()` 口径解耦**：后者报「本拍是否有引导目标」（纯直驱程序 = 无目标），
  前者报「最近指令」。二者不同源，读一个不能推另一个。

> `GraphWorkFlow` 是该口径的权威实现（竞赛产品路径唯一执行器）。`GraphWorkFlow` 与线性
> `TargetWorkFlow` / `SuperWorkFlow` 的双实现收敛属独立议题，见
> [`ROADMAP_WORKFLOW.md`](ROADMAP_WORKFLOW.md)。

## tick 顺序（Runtime 编排；摘要）

完整冻结帧序见 [`RUNTIME.md`](RUNTIME.md)。摘要：

1. 可选飞行 UserInput（仅 `Control::Controller`；帧初）
2. Controller / WorkFlow tick（读 pre-step、写执行器；@ T0）
3. 环境（求 `GravBody` + 推进天体；P4.2 经 `PlanetarySystem`）
4. `Assembly::step`
5. Runtime 读 **post-step** telemetry → 切片

渲染显示步进后数据。会话暂停/倍速等**不**经 Controller/WorkFlow。

**payload_satbus 扩展（R-7/R-8，2026-12-04）**：RCS 直驱写轴注册表与 KillRot tick
挂接遵守冻结顺序——控制 tick → `GraphWorkFlow::take_rcs_written()` → killrot tick
（控制 tick 之后、结构判定之前；单测 WB-4 固化，详见下节）。

## KillRot 消旋（payload_satbus R-8；v4 量纲闭合离散律）

**新模块**：`crates/orbitx-controller/src/killrot/`（INS-OC）。载荷激活序列开启
RCS 后自动消旋；退出阈值 `|ω| < 1e-5 rad/s`（`killrot::EXIT_OMEGA_RAD_S`）。

**控制律（实现权威 = 需求 R-8 v4；公式出处 = 经典刚体动力学，Goldstein
《Classical Mechanics》第 5 章）**：

```text
主轴系（I = diag(I_x, I_y, I_z) 绝对惯量 kg·m²（Vessel::inertia_about_com）；
ω 体体系 rad/s；dt = 物理步长）：
  τ_i = I_i·ω_i/dt + (I_k − I_j)·ω_j·ω_k        （(i,j,k) 为循环序）
  level_i = clamp(τ_i / τ_max_i, −1, +1)
  τ_max_i（MaxAngularMoment）= 旋转组推力和 × 力臂
                              = (max_thrust/2) × size（add_default_rcs 布局）
写 6 旋转组（经 set_attitude_rot）；|ω| < 1e-5 → 释放 6 组、armed → idle。
```

**量纲闭合（机器证明级，WB-2）**：两项同为 N·m 方可相加；任取 ω/I/dt 按律写
level 经真实执行器一步后 ω′ ≈ 0（±1e-12 相对容差）。律的 `τ_i` 语义 = 一步归零
所需动力学力矩的取反（τ_i = −T_req_i，三轴循环序逐轴成立）；level 映射的执行器
力矩方向符号由布局实测（`axis_pos_level_torque_sign` 读正组首喷口 r×F 主导轴），
不硬编码组语义。

**orbiter 字面公式量纲不一致结论（仅行为参照，禁照抄）**：orbiter
`Vessel.cpp:3890-3917`（KillRot navmode）第一项 `−ω·I·SimDT` 为**角动量量纲**
（kg·m²/s × s），第二项 `(I_k−I_j)·ω_j·ω_k` 为**力矩量纲**（N·m），直接相加不
闭合——第一项实际贡献 ∝ SimDT、数值上可忽略，行为退化为「主要补偿陀螺耦合项」
的近似 bang-bang。单测 `wb2_orbiter_literal_formula_fails_same_harness` 以同一
断言架固化「字面公式无法一步归零」的机器证明。orbiter 的组选择逻辑
（arot>0 → 正组）与 `set_attitude_rot` 正负组映射逐轴等价，此行为参照成立。

**触发与优先级（冻结）**：
1. **臂控**：`rcs_enabled == true` 且 vessel 存在 RCS 旋转组且未被销毁
   （per-vessel：!detached && !crashed && !destroyed）；
2. **TargetController 引导中不介入**：`attitude_targets_opt().is_some()` 同源判定，
   由宿主折算进臂控使能（runtime 传 `rcs_enabled && !guided`）→ 本拍整体 no-op
   （armed 挂起、不写不清——接管拍引导/手控同拍已写入的电平不被本模块清除，
   bang-bang 优先防打架）；
3. **直驱轴不覆盖**：`GraphWorkFlow::take_rcs_written()` 登记的本拍
   `(vessel_index, axis)` 命中轴跳过，其余轴照写；
4. **燃料耗尽**：RCS 无燃料无推力 → level 写入无效、模式保持 armed、无崩溃无
   错误刷屏（FM-7，声明性；`wb4_fuel_exhausted_armed_suspended` 固化）。

**臂控为电平触发**：`rcs_enabled == true` 自动启用，无需显式 arm（宿主
`SimBundle.killrot: KillRotState` 持跨步状态，Default = Idle）；退出后阈值附近
无写入抖动——收敛拍释放 6 组回 Idle，后续 tick 立即再判收敛、零写入
（`wb3_exit_does_not_rearm` 固化）。失能（调用方传 false）= 挂起不释放，
接管拍电平主权交引导/手控。API = 自由函数
`killrot::tick(&mut Assembly, &mut KillRotState, rcs_enabled, &[(usize, RotAxis)], dt)`
（INS-OR 已落挂接调用的对齐形态）。

**RCS 真值通道扩展注记（super 类图扩口，冻结）**：`apply_input` WorkFlow 臂增加
`InputCmd::SetRcsEnabled` 处理（WorkFlow 控制态存 `rcs_enabled` 标志 +
`rcs_state()` 回读，缺省 false 零回归）——属 orbitx-runtime 接线（INS-OR）；本
crate 侧配套 = `WorkFlow` trait 直驱写轴注册表 / 激活事件取走 / 分离后 caps
重建通知三默认方法（`take_rcs_written` / `take_activated_events` /
`after_separation`，OC↔OR 冻结接口；`GraphWorkFlow` 覆写，线性工作流缺省空）
与 KillRot tick 入口。

## 热路径性能

稳态每 tick 零堆分配：
- `ControlCapability` 不每 tick 重建（仅分离/对接事件点）。
- 遥测 index-set 方法返回惰性迭代器（借 Assembly 现有数据，无 mutation、无 copy）。
- 姿态/运动学/质量方法返回 `f64` / `(f64,f64)` / `Vec3`（Copy）。
- TVC / set_throttle 循环纯算术。
- group id lookup 在 ≤5 个 group 上线性扫描。

## WorkFlow TOML（模式 c/d，Godot 编辑）

TargetWorkFlow（模式 c）按阶段（`[[phases]]`）序列化目标 + transition；SuperWorkFlow（模式 d）按步骤（`[[steps]]`）编排 throttle/tvc/wait/separate 等。schema 与示例见 [`CONFIG_TOML.md`](CONFIG_TOML.md) 控制段（P4.1 阶段 B 落地）。

## 不做（P4.1 范围外）

- 不改 `orbitx-cli` 接线（P4.3 切 Zenoh 时退役）
- 不建 `orbitx-runtime` / 舰队驱动循环（P4.2）
- 不接 Zenoh / protobuf / SHM（P4.3 / P4.5）
- 不做 config 侧 `ControlCapabilityDesc` 命名/覆写（P4.1 用自动派生 id）
- 不动 demo-* / flight / launch / UserVessel
- 不做高程 / 接触入环（P5）
