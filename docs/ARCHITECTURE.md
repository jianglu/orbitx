# orbitx 产品架构（Runtime / Controller / 接触）

积木层（`math` / `dynamics` / `ephemeris` / `vessel`）按 Orbiter **技术参考**移植；本文件描述 **SimRocket 产品闭环** 的目标分层。完成度与排期见 [`ROADMAP.md`](ROADMAP.md)；crate 约束见 [`../AGENTS.md`](../AGENTS.md)；工作区 IPC 边界见根 [`AGENTS.md`](../../AGENTS.md)。

原 ROADMAP 的 P0–P2 是数值移植进度表；**不完整覆盖**本文件所述 Runtime / Godot 集成。二者互补，不以「P1 标 ✅」代替本架构已落地。

---

## 目标数据流

```text
Godot (sim-rocket)          orbitx 进程
  展示 / 会话控制              orbitx-runtime（主程序：通信 + Runtime，无 GUI）
       │                              │
       │         zenoh                │
       │   (+ protobuf / SHM)         ▼
       └──────────────────────►   Runtime 编排
  orbitx-cli ─────────────────►       │
    (同样经 zenoh)                     ├─► Controller（四档之一）
                                      ├─► Environment（`orbitx-environment`，`scenario_xxx.toml`）
                                      └─► Assembly（积木）
```

- **CLI 与 Godot 同为同机 Zenoh 客户端**：`cli | Godot → 本机 zenoh/SHM → orbitx-runtime`。不直连 Controller；飞行 input 经 Runtime 转交（仅手动 `Control::Controller`）。**当前版本不支持跨设备。**
- **切片**：`orbitx-runtime → （zenoh）→ cli / Godot`。P4.2 先冻结进程内 `Slice`；传输在 P4.3+。
- **P4 编号即实施顺序**（见 ROADMAP）：
  - **P4.1** `orbitx-controller`（不改 cli）✅
  - **P4.2** `orbitx-runtime`（不改 cli；**无** Zenoh；环境暂用 `dynamics::PlanetarySystem`）
  - **P4.3** 本机 Zenoh + SHM + cli 客户端（禁跨设备）
  - **P4.4** `orbitx-environment`（环境状态从 dynamics 迁出）✅
  - **P4.5** Godot 会话 / bridge ✅（`OrbitxSessionBridge`：spawn + 本机 Zenoh + 预计算/插值消费）
- **遗留**：`orbitx-flight` / `orbitx-launch`（kiss3d）暂搁。
- **`demo-*`**：不强制本阶段改走 Zenoh。`demo-landing` 触点仍外挂（P5）。
- **`orbitx-app` / `UserVessel`**：本地 GUI 旁路，废除另排；`orbitx-app` **不是**产品仿真主进程。

根 AGENTS：`sim-rocket/rust ↔ zenoh ↔ orbitx-runtime`；CLI 同通道形态。

---

## Runtime（物理步进总运行时）

**权威设计文档**：[`RUNTIME.md`](RUNTIME.md)（双服务 / 双 tokio / 时钟 / tick / Log·Recorder 架构）。黑匣子**格式**：[`FLIGHT_RECORDER.md`](FLIGHT_RECORDER.md)。

| 职责 | 说明 |
|------|------|
| 时钟 | **固定 `sim_dt`（不随 warp 变）**；跨倍率可复现；`Instant` 仅 SelfPaced 节拍 |
| 编排 | 可选飞行 Input → Control → 环境 → `Assembly::step` → 切片 |
| I/O | **P4.2** flume + Comms **stub**；**P4.3** Comms=**本机 Zenoh + SHM**（专用 Comms tokio；**不支持跨设备**） |
| 节奏 | Godot默认 ClientStep；cli/无头 SelfPaced。**Runtime=`std::thread`**；**Comms tokio ⊥ IO tokio**（Log/Recorder），见 [`RUNTIME.md`](RUNTIME.md) |
| 观测 | tracing（non_blocking）+ FlightRecorder（不丢帧；格式见专文） |
| 启动 | `clap` argv，分**进程级**（`--drive` / `--sim-dt` / `--log-dir` / `--recorder-*` / `--zenoh-endpoint` / `--ephemeris-data` / `--surface-*`）与**会话级**（`--rocket` / `--scenario` / `--launchpad` / `--control` / `--workflow`）；会话级 Eager 全量（cli）或**空载启动经 zenoh `Configure` 下发**（Godot bridge，见 [`RUNTIME.md`](RUNTIME.md)「空载启动与 Configure」） |

**不是**：力模型/积分公式；GNC。环境状态在 `orbitx-environment`。

**进程形态**：产品主程序 **`orbitx-runtime`**（无 GUI；**产品契约不依赖 GPU**——动力学/接触/地表采样均为 CPU）。cli/Godot 以 argv/`spawn` 拉起后经 Zenoh **客户端**接入。**`orbitx-app`** 保留作本地 wgpu/egui 可视化（可用 GPU，**非**产品主路径，勿把渲染依赖并进 runtime）。

---

## Controller（`orbitx-controller`）

在 Runtime 进程内、环境与船积分 **前**（T0）写执行器。不管时钟、不对客户端发切片、不管会话暂停/倍速。P4.1 已完成；经 Runtime 调用。

**权威设计文档**：[`CONTROLLER.md`](CONTROLLER.md)。完整帧序以 [`RUNTIME.md`](RUNTIME.md) 为准。

要点速览：
- **BaseController** 是 vessel 唯一全功能门面；`TargetController` / `WorkFlow` 必经它。
- 四档 a–d；顶层 `Control::Controller` | `Control::WorkFlow`。
- 飞行 UserInput 仅手动模式；WorkFlow 自拟飞控。
- 显示遥测由 Runtime 直读 telemetry，不经 Controller。

---

## 环境（演进）

| 阶段 | 宿主 |
|------|------|
| P4.2 | `orbitx-dynamics::PlanetarySystem`（过渡；dynamics 本为算法库） |
| P4.4 | **`orbitx-environment`**：按 `scenario_xxx.toml` 步进；dynamics 纯算法 ✅ |
| vessel | 不 own 环境；消费 `GravBody` / 大气 |

---

## 接触与碰撞

| 类型 | 权威 | 说明 |
|------|------|------|
| 星球地表 | **`orbitx-runtime`** | 与 Godot **共用** [`SURFACE_DATASET.md`](SURFACE_DATASET.md)；调度/注入见 [`SURFACE_RUNTIME.md`](SURFACE_RUNTIME.md)；**CPU** 稀疏采样；力进本步积分（P5.1） |
| 级间 / 多船简单体 | **Orbitx** | 代理几何；宽相后再窄相（P5） |
| 羽流撞击 | **待实现，本期不做** | |
| 复杂场景道具 | Godot 可选 | 经 zenoh 作 input 补充 |

**P5.1 地表分层（摘要）**：Runtime 并列持有 `PlanetarySystem` 与 `SurfacePackage`；按 `N_prefetch` / `N_inject` 与海拔滞后启停工作集；vessel 只消费注入的查询（关调度不供表；开着未就绪用光球占位；命中用真实接触高）。vessel **禁止**直接依赖 `orbitx-surface`。Godot 启动时协商 `working_max_level`，切档等可运行时热更新（与视觉最大深度对齐，钳制包上限）。

现有 `touchdown` / `demo-landing` 外挂施力：**非**联机权威闭环（至 P5.1 收口）。

---

| **结构失效/解体**（PLAN_2/P5.4） | runtime `structural/` 权威：四维判据（动压/过载/热失效/触地 Δv）+ 链式逐级爆炸；热模型纯函数在 dynamics；无 GPU | 判据见 [`STRUCTURAL_FAILURE.md`](STRUCTURAL_FAILURE.md) |

## 会话生命周期（概念）

1. 父进程（cli / Godot）**spawn `orbitx-runtime`**（进程级参数：`--drive` / `--zenoh-endpoint` 等）→ 再以**同机** Zenoh 客户端接入。会话配置两种路径：**argv 全量**（cli：启动即构建）或**空载 + zenoh `Configure` 下发**（Godot bridge：runtime 空载 pre-configure 循环等 Configure → 校验通过 `ConfigureAck(ok)` 进会话 / 失败 `ConfigureAck(err)` 保持空载；运行中热更新走 `SessionCmd`；详见 [`RUNTIME.md`](RUNTIME.md)「空载启动与 Configure」）。  
2. 启停 / 暂停 / 倍率（会话命令 → Clock）。  
3. **Godot**：`_physics_process` → Step（+ 可选飞行 input）→ 收 Slice；`_process` 插值。**不是**渲染帧驱动步进。  
4. 循环：可选飞行 input → Control → 环境 → 固定 `sim_dt` step → 切片；Recorder 在 IO tokio 受控落盘。  
5. 终止信号 → 停 Comms → Runtime 完整步结束 → IO drain → 进程退出（见 [`RUNTIME.md`](RUNTIME.md)）。

---

## Slice 口径契约（Godot / cli 消费者）

**`FocusTelem.pos` / `vel` / `rot` = 焦点船（`is_primary` = `asm.active` 主级，否则 detached 船）的船原点状态，pad 钉死与飞行全阶段恒定**（实现见 `runtime/tick.rs::build_focus_telem` 契约注释；防回归测试 `runtime/tick/tick_tests.rs`）。

**`FocusTelem.accel` = 对地速率增减率 d|speed|/dt [m/s²]（P3.11b）**：仅 primary 焦点权威差分（`SimBundle.acc_tracker`，与 `focus.speed` 地速同源），detached 恒 0.0 未差分；0.0 = 无有效差分（会话首片 / 焦点切换重锚 / 预发射 hold），勿当真零消费。

- `Assembly.state` 本身是双语义（pad 钉死阶段被 `pad.rs` 覆盖为主级原点；飞行阶段 `step_rigid_cluster` 以簇质心积分写回）——**该双语义是 Assembly 内部实现细节，禁止外泄到遥测**。
- 模型根挂在主级原点上（scene.toml 级 0，级原点 = 级满载质心），消费端免 CG 换算；级间分离切焦点时参考系随之切换到新主级（消费端按级 0 基准做级间变换；Godot 端已实现：`separated_vessels` 事件 → 拆级 reparent + `rename_main_stage` 静态变换重算，插值器焦点槽 prev 端钉在旧焦点 curr 端保证渲染连续）。
- `altitude` = 箭体底部点海拔（底部口径见 CONFIG_TOML「级坐标系」；`surface.radius` 与地表包 `R_elev` 的 datum 差另档记录）。

---

## 工程约定（传输）

- 端到端延迟目标约 **一个物理步进**。  
- protobuf + zenoh：**仅本机 SHM**（P4.3 / P4.5）；跨设备另排。  
- **时钟主从**：Godot 会话默认 ClientStep；勿与 SelfPaced 双主。  
- **可复现硬需求**：操作按 `sim_t` 对齐时，不同 warp 积到同一 `sim_t` 结果一致；禁止 `dt *= warp`。详见 [`RUNTIME.md`](RUNTIME.md)。

---

## 与 Orbiter 单体的关系

保留：「统一 tick、环境场进入同一积分器」。  
不保留：渲染焊在物理对象上、进程内插件 Pre/Post 作为产品默认。  
Godot / CLI 是前端与会话客户端，不是第二套飞行动力学引擎。
