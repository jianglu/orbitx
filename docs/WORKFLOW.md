# WorkFlow 图编排（权威设计）

游戏内（Godot GraphEdit）编排 **TargetWorkFlow / SuperWorkFlow** 的产品模型与连接规则。  
控制契约仍是 [`CONTROLLER.md`](CONTROLLER.md) 的 `ControlCapability` / `BaseController` / `TargetController`；本文件不发明 caps 之外的执行器。

| 相关文档 | 职责 |
|----------|------|
| 本文 | 图拓扑、三态、口/控制器/驱动、Target vs Super、颜色、存盘与 Godot 边界 |
| [`ROADMAP_WORKFLOW.md`](ROADMAP_WORKFLOW.md) | W1–W4 排期与 DoD |
| [`CONFIG_TOML.md`](CONFIG_TOML.md) | 现行线性 `wf_*.toml` 骨架；**图 IR 定稿后以本文为准演进 schema** |
| [`CONTROLLER.md`](CONTROLLER.md) | Base / Target / 四档 a–d |

**现状**：P4.1 已有线性 `[[phases]]` / `[[steps]]` 运行时。目标是图 IR →（校验）→ 运行时 WorkFlow；线性 TOML 可视为图的退化编译产物或过渡格式，细节在排期中收敛。

**修订记录（payload_satbus，2026-12-04，v1.1）**：功能口教义修订——v13「功能口不接驱动 / 口位预留」（§3 口表、§6、§9.3 三处成文）修订为「**只接抛罩驱动 `jettison`**」（payload_satbus R-3，契约权威 = `sim-rocket/docs/collab/payload_satbus/03_架构技术文档.md` §2.5/§4.2）；§9.3 drive 载荷表增 function 口 `action = "jettison"`；§9.6 线性 steps 增 jettison step；§9.5 once 型补 jettison 命中锁存；同拍混用写序注记补 Jettison。

---

**修订记录（payload_satbus v8 分体，2026-12-06，v1.5）**：功能口白名单由「只接 `jettison`」扩为**四动作** `jettison` / `release_payload` / `solar_deploy` / `solar_retract`（契约权威 = `sim-rocket/docs/collab/payload_satbus/03_架构技术文档.md` §2.5/§2.6 v1.5）；§3 口表 / §6 / §9.3 同步；§4 闭集增「释放载荷驱动 → 载荷级主节点」激活出边例外（唯一带出边的驱动叶，目标恒载荷级）；§9.5 once 型补 `release_payload` 命中锁存、增 solar **hold 型**（每拍重入，runtime 队列「同级后写胜出」）；§9.6 线性 steps 增 `release_payload` step（帆板仅图驱动，无线性 step）。文案冻结：「功能口只接受「抛罩/释放载荷/帆板展开/收起」驱动器」「释放载荷驱动器请挂级段功能口」「帆板驱动器请挂级段功能口」。

## 1. 目标与边界

- Godot：会话控制 + 图编辑；**不**在展示进程内嵌轨道步进。
- orbitx：`WorkFlow::tick` 快返回，只改控制面；物理在 Runtime。
- 不做：通用蓝图、对接流程、栅格翼 `deploy_target`（见 AERO 排期）、单喷管下标命令。

---

## 2. 节点类型三层

**主节点 = 级**（侧视/拓扑点选绑定级名）。

```text
点火                    （发射命令；不进入下面两层）
主节点(级)
  └─ 控制器：条件 / 延时（可选，可互嵌，深度不限）
        └─ 驱动（叶）：
              ├─ 激活
              └─ Base / Target 对应的能力驱动器
```

| 层 | 类型 | 说明 |
|----|------|------|
| 点火 | 发射命令 | **恰好连接一个**主节点；由客户端一次触发（见 §5.0）；触发后自身失效，目标主节点 → ACTIVE |
| 主节点(级) | 级 | 状态 `IDLE` / `ACTIVE` / `INVALID`；按本级能力露口 |
| 控制器 | 条件、延时 | 门控；不算驱动 |
| 驱动（叶） | 激活 + 能力驱动 | 无出边到控制器；激活特有「→ 下一主节点」 |
| 停机 | **Halt 指令**（§5.5） | 图末端停机原语；**三开关参数化**（缺省全真 = 真停机）；语义 =「本段终止」；与竞赛解耦（「任务完成」是客户端赋予的语义） |

---

## 3. 主节点能力口

按「本级是否具备该类能力」露口，**与器件个数无关**（有两个分离器仍只有一个分离口）。

定稿结构：**飞控 / 分离 / \<功能\>**

| 口 | 露口条件 | 子树驱动域 | v1 |
|----|----------|------------|-----|
| **飞控口** | 恒露出（v13 两 kind 统一：seed 前缀 = wf_target 快照，mode 驱动可挂无执行器级，投影不因 kind 收窄） | `TargetMode` 引导与 `throttle` / `tvc` / `rcs` 直驱**均合法**（v13 口域统一，与 kind 无关；油门在 TargetMode 参数内或由直驱写） | 有 |
| **分离口** | ≥1 分离器 | 仅分离器驱动 + **激活**驱动 | 有 |
| **功能口** | ≥1 未抛罩瓣级 **或** ≥1 载荷体级（v1.5 payload_satbus v8：`stage_ports_from_assembly` 按 `is_fairing_shell && !detached` **∨** `is_payload_unit` 投影——装配含未抛罩瓣或载荷体 → 所有级露出；两者皆无维持不露，v13 零回归） | **四动作**：`jettison`（全部罩瓣）/ `release_payload`（首个载荷体，唯一带激活出边）/ `solar_deploy` / `solar_retract`（首个载荷体帆板，hold 型）（v1.5 修订，2026-12-06：v1.1「只接 jettison」扩白名单；其余驱动含 TargetMode 一律拒绝） | v1.1 启用 / v1.5 扩 |

规则：

- **驱动域只由祖先主节点口决定**，与中间控制器类型无关。
- 能力口可挂控制器和/或**直连驱动**。
- 口随装配/caps 有无增减；不随器件数变成多口。多执行器用多个驱动叶区分。

---

## 4. 连接规则（闭集）

| 从 → 到 | 允许 |
|---------|------|
| 点火 → 主节点 | 是（恰好 1） |
| 主节点.口 → 条件 / 延时 | 是 |
| 主节点.口 → 驱动 | 是（直连） |
| 主节点.口 → 停机（Halt） | 是 |
| 条件 ↔ 延时 | 是（互嵌） |
| 条件 / 延时 → 驱动 | 是（域随祖先口） |
| 条件 / 延时 → 停机（Halt） | 是 |
| 条件 / 延时 → 主节点 | 否 |
| 能力驱动 → 任意 | 否（叶）——**例外（v1.5）**：`release_payload` 驱动允许恰好 **1 条**出边 → 载荷级主节点激活口（目标必须 `is_payload_unit` 级，否则校验拒「只能连接载荷体级段」；命中锁存后沿出边激活载荷级，激活出口语义 §5.2）；`jettison` / `solar_*` 无出边 |
| 激活 → 下一主节点 | 是（必接；无交棒则不要放激活） |
| 激活 → 控制器 / 其他驱动 | 否（叶） |
| 激活挂在非分离口 | 否 |
| 跨口域驱动（如飞控口下挂分离器） | 否 |
| 停机（Halt） → 主节点 | 仅**前缀 halt** 允许恰好 1 条出边 → 增量段入口（§5.5 / §9.1）——单文件 C3b 整图 = 图内真实 halt→main 边；DLC 叠加形态 = `entry_link` 合成产物；`target` 图 halt 出边必须 = 0（§5.5） |
| 驱动 / 激活 → 停机（Halt） | 否 |

条件控制有 **true / false** 两出口：本拍谓词为真只开 true 子树，为假只开 false 子树；未接线侧无动作。谓词集 v1 **先全量**（高度/速度/远近地点/燃料%/时间/姿态相关等可读集），再按问题减法。与/或/非组合。

---

## 5. 调度与语义

### 5.0 谁触发点火（接口保留）

点火**不是**每拍自动发生，而是客户端一次命令，类似 cli 里 `w` 键通过接口改油门的模式：场景 UI（按钮等）或键位绑定 → 会话/`InputCmd`（名称实现时定，如 `WorkflowIgnite`）→ Runtime → `WorkFlow` 消费。

- **orbitx**：`WorkFlow` 保留 `ignite()`（或等价一次入口）；未触发前点火节点与下游主节点保持未启动；触发后点火失效、所连主节点 → ACTIVE。
- **Godot**：场景留 UI/输入绑定位，不在文档规定具体控件样式。
- **cli**：可按同样接口加键位（不必占用 `w`；`w` 仍是油门切换的参考交互形态）。

每拍（`sim_dt`）：

1. `WorkFlow::tick` 快返回（若本拍刚收到 ignite，先完成 §5.0 再调度）。
2. 枚举所有 **ACTIVE** 主节点（允许多个；教学可抢执行器，引擎不强制同组合体单 ACTIVE）。
3. 对各已露出口：直连驱动 + 控制器子树。
4. 飞控/功能能力驱动可每拍 hold；**分离器驱动与激活为一次有效**（使能执行后用尽，本主节点本次 ACTIVE 周期内不再执行）。
5. `IDLE` / `INVALID` 主节点整棵子树不算。

### 5.1 延时控制

- 配置：`count`、`interval_s`（≥0，仿真秒）。
- **`count`**：`≥1` 为有限次数；**`0` 表示无限**（祖先生效期间按间隔一直脉冲，直到主节点离开 ACTIVE）。
- 祖先生效时才累加 `sim_dt`；满间隔脉冲打开子树一次；`interval_s = 0` 表示祖先生效时每拍脉冲（有限时仍受 `count`；无限则每拍）。
- 主节点进入 ACTIVE 时重置该主下全部延时累加器与已触发次数。
- 不堵 Runtime（假 wait）。

### 5.2 激活驱动

- 仅分离口域；**叶**；必指下一主节点。
- **一次有效**；可选是否将**当前**主节点置 `INVALID`（可只激下一主、当前仍 ACTIVE）。
- 无自带谓词；何时使能由上游条件/延时或分离口直连决定。
- 物理 `separate` 只由**分离器驱动叶**完成，与激活并列、互不为父子。
- 同拍多驱动顺序**不保证、不重要**（只改后续控制面）。

### 5.3 交棒与级名

- 无分离口的级不自挂激活；交棒只能由仍有分离口的主节点上的激活指入（符合发射程序）。
- 用户只认**级名**；分离体沿用级名，激活的下一主节点按级名关联。引擎 `BodyRef` 对用户不可见。

### 5.4 校验与标红（编辑期 / 加载期）

流程上某节点无法驱动（口消失、caps id 失效、激活未接下一主等）→ **标红提醒**，勿静默错飞。

### 5.5 Halt 指令（停机原语，参数化）

图末端**停机指令节点**：**三开关参数化**（C3 定稿，替代初版「纯标记无参数」）、**不知道
任何客户端业务**（「竞赛任务完成」是 DLC 侧赋予 Halt 的语义，见 sim-rocket `COMPETITION.md`
§8；自由工坊可直接使用 = 「程序到此停机」的中性功能）。

**节点参数**（图 IR `type = "halt"` 三个 bool；serde 缺省全 `true` = 真停机，旧文件不含
字段 → 解析为缺省，向后兼容，schema 维持 1）：

| 参数 | 缺省 | 语义 |
|------|------|------|
| `shutdown_controls` | `true` | 停全部控制输出——关节流阀、停 RCS/TVC 等一切力学输出能力（航天器停机）。**锁存后每拍持续断言清零**（幂等）：`BaseController` 命令写入 vessel 后持续生效、无自动衰减，仅激活当拍清零会在后续拍保持推力 |
| `stop_stepping` | `true` | 停止仿真步进（切片停发）；runtime 进停机终态（`Shutdown` / `Reset` 仍响应，见 RUNTIME.md） |
| `save_recorder` | `true` | 黑匣子 flush 收尾 + 上行停机事件 `Halted`（未启用录制则仅发事件、目录为空）；`false` = **不发** `Halted` |

**呈现标识 `title`（可选 String，C3 补全轮）**：halt 节点可携带的**能力字段**——客户端
语义键（呈现标识），serde 缺省 `None`、序列化 `None` 跳过；引擎解析支持但**执行路径
零消费**（visit / validate / dispatch 均不读）；业务含义 = 客户端赋予（引擎不理解
竞赛，见 sim-rocket `COMPETITION.md` §8）。字段登记见 §9.2。

**执行规则：Halt 节点角色由出边数判定（C5 裁定 2026-11-16；修订 C3「一律按参数执行」
口径）**——C3 定稿建立在单文件整图前提上；C5 起**角色一律看合成图出边数**（单文件
super 图自身即合成图；DLC 叠加文件经 `entry_link` 拼接，§8.1 / §9.1）：出边 = 0 的
Halt 与出边 = 1 的前缀边界 Halt 在文件内都可能是出边 = 0 的节点，前缀角色只能由合成图
上的**出边数**表达（与本节末校验规则同口径；sim-rocket 侧 C3b prefix/suffix 分槽仅在
DLC 场景简化——prefix 槽作废，suffix 槽仅用于 DLC 叠加文件末段 halt；本体工坊现状
保留）：

| 出边数 | 角色 | 执行语义 |
|--------|------|----------|
| `0`（末端） | 停机点 | **按节点三参数执行**：缺省全真 = 真停机（停步进 + flush + `Halted` 上行）；`shutdown_controls=true` 其余关 = 仅停控制（每拍断言清零，步进/录制继续）；全关 = 零指令静默 |
| `1`（仅前缀边界 Halt 合法） | **边界锚点** | **零停机动作**——不锁存三参数、不清零、不停步进、不存黑匣子、不发 `Halted`；纯图调度：激活出边目标主节点（增量段入口）+ **前缀侧现役 ACTIVE 主节点全部失效**（激活器 `invalidate_current=true` 语义的多级推广——防前段引导/驱动残留与后段同拍抢执行器）。业务语义 =「前段程序全体松手：控制输出保持最后值（滑行态），后段接管」；**控制模式交接**：Target 基础层引导段终止 → Super 叠加层（BaseController 直驱）接管（§8.1 / §9.1，DLC 形态） |

锁存语义（仅出边 = 0 的 Halt）：激活即锁存三参数为本次停机动作（`WorkFlow::halt_action()`
上报 runtime，见 RUNTIME.md 停机收尾）。**多 halt 分时锁存（C3b 修订）**：锁存器每次激活
时刷新——叠加图中途「仅停控制」点与末段停机点先后激活时以后者取值覆盖（前缀边界锚点
出边 = 1，**不参与锁存**；C5 前旧形态「前缀 halt 三关先锁存、末段覆盖刷新」随双文件
方案作废，controller 用例随 C5 P1 改写）。
已知组合注记：`save_recorder=true` 且 `stop_stepping=false` = 先 flush 收尾、后续帧不落盘
（当前语义，需要再演进）。

图 IR 校验（编辑期 / 加载期，双处同规则；拓扑规则不变）：

- `kind=target` **单文件整图**：Halt 节点**出边数必须 = 0**（末端；终局护栏——禁
  post-goal 续行改变竞赛停机语义）；
- **合成图**（DLC 叠加经 `entry_link` 拼接的合成产物，§9.1；**两 kind 同规则**，
  2026-12-01 P0-1 修复轮）：恰好一个末段停机（出边 = 0）+ 前缀停机恰 1 出边指向
  主节点（= `entry_link` 展开的边界边）——与 super 单文件口径一致；单文件 target
  的「Halt = 末端」护栏**不适用**于合成图（基础层 halt 出边 1 = 合成必经形态）；
  Target+Target 叠加（v6 重配平后初中/高中 `workflow_level = "basic"`）由此放行，
  不再被「Target 图停机出边须为 0」误拒；
- `kind=super` 图（统一按**合成图**校验——单文件整图自身即合成图；DLC 叠加文件经
  `entry_link` 拼接，§9.1）：恰好一个 Halt 出边 = 0（末段终点）；其余 Halt 中作为前缀
  边界者出边恰好 = 1（增量段入口；单文件形态 = 图内真实 halt→main 边，DLC 形态 =
  `entry_link` 合成产物），未被引用者出边必须 = 0（前缀 Halt 获得出边的唯一途径：
  单文件形态 = 图内边，DLC 形态 = `entry_link`——基础文件本身永远出边 = 0，零改动）；
- 激活/驱动不得连接 Halt（Halt 只接受主节点口 / 控制器 / 延时来源边，同 §4 闭集原则）；
- 参数为纯 bool，无额外校验（角色由出边数判定，见上表）；
- 叠加文件自身校验（加载期，合成前）：`base` 引用存在且其 kind 与叠加层**相同**（两层
  kind 不同 = 跨控制模式拼接，拒载）；
  `entry_link.from` 指向基础图中的 Halt 节点、`to` 指向本文件主节点；**基础图 Halt 恰
  恰 1**（即 `entry_link.from` 所指——引擎不拦多 Halt（单文件多停机点合法），DLC 形态
  收紧：多余 Halt = 真停机残留会提前终局 + `from` 引用歧义）；**增量段 `edges` 不得
  引用基础图节点 id**（跨文件边仅 `entry_link` 合成产生，否则合成图上成为真实边绕过
  闭集）；增量段自身拓扑合法（闭集 + 口域，`to` 主节点的唯一跨文件入边由 `entry_link`
  合成后自然满足）；
- 客户端可附加业务级校验（如「每程序恰好一个 Halt + 身份匹配」），由 DLC 编排场景经注入
  API 携带（本引擎不强制；自由程序无 Halt 照常运行）；
- 引擎校验入口分工（2026-12-01 P0-1 修复轮，orbitx `workflow::graph`）：`validate` =
  单文件整图口径（Target 末端护栏生效）；`validate_composed` = 合成图整体口径（强制
  合成规则）；合成产物 IR 自带合成标记（serde skip，文件层无此键）——下游重验调用点
  （`GraphWorkFlow::try_new`）经 `validate` 自动走合成口径、零感知；`load_composed`
  的基础文件在合成前仍按单文件口径单独校验（基础文件必须独立合法，护栏不回灌）。

### 5.6 编排实战语义注记（实飞实证，2026-12-01 决策门回写；D-D/D-E 消费）

以下四条为多组实飞实证的**编排语义级已知行为**，供编排作者（玩家 / KERWIN_AUTO / 探针脚本）与验收参照；均为编排层纪律，不触发引擎与 controller 能力变更。

**① 点火链四件套（F14）——级间分离 → 下一级点火缺一不可**：

| 环节 | 落点 | 语义 |
|------|------|------|
| 断油 | 前级飞控口引导油门 0（TargetMode 内油门字段） | 分离前切断本级推力输出 |
| 延时 | 延时控制器（§5.1，`count=1`、`interval_s ≥ 1.25`） | 分离事件姿态扰动稳定窗（实测 < 1.25 s 下级点火条件不稳） |
| separate | 分离器驱动叶（sep 口，`action="separate"`） | 物理分离（§5.2：只由分离器叶完成） |
| activate | 激活驱动叶（`invalidate_current=true` → next 主节点） | 交棒启动下一级（§5.2/§5.3） |

四环节缺任一，下一级主节点**永不点火**（「二级未点火」基线根因，两次独立实飞实证后修复确认）。注意激活不替代分离、分离不替代激活（并列两叶，§5.2）；断油与延时为前置条件/延时控制器链，不与驱动叶混接。

**② 方位角稳态偏差规则（F11，高优）**：`nose_to` 引导的 `azimuth` 指令方位与实际飞行方位存在**稳态偏差**（初中实测：指挥 90° → 实飞 ≈66°，**−22.6°**；机理 = TVC 单铰链轴方位稳态差 + 台位滚转相位）。依赖航向落点的编排（如竞赛 A 项经纬位置分）必须**实飞标定 azimuth 偏置**后写进引导参数，不可按名义方位直排；偏置随台位 / 构型变化，换台位或改构型须重标。

**③ vv 门高频抖动 → 延时门替代（F12）**：`v_vert` 类条件量在燃烧/滑行边界附近高频翻转（条件抖动 → 油门占空比化，实测瞬时油门峰值突破 8g 过载限）——燃烧/滑行切换类编排改用**延时门**（§5.1 一次性触发，`count=1`）替代 vv 速度门。

**④ 燃料门单调锁存切油（F13）**：速度门切油存在**复燃**风险——滑行减速后速度条件翻转回真 → 复燃 → 燃尽超速（初中实测 +1,339 m/s）；切油类编排改用**燃料门单调锁存**（`stage_fuel_pct` lte 不可逆穿越——燃料单调递减，条件一次满足后恒真，天然锁存）。

### 5.7 驱动器写入模式（`write`：目标值 / 增量值，2026-12 设计文档 §10 定稿）

> 任务单派发注记：本节注记原定落 §5.5——§5.5 为 Halt 停机原语专节，驱动写入语义与
> Halt 无关，故独立成 §5.7（§5 语义区，紧随 §5.6 实战注记），字段登记随 §9.3。

驱动节点数据可选字段 **`write`**（`target | delta`，snake_case；serde 缺省 = `target`）：
驱动激活写入的两模式切换——**`target`（缺省）= 绝对目标值**（现状语义，每次激活写同
值，幂等）；**`delta` = 相对增量**（激活时刻当前值 ± Δ）。旧 wf 无字段零迁移零回归，
schema 维持 1；纯参数语义，**不新增驱动类型**（`E_DRIVE_KIND` 白名单口径不变）。

**字段载体（同构增字段，键名必须用 `write`——`mode` 已被 TargetModeDesc serde tag
占用）**：`mode = "nose_to"` / `mode = "pitch_to"` 引导变体 + `action = "throttle"`
直驱三处（§9.3）。其余 TargetMode 变体无值输入项 / 动态路径引导（设计文档 §10.1 白名
单：gravity_turn 明示除外、vertical_hold / prograde_hold / retrograde_hold 不涉及），
**不带此字段**（TOML 中出现将被 serde 忽略）。

**主标量集（delta 只作用于该集，其余字段恒绝对）**：nose_to = `azimuth` + `elevation`
（方位增量填 0 表达纯俯仰）；pitch_to = `pitch`；throttle 直驱 = `level`。引导内
`throttle` / `yaw` 恒绝对。

**循环语义**：`delta` 基准 = **激活时刻** `TargetController::mode()` 上次激活写入的
目标值——延时循环（§5.1，`delay(count=N)`）每次激活下游增量驱动**累加一次 Δ**
（「每 x 时间增 / 减 y」一个节点对表达，替代 N 层梯）。异型模式（当前模式无对应标量）
基准回退 0（pitch_to 竖直 = 0 / nose_to 北向水平 = 0），不跨模式借值；油门增量写入
回写 `TargetController` 模式标量（口径闭环：本次激活写入值 = 下次激活基准）。

**钳制归属（物理权威在 orbitx）**：delta 写入 = `clamp(激活时刻当前值 ± Δ)` 在
**orbitx-controller 驱动激活写入处**（图执行器 `exec_drive` delta 分支）执行——俯仰 /
仰角钳 ±90°、油门钳 0~1；方位角为罗盘量不钳（回绕语义随三角链）。累计上限不设（仅物
理钳制，§10.7 定稿默认）；运行时微调链不变、不叠加。Godot UI 层不做值钳制（仅边界提
示）；同段混挂绝对引导会每拍重置增量基准（与 nose_to 绝对重写同理），增量律应在独立
段（activate 交棒后）编排。

**校验口径**：图 validate 的 `throttle` `level` ∈ [0,1] 校验对 `write = "delta"`
**放行**（增量量可负 / 可越界，绝对值在写入处钳 [0,1]）；`target`（含缺省）保持
[0,1]。线性 `[[phases]]`（TargetWorkFlow）解析兼容 `write` 键但语义仍按绝对目标
（增量仅图编排定义）；basic / super 组别可见性限定归编辑器校验（Godot 侧
`E_DRIVE_KIND` 镜像，引擎不按 kind 收窄——v13 口域统一）。round-trip 保真：`write`
键随节点数据落盘 / 加载往返保真；无 `write` 的旧文件落盘零新增键（serde skip）。

---

## 6. Target vs Super

| | Target（`kind=target`） | Super（`kind=super`） |
|--|------------------------|----------------------|
| 飞控口驱动 | `TargetMode` 与 `throttle` / `tvc` / `rcs` 均合法（v13 口域统一） | 同左 |
| 分离口 | 分离器 + 激活 | 同左 |
| 功能口 | 四动作 `jettison` / `release_payload` / `solar_deploy` / `solar_retract`（v1.5，2026-12-06） | 同左 |
| 飞控口条件个数 | 不限（2026-11-15 修订：撤销 v13「≤1」静态校验——条件每拍只走一支，子树累加计数把嵌套分段引导误判为并发；同拍多引导按下方写序语义执行并运行时告警） | 同左 |
| 姿控计算 | `TargetController` 内置 | 用户拼 Base 单元；v1 开环跑通 |

`TargetMode`：`vertical_hold` / `pitch_to` / `nose_to`（罗盘机头指向：`azimuth` 方位 0=北顺时针、`elevation` 仰角；参数同现行 CONTROLLER / CONFIG_TOML）/ `prograde_hold` / `retrograde_hold` / `gravity_turn`。  
多 TargetMode 叶同时激活：**不拦截**——`set_mode` 互覆，同拍仅**遍历序最后者生效**（先 visit 叶当拍被覆盖，为死代码）；运行时对同拍多次引导发令打 WARN。同类型节点同色（见下）。

**同拍混用写序注记（v13；2026-11-15 去规则化修订）**：TargetMode 引导（`target.tick` 内嵌油门写入）与 `throttle` 直驱同拍作用于同一执行器组时，**后执行者胜出**（图遍历序决定，行为确定但不作为编排契约）。同拍多引导发令由运行时打 WARN（人话提示「仅最后一个生效」）；编辑器侧软提示属交互层职责，不做静态拒绝。TVC/RCS 直驱与 TargetMode 姿态回路同拍叠加属开环偏置，语义同 Super 档现行行为。**Jettison 同拍写序（v1.1 补记）**：抛罩为一次性结构操作（非连续执行器写入），与引导/直驱同拍无电平覆盖关系；命中（拆走 ≥1 瓣）后锁存本叶不再执行，且重建 caps（罩瓣分离点消失）——同拍在其后执行的驱动按重建后 caps 解析组 id。KillRot 直驱轴注册表按「控制 tick → take_rcs_written → killrot tick」冻结顺序消费（CONTROLLER.md §KillRot）。**ReleasePayload / Solar 同拍写序（v1.5 补记）**：`release_payload` 一次性结构操作（同 Jettison）——命中（undock 载荷体）后锁存本叶 + 重建 caps（载荷体自caps 激活出口生效）；`solar_deploy` / `solar_retract` 为 **hold 型**（每拍重入非锁存），同拍并发展开/收起由 runtime 队列「同级后写胜出」收敛（IR 子节点序决定，消费端 GD facade 渐进播放幂等），与引导/直驱无电平覆盖关系。

---

## 7. 颜色

同类型同色。主节点色 = **火箭拓扑该级色**（侧视/装配拓扑与 GraphEdit 共用级色板）。

| 类型 | Hex（参考） |
|------|-------------|
| 点火 | `#E8A317` |
| 主节点(级) | 级色板（见下） |
| 条件 | `#7B6BC7` |
| 延时 | `#2A9D8F` |
| 飞控驱动 | `#2E8B57` |
| 分离器驱动 | `#D35400` |
| 激活 | `#C2185B` |
| 功能驱动 | `#607D4E` |
| 停机（Halt） | `#546E7A` |
| 异常标红描边 | `#E53935` |

级色板参考（按级稳定序循环；权威一处共享）：

| 序 | 例 | Hex |
|----|----|-----|
| 0 | S1 | `#4A90D9` |
| 1 | S2 | `#E07A3D` |
| 2 | S3 | `#6BCB77` |
| 3 | 助推 A | `#9B59B6` |
| 4 | 助推 B | `#F4D35E` |
| 5 | 上面级 | `#E76F51` |

---

## 8. Godot 与存盘（产品边界）

- 独立 feature：`sim-rocket/features/workflow/`（**不**并入 `features/design/`）。
- 渠道：`channels/*/manifest.json` 的 `enabled_features`；精简渠道默认关。
- 设计工坊：feature 启用才显示入口；浮窗叠在设计场景上，不切走工坊路由。
- 目录：正式 `spacecraft/sc_<uuid>/`；未保存用 `sc_cache/`（全局一份）。文件名**双形态分流**（C5 裁定 2026-11-16）：本体设计工坊沿用现状单文件固定名 `wf_target.toml` / `wf_super.toml`（两者都在时默认打开 Target）；DLC 竞赛任务采用多文件三段通式（§8.1）。

### 8.1 DLC 多文件形态（C5 裁定 2026-11-16）

**双形态分流**：本体设计工坊沿用现状单文件（`wf_target.toml` / `wf_super.toml`，
整图自足，零改动零迁移）；**DLC 竞赛任务**采用基础文件 + 叠加文件多份存盘——
叠加文件不含基础图任何节点，替代单文件「前缀快照 + 增量段」整图形态。

**文件名三段通式**（DLC 形态专用）：

```
wf_<kind>_<base|addon>_<DLC任务id>.toml
   └控制模式┘ └─层角色─┘  └─任务标识─┘
```

| 段 | 语义 | 依据 |
|----|------|------|
| 第一段 | **WorkFlow 控制模式**：`target` = TargetWorkFlow → TargetController（目标导向引导）；`super` = SuperWorkFlow → BaseController（编排 + 直驱）——文件名即控制模式声明，**由组别级别唯一决定**（basic→target / advanced→super），与任务序号无关；同一组别的所有任务 kind 相同 | CONTROLLER.md 模式 c/d |
| 第二段 | **层角色**：`base` = 被引用的完整程序（第 1 个任务）；`addon` = 带引用头的叠加文件（第 2 个及以后任务）。层由任务序号决定，与 kind 无关；被谁引用是运行时事实，不改名 | — |
| 第三段 | **DLC 任务 id**（如 `t_orbit` / `t_circulate`），任务 → 文件按 id 直查 | 消费键显式给完整文件名，加载器零猜测 |

当前业务实例：

| 文件 | 模式 | 内容 | 写入方 |
|------|------|------|--------|
| `wf_target_base_t_orbit.toml` | TargetWorkFlow（引导） | 小学组任务一完整程序（唯一产物，**无 addon 层**） | DLC 设计阶段① |
| `wf_super_base_t_orbit.toml` | SuperWorkFlow（直驱） | 初中/高中任务一完整程序，作基础层（**零改动**——叠加文件不含其任何内容） | DLC 设计阶段① |
| `wf_super_addon_t_circulate.toml` | SuperWorkFlow（直驱） | **引用头 + 增量段**：`base = "wf_super_base_t_orbit.toml"` + `entry_link`（§9.1）+ 增量段 `nodes`/`edges` | DLC 设计阶段④ 增量编排 |

要点：

- **形态区分 = IR 结构性判据**：文件有无 `base` 键——无 = 完整程序（base 层，单文件
  直载）；有 = 叠加文件（读引用头拼接合成，§9.1）；
- **两层 kind 必须相同**（`compose` 校验）：kind 是控制模式，层是 base/addon，两者
  独立——跨 kind 拼接拒载；
- **基础层结构性只读**：叠加文件不含前缀内容，任务二编排对任务一程序无从写起
  （DLC 场景替代 C3b「seed 快照 + E6 四面比对」保护——该链仅 DLC 场景拆除）；
- 前缀只读的交互锁在编辑器（禁编辑 / 禁拖拽 / 禁删——叠加会话中基础层节点画布位同样
  不可改，因无处落盘）；**base 层程序本身不露 halt 右出端口**（halt 必须末段，否则
  合成图该 halt 出边变 2 被拒载）；
- 会话加载：消费键显式给完整文件名——任务一 → `wf_<kind>_base_<task1>.toml`；任务二
  → `wf_<kind>_addon_<task2>.toml`，orbitx 加载层读 `base` 引用同目录拼接合成单图
  （§9.1）后走既有校验与执行器——**执行器与校验器消费的永远是合成图**；
- **合成图校验口径（2026-12-01 P0-1 修复轮）**：base+addon 合成图的 halt 拓扑
  **两 kind 同规则**（恰 1 末段停机 + 前缀停机 1 出边指向增量段入口 Main，§5.5）
  ——Target+Target 叠加（v6 重配平后初中/高中）不再被单文件 Target「Halt = 末端」
  护栏误拒；该护栏对**单文件 Target**（任务一独立程序）保持不变，禁 post-goal 续行；
- **边界切换 = 前缀段控制终止**（§5.5）：基础层现役主节点失效（控制输出保持滑行态）
  → 叠加层主节点接管；两层同 kind 故无 Controller 交接；
- 后续任务（任务三…）按通式直接加文件（`wf_<kind>_addon_<task3>.toml`），其 `base`
  头可指向既有叠加文件 → 链式叠加（当前 `compose` 限定基础层非叠加形态，链式留待
  后续任务扩展）；
- 存量兼容（2026-11-18 修订）：DLC 竞赛池识别旧固定名 `wf_target.toml` → 仅当期望
  kind = target 且层 = base 时**直接重命名**为 `wf_target_base_<task>.toml`（内容零
  变化，小学组存量）；期望 kind = super 时**报错不改写**（旧 target 产物在高级组 =
  编排类型错配，内容里的驱动类型与组别不符，不能静默沿用）；改名 IO 失败 → 兜底回落
  旧名直载。本体工坊固定名不受影响；resolve 收敛在 Godot 侧单点。
  写副作用注记（加固③，2026-11-17）：该改名发生在 `resolve_wf_path` **首次命中
  旧名时**（幂等，之后不再触发）；调用点含发射前置复校 / 会话装配 / DLC 校验器
  target_path 解析等多处，首次触发点不定——读路径语义的调用方须容忍该一次性改名。
- 关闭：非正式会话静默写 `sc_cache`；正式火箭未保存才三按钮（覆盖 / 另存留原目录 / 不保存）。细则实现时与设计存盘对齐，并同步 [`CONFIG_TOML.md`](CONFIG_TOML.md) 的 `sc_<uuid>` 规则。

---

## 9. 图 IR（定稿设计）

存盘与运行共用 **TOML 图 IR**（文件名双形态：本体工坊固定名 `wf_target.toml` /
`wf_super.toml`；DLC 竞赛三段通式见 §8.1）。Godot 只读写文件；orbitx 校验后按图调度。
`x`/`y` 仅编辑器布局，运行时忽略。

文件头：`schema` / `kind` / `name`（与航天器三文件版本规则一致，见 CONFIG_TOML）。
`kind` = WorkFlow 控制模式（`target` = TargetWorkFlow → TargetController；`super` =
SuperWorkFlow → BaseController，CONTROLLER.md 模式 c/d）——文件名第一段与 `kind` 一致。

### 9.1 总结构与叠加文件合成

**基础层（base，任意 kind）**——单文件完整图（本体工坊 `wf_target.toml` / `wf_super.toml`；
DLC 形态 `wf_<kind>_base_<task>.toml`，kind 由组别级别决定），总结构：

```toml
schema = 1
kind = "target"          # "target" | "super"
name = "demo-ascent"

[[nodes]]
id = "ign0"
type = "ignite"
x = 0.0
y = 40.0

[[nodes]]
id = "m_core"
type = "main"
stage = "Core"           # 级名；着色查级色板
x = 180.0
y = 40.0

[[nodes]]
id = "c_alt"
type = "condition"
combine = "and"          # "and" | "or"（无 not；取反靠 true/false 口叠加）
terms = [
  { kind = "altitude", op = "gt", value = 10000.0 },
]
x = 360.0
y = 0.0

[[nodes]]
id = "d_hold"
type = "drive"
# 飞控口下 mode（TargetMode 引导）与 action（throttle/tvc/rcs 直驱）均合法
# （v13 口域统一，见 9.3）
mode = "vertical_hold"
throttle = 1.0
x = 540.0
y = 0.0

[[nodes]]
id = "sep_booster"
type = "drive"
action = "separate"      # Super / 分离域；Target 分离叶同样用 action="separate"
point = "Booster-sep-0"
x = 540.0
y = 120.0

[[nodes]]
id = "act_next"
type = "activate"
invalidate_current = true
x = 540.0
y = 200.0

[[nodes]]
id = "m_upper"
type = "main"
stage = "Upper"
x = 720.0
y = 200.0

[[edges]]
from = "ign0"
to = "m_core"

[[edges]]
from = "m_core"
from_port = "flight"     # 主节点口：flight | sep | function
to = "c_alt"

[[edges]]
from = "c_alt"
from_port = "true"       # 条件口：true | false
to = "d_hold"

[[edges]]
from = "m_core"
from_port = "sep"
to = "sep_booster"

[[edges]]
from = "m_core"
from_port = "sep"
to = "act_next"

[[edges]]
from = "act_next"
from_port = "next"       # 激活唯一出边
to = "m_upper"
```

**叠加文件（任意 kind + `base` 键，DLC 形态，§8.1）**——增量段 + 引用头，不含基础层
任何节点：

```toml
schema = 1
kind = "super"                          # 必须与基础层 kind 相同
name = "circulate"
base = "wf_super_base_t_orbit.toml"    # 基础层引用（同目录 sibling；kind 必须与本文件相同）
                                        # ↑ `base` 键存在性 = 叠加形态判据（无 = 完整程序）
entry_link = { halt = "h1", to = "m_burn" }   # 前缀边界锚点接线（合成期展开为一条边）
                                  # halt = 基础层 Halt 节点 id；to = 本文件主节点 id

[[nodes]]                          # —— 以下全部为增量段（基础层零内容）——
id = "m_burn"
type = "main"
stage = "Upper"
x = 0.0
y = 40.0

# …增量段 nodes / edges（闭集与口域规则同上；末段 Halt 出边 = 0）…
```

合成规则（orbitx 加载层，执行器/校验器只见合成图）：读 `base` 文件 → 读叠加文件 →
校验两层 kind 相同 → 把 `entry_link` 展开为基础层 `halt` 节点的一条出边（`→ to`
主节点）→ 两图节点/边合并（节点 id 两文件各自命名空间，合成后冲突即拒载）→ 合成图
走 §5.5 校验（唯一前缀 halt 出边 = 1 恰为 entry_link 产物）→ 调度执行。合成产物
`kind` 沿用两层共同值——**边界切换 = 前缀段控制终止**：前缀边界锚点激活增量段入口即
前段现役主节点失效（控制输出保持滑行态），增量段主节点接管（§5.5）；两层同 kind
故无 Controller 交接。
校验入口（2026-12-01 P0-1 修复轮）：合成图整体走 `validate_composed`（halt 拓扑
两 kind 同规则，§5.5）；基础文件在合成前仍按单文件口径（`validate`）单独校验——
Target 基础文件自身 Halt 出边 = 0 不变；合成产物 IR 携带合成标记，下游重验
（`GraphWorkFlow::try_new`）经 `validate` 自动对齐合成口径。
`x`/`y` 布局：编辑器叠加会话中基础层节点画布位只读（§8.1），叠加文件不存基础节点位。

### 9.2 节点类型字段

| `type` | 必填字段 | 可选 | 出边端口 |
|--------|----------|------|----------|
| `ignite` | `id` | `x`,`y` | （默认）→ 恰好 1 个 `main` |
| `main` | `id`, `stage` | `x`,`y` | `flight` / `sep` / `function`（无能力则禁止使用该 port） |
| `condition` | `id`, `combine`, `terms` | `x`,`y` | `true` / `false` |
| `delay` | `id`, `count`（`≥1` 有限；**`0`=无限**）, `interval_s` (≥0) | `x`,`y` | （默认）→ 控制器或驱动 |
| `drive` | `id` + 见 9.3 | `x`,`y` | 无（叶） |
| `activate` | `id`, `invalidate_current` | `x`,`y` | `next` → 恰好 1 个 `main` |
| `halt` | `id` | `x`,`y` + 三开关 `shutdown_controls` / `stop_stepping` / `save_recorder`（bool，缺省全 `true` = 真停机）+ `title`（可选 String，呈现标识能力字段，缺省省略；见 §5.5） | 无（文件内恒末端；出边数 = 角色判据：出边 0 = 按参数停机，出边 1 = 边界锚点——仅合成图中经叠加文件 `entry_link` 产生，见 §5.5 / §9.1） |

`terms[]` 元素：`{ kind, op, value }`（与线性 `transition` 单条同形）。`kind` 仅为被测量；`op` ∈ `gt`\|`lt`\|`gte`\|`lte`\|`eq`；`terms` 至少 1 条。

| kind | value 单位 | 切片字段 |
|------|------------|----------|
| `altitude` | m（距地表） | `focus.altitude` |
| `speed` | m/s（对地速率） | `focus.speed` |
| `v_vert` | m/s | `focus.v_vert` |
| `v_horiz` | m/s | `focus.v_horiz` |
| `apoapsis` | m（距地表） | `orbit.ap_alt` |
| `periapsis` | m（距地表） | `orbit.pe_alt` |
| `fuel_pct` | %（0..100，整箭） | `focus.fuel_pct` |
| `stage_fuel_pct` | %（0..100，所属主节点的级） | `stages` 中 `name` 与该级相同的 `fuel_pct`；没有该级则为假 |
| `dynamic_pressure` | Pa | `focus.env.dynamic_pressure` |
| `static_pressure` | Pa | `focus.env.pressure` |
| `density` | kg/m³ | `focus.env.density` |
| `mach` | — | `focus.env.mach` |
| `twr` | — | `focus.twr` |
| `time` | s（该条件节点本次生效累计，非墙钟） | 不在切片上 |
| `tip_angle` | rad | `focus.tip` |
| `pitch` / `yaw` / `roll` | rad | `focus.pitch` / `yaw` / `roll` |
| `aoa` | rad（无符号迎角） | `focus.aoa` |
| `pitch_rate` / `yaw_rate` / `roll_rate` | rad/s | `focus.omega` 的 x / z / y |
| `tvc_pitch` / `tvc_yaw` | rad | `focus.gimbal_pitch` / `gimbal_yaw` |
| `throttle` | 0..1 | `focus.throttle` |

条件在控制拍读取**上一步**切片。第一步切片未就绪时，除 `time` 外这些条件为假。编辑器里角度与角速率按度填写，节流按百分数填写，写入文件时换回上表单位。

`combine = "and"`：全部 term 真为真；`"or"`：任一真为真。不做单卡「非」：对立动作接 `false` 口；更复杂否定再串一级条件控制器。

### 9.3 `drive` 载荷（随祖先口域校验；v13 与 `kind` 解耦）

**域不写进文件**：由边回溯到所属 `main` 的 `from_port` 决定；校验时驱动类型必须属于该域。v13 口域统一后驱动合法性**只由端口域决定**（`check_drive_domain` 无 kind 参数）。

| 文件 `kind` | 口域 | `drive` 字段 |
|-------------|------|----------------|
| `target` / `super` | `flight` | `mode` = TargetMode 名 + 该模式参数（同现行 phases）**或** `action` ∈ `throttle`\|`tvc`\|`rcs` + 对应字段（同现行 steps）；两类不可混写在同一节点。可选 `write` = `target`\|`delta`（serde 缺省 `target`）：驱动写入模式，仅 `nose_to` / `pitch_to` 引导与 `throttle` 直驱三处载体合法（其余变体上的 `write` 键被 serde 忽略）——两模式语义 / 主标量集 / 钳制归属见 §5.7 |
| `target` / `super` | `sep` | `action = "separate"`, `point` = 分离点 id |
| 任一 | `function` | **四动作单元变体，无附加字段**（无 group/point/level/write；v1.1 `jettison`，v1.5 扩白名单 2026-12-06）：`action = "jettison"` 目标 = 全部 `is_fairing_shell && !detached` 级（挂任意级段皆全抛；无罩瓣空操作）；`action = "release_payload"` 目标 = 首个 `is_payload_unit && !detached` 且有连接口的级（M3 单载荷语义；罩门禁——装配存在未抛罩瓣 → 拒绝不锁存；undock 前切 `active` 焦点迁移；幂等 once）；`action = "solar_deploy"` / `"solar_retract"` 目标 = 首个载荷体帆板（hold 型每拍重入，事件经 TTL 队列下发 GD facade 渐进正/倒播，runtime「同级后写胜出」幂等）。其余驱动（含 TargetMode / throttle / tvc / rcs / separate）在功能口一律拒绝（`check_drive_domain`，文案「功能口只接受「抛罩/释放载荷/帆板展开/收起」驱动器」） |

数值校验与 kind 无关：`throttle` 的 `level` 须在 [0,1]（**`write = "delta"` 放行**——增量量可负，绝对值在驱动激活写入处钳 [0,1]，§5.7）；`tvc` 的 pitch/yaw 限幅同执行器。

Godot 侧镜像校验（`simrocket_native` `WorkflowCanvas.validate_toml`，编辑器保存/加载链）已对齐本节口径（2026-11-17 修复⑥）：`check_drive` 同样只按端口域判定（kind 参数退役），`E_TARGET_ACTION` / `E_SUPER_MODE` / `E_TARGET_CONDITION`（≤1，随 orbitx 3dc6527 撤销）退役；悬空驱动（mode/action 皆空）报 `E_DRIVE`。能力**供给**收窄（级别 → Controller 固定映射）仍归编辑器，与合法性校验分属两层。

飞控直驱示例（target / super 图通用）：

```toml
[[nodes]]
id = "thr"
type = "drive"
action = "throttle"
group = "Core"
level = 1.0
```

增量律示例（§5.7 / 设计文档 §10.5 爬升律——「每 5 秒仰角减 2°」一个节点对，
nose_to 主标量集 = azimuth + elevation，方位增量 0 = 纯俯仰）：

```toml
[[nodes]]
id = "dly"
type = "delay"
count = 20
interval_s = 5.0

[[nodes]]
id = "climb"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = -0.0349066   # −2° [rad]（编辑器按度填写，落盘换 rad）
throttle = 1.0
write = "delta"
```

### 9.4 边

```toml
[[edges]]
from = "<node_id>"
from_port = "<port>"   # 可省略：非 main/condition/activate 时视为 "out"
to = "<node_id>"
to_port = "in"         # 可省略；预留
```

合法 `(from.type, from_port) → to.type` 即本文 §4 闭集。校验失败 → 编辑器标红 + 加载拒绝运行。

### 9.5 运行时状态（不进 TOML）

调度器内存态：每 `main` 的 `IDLE|ACTIVE|INVALID`；每 `delay` 的累加器与已触发次数；每 `drive(separate)` / `drive(jettison|release_payload, 命中才锁存)` / `activate` 的「本 ACTIVE 周期是否已用尽」；`drive(solar_deploy|solar_retract)` 为 **hold 型**（不锁存，ACTIVE 期每拍重入发事件）。进入 ACTIVE 时重置该主子树内延时与一次有效标记。

### 9.6 与线性格式

- **新文件**：只写图 IR（本节）。
- **旧 `[[phases]]` / `[[steps]]`**：继续可被现行解析器加载，直至 W1+ 迁移完成；不与图 IR 混在同一文件。
- **线性 `[[steps]]` 新增 `jettison`（v1.1 payload_satbus，2026-12-04）**：`[[steps]]` 内 `action = "jettison"`，`StepDesc::Jettison` 单元变体、无参数、**无 stage 绑定 = 全部罩瓣**（`separation::jettison_all` 全局标记解析；无罩瓣空操作、重复天然幂等），语义同图驱动；步骤执行后命中则重建 caps（与 `separate` 同判）。schema 见 [`CONFIG_TOML.md`](CONFIG_TOML.md) steps 表（INS-OR 批次同步）。
- **线性 `[[steps]]` 新增 `release_payload`（v1.5 payload_satbus v8，2026-12-06）**：`[[steps]]` 内 `action = "release_payload"`，`StepDesc::ReleasePayload` 单元变体、无参数、无 stage 绑定 = 首个载荷体（`separation::release_payload`：罩门禁拒绝 warn 后空推进；undock 前切 `active` 焦点迁移；命中才重建 caps），语义同图驱动。**帆板动作无线性 step**（`solar_deploy` / `solar_retract` 仅图 IR ActionDrive；线性 step 语义无「每拍重入」载体）。
- 不要求 Godot 再导出线性格式；若需兼容 cli 旧路径，可由工具图→线性单向编译（非产品主路径）。

字段表权威在本文；[`CONFIG_TOML.md`](CONFIG_TOML.md) 控制工作流节保留现行线性说明并链到本节。实现时 `orbitx-controller` 增加 `graph` 模块解析本 IR。

---

## 10. 与现行代码的关系

| 现行 | 目标 |
|------|------|
| `TargetWorkFlow` 线性 phases + transition | 图：主节点飞控口上的条件 + TargetMode 驱动；transition 语义并入条件控制器 |
| `SuperWorkFlow` 线性 steps + wait | 图：飞控/分离驱动 + 延时控制器；`wait` → 延时 |
| 单指针推进 | 多 ACTIVE 主节点 + 一次有效分离/激活 |

P4.1 行为测在迁移期保持绿；新图 IR 落地后以本文 + 单测为准。
