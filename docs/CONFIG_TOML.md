# orbitx TOML 配置结构

配置类型跨 orbitx 与 Godot，实现仍分属各自目录。下表是命名约束。`rocket.toml` / `scenario.toml` / `system.toml` 作为公开分类名退役，不另起第三套名字。下文仍记录**当前**火箭预设与旧混合场景文件的字段，直到对应新路径落地。`launch_attitude` 是代码里的起飞姿态函数，不是配置文件。

本格式为 orbitx 原生 TOML，与 Orbiter 的 `.cfg` / `.scn` **不兼容**。

## 配置文件类型

| 类型 | 路径 | 谁加载 | 内容 |
|------|------|--------|------|
| 航天器仿真 | `sc_xxx/sim.toml` | orbitx | 级、质量、推进、对接 |
| 航天器展示场景 | `sc_xxx/scene.toml` | Godot | 场景里加载的模型 |
| 航天器设计 | `sc_xxx/design.toml` | Godot | 设计器里加载的模型 |
| 工作流 | `sc_xxx/wf_*.toml` | orbitx | 双形态：本体工坊固定名 `wf_target.toml` / `wf_super.toml`；DLC 通式名 `wf_<target\|super>_<base\|addon>_<任务id>.toml`（见下「工作流档案文件名」） |
| 环境 | `scenario_xxx.toml` | orbitx 与 Godot | 行星系统：天体、自转、历表或固定位置、力学是否参与 |
| 发射台 | `lp_xxx.toml` | orbitx 与 Godot | 发射台 |
| 任务 | `task_xxx.toml` | 仅 Godot | 选用哪份航天器、发射台、环境，以及任务目标 |

环境文件字段与步进见 [`ENVIRONMENT.md`](ENVIRONMENT.md)。默认别名 `earth` 指向 [`crates/orbitx-config/presets/scenario_earth.toml`](../crates/orbitx-config/presets/scenario_earth.toml)。发射台 `lp_xxx.toml` 已在 orbitx 侧实现（见下「发射台」节与 [`SURFACE_RUNTIME.md`](SURFACE_RUNTIME.md) §7）；任务 `task_xxx.toml` **P4.5 最小版已落地**（见下「任务文件」节）。`sc_xxx/` 三文件由 sim-rocket 侧 `AssemblyExporter` 投影写出（见下节与 [`sim-rocket/docs/assembly_model.md`](../../sim-rocket/docs/assembly_model.md)），仓库里的火箭预设仍由 `RocketConfig` 加载。

### 用户数据根（Godot `user://`）

sim-rocket 工程设置 `application/config/use_custom_user_dir=true`、`custom_user_dir_name="WLCY/SimRocket"`。`user://` 展开为：

- macOS：`~/Library/Application Support/WLCY/SimRocket`
- Windows：`%APPDATA%\WLCY\SimRocket`
- Linux：`~/.local/share/WLCY/SimRocket`

`user://` 是项目唯一根 `{UserData}/WLCY/SimRocket`，编辑器与正式包读同一份；禁止再写 `user://WLCY/SimRocket/...`（会叠成 `SimRocket/WLCY/SimRocket`），也禁止使用 Godot 默认 `app_userdata/<工程名>`。

```text
{UserData}/WLCY/SimRocket/          # Godot user://；custom_user_dir_name
├── settings/                       # 显示等设置，含 display.cfg
└── spacecraft/sc_<class>/
    ├── design.toml                 # 设计拓扑（唯一可手改、可回读源）
    ├── scene.toml                  # 飞行场景拓扑（按级聚合，渲染用）
    └── sim.toml                    # orbitx 仿真描述（RocketConfig 形状）
```

`class` 首次保存时生成 8 位十六进制（目录为 `spacecraft/sc_<class>/`），改显示名不换目录。工作流 `wf_*.toml` 由设计工坊写入（文件名双形态见下「工作流档案文件名」）；任务 `task_*.toml`、发射台 `lp_*.toml` 本轮不生成。

### 配置文件版本通用规则

工作区所有 TOML 配置文件（含 `design.toml` / `scene.toml` / `sim.toml`、`scenario_*.toml`、`wf_*.toml`、`lp_*.toml`、`task_*.toml`、`display.cfg` 等）都必须带 `schema` 字段表示文件版本。读写方统一按以下三档加载：

- `schema` 等于当前支持版本：正常读。
- `schema` 小于当前版本（老版本文件）：按已知迁移规则迁到当前版本再读；迁移失败则拒绝并提示。
- `schema` 大于当前版本（文件比软件新）：拒绝加载，UI 提示「文件版本更高，请升级程序后再读取」。
- `schema` 缺失：视为非法文件，拒绝加载。本轮尚未发布，不背无版本旧文件包袱。

本轮 `schema = 1` 是首个版本，多数文件无实际迁移规则；实现时预留版本比较与迁移入口的代码路径，后续升版本时补迁移表。该规则是配置文件通用约束，不只适用于航天器三文件。

**`sim.toml` / `scene.toml` / `design.toml` 现行 `schema = 2`**（2026-10-25）：`sim.toml` 级表新增必备 `[stages.geometry]`（真实外观包络）。迁移规则：schema 1 旧文件无 `geometry` 段，读方按 `bottom_offset_m = top_offset_m = length/2`、`max_radius_m = radius` 回退（筒体对称近似），无需重导出即可加载；导出端一律写 2。`design.toml` / `scene.toml` 内容在 2 下不变（版本随三文件一致性提升）。

权威类型：

- [`crates/orbitx-config/src/rocket/mod.rs`](../crates/orbitx-config/src/rocket/mod.rs)
- [`crates/orbitx-config/src/planetary_scenario.rs`](../crates/orbitx-config/src/planetary_scenario.rs)
- [`crates/orbitx-config/src/body.rs`](../crates/orbitx-config/src/body.rs)
- 预设：[`crates/orbitx-config/presets/`](../crates/orbitx-config/presets/)

航天器组织（当前预设，对应未来 `sc_xxx/sim.toml`）= **火箭类定义**（`RocketConfig`）+ 运行时放置。旧 `ScenarioConfig` 混合文件不再作为环境入口。

```
RocketConfig.stages[]  ──►  StageSpec  ──►  Vessel
ShipConfig.class       ──►  选择哪个 RocketConfig
Assembly               =  Vec<Vessel>（底→顶）+ active
```

---

## rocket.toml

### 顶层 `RocketConfig`

```toml
name = "Falcon 9"
class = "Falcon9"

[[stages]]
# ... StageConfig，可重复多次
```

| 字段 | 类型 | 必填 | 描述 |
|------|------|------|------|
| `name` | string | 是 | 火箭名称 |
| `class` | string | 是 | 类名；场景 `ShipConfig.class` 引用此值 |
| `stages` | `StageConfig` 数组 | 是 | 级列表；同轴时通常底→顶；侧挂助推可插在列表中由 `dock_links` 连接 |
| `dock_links` | `DockLinkConfig[]`? | 否 | 显式对接边；缺省则运行时对相邻级做顶口↔底口自动对接 |

API：`RocketConfig::from_toml_str` / `to_toml_string` / `from_file` / `to_file`。

### 单级 `StageConfig`

| 字段 | 类型 | 必填 | 单位 | 默认 | 描述 |
|------|------|------|------|------|------|
| `name` | string | 是 | — | — | 级名称 |
| `dry_mass` | float | 是 | kg | — | 空重（不含燃料） |
| `dry_center` | `[x,y,z]` | 否 | m | `[0,0,0]` | 干质心（级体坐标；原点 = 满载质心） |
| `dry_inertia` | `[Ixx, Iyy, Izz]` | 否 | kg·m² | `[0,0,0]` | 干惯量对角线，绕 `dry_center` |
| `tanks` | `TankConfig[]` | 否 | — | `[]` | 推进剂储箱（级内罐池；载荷可空） |
| `thrusters` | `ThrusterConfig[]` | 否 | — | `[]` | 推进器列表；有动力级非空，载荷为空 |
| `length` | float | 是 | m | — | 级长度 |
| `radius` | float | 是 | m | — | 筒体外半径，不含翼 |
| `separation_impulse` | float | 是 | m/s | — | 分离时施加的脉冲速度 |
| `separation_tumble_rad_s` | float | 否 | rad/s | `0` | 分离姿态扰动：leave 体绕 `长轴 × 分离方向` 翻滚，鼻端外甩；径向侧挂填 `0.1–0.4`，轴向级间天然为零。**缺省 0 时运行时兜底 0.25**（仅侧挂径向分离生效；数据面建议显式填写） |
| `tidaldamp` | float | 否 | — | `0` | 重力梯度阻尼（Orbiter `tidaldamp`） |
| `structural` | 表 | 否 | — | 缺省不判定 | 结构承载能力（PLAN_2）：`max_dynamic_pressure_pa`/`max_temp_k`/`max_load_accel_mps2`/`max_touchdown_dv_mps`，投影端逐维聚合；判据见 [`STRUCTURAL_FAILURE.md`](STRUCTURAL_FAILURE.md) |
| `thermal` | 表 | 否 | — | 运行时默认涂层 | 级蒙皮热涂层（空间热平衡，schema 2 不变）：`solar_absorptivity` / `emissivity` / `areal_heat_capacity_j_m2k`，投影端按级内零件面积加权聚合（整流罩遮蔽罩内载荷）；见 [`STRUCTURAL_FAILURE.md`](STRUCTURAL_FAILURE.md) §3 |
| `rcs_thrusters[]` | 表数组? | 否 | — | 缺省省略（= 无 RCS） | **声明数据驱动 RCS**（payload_satbus 契约 v1.4；`rcs_max_thrust_n` 标量退役——「物理 = 外观单一真相源」，公式注入退役）。每项 `{pos: [f64;3], dir: [f64;3], thrust_n: float, role: RcsRole}`：喷口位置/推力方向（级体坐标，m/单位向量）、单喷口推力 [N]、role 组语义（冻结 12 枚举 **轴形字面量** `rot_x+`/`rot_x-`/`rot_y+`/`rot_y-`/`rot_z+`/`rot_z-`/`lin_x+`/`lin_x-`/`lin_y+`/`lin_y-`/`lin_z+`/`lin_z-`，语义形旧字面量 `pitch_up` 等已退役）。runtime 装配构造后每项 `Thruster::new(pos, dir, thrust_n, Isp 220 单组元肼)` + 按 role 映射组（同组多喷口合法）；**装载边界 z 翻转**（Godot 右手系声明 → orbitx 左手体架，`add_declared_rcs` 单一边界，dock 同待遇，2026-12-07 RCS_FRAME_AUDIT 裁定）；受 `rcs_enabled` 门控（缺省关）。数据源 = RcsComponent v2 `nozzles[]` / `rcs_nozzles.json`；含已退役键的旧档按未知键忽略 |
| `rcs_gas_kg` | float? | 否 | — | 缺省省略（= 无气 → 声明 RCS 零推） | **RCS 独立气源**（2026-12-07 v1.5「每级一罐」用户裁定）：级级独立肼池（单组元肼，Isp ≈220 s——神舟 RCS 锚点实为肼非冷气，astronautica+灰机双证；独立供给结构 = 独立肼池+高压气瓶挤压），**与主燃料罐池完全解耦**——不共池、不吃 `fuel_thrust_scale`/罐池 η；质量按与干重同位（dry_center）计入 mass/com/PMI；耗气 ṁ = F/(Isp·g0)；气尽 → RCS 独立归零。标定源 = `runs/SZ_PROP_CALIB/`（工程定值 50 kg）。写方 = exporter（Σ 级内成员 Rcs.gas_kg）；slice 遥测 `stages[].rcs_gas_percent`。耗气预算脚本 = `sim-rocket/docs/collab/payload_satbus/runs/RCS_FRAME_AUDIT/gas_budget.py` |
| `is_fairing_shell` | bool | 否 | — | `false` | 该级是罩瓣级（payload_satbus 契约，true 才写出）：消费方 = 结构遮蔽判定（[`STRUCTURAL_FAILURE.md`](STRUCTURAL_FAILURE.md) §2.5）/ 功能口投影 / `jettison_all` 目标解析 |
| `is_payload_unit` | bool | 否 | — | `false` | 该级是载荷体级（payload_satbus v8 分体契约，true 才写出）：消费方 = 释放载荷目标解析（`release_payload` M3 首个）/ 焦点迁移 ∧ RCS 激活翻沿（M7）/ 帆板驱动目标（全局首个）/ 功能口投影（v1.5 ∨ 罩瓣）/ 独立体身份（对接 P1.4c 预留）；导出端由 `PayloadUnit` 分体声明（`unit_id`）扩拆投影 |
| `cd_mach` | `[[mach, cd], …]` | 否 | — | 运行时默认火箭表 | 轴向阻力 Cd(M) 查表；有表或 `lifting_surfaces` 时走火箭气动路径（见 [`AERO.md`](AERO.md)） |
| `cn_alpha` | float? | 否 | 1/rad | 运行时 `2.0` | 势流小迎角斜率；力见 [`AERO.md`](AERO.md) |
| `lifting_surfaces` | `LiftingSurfaceConfig[]` | 否 | — | `[]` | 升力面；`[[stages.lifting_surfaces]]` |
| `docks` | `DockConfig[]`? | 否 | — | 自动顶/底 | 自定义对接口 |

火箭筒体 + 翼面算法与步进互斥规则见 [`AERO.md`](AERO.md)。

### 升力面 `LiftingSurfaceConfig`（`[[stages.lifting_surfaces]]`）

| 字段 | 类型 | 必填 | 单位 | 默认 | 描述 |
|------|------|------|------|------|------|
| `ref` | `[x,y,z]` | 是 | m | — | 压心（级体坐标；约翼中 / ¼ 弦） |
| `normal` | `[x,y,z]` | 是 | — | — | 翼面法向（「上」表面） |
| `chord_dir` | `[x,y,z]`? | 否 | — | 由法向与 −Y 推导 | 弦向（前缘→后缘） |
| `area` | float | 是 | m² | — | 翼平面面积 |
| `edge_area` | float | 否 | m² | `0` | 零升迎风窄缝（厚度 × 展长）；力见 [`AERO.md`](AERO.md) |
| `aspect_ratio` | float | 是 | — | — | 展弦比 |
| `cl_alpha` | float | 是 | 1/rad | — | CL/α |
| `cd0` | float | 否 | — | `0` | 保留；零升阻力由 `edge_area` 给出 |
| `alpha_stall0` | float? | 否 | rad | fixed≈18° / grid≈28° | 亚音速失速角 |
| `kind` | `"fixed"` \| `"grid"` | 否 | — | `"fixed"` | 翼面种类 |
| `deploy` | float | 否 | — | `1` | 当前展收 0..1（栅格） |
| `deploy_target` | float | 否 | — | `1` | 展收目标 |
| `deploy_rate` | float | 否 | 1/s | `0` | 展收限速；`0` = 瞬时 |

**已删除（无兼容路径）**：级级 `fuel_mass` / `inertia` / `thrust` / `isp` / `engine_pos` / `engine_dir` / `max_gimbal*`；推进器 `tank_id`。燃料一律 `[[stages.tanks]]`，本级引擎自动共享本级全部罐。

### 单罐 `TankConfig`（`[[stages.tanks]]`）

| 字段 | 类型 | 必填 | 单位 | 默认 | 描述 |
|------|------|------|------|------|------|
| `id` | u32 | 是 | — | — | 级内储箱 ID |
| `max_mass` | float | 是 | kg | — | 最大推进剂质量 |
| `mass` | float | 否 | kg | `max_mass` | 当前质量；缺省或负值 = 满罐 |
| `pos` | `[x,y,z]` | 是 | m | — | 满燃料质心（级体坐标） |
| `inertia` | `[Ixx, Iyy, Izz]` | 是 | kg·m² | — | 满罐主惯量，绕 `pos`；烧耗按 `mass/max` 线性缩放 |
| `efficiency` | float | 否 | — | `1.0` | 燃烧效率；罐池 η 按质量加权 |

### 单台 `ThrusterConfig`（`[[stages.thrusters]]`）

| 字段 | 类型 | 必填 | 单位 | 默认 | 描述 |
|------|------|------|------|------|------|
| `pos` | `[x,y,z]` | 是 | m | — | 体坐标系位置 |
| `dir` | `[x,y,z]` | 是 | — | — | 推力方向（单位向量） |
| `thrust` | float | 是 | N | — | **真空**最大推力 |
| `isp` | float | 是 | s | — | **真空**比冲 |
| `thrust_sl` | float? | 否 | N | — | 海平面推力（与 `isp_sl` 用于推导 `pfac`） |
| `isp_sl` | float? | 否 | s | — | 海平面比冲 |
| `max_gimbal` | float | 否 | rad | `0` | TVC 最大偏转角 |
| `max_gimbal_rate` | float | 否 | rad/s | `0` | TVC 最大偏转角速率 |
| `gimbal_axis` | `[x,y,z]` | 否 | — | `[1,0,0]` | TVC 偏转轴 |
| `throttle_rate` | float | 否 | 1/s | `0` | 节流斜坡最大速率（开度分数/秒）；`0` = 瞬时。液体缺公开数据时预设用标准代理 `0.8`（≈ CECE）；**固体**用 `0`（开/关 only） |

加载时由真空/海平面双点收成 Orbiter 式 `pfac`：`Isp(p)=Isp₀·(1−p·pfac)`。仅真空级可省略双点（`pfac=0`）。无 `tank_id`：本级全部引擎共享本级全部 `tanks`。

### `DockConfig`

| 字段 | 类型 | 描述 |
|------|------|------|
| `pos` | `[x,y,z]` | 体坐标系口位置 [m] |
| `dir` | `[x,y,z]` | 接近方向（单位向量，指向外） |
| `rot` | `[x,y,z]` | 滚转对齐参考（单位向量） |

### `DockLinkConfig`（火箭顶层 `dock_links`）

| 字段 | 类型 | 描述 |
|------|------|------|
| `stage` | usize | 本侧级在 `stages` 中的下标 |
| `port` | usize | 本侧端口下标 |
| `remote_stage` | usize | 对方级下标 |
| `remote_port` | usize | 对方端口下标 |

### 罩瓣级示例（payload_satbus）

罩瓣级（F1/F2）由 simrocket 导出端扩拆合成（03 §2.3）：`is_fairing_shell = true` +
分离冲量/翻滚显式写出（**勿依赖兜底**——缺省 0 运行时兜底 0.25 rad/s，罩瓣铰链
外摆取惯例带内 0.35，见 [`CONFIG_TOML.md`](CONFIG_TOML.md) `separation_tumble_rad_s`
行与 `orbitx_pending.md`）：

```toml
[[stages]]
name = "F1"
dry_mass = 500.0            # 罩瓣质量（FairingComponent.shells[].mass_kg 投影）
length = 10.7
radius = 1.9
separation_impulse = 2.5    # 分离冲量（undock leave 体分离速度源）
separation_tumble_rad_s = 0.35   # 显式写出——0.1–0.4 惯例带内建议值，勿依赖兜底
is_fairing_shell = true     # 罩瓣级标记（结构遮蔽/功能口/jettison 目标解析消费）
cd_mach = [[0.0, 0.35], [1.1, 0.9], [2.5, 0.5]]
structural = { max_dynamic_pressure_pa = 45000.0, max_temp_k = 450.0, max_load_accel_mps2 = 19.2, max_touchdown_dv_mps = 6.0 }
```

载荷模块级带 `rcs_thrusters[]` 声明喷口（RCS 消费入口，见 StageConfig 表；
数据源 RcsComponent v2 `nozzles[]` / `rcs_nozzles.json` 40 项 8pod×5）。

### 约定

- **体坐标**：火箭纵轴沿 **+Y（朝顶）**。发动机通常在底部（`pos.y < 0`），`dir` 常为 `[0, 1, 0]`。
- **多机**：每台发动机一条 `[[stages.thrusters]]`；**侧挂助推应单独成级 + `dock_links`**（见 CZ-2F）。
- **侧挂**：径向 `dir` 的 `docks` + `dock_links`；运行时走 Dock→组合体刚体（`Assembly`）。
  口方向语义 = **贴合面法线（进近方向，对齐 Orbiter `approach direction`）**：径向
  dock 的 `dir` 必须垂直于本级纵轴、两端口反向共线——并联点火/侧挂叶识别
  （`is_lateral_on_mate` 的 >60° 判据）依赖该约定；带轴向分量的斜向 `dir` 会被
  误判为同轴堆叠，导致侧挂助推不进 lit 集、无推力。
- **载荷级**：`thrusters = []`，`tanks = []`。
- **变质量**：步初冻结 `m` / COM / `I` / 推力 / `p_amb`（含燃料不足统一折扣 `s`）；步末按罐池质量比例扣油并刷新 PMI。
- **大气**（`body.toml` / `AtmosphereConfig`）：`model = "us76" | "exponential" | "none"`；地球默认 `us76`。

### 模板

```toml
name = "Example Rocket"
class = "ExampleRocket"

[[stages]]
name = "S1"
dry_mass = 1000.0
dry_center = [0.0, -1.67, 0.0]
dry_inertia = [1.0e4, 500.0, 1.0e4]
length = 10.0
radius = 1.0
separation_impulse = 2.0
cd_mach = [
  [0.0, 0.30],
  [0.9, 0.55],
  [1.1, 0.95],
  [5.0, 0.35],
]

[[stages.tanks]]
id = 0
max_mass = 5000.0
pos = [0.0, 0.33, 0.0]
inertia = [2.0e4, 2000.0, 2.0e4]
efficiency = 1.0

[[stages.thrusters]]
pos = [0.0, -5.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 110000.0      # 真空
isp = 310.0
thrust_sl = 100000.0   # 海平面（推导 pfac）
isp_sl = 280.0
max_gimbal = 0.087
max_gimbal_rate = 0.17
throttle_rate = 0.8    # [1/s] 液体标准代理；固体用 0
```

---

## scenario.toml

### 顶层 `ScenarioConfig`

```toml
[environment]
system = "Sol"
mjd = 52345.5

[focus]
ship = "Falcon-9"

[camera]   # 可选
[hud]      # 可选

[[ships]]
# ... ShipConfig，可重复多次
```

| 字段 | 类型 | 必填 | 描述 |
|------|------|------|------|
| `environment` | `Environment` | 是 | 模拟环境（行星系与起始时间） |
| `focus` | `Focus` | 是 | 相机焦点（跟随的飞船） |
| `camera` | `CameraConfig` | 否 | 相机配置 |
| `hud` | `HudConfig` | 否 | HUD 配置 |
| `ships` | `ShipConfig` 数组 | 是 | 飞船列表 |

### `Environment` / `Focus`

| 结构 | 字段 | 类型 | 单位 | 描述 |
|------|------|------|------|------|
| Environment | `system` | string | — | 行星系名称（如 `"Sol"`） |
| | `mjd` | float | MJD | 模拟开始时间 |
| Focus | `ship` | string | — | 相机跟随的飞船名称；须匹配某个 `ships[].name` |

### `CameraConfig`（可选）

| 字段 | 类型 | 默认 | 单位 | 描述 |
|------|------|------|------|------|
| `target` | string | （必填） | — | 相机目标（天体或飞船名） |
| `mode` | string | `"external"` | — | 相机模式 |
| `distance` | float | `300` | m | 距离 |
| `azimuth` | float | `0` | rad | 方位角 |
| `elevation` | float | `0` | rad | 仰角 |
| `fov` | float | `45` | deg | 视场角 |

### `HudConfig`（可选）

| 字段 | 类型 | 描述 |
|------|------|------|
| `mode` | string | HUD 模式：`"surface"` \| `"orbit"` \| `"docking"` |

### `ShipConfig`

场景**不内嵌**级参数；通过 `class` 选择火箭类文件。

| 字段 | 类型 | 条件 | 单位 | 描述 |
|------|------|------|------|------|
| `name` | string | 必填 | — | 飞船名称 |
| `class` | string | 必填 | — | 类名（对应 `RocketConfig.class`） |
| `status` | string | 必填 | — | 状态：`"landed"` \| `"orbiting"` |
| `body` | string | 必填 | — | 参考天体 |
| `longitude` | float? | landed | deg | 着陆经度 |
| `latitude` | float? | landed | deg | 着陆纬度 |
| `heading` | float? | landed | deg | 着陆朝向 |
| `altitude` | float? | landed | m | 着陆地面高度 |
| `rpos` | `[x,y,z]`? | orbiting | m | 轨道位置（相对参考天体） |
| `rvel` | `[x,y,z]`? | orbiting | m/s | 轨道速度 |
| `arot` | `[x,y,z]`? | 可选 | deg | 姿态欧拉角 |
| `fuel_level` | float[]? | 可选 | 0..1 | 各燃料罐/级液位（按级顺序） |
| `dock_info` | `DockInfo[]`? | 可选 | — | 对接信息列表 |

### `DockInfo`

```toml
dock_info = [
  { port = 0, remote_port = 1, vessel = "ISS" },
]
```

| 字段 | 类型 | 描述 |
|------|------|------|
| `port` | u32 | 本方端口索引 |
| `remote_port` | u32 | 对方端口索引 |
| `vessel` | string | 对方飞船名称 |

---

## 发射台 `lp_xxx.toml`（`schema = 2`）

权威类型：[`crates/orbitx-config/src/launchpad.rs`](../crates/orbitx-config/src/launchpad.rs)。orbitx 与 Godot 共用；runtime 以 `--launchpad <PATH> [--pad <台位名>] [--heading-deg <度>]` 指定且**必填**（runtime 不内置默认发射场，未传报错）；`orbitx-cli` 同名透传，未传参时默认单源 [`sim-rocket/launchpads/lp_default.toml`](../../sim-rocket/launchpads/lp_default.toml)（默认发射场，场区内容为海南文昌）。任务文件落地后只需透传路径。**缺口标注（2026-10-28）**：发射场资产（塔架/台体/钢网等）尚无碰撞体映射、不参与物理步进——P5（真实接触）落地时需扩展 lp schema（如 `[[colliders]]`）。

| 字段 | 类型 | 必填 | 描述 |
|------|------|------|------|
| `schema` | int | 是 | 文件版本，本轮 = 2（通用规则见上；schema 1 无 `base_elevation_m`，按版本过旧拒绝） |
| `name` | string | 是 | 发射场名 |
| `body` | string | 是 | 经纬度所属天体名，须在 scenario 天体表中（架构多天体；本轮仅主天体可摆放/飞行，非主天体在构建时明确报错） |
| `latitude_deg` / `longitude_deg` | float | 是 | 场原点经纬度（度，f64；Godot 渲染定位与 orbitx 逻辑原点共用） |
| `base_elevation_m` | float | 是 | **发射场底部高程**（场坪绝对地面高，相对天体高程球 `R_elev`，与全球包同口径）；当地坐标系原点立在该平面上 |
| `pads` | `PadConfig[]` | 是 | 台位列表（≥1，名唯一） |
| `pad_area` | `PadAreaConfig?` | 否 | **场坪填平域**（schema 2 增量段，2026-10-25）：圆域强制填平 + 过渡带羽化，最终裁决层（见下「高度模型」与 [`SURFACE_RUNTIME.md`](SURFACE_RUNTIME.md) §7.1） |
| `elevation_override` | string? | 否 | 覆盖网格数据文件（相对 lp 目录；f32 小端行主序，row0 = 北缘） |
| `grid_cell_m` / `grid_width` / `grid_height` | float/int | 覆盖时必填 | 格距（m）与节点宽高；四者须同时出现 |

`PadAreaConfig`（`[pad_area]`，与 Godot 侧 shader **同式统一公式**，双端一字不差）：

| 字段 | 类型 | 默认 | 描述 |
|------|------|------|------|
| `center_enu_m` | `[east, north]` | `[0,0]` | 圆心相对场原点的 ENU 偏移（m） |
| `radius_m` | float | — | 填平半径（m，正有限） |
| `blend_m` | float | `0` | 过渡带宽度（m，非负；0 = 硬边界） |

公式：`t = clamp((dist − radius_m)/blend_m, 0, 1); h = lerp(base_elevation_m, h_底层采样, t)`；`dist` = 查询点相对圆心 ENU 东/北范数。域内强制 `h = base_elevation_m`（**填平**，含水面）、法向 = ENU up、分类恒陆地；过渡带法向/分类维持底层采样；域外原样、边界按构造连续。

`PadConfig`（`[[pads]]`）：

| 字段 | 类型 | 默认 | 描述 |
|------|------|------|------|
| `name` | string | — | 台位名（场内唯一） |
| `axis_offset_m` | `[east, north, up]` | `[0,0,0]` | 发射轴基点在场原点 ENU 系的偏移（m）；**`up` = 台架高度**（台架顶面高出发射场底部平面的高度）；有覆盖时东/北须在足迹内 |
| `axis_dir` | `[east, north, up]` | `[0,0,1]` | 发射轴方向（加载时归一化；竖直即 `[0,0,1]`） |
| `heading_deg` | float | `0` | 绕发射轴方位（度）；`--heading-deg` 可覆盖（借鉴 Orbiter `BASE 基地:台号` + `HEADING` 语义） |

**高度模型**：发射场底部高程是场坪的权威高程。局部高程对齐在采样层做：覆盖网格足迹内地形高截平为 `min(高程, base_elevation_m)`（只截高、不填低；水面高与水陆分类不处理，由地表包独立水面层负责；无覆盖网格时不做面状对齐）；有 `[pad_area]` 时其作为**最终裁决层**在截平之后生效（域内强制填平，公式见上表）。台位支持面（火箭底部落点）不走地形采样，直接按发射场坐标系换算：支持面地心半径 = `R_elev + base_elevation_m + axis_offset_m[2]`；地形低于场坪时台架等效架空。加载时各台位点全球高程与 `base_elevation_m` 比对，超差 >5 m 仅告警。摆放与触地判定一律以箭体**底部净间隙**为口径（台上间隙 = 台架高度），不再用质心高度。

覆盖网格值 = 相对高程球的绝对地面高（m），与全球包接触高同口径；合成（足迹内硬切换）、一致性规范与黄金夹具见 [`SURFACE_RUNTIME.md`](SURFACE_RUNTIME.md) §7。示例：[`presets/lp_cape.toml`](../crates/orbitx-config/presets/lp_cape.toml)（合成演示数据，网格由同目录 `gen_lp_example_grid.py` 生成）。

**单源（2026-10-28 收敛）**：唯一副本 **`sim-rocket/launchpads/lp_default.toml`**（显示名「默认发射场」，场区内容海南文昌；工程目录内、随包导出分发到各平台，`build_channel` 从 `sim-rocket/launchpads/` 旁路拷贝）。task 文件以 `launchpad = "launchpads/lp_default.toml"` 相对 `res://` 引用，经 globalize 后透传 runtime。**orbitx 侧不再存副本**：`presets/lp_wenchang.toml` 已删；`orbitx-cli` 未传 `--launchpad` 时按 workspace 布局候选指向单源（见 `orbitx-cli/src/main.rs resolve_launchpad`）。

---

## 任务文件 `task_xxx.toml`（P4.5 最小版）

权威读取：sim-rocket `SessionTask`（gdext，toml crate）。位置 **`sim-rocket/tasks/task_<id>.toml`**（随包分发；`exclude_filter` 不裁剪）。关卡/任务场景共用统一沙盒（`core/scenes/solar_sandbox.tscn`），差异只在 task 文件。

```toml
schema = 1
name = "任务测试"
spacecraft = ""              # 航天器**目录**：空 = 由上层显式指定（沙盒不允许无火箭）；
                             # 非空 = 目录路径（相对 res:// / user:// 或绝对）
launchpad = "launchpads/lp_default.toml"   # 相对 res:// 或绝对路径
scenario = "earth"
surface_tier = 1             # 0=low / 1=medium / 2=high（地表包与 working_max_level 联动）
surface_working_max_level = 3   # 可选；缺省按 tier 映射（2/3/4）
recorder_enabled = true       # 缺省 true（R10：沙盒类会话默认开）；显式 false 关闭
control = "target"
# 工作流文件（相对 spacecraft 目录；空/缺省 = 弹窗置灰该工作流选项）。
# 本体工坊固定名；DLC 竞赛任务由设计产物派生三段通式名（见下「工作流档案文件名」）。
workflow_target = "wf_target.toml"
workflow_super = "wf_super.toml"
```

| 字段 | 类型 | 必填 | 说明 |
|------|------|------|------|
| `schema` | int | 是 | 文件版本（本轮 1） |
| `name` | string | 是 | 任务名（UI/日志） |
| `spacecraft` | string | 否 | **航天器目录**引用。空 = 由入口层显式指定（两类来源：用户自选 `spacecraft/sc_<class>/`、设计工坊测试 `spacecraft/sc_cache/`）；非空 = 目录路径。各功能按需加载目录内文件：orbitx 读 `<dir>/sim.toml`（`--rocket`）、Godot 读 `<dir>/scene.toml`（缺失→占位）。**沙盒不允许没有火箭**：最终解析不出目录 = 进场失败报错，无暗默认回退 |
| `launchpad` | string | 是 | lp 路径（相对 `res://` 或绝对） |
| `scenario` | string | 否 | 环境别名/路径（默认 `earth`） |
| `surface_tier` | int | 否 | 地表包质量档（默认 1） |
| `surface_working_max_level` | int | 否 | 物理工作集最大层级（默认按 tier） |
| `recorder_enabled` | bool | 否 | 黑匣子（缺省 true，R10：沙盒类会话默认开；显式 false 关闭。录制链路与「无黑匣子会话」语义见 sim-rocket `docs/AGENT.md`） |
| `control` | string | 否 | `target`（默认） |
| `workflow_target` | string | 否 | 目标工作流文件，相对 spacecraft 目录解析（选中「目标工作流」时以 `--workflow` 代替 `--control`，互斥）。空/缺省/文件不存在 → 控制方式弹窗该项置灰。显式键未命中时按形态兜底：DLC 任务（`task_id` 存在）查通式名 `wf_target_base_<task>.toml`，本体 / 无任务上下文查固定名 `wf_target.toml`（编辑器保存产物）。文件必须**落盘 spacecraft 目录**（导出包 .pck 内文件 runtime 独立进程读不到；`res://tasks/` 仅 dev 态磁盘兜底） |
| `workflow_super` | string | 否 | 超级工作流文件，同上（DLC 任务兜底 `wf_super_addon_<task>.toml`；本体兜底固定名 `wf_super.toml`）。DLC 文件为**叠加形态**：引用头 `base` + `entry_link` + 增量段，运行时读同目录基础文件拼接合成（见下「工作流档案文件名」） |

任务目标/可视化内容（任务层挂载 `MissionContent`）后续版本扩展；未知字段 serde 忽略，文件可扩展。

### 工作流档案文件名（双形态，C5 裁定 2026-11-16）

| 形态 | 文件名 | 内容 |
|------|--------|------|
| 本体工坊 | `wf_target.toml` / `wf_super.toml` | 单文件整图，固定名零迁移（两者都在时默认打开 Target） |
| DLC base 层（第 1 个任务） | `wf_<kind>_base_<任务id>.toml` | 完整程序，可被叠加文件引用；叠加文件不含其任何节点。小学组唯一产物 |
| DLC addon 层（第 2 个及以后任务） | `wf_<kind>_addon_<任务id>.toml` | 引用头（`base` + `entry_link`）+ 增量段，非整图 |

- 三段通式 `wf_<kind>_<base|addon>_<任务id>.toml`：第一段 = 控制模式 kind
  （target = TargetWorkFlow 引导 / super = SuperWorkFlow 直驱；**由组别级别唯一决定**——
  basic→target / advanced→super，与任务序号无关，同组别所有任务 kind 相同），第二段 =
  层角色（base = 完整程序 / addon = 叠加文件；**由任务序号决定**），第三段 = DLC 任务 id。
  **前缀必须等于文件内 `kind`**。
- 形态判据 = IR 结构性：文件有无 `base` 键——无 = 完整程序（单文件直载）；有 = 叠加
  文件（读引用头拼接合成）。**合成要求两层 kind 相同**。合成与校验规则见
  [`WORKFLOW.md`](WORKFLOW.md) §9.1，DLC 侧编辑器 / 交互锁契约见 sim-rocket
  [`DESIGN_SCENE_EXTENSION.md`](../../sim-rocket/docs/DESIGN_SCENE_EXTENSION.md) E13
  与 [`COMPETITION.md`](../../sim-rocket/docs/COMPETITION.md) §8/§9。
- 存量兼容（仅 DLC 竞赛池）：旧固定名 `wf_target.toml` 在期望 kind=target 且层=base 时
  首次解析直接改名为 `wf_target_base_<task>.toml`（内容零变化；改名 IO 失败回落旧名直载）；
  期望 kind=super 时报「编排类型与组别不符」不改写（旧 target 产物在高级组 = 驱动类型错配）。
  旧
  `wf_super.toml` 是 C3b 整图存量，与叠加文件语义不同——明确报错提示手工处理，
  不静默忽略、不自动拆分。本体工坊固定名不受影响。

---

## 配置 → 运行时边界

| 配置侧 | 运行时（`orbitx-vessel`） |
|--------|---------------------------|
| `RocketConfig` | 无直接类型；展开为 `Vec<StageSpec>` |
| `StageConfig` | `StageSpec` → `Vessel` |
| `thrust` + 引擎几何 | **一个**带 TVC 的主推（`thrust > 0`）；否则无发动机 |
| `inertia`（kg·m²） | `Vessel.pmi`（归一化 m²） |
| （自动） | 按 `length` 生成顶/底对接端口 |
| （无） | 多储箱、RCS、气动、触地——仅 API / 代码配置 |

转换发生在消费方（如 `orbitx-cli`），不在 `orbitx-config` crate 内。

`fuel_level` 表达场景意图；写回各罐 `mass`（按级内 max 比例）属延期项，当前加载不生效。

---

## 预制航天器参考

预设目录：[`crates/orbitx-config/presets/`](../crates/orbitx-config/presets/)。

### TOML 火箭类

| 文件 | name | class | 级数 | 级名（底→顶） | 一级推力 / Isp | 直径 (2r) | TVC | 备注 |
|------|------|-------|------|---------------|----------------|-----------|-----|------|
| `falcon9.toml` | Falcon 9 | `Falcon9` | 3 | F9-S1, F9-S2, Payload | 7.61 MN / 282 s | 3.7 m | 有 | 与 vessel Rust 预设对齐 |
| `saturn_v.toml` | Saturn V | `SaturnV` | 4 | S-IC, S-II, S-IVB, CSM-LM | 34.5 MN / 263 s | 10 m | 有 | 与 vessel Rust 预设对齐 |
| `long_march_2f.toml` | 长征二号F | `LongMarch2F` | 7 | CZ2F-S1, S2, Shenzhou, 4×Booster | 芯 2.962 MN + 助推 4×0.740 MN | 芯 6.7 m | 有 | Y 型公开资料近似；侧挂 Dock；见下方数据来源 |
| `long_march_5.toml` | 长征五号 | `LongMarch5` | 3 | CZ5-S1, CZ5-S2, Payload | 12 MN / 300 s | 10 m | 有 | 助推折入一级 |
| `long_march_7.toml` | 长征七号 | `LongMarch7` | 3 | CZ7-S1, CZ7-S2, Tianzhou | 7.2 MN / 310 s | 6.7 m | 有 | 载荷=天舟 |
| `long_march_9.toml` | 长征九号 | `LongMarch9` | 4 | CZ9-S1, CZ9-S2, CZ9-S3, Payload | 30 MN / 315 s | 10 m | 有 | 估算/规划参数 |

### 场景预制

| 文件 | 飞船实例 | class | status | 说明 |
|------|----------|-------|--------|------|
| `launch_scenario.toml` | `Falcon-9` | `Falcon9` | landed（赤道） | `fuel_level = [1.0, 1.0, 0.0]` |

### Rust 运行时预设（非 TOML）

见 [`crates/orbitx-vessel/src/presets.rs`](../crates/orbitx-vessel/src/presets.rs)：

| API | 对应 class | 说明 |
|-----|------------|------|
| `presets::falcon9()` | `Falcon9` | 数值与 `falcon9.toml` 基本一致；单元测试主用 |
| `presets::saturn_v()` | `SaturnV` | 同上 |
| `configure_default_aero` | — | 为 Vessel 填阻力等；**无 TOML 字段** |

长征系列**没有** `presets::long_march_*()`，仅通过 TOML / CLI 加载。

改 TOML **不会**自动更新 `orbitx-vessel/presets.rs`；维护 Falcon 9 / Saturn V 时需两边对照。

### CLI / Runtime 内置别名

`cargo run -p orbitx-cli -- <alias>` 与 `cargo run -p orbitx-runtime -- --rocket <alias>` 共用 [`orbitx-config`](../crates/orbitx-config/src/rocket/builtin/mod.rs) 别名表：

| 别名 | 嵌入的 TOML |
|------|-------------|
| `falcon9` | `falcon9.toml` |
| `saturnv` | `saturn_v.toml` |
| `lm5` | `long_march_5.toml` |
| `lm2f` | `long_march_2f.toml` |
| `lm7` | `long_march_7.toml` |
| `lm9` | `long_march_9.toml` |

复现测试覆盖 Falcon 9 / Saturn V 的 TOML → 轨迹全链路。

### 长征二号F 数据来源与控制分层

`long_march_2f.toml` 取 **CZ-2F 载人 Y 型**公开汇总（起飞质量约 479.8 t、起飞推力约 5923 kN），非遥测级。主要出处：

1. [国家航天局 · 长征二号F](https://www.cnsa.gov.cn/n6758824/n6759008/n6759011/c6794041/content.html)（总体质量、尺寸）
2. [中国航天科技集团公开介绍](https://m.spacechina.com/n146/n238/n12985/c3961203/content.html)
3. [中文维基 · 长征二号F运载火箭](https://zh.wikipedia.org/zh-hans/长征二号F运载火箭)（分级干/总重、YF-20 / YF-24B）

逃逸塔/整流罩未单独成 vessel，与官方总重差额并入载荷干重。Orbiter 树内无 CZ-2F 配置。

**油门组合与分离顺序**由上层控制决定（物理层仅单船 `set_throttle` / `undock`）。`orbitx-cli` 过渡策略：`SyncPrimary` 按对接图同步 lit（`active` ∪ 侧挂有推叶；同轴非 lit 有推油门为 0，分离后随 `active` 切换）；侧挂叶优先分离。`active` 仍为单主控指针，侧挂点火显示为 `FIRING` 而非第二个 `ACTIVE`。

规划中的 **`orbitx-controller`**（经 **Runtime** 调度）承接此类逻辑；产品四档（手飞 / 目标导向 / TargetWorkFlow / SuperWorkFlow）见 [`ARCHITECTURE.md`](ARCHITECTURE.md)。cli `control` 仅为过渡实现。

### 建模注意

- 侧挂助推：用 `docks` + `dock_links` 建独立 vessel（CZ-2F）；长征五号等仍可暂时折进一级。
- 末级载荷：`thrusters = []`，只保留质量与外形。
- 双数据源：`Falcon9` / `SaturnV` 同时存在于 TOML 与 Rust `presets`。

---

## 完整示例

### `falcon9.toml`（节选）

```toml
name = "Falcon 9"
class = "Falcon9"

[[stages]]
name = "F9-S1"
dry_mass = 25600.0
dry_center = [0.0, -1.88, 0.0]
dry_inertia = [4.73e6, 4.38e4, 4.73e6]
length = 47.0
radius = 1.85
separation_impulse = 3.0

[[stages.tanks]]
id = 0
max_mass = 411000.0
pos = [0.0, 0.12, 0.0]
inertia = [3.74e7, 7.03e5, 3.74e7]
# 9×Merlin：见 presets/falcon9.toml 中完整 thrusters 列表
[[stages.thrusters]]
pos = [0.0, -23.5, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 914000.0
isp = 311.0
thrust_sl = 845000.0
isp_sl = 282.0
max_gimbal = 0.122
max_gimbal_rate = 0.35

[[stages]]
name = "F9-S2"
dry_mass = 4000.0
# … dry_center / dry_inertia / [[stages.tanks]] 见 presets/falcon9.toml
length = 14.0
radius = 1.85
separation_impulse = 2.0
[[stages.thrusters]]
pos = [0.0, -7.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 934000.0
isp = 348.0
max_gimbal = 0.087
max_gimbal_rate = 0.17

[[stages]]
name = "Payload"
dry_mass = 22800.0
length = 5.0
radius = 1.85
separation_impulse = 1.0
thrusters = []
tanks = []
```

### `launch_scenario.toml`（节选）

```toml
[environment]
system = "Sol"
mjd = 52345.5

[focus]
ship = "Falcon-9"

[camera]
target = "Earth"
mode = "external"
distance = 300.0
azimuth = 0.0
elevation = 0.3
fov = 45.0

[hud]
mode = "surface"

[[ships]]
name = "Falcon-9"
class = "Falcon9"
status = "landed"
body = "Earth"
longitude = 0.0
latitude = 0.0
heading = 90.0
altitude = 2.5
fuel_level = [1.0, 1.0, 0.0]
```

---

## 控制工作流（Control Workflow）

`orbitx-controller`（P4.1）落地两档工作流 TOML：`TargetWorkFlow`（模式 c，简易目标导向）与
`SuperWorkFlow`（模式 d，复杂自动控制）。权威类型与解析见
[`crates/orbitx-controller/src/workflow/mod.rs`](../crates/orbitx-controller/src/workflow/mod.rs)；
四档控制分层与产品闭环见 [`ARCHITECTURE.md`](ARCHITECTURE.md) 与 [`CONTROLLER.md`](CONTROLLER.md)。

**图编排产品模型与图 IR（`[[nodes]]` / `[[edges]]`）**见 [`WORKFLOW.md`](WORKFLOW.md) §9；排期 [`ROADMAP_WORKFLOW.md`](ROADMAP_WORKFLOW.md)。下列 `[[phases]]` / `[[steps]]` 为**现行线性骨架**（与图 IR 不同文件、不混写）；迁移期仍可加载，新产品主路径以图 IR 为准。

### `TargetWorkFlow`（`kind = "target"`）

按 `[[phases]]` 序列化目标 + 过渡条件；满足过渡即进入下一阶段。末段可不写 `transition`（永驻）。

```toml
kind = "target"
name = "falcon9-ascent"

[[phases]]
mode = "vertical_hold"
throttle = 1.0
transition = { kind = "altitude", op = "gt", value = 10000.0 }

[[phases]]
mode = "gravity_turn"
throttle = 1.0
kick_pitch = 0.0
kick_yaw = 0.087
kick_rate = 0.05
transition = { kind = "altitude", op = "gt", value = 80000.0 }

[[phases]]
mode = "prograde_hold"
throttle = 1.0
```

`mode` 取值与字段：

| mode | 字段 | 说明 |
|------|------|------|
| `vertical_hold` | `throttle` | 保竖直（pitch/yaw 目标 = 0） |
| `pitch_to` | `pitch`, `yaw`, `throttle` | 朝指定俯仰/偏航角 [rad] |
| `nose_to` | `azimuth`, `elevation`, `throttle` | 罗盘机头指向：`azimuth` 方位角 0=北顺时针 [rad]（随星球自转每 tick 重投影）、`elevation` 仰角 [rad]（±90° 极点塌缩就近极竖直）；roll 无 TOML 入口（无滚转执行机构）。详见 CONTROLLER「NoseTo」 |
| `prograde_hold` | `throttle` | 沿速度方向 |
| `retrograde_hold` | `throttle` | 反速度方向 |
| `gravity_turn` | `throttle`, `kick_pitch`, `kick_yaw`, `kick_rate`, `min_alt`, `min_speed` | 标准重力转向。过 `min_alt`（默认 500 m）和 `min_speed`（默认 50 m/s）后，姿态指令沿 `(kick_pitch, kick_yaw)` 按 `kick_rate`（默认 0.05 rad/s）爬升，播种段用原来的 TVC 跟随该指令。地速在播种方向上的倾角为正（水平投影对垂直地速的 `atan2`）且机头到位后，仍用原来的 TVC 对齐地面速度，直到箭体接近水平。默认 `kick_pitch` 0、`kick_yaw` 约 +5°，在默认赤道台上朝当地向东。 |

`transition` 为单条谓词 `{ kind, op, value }`（与图 `terms[]` 元素同形；无 `combine`）：

| kind | 单位 | 切片字段 |
|------|------|----------|
| `altitude` | m（距地表） | `focus.altitude` |
| `speed` | m/s（对地速率） | `focus.speed` |
| `v_vert` | m/s | `focus.v_vert` |
| `v_horiz` | m/s | `focus.v_horiz` |
| `apoapsis` | m（距地表） | `orbit.ap_alt` |
| `periapsis` | m（距地表） | `orbit.pe_alt` |
| `fuel_pct` | %（0..100，整箭） | `focus.fuel_pct` |
| `stage_fuel_pct` | %（0..100，所属主节点的级） | `stages` 中 `name` 与该级相同的 `fuel_pct`。线性工作流没有所属级，这条为假 |
| `dynamic_pressure` | Pa | `focus.env.dynamic_pressure` |
| `static_pressure` | Pa | `focus.env.pressure` |
| `density` | kg/m³ | `focus.env.density` |
| `mach` | — | `focus.env.mach` |
| `twr` | — | `focus.twr` |
| `time` | s（当前阶段累计时长） | 不在切片上 |
| `tip_angle` | rad | `focus.tip` |
| `pitch` / `yaw` / `roll` | rad | `focus` 同名字段 |
| `aoa` | rad | `focus.aoa` |
| `pitch_rate` / `yaw_rate` / `roll_rate` | rad/s | `focus.omega` 的 x / z / y |
| `tvc_pitch` / `tvc_yaw` | rad | `focus.gimbal_pitch` / `gimbal_yaw` |
| `throttle` | 0..1 | `focus.throttle` |

除 `time` 外都读上一步切片。第一步切片未就绪时这些条件为假。不再用 `mu` 现算远近地点。

`op` ∈ `gt`\|`lt`\|`gte`\|`lte`\|`eq`（`eq` 相对容差）。

### `SuperWorkFlow`（`kind = "super"`）

按 `[[steps]]` 序列命令执行器；即时命令（`throttle` / `tvc` / `rcs` / `separate`）执行一次后下一
tick 推进，`wait` 持续 `duration` 后推进。**P4.1 骨架**：完整的「子控制器舰队 + 连续姿态保持 +
分离派生子控制器 + 入轨自动驾驶」留待 P4.2+（见 [`ROADMAP.md`](ROADMAP.md)）。

```toml
kind = "super"
name = "falcon9-full"

[[steps]]
action = "throttle"
group = "Core"
level = 1.0

[[steps]]
action = "tvc"
group = "Core-tvc"
pitch = 0.0
yaw = 0.0

[[steps]]
action = "wait"
duration = 5.0

[[steps]]
action = "separate"
point = "Booster-sep-0"
```

`action` 取值与字段：

| action | 字段 | 说明 |
|--------|------|------|
| `throttle` | `group`, `level` | 设指定 throttle group（单船）油门；`level ∈ [0,1]` |
| `tvc` | `group`, `pitch`, `yaw` | 设指定 tvc 组目标角 [rad] |
| `rcs` | `group`, `axis`, `level` | 设指定 rcs 组；`axis ∈ {pitch, yaw, bank}` |
| `separate` | `point` | 执行分离点；分离后工作流自动重建主 caps |
| `jettison` | （无） | 抛罩（payload_satbus R-3）：全抛装配内全部 `is_fairing_shell && !detached` 罩瓣级；无罩瓣 = 零操作零错误；重复触发幂等（图驱动层另有 once 锁存）；无 stage 绑定 = 全局解析 |
| `release_payload` | （无） | 释放载荷（payload_satbus v8）：undock 装配内首个 `is_payload_unit && !detached` 且有连接口的级（M3 单载荷语义）；罩门禁——装配存在未抛罩瓣 → 拒绝（warn 后空推进）；undock 前切 `active` 焦点迁移；命中才重建 caps。**无线性 `solar_*` step**（帆板仅图 IR ActionDrive，hold 型） |
| `wait` | `duration` | 等待 `duration` 秒后推进（`duration ≥ 0`） |

`group` / `point` 的 id 由 `ControlCapability` 从 `Assembly` 自动派生（`{vessel}` / `{vessel}-tvc` /
`{vessel}-{group_type}` / `{vessel}-sep-{port}` 等），见 [`CONTROLLER.md`](CONTROLLER.md)。

---

## 航天器三文件（`sc_<class>/`）

由 sim-rocket 侧 `AssemblyExporter` 从设计场景的火箭树投影写出（见 [`sim-rocket/docs/assembly_model.md`](../../sim-rocket/docs/assembly_model.md)）。三文件头部都写 `schema = 2`、`name`、`class`，必须一致。版本加载规则见上「配置文件版本通用规则」。

`design.toml` 是唯一可手改、可回读的源；`scene.toml` 与 `sim.toml` 在确认保存时由同一棵火箭树投影，不单独编辑。

### 分层

`orbitx-cli` 今天的角色 = 未来 Godot 侧 `sim-rocket/rust` 的角色：会话控制、装配投影、读写用户 TOML。Godot（GDScript）只做 UI 与场景节点；三文件投影都在 Rust 层完成。`sim.toml` 字段形状与 `RocketConfig` 对齐，由 sim-rocket 侧序列化写出，供以后独立进程的 orbitx 读取；不在 GDScript 里手写级投影或 TOML 拼装。

### `design.toml`

设计工坊回读用。每条实例对应一个 `PartController`，主键是 `instance_id`。

- 位姿：`origin` + `basis`（3×3），根缩放不存（恒为 1）。
- 缩放：`PartController.get_scale_params()` 全套（`scale`、`scale_mode`、三轴系数、`top_radius_factor` / `bottom_radius_factor` / `bottom_socket_layout`）。直接读控制器，不只存 `Visual.scale`，否则回读可变截面和底口布局会丢。
- `attach`：`mode` / `parent_instance_id` / `target_id` / `child_port` / `theta` / `height`。
- `symmetry_groups`：现有组表（成员、主件、count、lattice）。
- `components`：六个能力的 `to_dict()` 全量，供 Inspector 回读。`throttle_opening`、`gimbal_angle`、`level` 是运行时控制量，写入时固定回默认（1 / 0 / 0），不把飞行状态冻进设计文件。
- `rocket_root_instance_id`。

回读：清空 `PartsRoot`，按 catalog 实例化，`assign_instance_id` 用存档 UUID，套用缩放、位姿、attach、对称组、组件字段。

### 级的切分（scene 与 sim 共用）

只走火箭树，不走场景父子节点。

- `separator_stack` 且 `marks_stage_boundary`：边界下方（含这只分离器）为下一级，上方为上一级。没有级间分离器的多段箭体并成一级。
- `booster_*` 各自成级。径向分离器（连接芯级与助推的那只件）的质量归芯级（父级）；该分离器承载的 `separation_impulse` 投影到它分离出去的助推级上——分离时给子级一个推开脉冲，避免与父级碰撞。
- 发动机、翼面、整流罩、载荷、伞不单独成级，并入所挂箭体的那一级。
- 级坐标原点取该级满载质心（`dry_mass×dry_center + Σ tank.mass×tank.pos`）。导出写入 `dry_center` / `dry_inertia` / `[[stages.tanks]]`；推力口、对接口和 `scene.toml` 里的位姿都相对该原点。运行时烧耗后 COM/惯量按罐质量刷新。
- 级名按底→顶 `S1`、`S2`…，助推按方位角 `B1`、`B2`…。
- `separation_impulse` 是**分离器部件的能力字段**。被抛离的那一级携带它（与 `Assembly::separate_stage` 读底级脉冲一致：代码读 `bottom` 级的 `separation_impulse`）。最上级没有父级时脉冲为 0；径向分离器的脉冲赋给它分离出去的助推级，分离器自身质量留在芯级。
- **所有级都显式写 `docks`**，无对接需求的级写 `[]`。绝不靠 `StageConfig.docks` 缺省——缺省会按 `length` 在 ±length/2 自动生成顶/底口，而级原点在质心而非几何中心，自动生成的位置会错位。

### `scene.toml`

飞行沙盒按级挂模型用。**以级为单位**驱动，级内逐件渲染：`bodies[i]` 是级聚合（能力/外形/位姿），`bodies[i].parts` 是级内逐件清单。不含吸附参数、对称组（这些只在 `design.toml`）。

- `[[bodies]]`：`id` 与 sim 级名相同，`stage_index` 对齐 `sim.toml` 的 `stages` 下标。
- 级坐标系（P4.5 钉死）：`origin` = 该级**满载质心**（设计根系）、`basis` 每行 = 一根轴（Godot `Basis` 的**列**，= 级参考轴 = 最重件 basis）、`scale` 恒 [1,1,1]；与 `sim.toml` 推力口/对接口同一约定。级聚合 `length` / `radius` / `dry_mass` / `fuel_mass` 供 HUD/兜底几何。
- `[[bodies.parts]]`（逐件，渲染权威）：`part_id`（Godot `PartSceneCatalog` 解析为部件场景，自带 mesh/材质纹理）、`origin` / `basis` / `scale` 相对**该级原点**（级参考轴系；视觉缩放如实投影）、`livery_id`（涂装预留，空 = 用目录自带材质）。
- `[[liveries]]`（涂装预留钩子）：`id` / `texture`（相对 spacecraft 目录；空 = 纯色）/ `tint`（RGB 乘 albedo）。本轮 schema 已进、消费端「空值跳过」；设计侧涂装编辑与材质覆写实现另批。
- `[bodies.stage_shell]`（级间蒙皮，可选；未接分离器的级不写）：`source_part_id`（剖面来源 body 零件 instance_id）+ `profile`（`[[y, r], ...]` 从上到下，**级参考轴系** [m]）。该级箭体零件底部到分离器筒段顶的回转面轮廓：设计态由 `StageShellProfile` 采样（箭体底部贴合带 → 箭体底缘 → 分离器 Attach_Top；锯齿环不入剖面），exporter 与 `ScenePart.origin` 同变换链转级系写出。消费：Facade 按 `StageShellProfile.build_shell_mesh` 重建蒙皮（分离时随下级拆走）。缺段 = 无蒙皮，旧文件零迁移。
- 消费：Godot 侧 `SpacecraftScene`（gdext）读取；Facade 按级实例化部件 `Visual` 子树。本轮已接通；级分离后独立渲染（detached 复用同一文件）另批。
- **Facade 锚点语义（2026-10-25 修订，见 ARCHITECTURE「Slice 口径契约」）**：slice `focus.pos/rot` 恒 = 焦点（主级）船**原点 + 主级参考系**（pad 钉死与飞行全阶段一致；`Assembly.state` 的簇质心/钉死双语义不外泄遥测）。Facade 根节点 = 主级（S1）级参考系原点，与 `focus.pos` 天然重合——**不做 CG 换算**（旧实现按「pos = 簇质心」扣 `basis·model_com`，钉死阶段双扣 CG 抬船悬空，已废弃）。级间分离切焦点时的级 0 基准变换在分离视觉集成阶段处理。

### `sim.toml`

字段与现有 `RocketConfig` 对齐，保存后 `RocketConfig::from_file` 能读。**文件保持可扩展**：当前引擎会读的字段必须写对；为后续 orbitx 预留的扩展段/数组可以先写出，serde 忽略未知字段，不会把现有加载读坏。设计里有、仿真配置还不读的能力不写进 `sim.toml`，只留在 `design.toml` 的 `components` 与 [`sim-rocket/docs/parts/orbitx_pending.md`](../../sim-rocket/docs/parts/orbitx_pending.md)（缺口建档，可追溯，与文件可扩展是两件事）。

已有字段，由部件投影（能力接口已给出缩放生效值，再合成；Rust 不再二次缩放）：

- `dry_mass` / `dry_center` / `dry_inertia`：级内干结构求和；`Mass.inertia_kg_m2` 为**干惯量**（绕件 `dry_center`），平行轴合成到级干质心。
- `[[stages.tanks]]`：每个含罐件一罐；`pos`/`inertia`（满罐圆柱估算）相对满载级原点；无 `thruster.tank_id`。
- `[[stages.thrusters]]`：每台 `Engine` 一条；允许空数组。`pos`/`dir` 来自装配姿态（火箭类推力沿零件 +Y，喷口在 -Y）。`thrust`/`isp`/海平面双点/万向节/`throttle_rate` 来自该件 `Engine` 的**已生效**推力（比冲不变）。
- `length` / `radius`：该级各件已生效的 `Mass.length_m` / `radius_m` 取外包。可变截面用上下半径外包。必填，不参与惯量公式本身。
- `[stages.geometry]`（schema 2 起必备，**真实外观权威**）：`bottom_offset_m` / `top_offset_m` / `max_radius_m`——级原点（满载质心）沿级轴到**底沿/顶沿**的距离与最大截面包络半径。由 exporter 从部件 mesh AABB 投影（与 Godot 会话态底沿算法同法）；schema 1 旧文件回退 `±length/2` 筒体近似（`StageConfig::geometry_or_legacy` 统一消费入口）。物理消费方：摆放底部归零、触地判定（缺省底环）、`FocusTelem.altitude`、坠毁判定——**底部口径一律以本段为准**，禁止 `length/2` 直读。
- `tidaldamp`：该级各件 `Mass.tidaldamp` 按总质量加权平均。默认 0。
- `docks` + 顶层 `dock_links`：由跨级 attach 口变到级坐标。栈式顶口↔底口，助推走侧口。
- `cd_mach`：已生效的 `Aero.reference_area_m2` 加权合成整级表；阻力作用在级原点。

### 缩放对能力的生效规则

- **Component `@export` / `design.toml` `components`**：静止基准（catalog 默认）；`design.toml` 另存 `scale` 全套。
- **能力接口**（`PartController.get_capabilities_dict()` / meta / UI 读出）：按下表量纲随 `(sx, sy, sz)` 换算后的**实际值**。
- **`sim.toml` / `scene.toml`**：读能力接口生效值后合成；导出路径把 `PartData.scale` 视为 1，**禁止**再对质量/推力/面积套一层缩放。

量纲表（火箭类 Y 纵轴，X/Z 径向，`vmul = sx·sy·sz`）：

| 量 | 缩放 | 均匀 k |
|---|---|---|
| `length_m` | × `sy` | × k |
| `radius_m` | × `(sx+sz)/2` | × k |
| 米制位置偏移（`dry_center`/`fuel_center`/压心） | 各分量 × 对应轴 | × k |
| `reference_area_m2`、控制面面积 | × 面内两轴积（箭体截面 `sx·sz`） | × k² |
| `dry_mass` / `Tank.fuel_mass_kg` | × `vmul` | × k³ |
| 干 `inertia_kg_m2` `Iyy`（纵轴滚转） | × `vmul·sr²`，`sr=(sx+sz)/2` | × k⁵ |
| 干 `inertia_kg_m2` `Ixx` | × `vmul·(sy²+sz²)/2` | × k⁵ |
| 干 `inertia_kg_m2` `Izz` | × `vmul·(sx²+sy²)/2` | × k⁵ |
| 翼面升力/阻力（力） | × 面积比 | × k² |
| 引擎推力 `thrust` | × `sx·sz`（面积档，喷管喉部） | × k² |
| 引擎比冲 `isp` | 不变 | × 1 |
| 燃料质量流率 `ṁ` | × `sx·sz`（随推力） | × k² |
| `cd`/`cl` 无量纲系数 | 不变 | × 1 |
| `tidaldamp`/`throttle_rate`/万向节角与速率 | 不变 | × 1 |

推力 × k²、燃料量 × k³，燃烧时间 ∝ k³/k² = k，随放大线性变长。质量 × k³、推力 × k²，T/W ∝ 1/k，随放大下降——几何相似缩放的物理。

合成进 `stages.dry_inertia`（绕级干质心）与各 `tanks[].inertia`（满罐，绕罐 `pos`）。orbitx 只收对角线；惯量积丢掉。零件相对级轴有滚转时是近似。

### 已知缺陷 / 延期

- 场景 `fuel_level` 尚未写回罐 `mass`；液面晃动与惯量积未做。
- 惯量合成只保留对角线，零件相对级轴滚转时丢掉惯量积。

### 缺口建档（与文件可扩展无关）

设计有而仿真尚未接、或两边零件不对齐的项，单独建档在 [`sim-rocket/docs/parts/orbitx_pending.md`](../../sim-rocket/docs/parts/orbitx_pending.md)，避免以后忘掉。它不是「禁止往 TOML 写扩展键」的理由；文件扩展性见上。本轮这些项仍留在部件能力与 `design.toml` 的 `components`（Inspector 回读要用）；`sim.toml` / `scene.toml` 是否预写对应扩展段，按该项是否已有明确落点决定——没有约定 schema 的先只记文档，有约定的可以先写出供以后消费。

