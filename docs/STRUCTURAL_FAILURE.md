# 结构失效与解体（PLAN_2 / P5.4）

本文是航天器结构失效（动压/过载/热失效/触地）判据与解体仿真的**算法权威**。
术语遵循项目标准：**热失效**（thermal failure，禁「热失控」——该词在航天语境专指
电池热失控）、**热流密度**（W/m²）、**撞击速度门限**、**承载极限**（失效阈值，
非「许用值」）。根目录 [`PLAN_2_BREAKUP_SIMULATION.md`](../../PLAN_2_BREAKUP_SIMULATION.md)
为方案文档；数值锚点见 `sim-rocket/tools/verify_part_calibration.py`（PLAN_1 权威计算链）。

## 1. 参考资料

- NASA TR R-376（Sutton & Graves 1971）：驻点对流**热流密度**公式
  （[ntrs.nasa.gov](https://ntrs.nasa.gov/api/citations/19720003329/downloads/19720003329.pdf)）
- NASA Orbital Debris Program Office：真实航天器 84–72 km 高度带解体
  （[orbitaldebris.jsc.nasa.gov/reentry](https://orbitaldebris.jsc.nasa.gov/reentry)）
- De Persis et al. 2024：欧洲解体工具综述（DRAMA/SCARAB/DEBRISK）——均为
  **确定性**熔融/载荷判据
- "Orbital spacecraft reentry breakup"：熔融温度判据验证三个历史再入案例
- AIAA 材料热退化研究：接近材料熔点为退化判据（铝合金 ~933 K）
- **触地判据行业参考**：EASA CS-25 / FAA 14 CFR 25.473 设计垂直下沉率 1.83/3.05 m/s
  （[EASA CS-25](https://www.easa.europa.eu/sites/default/files/dfu/CS-25%20Consolidated%20version.pdf)、
  [MDPI 2025](https://www.mdpi.com/2226-4310/12/2/127)）、
  载人舱 ~5–10 m/s 设计触地——法向设计触地速度即行业标准判据
- **运载火箭气动/横向载荷参考**：NASA SP-8057
  （[ntrs.nasa.gov 19730009154](https://ntrs.nasa.gov/citations/19730009154)）、
  NASA 2024 Launch Vehicle Loads and Sizing（q-α / q-β 法向弯矩工况，
  [ntrs.nasa.gov 20240002646](https://ntrs.nasa.gov/api/citations/20240002646/downloads/05-LV_Loads_Sizing.pdf)）
- **空间热环境（2026-11-29 补全，双落档）**：
  - 太阳常数 1361 W/m² @ 1 AU：NASA TSIS-1
    （[earth.gsfc.nasa.gov](https://earth.gsfc.nasa.gov/climate/projects/solar-irradiance/science)）、
    SORCE/TIM（[lasp.colorado.edu](https://lasp.colorado.edu/sorce/instruments/tim/science)）
  - 航天器热环境（太阳/反照/行星红外）：Gilmore《Spacecraft Thermal Control
    Handbook》2nd ed. 2002 Ch.2、NASA SP-8105
    （[ntrs.nasa.gov 19730018163](https://ntrs.nasa.gov/citations/19730018163)）、
    Anderson 2001 近地热环境参数指南
    （[ntrs.nasa.gov 20020004360](https://ntrs.nasa.gov/api/citations/20020004360/downloads/20020004360.pdf)）、
    ECSS-E-ST-31C
    （[ecss.nl](https://ecss.nl/wp-content/uploads/standards/ecss-e/ECSS-E-ST-31C15November2008.pdf)）
  - 球体对行星视角因子 `F=(1−cosρ)/2`：MIT OCW 16.851
    （[ocw.mit.edu](https://ocw.mit.edu/courses/16-851-satellite-engineering-fall-2003/e3a84cc153960fff8d55480fe228bbcc_l23thermalcontro.pdf)）、
    NASA S3VI
    （[s3vi.ndc.nasa.gov](https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/Preliminary_Thermal_Analysis_of_Small_Satellites.pdf)）、
    Arifin 2008（[ejournal.brin.go.id](https://ejournal.brin.go.id/ijoa/article/download/12265/9574)）
  - **Orbiter 对照**：核心只有光压（`Psys.cpp:806` 动量通量）与视圆盘重叠
    光照因子（`Vessel.cpp:5329`），无热平衡；`DeltaGlider/ThermalSubsys.cpp`
    （`:229-257` 太阳直射+圆柱地影+大气衰减、`:261-275` 行星红外 237 W/m²、
    `:288-300` 反照 a=0.3、`:392-408` 黑体辐射）是本项目空间热平衡的参考
    实现——本项目采纳其圆柱地影与常数，改用精确球体视角因子（DG 的
    `(R/r)²` 近地在 LEO 过估 ~2×）
- **Orbiter 对照（结构失效）**：核心无任何结构失效/触地判毁（`FLIGHTSTATUS_CRASHED` 从未
  赋值）；唯一样本 Delta-glider 损伤模型为概率式（p=1−exp(−α·dt)、默认关闭）
  ——本项目裁定**弃概率式**（概率=统计分散性建模非物理本体；确定性判据
  可测/可复现，与业界解体工具一致）

## 2. 判据设计（四维度，确定性阈值）

每 Vessel 独立判定（含 detached 碎片；`crashed`/`destroyed` 不再判定）。
`[stages.structural]` 缺省 = 不判定，行为与既有版本逐位一致。

| 维度 | 输入（全部复用既有量） | 判定 | 类型 |
|---|---|---|---|
| 动压 | `diagnostics.dynamic_pressure` | > `max_dynamic_pressure_pa` | 瞬时 |
| 过载 | `load_factor × G0`（非引力加速度） | > `max_load_accel_mps2` | 瞬时 |
| 热失效 | `skin_temp_k`（集总蒙皮积分状态） | > `max_temp_k` | 累积 |
| 触地 | 接触事件法向速度变化分量 Δv_n（airborne 首次接触起沿当地径向法线累积） | > `max_touchdown_dv_mps` | 事件累积 |

**承载极限加速度推导**（`max_load_accel_mps2 = min_i(load_n_i / m_sup_i)`）：
刚体均匀加速度下，部件 i 的底环承受内力 =「该环以上全部质量」× a——
**含部件自身筒体/贮箱质量**（自身质量位于自身底环之上）；
失效条件 `(m_own_i + m_above_i) × a > max_load_n_i` ⟺ `a > load_n_i / m_sup_i`。
级内 min 取最短板。m_sup 分类（2026-11-29 定稿：关节件/承挂件双分支 +
堆叠回落修正 + **堆叠件含自身满载的自洽修正**——修正前堆叠件只算上方，
顶端回落自身时 a_lim 崩塌：body_tapered 0.37g / fairing 2.2g / core 4.5g 假短板；
校准端 PLAN_1 §3.1 同口径）：
- **关节件**（`separator_*`，自重位于关节面、校准不含）= **挂接子树满载**
  （递归遍历直接子件子树，任意深度嵌套侧挂全覆盖；子件不限助推——连箭体时
  含其上方堆叠；无子件回落自身；visited 守卫防环快照）
- **承挂件**（助推/翼/伞，有子件时）= 自身 + 挂接子树满载和（自身质量计入驻点）
- **堆叠承力件**（body/separator_stack/整流罩/载荷）= **自身满载** + 上方堆叠
  （级内 Y 序）+ 上方各级满载（顶端特例消融：above=upper=0 时自然 = 自身）
- **发动机** = （本级满载 + 上方各级满载）/ 台数
- **过载诊断口径（同日修正）**：`load_factor` 为**簇级统一值**——坞接各船
  （含非气动代理船）全部下发真实簇过载/密度/动压（气动力/力矩仍只记代理船）；
  修正前非代理船恒 0，门限对其形同虚设、只在分离后爆发
- 声明近似：级内 Y 序「上方」含相邻侧挂件自重（≤0.03%，方向保守）；
  自身满载对校准半径缩放按部件缩放律联动（承挂件子树口径同理）

**触地 Δv 等价形式**（2026-11-29 算法审查裁定）：结构 i 的透传冲量
= m_above_i × Δv_event（冲量-动量定理，刚体短事件近似），对比容量
`J_cap_i = m_above_i × v_design_i` 后 m_above 相消 ⟺ `Δv_event > v_design_i`。
目录 `max_impact_impulse_n_s`（J_cap，PLAN_1 校准数据）在投影端换算
`J_cap_i / m_sup_i` 得阈值。**为何不用 ∑F·dt**：台架静置/着陆后重力持续
灌入接触冲量（455t 停台 10s ≈ 4.5e7 N·s ≫ 任意 J_cap）会虚假触发；Δv
速度计天然免疫。**遮蔽规则**：整流罩只遮蔽气动量——罩内 payload 的
q/temp 不进级 min，触地 Δv 与承载极限**不遮蔽**（冲击非气动量）。

## 2.5 罩瓣遮蔽规则（payload_satbus R-5.3，2026-12-04）

**判定谓词（冻结）**：`fairing_shielded(asm, vi)` = 本 vessel **未分离** 且存在已连接
mate 满足 `mate.is_fairing_shell && !mate.detached`——即「**直连罩瓣 stage 的
vessel，对接期**」。罩瓣自身（`is_fairing_shell = true` 的级）**不自遮蔽**（它就是罩，
以罩级极限全量受判）。实现落点：`orbitx-runtime/src/structural/mod.rs`（步 1.5 预计算
逐 vessel 谓词；`orbitx-vessel` `is_fairing_shell` 透传链 StageConfig → StageSpec →
Vessel）。

**注入点（两处，其余维度不动）**：
1. **热积分（步 2）**：被遮蔽 vessel 的蒙皮气动加热项置零——`q_aero = 0.0`（空间热
   环境与纯气动两分支统一置零）；**空间热项 `q_space` 保留**（太阳辐照/行星红外/
   反照与遮蔽无关）。物理语义：驻点气动热流由罩壳承担（罩瓣自身正常积分加热）。
2. **瞬时判定（步 3）**：被遮蔽 vessel **跳过仅动压判定与热失效判定**；**过载判定与
   触地 Δv 不遮蔽**（冲击非气动量，§2 既有教义）。

**抛罩后**：罩瓣 `detached` → 谓词恒 false → 模块以自身（载荷级）极限**全量受判**；
大气内抛罩 q 超限走现成 P5.4 链（`ExplosionEventTelem` + BFS 0.3s + crash_msg
「结构解体：动压超限」），**零新爆炸机制**。已脱离的罩瓣不入模块解体链（链沿 dock
图传播，抛罩后对接边已断——链图 = 模块及其仍连接体）。

**两级极限值表（罩级 / 载荷级，PLAN_1 值；落值链 = FairingComponent `structural`
（罩级）+ 模块级 StructuralComponent（载荷级），INS-NUM `verify_part_calibration.py`
唯一数值口径 → simrocket 投影 → sim.toml `[stages.structural]`）**：

| 维度 | 罩瓣级（F1/F2，`is_fairing_shell = true`） | 载荷级（模块本体） |
|---|---|---|
| 动压 `max_dynamic_pressure_pa` | 45,000 Pa | 30,000 Pa |
| 蒙皮温度 `max_temp_k` | 450 K | 350 K |
| 承载 `max_load_accel_mps2` | `max_load_n 75,000 N ÷ m_sup` | `max_load_n 215,000 N ÷ m_sup` |
| 触地 `max_touchdown_dv_mps` | `J_cap 4,779 N·s ÷ m_sup` | `J_cap 13,684 N·s ÷ m_sup` |

> 上表四行为**机器冻结值**（2026-12-05 验收同步）：来源 = INS-NUM
> `verify_part_calibration.py` §8.5 结构两级极限段当前输出（罩级 75,000 N /
> J_cap 4,779 N·s；载荷级 215,000 N / J_cap 13,684 N·s；q/temp 字面不变）——
> 脚本为唯一数值口径，本文档表值随其重跑联动，禁止手改。承载/触地两行随
> `m_sup`（挂接子树满载）派生为级阈值（§2 推导口径）；此二值为 payload_satbus
> 示例定值（工程配额声明，来源双落档见新零件一页），非逐案例精确校准。

**配对差分验收口径（R-5 / WB-1）**：同一飞行剖面探针，diagnostics 机器读数
`q ∈ (30, 45] kPa` 带内——对接态模块**必须存活**、抛罩态模块**必须解体**
（ExplosionEventTelem + crash_msg「结构解体：动压超限」逐字）；两个 profile 仅
「是否触发抛罩」一个变量。机器自测：
- 单测 `structural::tests::wb1_paired_differential_docked_survives_jettisoned_breaks`
  （进程内、确定性、自退短时程）；
- 全链探针 `cargo run -p orbitx-runtime --example payload_satbus_probe -- --mode
  wb1-paired`（真实 tick 管线，`--out` 机器可读 JSON 结论，自退）。


## 3. 热模型（`orbitx-dynamics/src/thermal.rs`，纯函数；2026-11-29 扩展为完整空间热平衡）

统一能量平衡（单位总表面积口径）：
`C_areal·dT/dt = q̇_aero·η + q̇_sun + q̇_alb + q̇_ir − ε·σ·(T⁴ − T_space⁴)`

- **对流气动加热**（Sutton–Graves 驻点公式，W/m²）：`q̇_aero = k·√(ρ/Rₙ)·v_air³`；
  `k` 由主天体 `[bodies.thermal].sutton_graves_k` 传入（地球 1.7415e-4，NASA TR R-376；
  旧签名 `stagnation_heat_flux_w_m2` 保留兼容）；Rₙ = 级半径；**v 必须用空速**
  （与气动路径同源，q=½ρ·v_air² 反推；惯性速度会在台面引入地转风虚热）
- **太阳直射**：`q̇_sun = 0.25·α_s·S(r)·sunlit·exp(-atten·p)`；
  `S(r) = irradiance_1au·(AU/r_sun)²`（恒星 `[bodies.thermal].irradiance_1au_w_m2`，
  地球场景 Sun=1361 W/m²）；0.25 = 集总球体投影面积比（A_proj/A_tot）；
  圆柱地影判定（背阳侧 & 垂距 < R_p，与 DeltaGlider 同构；半影 ~10 s ≪ 小时级
  热时间常数，误差 < 0.1 K）；大气衰减逐船按自身高度取气压（防 detached 碎片
  串用主簇气压）；多体遮挡（如月球）为文档扩展位
- **行星红外**：`q̇_ir = ε·Q_IR·F_p`；`F_p = 0.5·(1−√(1−(R_p/r)²))`（精确球体
  视角因子，近地 →0.5；`r ≤ R_p` 守卫返回 0.5）；Q_IR = 地球 237 W/m²
- **行星反照**：`q̇_alb = α_s·a·S(r)·F_p·max(cos θ_s, 0)`（a = 地球 0.30；
  cos θ_s = 当地径向与太阳方向夹角余弦）
- **深空辐射散热**：`ε·σ·(T⁴ − T_space⁴)`，`T_space = 2.725 K`（CMB）；大气层内
  与太空段统一——近地面由行星红外（F_p→0.5）提供环境辐射平衡

**环境参数全部配置化**（`scenario_xxx.toml` `[bodies.thermal]` 可选段；代码零天体
硬编码，缺段 = 无对应项，不做代码缺省）：`albedo`（地球 0.30）、`ir_flux_w_m2`
（地球 237.0）、`sutton_graves_k`（地球 1.7415e-4）、`solar_atm_atten_per_pa`
（地球 3.63e-6）、`irradiance_1au_w_m2`（Sun 1361.0）。

**级蒙皮涂层**（`[stages.thermal]` 可选段 = 投影端面积加权有效值；键名契约
`solar_absorptivity` / `emissivity` / `areal_heat_capacity_j_m2k` 与部件库
`StructuralComponent` 逐字一致；缺省 = 模块默认值）：

| 常量/默认值 | 值 | 说明 |
|---|---|---|
| `SKIN_SOLAR_ABSORPTIVITY` | 0.35 | 默认太阳吸收率（白漆/氧化铝典型，Gilmore Ch.2） |
| `SKIN_EMISSIVITY` ε | 0.8 | 默认红外发射率（铝氧化面；基尔霍夫定律下同为行星红外吸收率） |
| `SKIN_AREAL_HEAT_CAPACITY` | 5e4 J/(m²·K) | 默认集总面热容（箱壁贴低温推进剂大热沉；裸 3mm 铝 ~7.3e3） |
| `SKIN_WINDWARD_FACTOR` η | 1.0 | 迎风因子保守上界 |
| `DEEP_SPACE_TEMP_K` | 2.725 K | 宇宙微波背景（普适自然常数） |

- 校准目标（Python 机器定值，α=0.35/ε=0.80 基准）：LEO 400 km 日下点平衡
  266.6 K、晨昏线 251.6 K、地影 192.8 K、GEO 地影 70.0 K、海平面日照 272.1 K；
  名义上升 <450 K（body 500 K 限留余量）；持续再入（数十秒峰值加热）才越限
  ——**热失效语义：短时峰值烧不坏**
- 数值稳定性：步长 20 ms ≪ 热时间常数 C/(4εσT³) ~2,200 s，显式 Euler 稳定；
  涂层校准下限 C_areal ≥ 1e3（τ ≥ 5 s）
- 范围：羽流底热/台面大气自然对流/多舱室导热不做（v1 一阶近似边界：标量过载/动压暂不拆横向 g 限与 q·α，台面驻留数分钟无自然对流温漂 <0.5 K）；密度=0 气动项自然归零；
  初温 288.15 K

## 4. 解体表现（用户裁定）

失效级 t₀ 起沿 dock 图邻接 BFS 逐级 `CHAIN_DELAY_S = 0.3 s` 依次爆炸：
发 `ExplosionEventTelem`（TTL 重发，消费端按 (born_t_ms, vessel) 去重）、
置 `destroyed`、切断推进（level=0）、undock 拆出主簇（脱离冲量 =
`separation_impulse × 8`）。碎片弹道飞行（`destroyed` ≠ `crashed`：不冻结、
不参与判定），触地走现有 detached 坠毁。首触发写 `crash_msg`（终局门禁），
文案枚举：「结构解体：动压超限 / 热失效（蒙皮温度超限）/ 过载超限 /
触地冲击超限」；链队排空后暂停。

## 5. 架构与数据流

```
部件库 StructuralComponent（4 字段，PLAN_1 校准值）
  → simrocket-native 投影聚合（extract_structural + aggregate_structural）
      q/temp = 逐维 min（遮蔽规则）；load_accel = min(load_n/m_sup)；
      touchdown_dv = min(J_cap/m_sup)
  → sim.toml [stages.structural]（可选段，schema 2 不变）
  → orbitx-config StructuralLimits → StageSpec/Vessel（structural/skin_temp_k/destroyed）
  → orbitx-runtime structural/（tick 步 5.5 判定+调度）
  → ExplosionEventTelem（protocol TTL）→ Godot explosion.tscn / CLI 日志行
  → crash_msg（终局消息链：Recorder/CLI/Godot 弹窗）
```

责任边界：`orbitx-config` 只持类型；`orbitx-dynamics` 只出热模型纯函数；
`orbitx-vessel` 只承载状态；`orbitx-runtime` 判定+调度（不实现物理公式、
不碰 GPU）；`orbitx-protocol` 只定义事件；simrocket-native 只投影（运行时
判定权威在 orbitx）；Godot 只呈现。与 `crash/`（触地峰值力判据）互补：
峰值力守瞬时压溃、Δv 守动量交付总量；与 P5.2 级间碰撞独立（本期不做）。

## 6. schema 映射

部件库 4 字段 → sim.toml 4 项派生：

| 部件字段（design.toml opaque） | sim.toml `[stages.structural]` | 聚合 |
|---|---|---|
| `max_dynamic_pressure_pa` | `max_dynamic_pressure_pa` | 级内 min（遮蔽） |
| `max_temp_k` | `max_temp_k` | 级内 min（遮蔽） |
| `max_load_n` | `max_load_accel_mps2` | min(load_n_i/m_sup_i) |
| `max_impact_impulse_n_s`（J_cap 数据） | `max_touchdown_dv_mps` | min(J_cap_i/m_sup_i)（=目录 v_design 等价） |

`orbitx_pending.md` 台账：四项消费方全部落地（本文件 + PLAN_2）。
