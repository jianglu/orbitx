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
- **触地判据行业参考**：CS-25/14 CFR 25.473 设计触地速度 1.83/3.05 m/s、
  载人舱 ~5–10 m/s 设计触地——设计触地速度即行业标准判据
- **Orbiter 对照**：核心无任何结构失效/触地判毁（`FLIGHTSTATUS_CRASHED` 从未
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
| 触地 | 接触事件 Δv（airborne 首次接触起累积速度变化） | > `max_touchdown_dv_mps` | 事件累积 |

**承载极限加速度推导**（`max_load_accel_mps2 = min_i(load_n_i / m_sup_i)`）：
刚体均匀加速度下，结构 i 承受内力 = m_above_i × a（其上方堆叠质量 × 加速度）；
失效条件 `m_above_i × a > max_load_n_i` ⟺ `a > load_n_i / m_above_i`。级内
min 取最短板。m_sup 分类：堆叠承力件（body/级间分离器/整流罩/载荷）=上方
堆叠质量（顶端件回落自身）；发动机 =（本级满载+上方各级满载）/台数；
翼/伞/径向件 = 自身满载。

**触地 Δv 等价形式**（2026-11-29 算法审查裁定）：结构 i 的透传冲量
= m_above_i × Δv_event（冲量-动量定理，刚体短事件近似），对比容量
`J_cap_i = m_above_i × v_design_i` 后 m_above 相消 ⟺ `Δv_event > v_design_i`。
目录 `max_impact_impulse_n_s`（J_cap，PLAN_1 校准数据）在投影端换算
`J_cap_i / m_sup_i` 得阈值。**为何不用 ∑F·dt**：台架静置/着陆后重力持续
灌入接触冲量（455t 停台 10s ≈ 4.5e7 N·s ≫ 任意 J_cap）会虚假触发；Δv
速度计天然免疫。**遮蔽规则**：整流罩只遮蔽气动量——罩内 payload 的
q/temp 不进级 min，触地 Δv 与承载极限**不遮蔽**（冲击非气动量）。

## 3. 热模型（`orbitx-dynamics/src/thermal.rs`，纯函数）

- 对流热流密度（Sutton–Graves 驻点公式，W/m²）：`q̇ = k·√(ρ/Rₙ)·v³`；
  Earth `k = 1.7415e-4`（NASA TR R-376）；Rₙ = 级半径；**v 必须用空速**
  （与气动路径同源，q=½ρ·v_air² 反推；惯性速度会在台面引入地转风虚热）
- 集总蒙皮能量平衡：`C_areal·dT/dt = q̇·η − ε·σ·(T⁴ − T_sky⁴)`

| 常量 | 值 | 说明 |
|---|---|---|
| `SUTTON_GRAVES_K_EARTH` | 1.7415e-4 kg^0.5/m | NASA TR R-376（Mars/Venus 扩展位预留） |
| `SKIN_WINDWARD_FACTOR` η | 1.0 | 迎风因子保守上界（2026-11-29 数值验证定值：名义上升 ~330 K、再入数十秒破 500 K、亚轨道 +68 K——区分度达成） |
| `SKIN_AREAL_HEAT_CAPACITY` | 5e4 J/(m²·K) | 箱壁贴低温推进剂=大热沉（非裸 3mm 铝 ~7.3e3） |
| `SKIN_EMISSIVITY` ε | 0.8 | 铝氧化面典型值 |
| `SKY_EFFECTIVE_TEMP_K` | 220 K | 晴空有效辐射温度工程典型值 |

- 校准目标：名义上升 <450 K（body 500 K 限留余量）；持续再入（数十秒
  峰值加热）才越限——**热失效语义：短时峰值烧不坏**
- 数值稳定性：步长 20 ms ≪ 热时间常数 C/(4εσT³) ~2,200 s，显式 Euler 稳定
- 范围：只做来流气动加热（羽流底热不做，对齐既有裁定）；密度=0 自然归零；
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
