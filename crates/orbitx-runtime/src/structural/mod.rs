//! 结构失效判定与链式解体调度（PLAN_2 / `docs/STRUCTURAL_FAILURE.md`）。
//!
//! 职责边界：限值对比与调度在此（runtime）；物理公式（热模型）在
//! `orbitx-dynamics::thermal` 纯函数；状态在 `Vessel`（skin_temp_k/destroyed）。
//!
//! 四维度判定（每 Vessel 独立，任一超限触发该级失效；无 `[stages.structural]`
//! 段的级不判定）：
//! 1. 动压：`diagnostics.dynamic_pressure > max_dynamic_pressure_pa`（瞬时）
//! 2. 过载：`load_factor × G0 > max_load_accel_mps2`（瞬时；非引力加速度）
//! 3. 热失效：`skin_temp_k > max_temp_k`（累积；集总蒙皮积分，空速口径）
//! 4. 触地 Δv：接触事件累积速度变化 > `max_touchdown_dv_mps`（事件累积，
//!    主簇级；结构透传冲量 m_above×Δv vs J_cap 的等价形式，免重力污染——
//!    静置/台架保持 Δv≈0 永不触发）
//!
//! 解体表现（用户裁定）：失效级 t₀ 起沿 dock 图邻接 BFS 逐级
//! `CHAIN_DELAY_S` 依次爆炸（`ExplosionEventTelem` + destroyed +
//! 切断推进 + undock 拆出主簇），碎片弹道飞行、不再参与判定，触地走
//! 现有 detached 坠毁。首触发写 `crash_msg`（终局门禁），链队空后暂停。

use orbitx_protocol::mem::ExplosionEventTelem;
use orbitx_vessel::{Assembly, G0};

/// 链式逐级爆炸间隔 [s]。
pub const CHAIN_DELAY_S: f64 = 0.3;
/// 爆炸脱离速度系数：`separation_impulse × K`（PLAN_2 常量）。
pub const EXPLOSION_SEP_MULT: f64 = 8.0;
/// 爆炸事件 TTL 窗口 [ms]（切片重发，消费端按 (born_t_ms, vessel) 去重）。
const EVENT_TTL_MS: u64 = 1_500;

/// 结构失效模块跨步状态（`SimBundle.structural`）。
#[derive(Debug, Default)]
pub struct StructuralState {
    /// 触地事件累积 Δv [m/s]（主簇；接触沿重置）。
    episode_dv: f64,
    /// 上一步主簇速度（Δv 逐步差分；None=首步）。
    prev_vel: Option<orbitx_math::Vec3>,
    /// 上一步主簇是否接触。
    prev_in_contact: bool,
    /// 链式解体队列：(vessel 下标, 到期 sim_t [s])。BFS 序，origin 因子 0。
    chain_queue: Vec<(usize, f64)>,
    /// 未过期爆炸事件（切片 TTL 重发）。
    events: Vec<ExplosionEventTelem>,
}

/// 单步空间热环境输入（由 `tick.rs` 从 `PlanetarySystem` 组装；全部天体参数
/// 来自 `[bodies.thermal]`，代码零硬编码）。
#[derive(Clone, Copy, Debug)]
pub struct SpaceThermalEnv {
    /// 恒星相对主天体中心位置 [m]（`None` = 无恒星）。
    pub sun_pos_rel_planet: Option<orbitx_math::Vec3>,
    /// 恒星 1 AU 处太阳辐照度 [W/m²]。
    pub irradiance_1au_w_m2: f64,
    /// 主天体半径 [m]。
    pub primary_radius_m: f64,
    /// 主天体 Bond 反照率。
    pub albedo: f64,
    /// 主天体出射长波红外通量 [W/m²]。
    pub planetary_ir_w_m2: f64,
    /// 主天体 Sutton–Graves 气动加热常数 [kg^0.5/m]。
    pub sutton_graves_k: f64,
    /// 主天体太阳辐射大气衰减系数 [1/Pa]。
    pub solar_atm_atten_per_pa: f64,
}

/// 单步产出。
#[derive(Debug, Default)]
pub struct StructuralOutcome {
    /// 本步新触发的解体原因（首个；tick 写 `crash_msg`）。
    pub breakup_cause: Option<String>,
    /// 链队本步排空（tick 据此暂停）。
    pub chain_just_emptied: bool,
}

/// R-5.3 遮蔽谓词（payload_satbus，架构文档 §4.3 冻结）：**直连罩瓣 stage 的
/// vessel，对接期**——`!detached` 且存在已连接 mate 满足
/// `mate.is_fairing_shell && !mate.detached`。罩瓣自身（is_fairing_shell）不
/// 自遮蔽（它就是罩）；抛罩后 mate detached → 恒 false → 模块以载荷级极限
/// 全量受判走现成 P5.4 链。消费面：热积分蒙皮气动项置零（q_space 保留）+
/// 瞬时判定跳 q/热失效；**过载与触地不遮蔽**（冲击非气动量，§2 既有教义）。
pub(crate) fn fairing_shielded(asm: &Assembly, vi: usize) -> bool {
    let v = &asm.vessels[vi];
    if v.detached {
        return false;
    }
    v.docks.iter().any(|d| {
        d.connected_to.is_some_and(|(mate_id, _)| {
            asm.vessels
                .iter()
                .any(|m| m.id == mate_id && m.is_fairing_shell && !m.detached)
        })
    })
}

impl StructuralState {
    /// 切片用未过期爆炸事件快照（TTL 重发）。
    pub fn telem(&self) -> Vec<ExplosionEventTelem> {
        self.events.clone()
    }

    /// 步后判定与调度。`terminal_already` = 终局已由其它原因落定（跳过新
    /// 判定，链队继续走完）；`space_env = None` 时退化为纯气动（单测兼容）。
    pub fn after_step(
        &mut self,
        asm: &mut Assembly,
        sim_t_s: f64,
        sim_t_ms: u64,
        dt: f64,
        terminal_already: bool,
        space_env: Option<SpaceThermalEnv>,
    ) -> StructuralOutcome {
        let mut out = StructuralOutcome::default();

        // 0) 爆炸事件 TTL 修剪
        self.events
            .retain(|e| sim_t_ms.saturating_sub(e.born_t_ms) <= EVENT_TTL_MS);

        // 1) 链式队列到期爆炸
        let mut due: Vec<usize> = Vec::new();
        let mut remaining: Vec<(usize, f64)> = Vec::new();
        for &(vi, t_due) in &self.chain_queue {
            if sim_t_s >= t_due {
                due.push(vi);
            } else {
                remaining.push((vi, t_due));
            }
        }
        self.chain_queue = remaining;
        for vi in due {
            self.explode_one(asm, vi, sim_t_ms);
        }
        if !self.chain_queue.is_empty() {
            // 链未走完：跳过新判定（整船已在解体中）
            return out;
        }
        // 1.5) 遮蔽标记（payload_satbus R-5.3，架构文档 §4.3 冻结谓词）：直连
        // 未抛罩瓣级、自身未分离的 vessel，对接期受罩保护——热积分蒙皮气动项
        // 抑制 + q/热失效判定延迟；**过载与触地不遮蔽**（冲击非气动量，本文档
        // §2 既有教义）。罩瓣自身（is_fairing_shell）以罩级极限全量受判。
        let shielded: Vec<bool> = (0..asm.vessels.len())
            .map(|vi| fairing_shielded(asm, vi))
            .collect();

        // 2) 蒙皮温度积分（空速口径 + 完整空间热平衡；gate 维持挂在 structural 存在性）
        for (vi, v) in asm.vessels.iter_mut().enumerate() {
            let Some(lim) = v.structural else { continue };
            let _ = lim;
            if v.destroyed || v.crashed {
                continue;
            }
            let props = v
                .thermal
                .map(|t| orbitx_dynamics::thermal::SkinThermalProps {
                    solar_absorptivity: t.solar_absorptivity,
                    emissivity: t.emissivity,
                    areal_heat_capacity_j_m2k: t.areal_heat_capacity_j_m2k,
                })
                .unwrap_or_default();
            let rho = v.diagnostics.density;
            let airspeed = if rho > 1e-12 {
                (2.0 * v.diagnostics.dynamic_pressure / rho).sqrt()
            } else {
                0.0
            };
            let (mut q_aero, q_space) = if let Some(env) = space_env {
                let qa = orbitx_dynamics::thermal::stagnation_heat_flux_with_k_w_m2(
                    env.sutton_graves_k,
                    rho,
                    v.radius,
                    airspeed,
                );
                let alt_m = v.state.pos.length() - env.primary_radius_m;
                let pressure_pa = asm
                    .atmosphere
                    .as_ref()
                    .map(|a| a.pressure(alt_m))
                    .unwrap_or(0.0);
                let inp = orbitx_dynamics::thermal::SpaceThermalInput {
                    vessel_pos_rel_planet: v.state.pos,
                    sun_pos_rel_planet: env.sun_pos_rel_planet,
                    irradiance_1au_w_m2: env.irradiance_1au_w_m2,
                    planet_radius_m: env.primary_radius_m,
                    pressure_pa,
                    albedo: env.albedo,
                    planetary_ir_w_m2: env.planetary_ir_w_m2,
                    solar_atm_atten_per_pa: env.solar_atm_atten_per_pa,
                };
                let qs = orbitx_dynamics::thermal::space_heat_flux_w_m2(&inp, props);
                (qa, qs)
            } else {
                let qa = orbitx_dynamics::thermal::stagnation_heat_flux_w_m2(
                    rho, v.radius, airspeed,
                );
                (qa, 0.0)
            };
            if shielded[vi] {
                // 蒙皮气动加热项抑制：气动热流由罩壳承担；空间热项（太阳辐照/
                // 行星红外）与遮蔽无关，保留。
                q_aero = 0.0;
            }
            let total_abs = q_aero * orbitx_dynamics::thermal::SKIN_WINDWARD_FACTOR + q_space;
            v.skin_temp_k = orbitx_dynamics::thermal::advance_skin_temp_with_props_k(
                v.skin_temp_k,
                total_abs,
                props,
                dt,
            );
        }

        // 3) 瞬时/累积维度判定（detached 碎片同样判定——再入解体物理成立）
        if !terminal_already {
            let mut triggered: Option<(usize, &'static str)> = None;
            for (vi, v) in asm.vessels.iter().enumerate() {
                let Some(lim) = v.structural else { continue };
                if v.destroyed || v.crashed {
                    continue;
                }
                // 遮蔽（R-5.3）：q 判定与热失效判定延迟（罩瓣先扛，罩级极限
                // 全量受判）；**过载判定不遮蔽**（冲击非气动量）。
                let shielded = shielded[vi];
                if !shielded && v.diagnostics.dynamic_pressure > lim.max_dynamic_pressure_pa {
                    triggered = Some((vi, "动压超限"));
                    break;
                }
                if v.diagnostics.load_factor * G0 > lim.max_load_accel_mps2 {
                    triggered = Some((vi, "过载超限"));
                    break;
                }
                if !shielded && v.skin_temp_k > lim.max_temp_k {
                    triggered = Some((vi, "热失效（蒙皮温度超限）"));
                    break;
                }
            }
            // 4) 触地 Δv（主簇级；仅计当地法向分量 Δv_n，对齐 CS-25.473 垂直下沉率，
            //    防水平滑行减速误杀；pos=0 退化测试回落总模长）
            let in_contact = asm.last_surface_contact.in_contact;
            let vel = asm.state.vel;
            if in_contact && !self.prev_in_contact {
                self.episode_dv = 0.0; // 事件起点
            }
            if in_contact {
                if let Some(pv) = self.prev_vel {
                    let dv_vec = vel - pv;
                    let r_len = asm.state.pos.length();
                    let dv_step = if r_len > 1e-6 {
                        orbitx_math::dot(dv_vec, asm.state.pos * (1.0 / r_len)).abs()
                    } else {
                        dv_vec.length()
                    };
                    self.episode_dv += dv_step;
                }
                if triggered.is_none() {
                    if let Some((vi, lim)) = asm.vessels.iter().enumerate().find_map(|(vi, v)| {
                        v.structural
                            .as_ref()
                            .filter(|_| !v.destroyed && !v.crashed)
                            .map(|l| (vi, l.max_touchdown_dv_mps))
                    }) {
                        if self.episode_dv > lim {
                            triggered = Some((vi, "触地冲击超限"));
                        }
                    }
                }
            }
            self.prev_in_contact = in_contact;
            self.prev_vel = Some(vel);

            // 5) 触发 → 链式调度（BFS 全图）
            if let Some((origin, cause)) = triggered {
                self.schedule_chain(asm, origin, sim_t_s);
                self.explode_one(asm, origin, sim_t_ms);
                out.breakup_cause = Some(cause.to_string());
                if self.chain_queue.is_empty() {
                    out.chain_just_emptied = true;
                }
                return out;
            }
        }

        out.chain_just_emptied = !self.events.is_empty() && self.chain_queue.is_empty();
        out
    }

    /// dock 图 BFS 调度全船链式爆炸（origin 因子 0）。
    fn schedule_chain(&mut self, asm: &Assembly, origin: usize, sim_t_s: f64) {        let n = asm.vessels.len();
        let mut order = vec![origin];
        let mut visited = vec![false; n];
        visited[origin] = true;
        let mut i = 0;
        while i < order.len() {
            let vi = order[i];
            i += 1;
            for (uj, u) in asm.vessels.iter().enumerate() {
                if visited[uj] || u.destroyed {
                    continue;
                }
                let adjacent = u.docks.iter().any(|d| {
                    d.connected_to.is_some_and(|(mate, _)| {
                        asm.vessels.iter().position(|v| v.id == mate) == Some(vi)
                    })
                }) || asm.vessels[vi].docks.iter().any(|d| {
                    d.connected_to
                        .is_some_and(|(mate, _)| asm.vessels.iter().position(|v| v.id == mate) == Some(uj))
                });
                if adjacent {
                    visited[uj] = true;
                    order.push(uj);
                }
            }
        }
        self.chain_queue = order
            .into_iter()
            .enumerate()
            .map(|(k, vi)| (vi, sim_t_s + k as f64 * CHAIN_DELAY_S))
            .collect();
    }

    /// 单级爆炸：destroyed + 切断推进 + 拆出主簇 + 事件入队。
    fn explode_one(&mut self, asm: &mut Assembly, vi: usize, sim_t_ms: u64) {
        if vi >= asm.vessels.len() || asm.vessels[vi].destroyed {
            return;
        }
        let pos = {
            let v = &asm.vessels[vi];
            [v.state.pos.x, v.state.pos.y, v.state.pos.z]
        };
        {
            let x = &mut asm.vessels[vi];
            x.destroyed = true;
            for t in &mut x.thrusters {
                t.level = 0.0;
                t.level_cmd = 0.0;
            }
        }
        self.events.push(ExplosionEventTelem {
            born_t_ms: sim_t_ms,
            vessel: vi as u32,
            pos,
        });
        // 拆出主簇：反复 undock 该船任一已对口（keep=active 侧，分支逐个
        // 脱离）；vi 自身成为独立碎片（active 根爆炸时为主簇单船，弹道续飞）。
        let mut guard = 0;
        while guard < 16 {
            guard += 1;
            if asm.vessels[vi].detached {
                break;
            }
            let vid = asm.vessels[vi].id;
            let Some(port) = asm
                .vessels[vi]
                .docks
                .iter()
                .position(|d| d.connected_to.is_some())
            else {
                break;
            };
            // 注：载荷体级 separation_impulse 自 2026-12-08 起 = v_des 目标离开
            // 速度语义（1.5 m/s，release_payload 动态反解口径）——解体弹速对该级
            // 碎片相应变小（与其他级分离器声明同量级化），预期行为非回归。
            let vsep = asm.vessels[vi].separation_impulse * EXPLOSION_SEP_MULT;
            asm.undock(vid, port, vsep);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use orbitx_math::StateVectors;
use orbitx_vessel::{StageSpec, StructuralSpec};

    fn stage_spec(name: &str, structural: Option<StructuralSpec>) -> StageSpec {
        StageSpec {
            name: Box::leak(name.to_string().into_boxed_str()),
            dry_mass: 1000.0,
            length: 10.0,
            radius: 1.0,
            separation_impulse: 2.0,
            structural,
            ..Default::default()
        }
    }

    fn limits(dv: f64) -> StructuralSpec {
        StructuralSpec {
            max_dynamic_pressure_pa: 55_000.0,
            max_temp_k: 500.0,
            max_load_accel_mps2: 80.0,
            max_touchdown_dv_mps: dv,
        }
    }

    /// 两级串联（0 顶口 ↔ 1 底口），主簇静止。
    fn two_stage_asm(limits01: Option<StructuralSpec>, limits1: Option<StructuralSpec>) -> Assembly {
        let mut s0 = stage_spec("S1", limits01);
        s0.docks = None; // from_spec 自动生成顶/底口
        let s1 = stage_spec("S2", limits1);
        Assembly::with_dock_links(&[s0, s1], StateVectors::default(), &[(0, 1, 1, 0)])
    }

    #[test]
    fn horizontal_slide_contact_does_not_trigger_touchdown_dv() {
        // 水平滑行减速 Δv=15 m/s、法向 Δv=0：按 CS-25.473 法向口径不得误判解体
        let mut asm = two_stage_asm(Some(limits(5.0)), Some(limits(5.0)));
        asm.state.pos = orbitx_math::Vec3::new(0.0, 6_371_010.0, 0.0);
        let mut st = StructuralState::default();
        asm.last_surface_contact.in_contact = true;
        asm.state.vel = orbitx_math::Vec3::new(15.0, 0.0, 0.0);
        let _ = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        asm.state.vel = orbitx_math::Vec3::ZERO; // 纯水平刹停 15 m/s
        let out = st.after_step(&mut asm, 0.02, 20, 0.02, false, None);
        assert!(out.breakup_cause.is_none(), "纯水平滑行不应触发触地解体");
        assert!(!asm.vessels[0].destroyed);
    }

    #[test]
    fn pad_hold_contact_never_triggers() {
        // 台架静置：in_contact=true、速度恒 0 → Δv 累积恒 0，永不触发
        let mut asm = two_stage_asm(Some(limits(5.0)), Some(limits(5.0)));
        asm.last_surface_contact.in_contact = true;
        let mut st = StructuralState::default();
        for k in 0..1_000u64 {
            let out = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
            assert!(out.breakup_cause.is_none(), "台架静置不应触发解体");
        }
    }

    #[test]
    fn touchdown_dv_triggers_on_hard_contact() {
        // 触地：每步速度变化 2 m/s（剧烈减速），阈值 5 → 3 步内触发
        let mut asm = two_stage_asm(Some(limits(5.0)), Some(limits(5.0)));
        asm.last_surface_contact.in_contact = true;
        let mut st = StructuralState::default();
        let mut cause = None;
        for k in 0..20u64 {
            // 模拟每步 2 m/s 的减速（沿 -Y）
            asm.state.vel = orbitx_math::Vec3::new(0.0, -(k as f64) * 2.0, 0.0);
            for v in &mut asm.vessels {
                v.state.vel = asm.state.vel;
            }
            let out = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
            if let Some(c) = out.breakup_cause {
                cause = Some(c);
                break;
            }
        }
        assert_eq!(cause.as_deref(), Some("触地冲击超限"));
    }

    #[test]
    fn soft_touchdown_below_limit_survives() {
        // 软着陆：总 Δv 4 m/s（每步 0.5 × 8 步后静止）< 阈值 5 → 不触发
        let mut asm = two_stage_asm(Some(limits(5.0)), Some(limits(5.0)));
        asm.last_surface_contact.in_contact = true;
        let mut st = StructuralState::default();
        for k in 0..50u64 {
            let dv_step = if k < 8 { 0.5 } else { 0.0 };
            asm.state.vel = orbitx_math::Vec3::new(0.0, -(8.0 - (k as f64).min(8.0) * 0.5), 0.0);
            for v in &mut asm.vessels {
                v.state.vel = asm.state.vel;
            }
            let _ = dv_step;
            let out = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
            assert!(out.breakup_cause.is_none(), "4 m/s 软着陆不应触发");
        }
    }

    #[test]
    fn dynamic_pressure_criterion_triggers() {
        let mut asm = two_stage_asm(Some(limits(5.0)), None);
        asm.vessels[0].diagnostics.dynamic_pressure = 60_000.0; // > 55,000
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        assert_eq!(out.breakup_cause.as_deref(), Some("动压超限"));
    }

    #[test]
    fn thermal_criterion_triggers_after_integration() {
        // 蒙皮温度由积分推高：再入量级热流（ρ·v 空速合成 ~7.9e5 W/m²）
        let mut asm = two_stage_asm(Some(limits(5.0)), None);
        asm.vessels[0].diagnostics.density = 2.0e-4;
        asm.vessels[0].diagnostics.dynamic_pressure = 0.5 * 2.0e-4 * 7800.0_f64.powi(2);
        let mut st = StructuralState::default();
        let mut cause = None;
        for k in 0..10_000u64 {
            let out = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
            if let Some(c) = out.breakup_cause {
                cause = Some(c);
                break;
            }
        }
        assert_eq!(cause.as_deref(), Some("热失效（蒙皮温度超限）"));
    }

    #[test]
    fn no_structural_segment_means_no_judgment() {
        // 无 structural 段：动压/温度再高也不判定、不积分
        let mut asm = two_stage_asm(None, None);
        asm.vessels[0].diagnostics.dynamic_pressure = 1e9;
        asm.vessels[0].skin_temp_k = 10_000.0;
        asm.last_surface_contact.in_contact = true;
        let mut st = StructuralState::default();
        for k in 0..100u64 {
            let out = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
            assert!(out.breakup_cause.is_none());
        }
        assert!(asm.vessels[0].skin_temp_k >= 10_000.0 - 1e-6, "未配置级不积分");
    }

    #[test]
    fn chain_explosion_order_and_destroyed_flags() {
        // 三级串联：中段失效 → BFS 链 [1, 0, 2]，0.3s 间隔依次 destroyed
        let mut s0 = stage_spec("A", Some(limits(5.0)));
        let mut s1 = stage_spec("B", Some(limits(5.0)));
        let mut s2 = stage_spec("C", Some(limits(5.0)));
        s0.docks = None;
        s1.docks = None;
        s2.docks = None;
        let mut asm = Assembly::with_dock_links(&[s0, s1, s2], StateVectors::default(), &[
            (0, 1, 1, 0),
            (1, 1, 2, 0),
        ]);
        // 中段过载超限触发
        asm.vessels[1].diagnostics.load_factor = 80.0 / 9.80665 + 1.0;
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        assert_eq!(out.breakup_cause.as_deref(), Some("过载超限"));
        assert!(asm.vessels[1].destroyed, "origin 即刻爆炸");
        assert!(!asm.vessels[0].destroyed && !asm.vessels[2].destroyed);
        assert_eq!(st.events.len(), 1, "首爆事件已入队");
        assert_eq!(st.chain_queue.len(), 3, "全链已调度（origin 条目下一步无害弹出）");

        // +0.3s：k=1 级到期（A 爆炸），链未空
        let _ = st.after_step(&mut asm, 0.3, 300, 0.02, false, None);
        assert!(asm.vessels[0].destroyed);
        assert!(!asm.vessels[2].destroyed, "C 级 k=2 应在 0.6s");
        // +0.6s：k=2 级到期，链空
        let out = st.after_step(&mut asm, 0.6, 600, 0.02, false, None);
        assert!(out.chain_just_emptied, "链队排空应报告暂停时机");
        assert!(asm.vessels[2].destroyed);
        assert_eq!(st.events.len(), 3);
        assert!(asm.vessels[0].thrusters.iter().all(|t| t.level == 0.0), "切断推进");
    }

    #[test]
    fn terminal_already_skips_new_criteria_but_chain_continues() {
        let mut asm = two_stage_asm(Some(limits(5.0)), None);
        asm.vessels[0].diagnostics.dynamic_pressure = 1e6;
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, true, None);
        assert!(out.breakup_cause.is_none(), "终局已定不再判定");
        assert!(!asm.vessels[0].destroyed);
        assert_eq!(st.chain_queue.len(), 0);
    }

    // ── payload_satbus R-5.3 / WB-1（INS-OR）：罩瓣遮蔽 + 配对差分 ──

    use orbitx_vessel::DockPort;

    /// 载荷级极限（R-5.2，PLAN_1 值）：q 30,000 Pa / 350 K / 8g / J_cap 2,400。
    fn payload_lim() -> StructuralSpec {
        StructuralSpec {
            max_dynamic_pressure_pa: 30_000.0,
            max_temp_k: 350.0,
            max_load_accel_mps2: 8.0 * 9.80665,
            max_touchdown_dv_mps: 6.0,
        }
    }

    /// 罩级极限（R-5.1，PLAN_1 值）：q 45,000 Pa / 450 K / 承载 15,700 N / 1,000。
    fn fairing_lim() -> StructuralSpec {
        StructuralSpec {
            max_dynamic_pressure_pa: 45_000.0,
            max_temp_k: 450.0,
            max_load_accel_mps2: 15_700.0 / 8.0 * 9.80665,
            max_touchdown_dv_mps: 6.0,
        }
    }

    /// 模块（载荷级极限）+ F1/F2（罩级极限，is_fairing_shell）三体装配。
    /// 模块 docks：0=底 1=顶 2=径向+X（接 F1）3=径向−X（接 F2）。
    fn fairing_stack() -> Assembly {
        let v3 = orbitx_math::Vec3::new;
        let m = StageSpec {
            name: Box::leak("S2".to_string().into_boxed_str()),
            dry_mass: 3000.0,
            length: 8.0,
            radius: 1.9,
            separation_impulse: 2.0,
            structural: Some(payload_lim()),
            docks: Some(vec![
                DockPort::with_rot(v3(0.0, -4.0, 0.0), v3(0.0, -1.0, 0.0), v3(0.0, 0.0, 1.0)),
                DockPort::with_rot(v3(0.0, 4.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)),
                DockPort::with_rot(v3(1.9, 0.0, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 0.0, 1.0)),
                DockPort::with_rot(v3(-1.9, 0.0, 0.0), v3(-1.0, 0.0, 0.0), v3(0.0, 0.0, 1.0)),
            ]),
            ..Default::default()
        };
        let shell = |name: &'static str| StageSpec {
            name: Box::leak(name.to_string().into_boxed_str()),
            dry_mass: 500.0,
            length: 10.0,
            radius: 1.9,
            separation_impulse: 2.0,
            separation_tumble_rad_s: Some(0.35),
            structural: Some(fairing_lim()),
            is_fairing_shell: true,
            docks: Some(vec![DockPort::with_rot(
                v3(-1.9, 0.0, 0.0),
                v3(-1.0, 0.0, 0.0),
                v3(0.0, 0.0, 1.0),
            )]),
            ..Default::default()
        };
        Assembly::with_dock_links(
            &[m, shell("F1"), shell("F2")],
            StateVectors::default(),
            &[(0, 2, 1, 0), (0, 3, 2, 0)],
        )
    }

    /// 抛两瓣（罩瓣各自唯一 dock 口 undock，读 separation_impulse）。
    fn jettison_all_shells(asm: &mut Assembly) {
        for vi in [1usize, 2] {
            if asm.vessels[vi].detached {
                continue;
            }
            let id = asm.vessels[vi].id;
            let port = asm.vessels[vi]
                .docks
                .iter()
                .position(|d| d.connected_to.is_some())
                .unwrap();
            let sep = asm.vessels[vi].separation_impulse;
            asm.undock(id, port, sep);
        }
    }

    /// WB-1 配对差分（R-5 验收，R-5.4 零新爆炸机制口径）：同一剖面
    /// q=31 kPa（> 载荷级 30 kPa、< 罩级 45 kPa）——对接态模块**存活**、
    /// 抛罩态模块**解体**（ExplosionEventTelem + 0.3s BFS 链爆 + breakup_cause
    /// 「动压超限」；tick 写 crash_msg「{name} 结构解体：动压超限」逐字）。
    /// 两个状态仅「是否触发抛罩」一个变量。进程内单测 = 自退 + 短时程。
    #[test]
    fn wb1_paired_differential_docked_survives_jettisoned_breaks() {
        let q_profile = 31_000.0_f64;

        // 剖面 A：对接（未抛罩）——模块被罩遮蔽存活。
        let mut asm = fairing_stack();
        for v in asm.vessels.iter_mut() {
            v.diagnostics.dynamic_pressure = q_profile;
        }
        assert!(fairing_shielded(&asm, 0), "模块直连罩瓣对接期应遮蔽");
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        assert!(out.breakup_cause.is_none(), "对接态 q>30kPa 必须存活");
        assert!(!asm.vessels[0].destroyed);
        assert!(st.telem().is_empty(), "存活态零爆炸事件");

        // 剖面 B：抛罩（同一 q 剖面，仅 undock 两瓣）——模块载荷级极限全量
        // 受判解体，ExplosionEventTelem + 0.3s BFS 链爆。
        let mut asm = fairing_stack();
        for v in asm.vessels.iter_mut() {
            v.diagnostics.dynamic_pressure = q_profile;
        }
        jettison_all_shells(&mut asm);
        assert!(!fairing_shielded(&asm, 0), "抛罩后模块全量受判");
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        assert_eq!(
            out.breakup_cause.as_deref(),
            Some("动压超限"),
            "抛罩态 q>30kPa 必须解体（crash_msg = 「…结构解体：动压超限」）"
        );
        assert!(asm.vessels[0].destroyed, "首爆 = 模块即刻爆炸");
        assert!(st.telem().iter().any(|e| e.vessel == 0), "ExplosionEventTelem 含模块");
        // 链图口径：抛罩后对接边已断，链 = 模块单体（罩瓣已脱离不受连坐）——
        // P5.4 链沿 dock 图传播的物理正确语义；模块事件 + 排空暂停即可断言。
        for k in 1..4u64 {
            let _ = st.after_step(&mut asm, k as f64 * 0.3, k * 300, 0.02, false, None);
        }
        assert!(!asm.vessels[1].destroyed && !asm.vessels[2].destroyed,
            "已脱离罩瓣不入模块解体链（dock 图语义）");
    }

    /// 链爆机制回归（同一罩瓣 fixture 的 dock 图口径）：对接态过载触发
    /// （过载不遮蔽）→ 0.3s BFS 链爆沿 模块→F1→F2 逐体 destroyed。
    #[test]
    fn chain_explosion_bfs_over_fairing_stack_docked() {
        let mut asm = fairing_stack();
        asm.vessels[0].diagnostics.load_factor = 8.0 * 9.80665 / 9.80665 + 1.0;
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        assert_eq!(out.breakup_cause.as_deref(), Some("过载超限"));
        assert!(asm.vessels[0].destroyed);
        assert!(!asm.vessels[1].destroyed && !asm.vessels[2].destroyed);
        assert_eq!(st.chain_queue.len(), 3, "全链已调度（模块↔F1↔F2 dock 图）");
        // +0.3s：F1 到期；+0.6s：F2 到期。
        let _ = st.after_step(&mut asm, 0.3, 300, 0.02, false, None);
        assert!(asm.vessels[1].destroyed);
        let out = st.after_step(&mut asm, 0.6, 600, 0.02, false, None);
        assert!(asm.vessels[2].destroyed);
        assert!(out.chain_just_emptied, "链队排空应报告暂停时机");
        assert_eq!(st.telem().len(), 3);
    }

    /// 遮蔽单元：蒙皮气动加热项抑制（q_aero 置零、q_space 保留）——被遮蔽
    /// 模块蒙皮不升温，未遮蔽罩瓣同剖面升温。
    #[test]
    fn shielded_vessel_aero_heating_suppressed() {
        let mut asm = fairing_stack();
        // 高气动热流剖面（ρ、q 组合出再入量级 stagnation flux）。
        for v in asm.vessels.iter_mut() {
            v.diagnostics.density = 2.0e-4;
            v.diagnostics.dynamic_pressure = 0.5 * 2.0e-4 * 7800.0_f64.powi(2);
        }
        let mut st = StructuralState::default();
        let t0_module = asm.vessels[0].skin_temp_k;
        let t0_shell = asm.vessels[1].skin_temp_k;
        for k in 0..500u64 {
            let _ = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
        }
        assert!(
            asm.vessels[0].skin_temp_k <= t0_module + 1e-6,
            "被遮蔽模块蒙皮气动项应置零（只可能辐射冷却，不升温）"
        );
        assert!(
            asm.vessels[1].skin_temp_k > t0_shell + 1.0,
            "罩瓣（未遮蔽）同剖面应显著升温"
        );
        assert!(
            asm.vessels[1].skin_temp_k > asm.vessels[0].skin_temp_k + 20.0,
            "罩/模块蒙皮温差应显著（气动项遮蔽生效）"
        );
    }

    /// 遮蔽单元：过载与触地**不遮蔽**（冲击非气动量，§2 既有教义）。
    #[test]
    fn shielded_does_not_exempt_overload_and_touchdown() {
        // 过载：对接态（遮蔽中）仍判定。
        let mut asm = fairing_stack();
        asm.vessels[0].diagnostics.load_factor = 8.0 * 9.80665 / 9.80665 + 1.0;
        let mut st = StructuralState::default();
        let out = st.after_step(&mut asm, 0.0, 0, 0.02, false, None);
        assert_eq!(
            out.breakup_cause.as_deref(),
            Some("过载超限"),
            "过载判定不受遮蔽"
        );

        // 触地：对接态（遮蔽中）仍判定。
        let mut asm = fairing_stack();
        asm.last_surface_contact.in_contact = true;
        let mut st = StructuralState::default();
        let mut cause: Option<String> = None;
        for k in 0..20u64 {
            asm.state.vel = orbitx_math::Vec3::new(0.0, -(k as f64) * 2.0, 0.0);
            for v in asm.vessels.iter_mut() {
                v.state.vel = asm.state.vel;
            }
            let out = st.after_step(&mut asm, k as f64 * 0.02, k * 20, 0.02, false, None);
            if let Some(c) = out.breakup_cause {
                cause = Some(c.to_string());
                break;
            }
        }
        assert_eq!(cause.as_deref(), Some("触地冲击超限"), "触地判定不受遮蔽");
    }

    /// 遮蔽单元：抛罩后（mate detached）遮蔽解除；罩瓣不自遮蔽。
    #[test]
    fn shield_released_after_jettison() {
        let mut asm = fairing_stack();
        assert!(fairing_shielded(&asm, 0));
        assert!(!fairing_shielded(&asm, 1), "罩瓣不自遮蔽");
        // 抛 F1（F2 仍连接）：模块仍被 F2 遮蔽；F1 detached 后自身不再遮人。
        let id = asm.vessels[1].id;
        let port = asm.vessels[1]
            .docks
            .iter()
            .position(|d| d.connected_to.is_some())
            .unwrap();
        let sep = asm.vessels[1].separation_impulse;
        asm.undock(id, port, sep);
        assert!(fairing_shielded(&asm, 0), "F2 仍在对接，模块仍遮蔽");
        jettison_all_shells(&mut asm);
        assert!(!fairing_shielded(&asm, 0), "全抛后遮蔽解除");
    }
}