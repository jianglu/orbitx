//! 步进编排：Control → StepEnv → Assembly::step → 台架/坠毁 → 富 Slice。

use std::collections::HashSet;

use orbitx_math::mat3::Matrix3;
use orbitx_math::{dot, tmul, Elements, Vec3, GGRAV};
use orbitx_protocol::mem::mat3_from_orbitx;
use orbitx_vessel::{
    atmosphere_from_config, geocentric_lat_lon_deg_orient, surface_inertial_velocity, Assembly, G0,
};

use crate::crash;
use crate::pad;
use crate::runtime::clock::Clock;
use crate::runtime::separation_queue::{SeparationEvent, SeparationQueue};
use crate::session::SimBundle;
use crate::slice::{
    AttitudeTelem, EnvTelem, FocusTelem, LaunchpadTelem, OrbitTelem, Slice, StageTelem,
};
use orbitx_vessel::StepEnv;

pub enum TickOutcome {
    Stepped {
        slice: Slice,
        /// 本步新产生的分离事件（黑匣子产生步一次性记录；不含队列旧账——
        /// 旧账随切片 TTL 重发，不属于「本步发生」）。
        new_separations: Vec<SeparationEvent>,
    },
    Skipped,
}

/// 完成一步固定 `sim_dt`（物理秒）。`stepping` = 发射门禁状态（切片回显；
/// false = 预发射 hold，客户端据此停发 Step）。`separations` = 分离事件
/// TTL 队列（runtime 持有；新产生事件入队打产生步，窗口出队随切片下发）。
pub fn tick(
    clock: &mut Clock,
    sim: &mut SimBundle,
    stepping: bool,
    separations: &mut SeparationQueue,
) -> TickOutcome {
    if clock.paused() {
        return TickOutcome::Skipped;
    }

    let dt = clock.sim_dt_secs();

    // 1 Control @ T0（读上一步切片；第一步尚无切片）
    sim.control.tick(&mut sim.asm, &sim.last_slice, dt);

    // 1.5 StageActivated 事件入 TTL 队列（payload_satbus R-6，OC↔OR 接口 #3）：
    // 控制 tick 内图编排可能 set_active——取走即清，入队打产生步，窗口出队
    // 随切片下发（`stage_activated_events`，镜像 separations 重发语义）。
    let activated_events = sim.control.take_activated_events();
    sim.activated.enqueue(activated_events);
    // v8 帆板事件排水（镜像 activated；SimBundle.solar）。
    let solar_events = sim.control.take_solar_events();
    sim.solar.enqueue(solar_events);

    // 1.6 KillRot 挂接（payload_satbus R-8；冻结顺序 03 §8.2-R7：控制 tick →
    // take_rcs_written → killrot tick；结构判定之前）。优先级②：TargetController
    // 引导中 no-op（`attitude_targets_opt` 与 slice `has_attitude_target` 同源
    // 判定——Manual 常驻引导目标，KillRot 天然只在纯直驱图程序中生效）。
    let rcs_written = sim.control.take_rcs_written();
    let guided = sim.control.attitude_targets_opt().is_some();
    let rcs_armed = sim.control.rcs_enabled_cmd() && !guided;
    {
        let sim_b = &mut *sim;
        let crate::session::SimBundle { asm, killrot, .. } = sim_b;
        orbitx_controller::killrot::tick(asm, killrot, rcs_armed, &rcs_written, dt);
    }

    // 2 环境 @ T0
    sim.world.psys.update();
    let surface = sim.world.psys.primary_surface();
    sim.asm.atmosphere = atmosphere_from_config(surface.atmosphere.as_ref());
    sim.asm.sid_rot_period = surface.sid_rot_period;
    sim.asm.planet_orientation = surface.orientation;
    sim.asm.planet_radius = surface.radius;
    sim.earth_radius = surface.radius;

    // P5.1：SurfaceSession 分频预取 + 三态注入；无会话时保持光滑球（与 P4.3 一致）。
    // 体固经纬经 Rᵀ 采样，与共转 ω×r 同源（PlanetOrientation）。
    let sim_t_s = clock.sim_t_ms() as f64 / 1000.0;
    let pos0 = sim.asm.state.pos;
    let vel0 = sim.asm.state.vel;
    if let Some(ref mut surf) = sim.surface {
        surf.on_tick(pos0, vel0, surface.orientation.rot);
        sim.asm.ground = surf.inject();
    } else {
        sim.asm.ground = orbitx_vessel::GroundContact::Sphere {
            radius_m: surface.radius,
        };
    }

    let grav = sim.world.psys.grav_bodies();
    let primary = sim.world.psys.primary_grav_index();

    // 3 航天器（触点力读 asm.ground）
    sim.asm.step(dt, StepEnv::new(&grav, primary));

    // 4 台架（用装配实际油门；WorkFlow 下 throttle_cmd 恒 0）
    // 释放门槛用大气有效推力（diagnostics 口径），非真空额定。
    let thr_level = pad::max_thrusting_level(&sim.asm);
    let eff_thrust = pad::effective_thrust(&sim.asm);
    pad::after_step(&mut sim.asm, &mut sim.pad, thr_level, eff_thrust);

    // 5 触地终局（坠毁 runtime 暂停；着陆成功/发射失败只上报，CLI 负责暂停）
    // 已落定：每拍体固钉姿共转（对齐 Orbiter LANDED / land_rot），不再走接触终局。
    if sim.landed.active {
        crash::apply_landed_nail(&mut sim.asm, &sim.landed);
    }
    let terminal = !sim.crash_msg.is_empty()
        || !sim.landed_msg.is_empty()
        || !sim.launch_failed_msg.is_empty();
    if !terminal && !sim.landed.active {
        if thr_level > 1e-6 {
            sim.thrust_attempted = true;
        }
        // 离地解锁：底部相对**地形**净间隙曾 >1 m（径向高度在丘陵地形下会误解锁）。
        if sim.pad.launched && !sim.was_airborne {
            if let Some(clearance) = sim.asm.bottom_clearance() {
                if clearance > 1.0 {
                    sim.was_airborne = true;
                }
            }
        }
        let pad_timeout = pad::note_ignition_and_check_timeout(&mut sim.pad, thr_level, sim_t_s);
        if pad_timeout {
            let name = sim.asm.active_name().to_string();
            sim.launch_failed_msg = format!(
                "{name} 发射失败：点火 10 秒推力未超过重量的 1.05 倍，台架未释放（T/W {:.2}）",
                current_twr(&sim.asm)
            );
        } else {
            match crash::apply_contact_checks(
                &mut sim.asm,
                sim.pad.launched,
                sim.was_airborne,
                sim.thrust_attempted,
                eff_thrust,
                &mut sim.land_dwell,
                &mut sim.landed,
                sim_t_s,
            ) {
                crash::ContactOutcome::Crash {
                    water,
                    force_n,
                    penetration_m,
                } => {
                    let name = sim.asm.active_name().to_string();
                    sim.crash_msg = if water {
                        format!("{name} 坠入水面")
                    } else if penetration_m > crash::CRASH_MAX_PENETRATION_M {
                        format!(
                            "{name} 撞击地面，穿透 {penetration_m:.2} m（接触力 {force_n:.0} N）"
                        )
                    } else {
                        format!("{name} 撞击地面，接触力 {force_n:.0} N")
                    };
                    clock.set_paused(true);
                }
                crash::ContactOutcome::Landed { force_n } => {
                    let name = sim.asm.active_name().to_string();
                    sim.landed_msg = format!(
                        "{name} 着陆成功（无动力稳定 {land_stable:.0} s），接触力 {force_n:.0} N",
                        land_stable = crash::LAND_STABLE_S
                    );
                }
                crash::ContactOutcome::ReturnedToPad => {
                    // 已释放但从未离地、慢速回落：台架重新接管，可再次点火，非终局。
                    sim.pad.reengage();
                    sim.land_dwell.clear();
                }
                crash::ContactOutcome::None => {}
            }
        }
    }

    // 5.5 结构失效（PLAN_2）：四维判定 + 完整空间热平衡 + 触地 Δv + 链式解体调度。
    // 终局已由其它原因落定时跳过新判定，链队继续走完；首触发写
    // crash_msg（不即停——链式爆炸走完再暂停，事件随切片 TTL 下发）。
    {
        let bodies = sim.world.psys.bodies();
        let primary_body = sim.world.psys.primary_body();
        let primary_pos = primary_body.pos;
        let primary_th = primary_body.thermal.unwrap_or_default();
        let star_name = sim.world.psys.star();
        let star_body = if !star_name.is_empty() {
            bodies.iter().find(|b| b.name == star_name)
        } else {
            bodies.iter().find(|b| b.name == "Sun")
        };
        let space_env = crate::structural::SpaceThermalEnv {
            sun_pos_rel_planet: star_body.map(|b| b.pos - primary_pos),
            irradiance_1au_w_m2: star_body
                .and_then(|b| b.thermal)
                .map(|t| t.irradiance_1au_w_m2)
                .unwrap_or(0.0),
            primary_radius_m: sim.asm.planet_radius,
            albedo: primary_th.albedo,
            planetary_ir_w_m2: primary_th.ir_flux_w_m2,
            sutton_graves_k: primary_th.sutton_graves_k,
            solar_atm_atten_per_pa: primary_th.solar_atm_atten_per_pa,
        };
        let mut st = std::mem::take(&mut sim.structural);
        let s_out = st.after_step(
            &mut sim.asm,
            sim_t_s,
            clock.sim_t_ms(),
            dt,
            !sim.crash_msg.is_empty() || !sim.landed_msg.is_empty() || !sim.launch_failed_msg.is_empty(),
            Some(space_env),
        );
        sim.structural = st;
        if let Some(cause) = s_out.breakup_cause {
            let name = sim.asm.active_name().to_string();
            sim.crash_msg = format!("{name} 结构解体：{cause}");
        }
        if s_out.chain_just_emptied {
            clock.set_paused(true);
        }
    }

    // 6 环境 → T1
    sim.world.psys.advance(dt / 86_400.0);
    clock.advance_fixed_step();

    // 7 分离事件（若有）：取走即清 → 入队（打产生步）→ 窗口出队随切片下发
    // （P45 TTL 重发：防 P3.14 倍速三层 keep-latest 覆盖丢片；消费端按 vi
    // 去重，重发不产生重复拆级）。黑匣子记录锚产生步（born 权威直录）。
    let born_step = clock.step_index();
    let new_seps = sim.asm.take_pending_separations();
    let new_separations = if new_seps.is_empty() {
        Vec::new()
    } else {
        vec![SeparationEvent {
            born_step,
            vessels: new_seps.clone(),
        }]
    };
    separations.enqueue(born_step, new_seps);
    separations.prune(born_step, clock.warp());
    sim.activated.prune(born_step, clock.warp());
    sim.solar.prune(born_step, clock.warp());
    let slice = build_slice(clock, sim, stepping, separations);
    sim.last_slice = slice.clone();
    TickOutcome::Stepped {
        slice,
        new_separations,
    }
}

/// 富 Slice 组装**单一来源**：步进切片（tick）与非步进状态切片（run_loop
/// 状态回显，P3.13）共用。**纯读契约**——只读 `clock` / `sim` / 队列当前态，
/// 无任何步进副作用（`last_slice` 写权归 tick()；队列出队归 prune 调用方）。
/// `separations` 传空队列 = 切片不携带分离事件（hold 首片等无会话事件态）。
pub(crate) fn build_slice(
    clock: &Clock,
    sim: &mut SimBundle,
    stepping: bool,
    separations: &SeparationQueue,
) -> Slice {
    let asm = &sim.asm;
    let pos = asm.state.pos;
    let vel = asm.state.vel;
    let r_mag = pos.length().max(1e-3);
    let radial = pos * (1.0 / r_mag);
    let v_vert_i = dot(vel, radial);

    let primary: HashSet<usize> = asm.components.iter().map(|c| c.vessel_index).collect();

    let stages: Vec<StageTelem> = sim
        .stage_display_order
        .iter()
        .copied()
        .filter(|&i| i < asm.vessels.len())
        .map(|i| {
            let v = &asm.vessels[i];
            let init_f = sim.initial_fuel.get(i).copied().unwrap_or(v.fuel_mass());
            let fp = if init_f > 1e-9 {
                (v.fuel_mass() / init_f * 100.0).clamp(0.0, 100.0)
            } else {
                0.0
            };
            let (throttle, firing) = visual_throttle(v);
            let strap_on = !primary.contains(&i)
                || (primary.contains(&i)
                    && i != asm.active
                    && v.thrusters.iter().any(|t| t.max_thrust > 0.0));
            // RCS 六轴带符号电平（payload_satbus R-7；符号约定表 03 §2.2）：
            // 真值 = 该轴正负组 get_group_level 之差；连续比例电平 [−1,+1]
            // （v1.5 TargetController 比例化，旧 bang-bang ±1 为其特例）。
            let (rcs_rot_x, rcs_rot_y, rcs_rot_z, rcs_lin_x, rcs_lin_y, rcs_lin_z) =
                rcs_axis_levels(v);
            StageTelem {
                name: v.name.clone(),
                fuel_pct: fp,
                active: i == asm.active && primary.contains(&i),
                detached: v.detached,
                // v8 载荷释放切片位（2026-12-08）：载荷体 = undock keep 侧，v.detached
                // 恒 false（leave 侧才翻）——释放态走**独立字段**，勿混入 detached：
                // detached 的 GD 语义 = 「该级视觉已拆离主控根」，stages[].detached
                // 翻沿被 _collect_pending_detach 扫掠消费 → 载荷级节点被搬进分离
                // 体根 = 视觉冻结（「释放后姿态不动」回归）。GD 面板归属与 N9 门禁
                // 消费 payload_released。
                payload_released: payload_stage_released(v),
                crashed: v.crashed,
                firing,
                empty_fuel: v.fuel_mass() < 1.0,
                strap_on: strap_on && primary.contains(&i) && i != asm.active,
                fuel: v.fuel_mass(),
                throttle,
                vessel_index: i as u32,
                is_payload_unit: v.is_payload_unit,
                rcs_rot_x,
                rcs_rot_y,
                rcs_rot_z,
                rcs_lin_x,
                rcs_lin_y,
                rcs_lin_z,
                // RCS 独立气源余量百分比（2026-12-07 v1.5；无装载 = 0）。
                rcs_gas_percent: v.rcs_gas_percent(),
                // 本步冻结的 RCS 推力门控系数（有效电平口径 = 指令 × 此值）。
                rcs_thrust_scale: v.rcs_gas_scale_frozen,
            }
        })
        .collect();

    let active_vi = asm.active.min(asm.vessels.len().saturating_sub(1));
    let mut focus = build_focus_telem(asm, active_vi, true, &sim.initial_fuel, sim.earth_radius);

    let mut detached = Vec::new();
    for i in 0..asm.vessels.len() {
        if asm.vessels[i].detached || !primary.contains(&i) {
            let mut ft = build_focus_telem(asm, i, false, &sim.initial_fuel, sim.earth_radius);
            // 分离体 throttle 用视觉口径（dtbl 喂焰效）：燃空/关机 → 0；
            // 主船 focus 保留 level 口径作滑条指令回显。
            ft.throttle = visual_throttle(&asm.vessels[i]).0;
            detached.push(ft);
        }
    }

    let (pitch_t, yaw_t, roll_t) = sim.control.attitude_targets();
    let has_att_target = sim.control.attitude_targets_opt().is_some();
    let (rcs_enabled, has_rcs) = sim.control.rcs_state(asm);

    let mu = GGRAV * sim.world.psys.primary_surface().mass;
    let el = Elements::calculate(pos, vel, mu, 0.0);
    let energy = vel.length2() * 0.5 - mu / r_mag;
    let escaping = energy >= 0.0;
    // e ≥ 1（逃逸）pe 取保护值 pe_alt_m = 0（必坠语义，与评分快照
    // orbit_elements_of 同式；gate/GOAL 的 escaping 布尔另行守卫）。
    let pe_r = if el.e < 1.0 { el.a * (1.0 - el.e) } else { sim.earth_radius };
    let ap_r = if el.e < 1.0 {
        el.a * (1.0 + el.e)
    } else {
        f64::INFINITY
    };
    let suborbital = !escaping && pe_r < sim.earth_radius;
    let period = if el.e < 1.0 && el.a > 0.0 {
        std::f64::consts::TAU * (el.a.powi(3) / mu).sqrt()
    } else {
        0.0
    };

    let speed_inertial = vel.length();
    let v_circular = (mu / r_mag).sqrt();
    let energy_margin = mu / r_mag * 0.01;
    let v_horiz_inertial = (vel - radial * v_vert_i).length();
    let hud_mode: u32 = if v_horiz_inertial > v_circular * 0.5 && energy < -energy_margin {
        1
    } else if energy > energy_margin && speed_inertial > 100.0 {
        2
    } else {
        0
    };

    // HUD 经纬与地表采样同口径（体固系），共转时不爬经度。
    let (lat, lng) = geocentric_lat_lon_deg_orient(pos, asm.planet_orientation.rot);
    let alt = bottom_elevation_m(asm, sim.earth_radius);

    let (sun_direction, earth_obl, earth_lan, earth_rot, starfield) =
        solar_orientation_fields(sim, pos);
    // 地球相对焦点（root 船原点，= focus.pos）；装配 CG 与 root 原点不再重合
    // （刚体钉死保持 rest 布局），勿用 asm.state.pos（CG）口径。
    let earth_position_rel_focus = [-focus.pos[0], -focus.pos[1], -focus.pos[2]];
    let planet_rot = flatten_mat3(asm.planet_orientation.rot);
    // NoseTo 目标机头（惯性系单位向量）→ 体固系（HUD 在体固系合成目标鼻向；
    // 消费端经 planet_rot 可逆回惯性）。rot 为体固→惯性，tmul 即逆变换。
    // 无目标 → 空数组（切片字段缺省语义）。
    let nose_target_body = sim.control.nose_target().map(|d| {
        let v = tmul(asm.planet_orientation.rot, Vec3::new(d[0], d[1], d[2]));
        vec![v.x, v.y, v.z]
    });

    // 对地速率增减率（HUD ACC 真值，P3.11b）：权威侧逐切片差分 d|speed|/dt
    // （与 focus.speed 地速同源）；仅 primary 焦点差分，detached 恒 0.0
    // （未实现差分，勿消费）。asm 借用到 planet_rot 止，此处才可 &mut tracker。
    focus.accel = sim
        .acc_tracker
        .diff(focus.vessel_index, clock.sim_t_ms(), focus.speed);

    Slice {
        sim_t: clock.sim_t_ms(),
        step_index: clock.step_index(),
        paused: clock.paused(),
        warp: clock.warp(),
        rocket_name: sim.world.rocket_name.clone(),
        active_name: asm.active_name().to_string(),
        launched: sim.pad.launched,
        crash_msg: sim.crash_msg.clone(),
        landed_msg: sim.landed_msg.clone(),
        launch_failed_msg: sim.launch_failed_msg.clone(),
        pitch_target: pitch_t,
        yaw_target: yaw_t,
        roll_target: roll_t,
        throttle_cmd: sim.control.throttle_cmd(),
        gravity_turn: sim.control.gravity_turn_enabled(),
        stepping,
        rcs_enabled: rcs_enabled,
        has_rcs: has_rcs,
        has_attitude_target: has_att_target,
        focus: focus.clone(),
        detached,
        // 旧字段：队列全量 vessels 并集（TTL 窗口内持续非空，出队后清空）；
        // 新字段：队列快照（事件级 born_t_ms）。二者同源 single queue。
        separated_vessels: separations.all_vessels(),
        separated_events: separations.telem(clock),
        nose_target: nose_target_body.unwrap_or_default(),
        explosion_events: sim.structural.telem(),
        // 级段激活事件 TTL 快照（payload_satbus R-6）：窗口内每片重发，消费端
        // 按 (born_t_ms, stage) 去重——与 separated_events 完全同构。
        stage_activated_events: sim.activated.telem(clock),
        solar_events: sim.solar.telem(clock),
        launchpad: LaunchpadTelem {
            lat_deg: lat,
            lng_deg: lng,
            alt_m: alt,
            launched: sim.pad.launched,
        },
        orbit: OrbitTelem {
            escaping,
            suborbital,
            ap_alt: if ap_r.is_finite() {
                ap_r - sim.earth_radius
            } else {
                0.0
            },
            pe_alt: pe_r - sim.earth_radius,
            period_s: period,
            energy_mj_kg: energy / 1e6,
            hud_mode,
            arg_latitude_deg: el.arg_latitude().to_degrees(),
        },
        stages,
        attitude: AttitudeTelem {
            pitch: focus.pitch,
            yaw: focus.yaw,
            roll: focus.roll,
            pitch_target: pitch_t,
            yaw_target: yaw_t,
            roll_target: roll_t,
            omega: focus.omega,
            throttle: focus.throttle,
            gimbal_pitch: focus.gimbal_pitch,
            gimbal_yaw: focus.gimbal_yaw,
        },
        ready: true,
        sun_direction,
        earth_position_rel_focus,
        earth_obliquity_deg: earth_obl,
        earth_lan_deg: earth_lan,
        earth_rotation_deg: earth_rot,
        starfield_alignment: starfield,
        planet_rot,
    }
}

fn flatten_mat3(m: Matrix3) -> [f64; 9] {
    mat3_from_orbitx(
        m.m11, m.m12, m.m13, m.m21, m.m22, m.m23, m.m31, m.m32, m.m33,
    )
}

fn solar_orientation_fields(
    sim: &SimBundle,
    focus_pos: orbitx_math::vec3::Vec3,
) -> ([f64; 3], f64, f64, f64, [f64; 4]) {
    let rad2deg = 180.0 / std::f64::consts::PI;
    let sun_pos = sim
        .world
        .psys
        .bodies()
        .iter()
        .find(|b| b.name == "Sun")
        .map(|b| b.pos);
    let sun_direction = match sun_pos {
        Some(sp) => {
            let d = sp - focus_pos;
            let n = d.length();
            if n > 1e-9 {
                [d.x / n, d.y / n, d.z / n]
            } else {
                [1.0, 0.0, 0.0]
            }
        }
        None => [1.0, 0.0, 0.0],
    };

    // 主天体 = 有自转且 dynamics 的体（地心系下为 Earth）。
    let (obl_rad, lan_rad, rot_rad) = sim
        .world
        .psys
        .bodies()
        .iter()
        .find(|b| b.dynamics && b.rotation.is_some())
        .and_then(|b| b.rotation.as_ref())
        .map(|r| (r.obliquity_rel(), r.lan_ecl(), r.rotation()))
        .unwrap_or((0.409_092_802_3, 0.0, 0.0));

    let half = obl_rad * 0.5;
    let starfield = [half.sin(), 0.0, 0.0, half.cos()];

    (
        sun_direction,
        obl_rad * rad2deg,
        lan_rad * rad2deg,
        rot_rad * rad2deg,
        starfield,
    )
}

/// 当前推重比（大气有效推力 / 重量），供发射失败文案；与遥测 T/W 同口径。
fn current_twr(asm: &Assembly) -> f64 {
    let weight = asm.total_mass() * G0;
    if weight > 1e-9 {
        pad::effective_thrust(asm) / weight
    } else {
        0.0
    }
}

/// 显示用底部海拔 [m]：主组合体底点相对高程球（`earth_radius`）的高度。
/// 台上待命 ≈ 场坪海拔 + 台架高；与触地判定用的底部净间隙（相对地形）是两个量。
fn bottom_elevation_m(asm: &Assembly, earth_radius: f64) -> f64 {
    asm.primary_bottom_point()
        .map(|p| p.length() - earth_radius)
        .unwrap_or_else(|| asm.state.pos.length() - earth_radius)
}

/// v8 载荷释放判定（切片 `stages[].payload_released` 数据源，2026-12-08）：
/// 载荷体 = undock **keep 侧**（新主控箭体），`v.detached` 不翻（leave 侧才置
/// true，见 `Assembly::undock`）——真机实证「释放后点载荷仍开载荷舱面板、释放
/// 按钮不置灰」根因。按连接口判定：载荷体无任何已连接 dock = 已释放。
/// ⚠ 勿把本位混入 `detached`：detached 的 GD 语义 = 视觉已拆离主控根，
/// stages[].detached 翻沿被 _collect_pending_detach 扫掠消费 → 载荷级节点被
/// 搬进分离体根 = 视觉冻结（「释放后姿态不动」回归，2026-12-08 实证）。
/// 纯函数（tick_tests 单测锚点）。
pub(crate) fn payload_stage_released(v: &orbitx_vessel::Vessel) -> bool {
    v.is_payload_unit && !v.docks.iter().any(|d| d.connected_to.is_some())
}

/// 逐 vessel RCS 六轴带符号电平（payload_satbus R-7，符号约定表 03 §2.2 冻结；
/// 与 `set_attitude_rot`/`set_attitude_lin` 正负组映射 rcs/mod.rs 一致）：
/// 真值 = 该轴**正组 − 负组** `get_group_level` 之差（连续比例电平 [−1,+1]，
/// v1.5 比例化后 bang-bang ±1 为特例）；
/// 镜像 `stages[].throttle` 尾焰口径（mem.rs 注记）。返回
/// `(rot_x, rot_y, rot_z, lin_x, lin_y, lin_z)`。
fn rcs_axis_levels(v: &orbitx_vessel::Vessel) -> (f64, f64, f64, f64, f64, f64) {
    use orbitx_vessel::{get_group_level, ThrusterGroupType as G};
    let lvl = |g: G| get_group_level(v, g);
    let rot_x = lvl(G::AttBankRight) - lvl(G::AttBankLeft); // 滚转：+1 = BankRight
    let rot_y = lvl(G::AttPitchUp) - lvl(G::AttPitchDown); // 俯仰：+1 = PitchUp
    let rot_z = lvl(G::AttYawRight) - lvl(G::AttYawLeft); // 偏航：+1 = YawRight
    let lin_x = lvl(G::AttRight) - lvl(G::AttLeft);
    let lin_y = lvl(G::AttUp) - lvl(G::AttDown);
    let lin_z = lvl(G::AttForward) - lvl(G::AttBack);
    (rot_x, rot_y, rot_z, lin_x, lin_y, lin_z)
}

/// 焦点遥测构建。
///
/// # 口径契约（P4.5 修订）
/// `pos`/`vel`/`r` 恒取焦点船（is_primary = `asm.active` 主级，否则 detached 船）的
/// **船原点状态**——`Assembly.state` 在飞行阶段是簇质心、pad 钉死阶段被 `pad.rs`
/// 覆盖为主级原点，双语义禁止外泄到遥测。模型根挂在主级原点上（scene.toml 级 0），
/// 消费端免 CG 换算；级间分离切焦点时参考系随之切换（集成阶段处理级 0 基准变换）。
/// 视觉/点火口径：本步实际推力占该级主推真空总推力比 ∈ [0,1]。
/// 取 `diagnostics.thrust`（步进冻结，燃空/气压关断为 0），与焰效/点火显示同源；
/// 与油门指令 `level`（控制回显口径）区分。返回 (throttle, firing)。
/// 视觉/点火口径推力级（黑匣子帧 `thrust_level` 同源复用，禁止第二份实现）。
pub(crate) fn visual_throttle(v: &orbitx_vessel::Vessel) -> (f64, bool) {
    let max_total: f64 = v
        .thrusters
        .iter()
        .filter(|t| t.max_thrust > 0.0)
        .map(|t| t.max_thrust)
        .sum();
    if max_total <= 1e-9 {
        return (0.0, false);
    }
    let ratio = (v.diagnostics.thrust / max_total).clamp(0.0, 1.0);
    (ratio, ratio > 0.02)
}

/// 焦点船遥测组装（FlightHud 表盘数据源口径）：pub 供 crate 级诊断探针
/// （tests/tvc_probe.rs）与切片组装（build_slice）同源复用，禁止第二份实现。
pub fn build_focus_telem(
    asm: &Assembly,
    vessel_idx: usize,
    is_primary: bool,
    initial_fuel: &[f64],
    earth_radius: f64,
) -> FocusTelem {
    let vi = vessel_idx.min(asm.vessels.len().saturating_sub(1));
    let v = &asm.vessels[vi];

    let (pos, vel_inertial, mass, fuel, fuel_pct, thrust, display_name) = if is_primary {
        let mass = asm.total_mass();
        let fuel = asm.total_fuel();
        let init: f64 = initial_fuel.iter().sum();
        let fuel_pct = if init > 1e-9 {
            (fuel / init * 100.0).clamp(0.0, 100.0)
        } else {
            0.0
        };
        let thrust: f64 = asm
            .vessels
            .iter()
            .filter(|vv| !vv.detached)
            .map(|vv| vv.diagnostics.thrust)
            .sum();
        (
            v.state.pos,
            v.state.vel,
            mass,
            fuel,
            fuel_pct,
            thrust,
            asm.active_name().to_string(),
        )
    } else {
        let init = initial_fuel
            .get(vi)
            .copied()
            .unwrap_or(v.fuel_mass())
            .max(v.fuel_mass());
        let fuel_pct = if init > 1e-9 {
            (v.fuel_mass() / init * 100.0).clamp(0.0, 100.0)
        } else {
            0.0
        };
        (
            v.state.pos,
            v.state.vel,
            v.mass(),
            v.fuel_mass(),
            fuel_pct,
            v.diagnostics.thrust,
            v.name.clone(),
        )
    };

    let surf = surface_inertial_velocity(pos, asm.planet_orientation.omega);
    let vel_ground = vel_inertial - surf;
    let r_mag = pos.length().max(1e-3);
    let radial = pos * (1.0 / r_mag);
    let mut v_vert = dot(vel_ground, radial);
    if v_vert.abs() < 0.5 {
        v_vert = 0.0;
    }
    let v_horiz = (vel_ground - radial * v_vert).length();
    // 显示高度 = 底部海拔（相对高程球），非离地间隙；判定口径不受影响。
    let alt = if is_primary {
        asm.primary_bottom_point()
    } else {
        Some(Assembly::vessel_bottom_point(&asm.vessels[vi]))
    }
    .map(|p| p.length() - earth_radius)
    .unwrap_or_else(|| pos.length() - earth_radius);
    let twr = if mass > 1e-9 {
        thrust / (mass * G0)
    } else {
        0.0
    };

    let d = &v.diagnostics;
    // 主栈/分离体姿态一律读步进写入的 diagnostics，禁止对 live state 再算一套。
    let (pitch, yaw, roll, tip) = (d.pitch, d.yaw, d.roll, d.tip);

    // 推力方向（WP1）：跨全簇推进器推力加权合成（含固定与万向喷管）——
    // 混合簇里只读单台会漏掉 gimbal 打舵（2026-10-29 实锤：首台固定 lch4
    // → gimbal telem 恒 0，重力转弯段真实打舵被掩盖）。零推力回退 +Y。
    // gimbal 遥测同遍加权：主推（ti < n_main）∧ 点火 ∧ 矢量（max_gimbal>0）
    // ——与 apply_tvc_stack 的 slew 范围同界（tvc/mod.rs 0..n_main 且
    // max_gimbal>0）；无点火矢量引擎回退 0（未打舵，非「首台」口径）。
    let mut dir_acc = Vec3::ZERO;
    let mut thrust_w_sum = 0.0;
    let mut gim_p_acc = 0.0_f64;
    let mut gim_y_acc = 0.0_f64;
    let mut gim_w_sum = 0.0_f64;
    for (ti, t) in v.thrusters.iter().enumerate() {
        let w = t.current_thrust(d.pressure);
        if w <= 0.0 {
            continue;
        }
        dir_acc = dir_acc + t.current_dir() * w;
        thrust_w_sum += w;
        if ti < v.n_main_thrusters && t.max_gimbal > 0.0 {
            gim_p_acc += t.gimbal_pitch * w;
            gim_y_acc += t.gimbal_yaw * w;
            gim_w_sum += w;
        }
    }
    let thrust_dir = if thrust_w_sum > 1e-9 {
        (dir_acc * (1.0 / thrust_w_sum)).unit()
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let (gimbal_p, gimbal_y) = if gim_w_sum > 1e-9 {
        (gim_p_acc / gim_w_sum, gim_y_acc / gim_w_sum)
    } else {
        (0.0, 0.0)
    };
    // TVC 量程（FocusTelem.gimbal_max）：焦点级主推矢量引擎最大舵量，Godot
    // TVC 表盘满量程定标（分离切焦点随下一片自动重算，消费端免分离钩子）。
    // 能力口径与点火无关（未点火矢量引擎仍计入）；无矢量引擎回退 0（消费端
    // 保留默认量程）。slew 范围同界：主推 0..n_main（tvc/mod.rs 同口径）。
    let gimbal_max = v
        .thrusters
        .iter()
        .take(v.n_main_thrusters)
        .map(|t| t.max_gimbal)
        .fold(0.0_f64, f64::max);
    let omega = v.state.omega;

    // 姿态恒取主级（焦点）船参考系：与 pos 同源，pad 钉死/飞行全阶段一致。
    let r = v.state.r;

    FocusTelem {
        is_primary,
        display_name,
        vessel_index: vi as u32,
        pos: [pos.x, pos.y, pos.z],
        vel: [vel_ground.x, vel_ground.y, vel_ground.z],
        altitude: alt,
        speed: vel_ground.length(),
        // 惯性地心速 |v|（评分口径，COMPETITION_RULES §6「惯性地心速」）：
        // speed = 地速（表面相对，大气段仪表语义），本字段 = 惯性系真值。
        speed_inertial: vel_inertial.length(),
        // primary 由 build_slice 尾部 diff 覆盖；detached 恒 0.0（未差分）。
        accel: 0.0,
        v_vert,
        v_horiz,
        mass,
        fuel,
        fuel_pct,
        thrust,
        twr,
        pitch,
        yaw,
        roll,
        tip,
        aoa: d.aoa,
        env: EnvTelem {
            a_grav: d.a_grav,
            g_multiple: d.g_multiple,
            mach: d.mach,
            density: d.density,
            dynamic_pressure: d.dynamic_pressure,
            pressure: d.pressure,
            thrust_atm_scale: d.thrust_atm_scale,
            isp_eff: d.isp_eff,
            drag_force: d.drag_force,
            cd_eff: d.cd_eff,
            temperature: d.temperature,
            sound_speed: d.sound_speed,
            load_factor: d.load_factor,
        },
        omega: [omega.x, omega.y, omega.z],
        gimbal_pitch: gimbal_p,
        gimbal_yaw: gimbal_y,
        gimbal_max,
        // 视觉/点火口径（visual_throttle 单一实现，禁止第二份）：与
        // stages[].throttle / detached .throttle 同源——旧「首台 level」在
        // 首台熄火时会掩盖其余引擎的真实点火。
        throttle: visual_throttle(v).0,
        thrust_dir: [thrust_dir.x, thrust_dir.y, thrust_dir.z],
        rot: flatten_mat3(r),
        skin_temp_k: v.skin_temp_k,
    }
}

#[cfg(test)]
mod tick_tests;
