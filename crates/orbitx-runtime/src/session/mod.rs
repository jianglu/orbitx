//! 从 LoadedSession 装配 Assembly / Control / PlanetarySystem。

mod place;

use orbitx_config::RocketConfig;
use orbitx_controller::capability::ControlCapability;
use orbitx_controller::factory::{build_control, build_graph_workflow, Control};
use orbitx_controller::target::{TargetController, TargetMode};
use orbitx_controller::workflow::WorkFlow;
use orbitx_environment::PlanetarySystem;
use orbitx_math::{StateVectors, Vec3, GGRAV};
use orbitx_vessel::{
    atmosphere_from_config, stage_spec_from_config, surface_inertial_velocity, Assembly, StageSpec,
};
use tracing::info;

use crate::cli::{ControlKindArg, LoadedSession, SessionControl};
use crate::crash::{LandDwellState, LandedState};
use crate::input::InputCmd;
use crate::pad::PadState;
use crate::slice::Slice;
use crate::world::World;

pub use place::launch_attitude;

/// 焦点船对地速率差分记忆（切片导出流状态，与 `last_slice` 同类——非仿真
/// 状态；会话重建即清零）。runtime 逐切片对 primary focus 计算 d|speed|/dt
/// 权威真值：记忆上一有效焦点 (vessel_index, sim_t_ms, speed)，序列起锚 /
/// 焦点切换 / sim_t 不前进或回退（预发射 hold、切片重喂）即重锚发 0.0。
/// 输出单位 m/s²。0.0 语义 = 无有效差分，勿当真零消费。
#[derive(Debug, Clone, Default)]
pub struct SpeedDiffTracker {
    prev: Option<(u32, u64, f64)>,
}

impl SpeedDiffTracker {
    /// 喂入本步焦点 (vessel_index, sim_t_ms, speed)，返回 d|speed|/dt；
    /// 序列起锚 / 焦点切换 / sim_t 不前进或回退 → 0.0 并重锚。
    pub fn diff(&mut self, vessel_index: u32, sim_t: u64, speed: f64) -> f64 {
        let accel = match self.prev {
            Some((pvi, pt, ps)) if pvi == vessel_index && sim_t > pt => {
                (speed - ps) / ((sim_t - pt) as f64 * 1e-3)
            }
            _ => 0.0,
        };
        self.prev = Some((vessel_index, sim_t, speed));
        accel
    }
}

/// 运行态：步进权威持有的船 / 控制 / 环境。
pub struct SimBundle {
    pub asm: Assembly,
    pub control: ActiveControl,
    pub world: World,
    pub earth_radius: f64,
    pub pad: PadState,
    /// 台位支持面（底部落点）地心半径 [m]：`R_elev + base + 台架高`；离地判定基准。
    pub pad_support_radius_m: f64,
    pub crash_msg: String,
    /// 着陆成功终局消息（非空即终局；CLI 负责暂停）。
    pub landed_msg: String,
    /// 发射失败终局消息（非空即终局；CLI 负责暂停）。
    pub launch_failed_msg: String,
    /// 本次飞行曾相对地面离地 >1 m（着陆成功解锁条件）。
    pub was_airborne: bool,
    /// 本次飞行曾有推力尝试（发射失败判定条件）。
    pub thrust_attempted: bool,
    /// Orbiter 式着陆稳定计时（无动力贴地连续 5 s）。
    pub land_dwell: LandDwellState,
    /// 软着陆落定（体固钉姿 / 共转，对齐 Orbiter `land_rot`）。
    pub landed: LandedState,
    pub initial_fuel: Vec<f64>,
    /// 级表显示序（vessel 下标）：上→下→侧挂；加载时算一次，不改 `asm.vessels`。
    pub stage_display_order: Vec<usize>,
    /// 上一步 `build_slice` 的产物。第一步为未就绪的空切片。
    pub last_slice: Slice,
    /// 焦点船 d|speed|/dt 差分记忆（切片导出流状态，同 `last_slice`；会话
    /// 重建清零）。`build_slice` 喂入产出 `FocusTelem.accel`。
    pub acc_tracker: SpeedDiffTracker,
    /// P5.1：可选地表会话（由 `--surface-package` 打开）。
    pub surface: Option<crate::surface_session::SurfaceSession>,
    /// PLAN_2 结构失效模块跨步状态（判定/触地 Δv/链式队列/爆炸事件）。
    pub structural: crate::structural::StructuralState,
    /// payload_satbus R-6：StageActivated 事件 TTL 队列（镜像 separations 模式；
    /// 挂 SimBundle——Reset 重建装配时随会话自然作废，无需显式 clear）。
    pub activated: crate::runtime::activated_queue::ActivatedQueue,
    /// v8 帆板事件 TTL 队列（镜像 activated 模式；随会话作废）。
    pub solar: crate::runtime::solar_queue::SolarQueue,
    /// payload_satbus R-8：KillRot 跨步状态（armed/退出；OC killrot 模块，
    /// runtime tick 挂接：控制 tick → take_rcs_written → killrot tick）。
    pub killrot: orbitx_controller::killrot::KillRotState,
}

impl SimBundle {
    /// True when a surface package session is attached (inject owns `asm.ground`).
    pub fn has_surface_session(&self) -> bool {
        self.surface.is_some()
    }
}

/// 顶层控制（含 Base 空档）。
pub enum ActiveControl {
    Base,
    Manual {
        controller: TargetController,
        caps: ControlCapability,
    },
    /// WorkFlow 控制态。`rcs_enabled` = payload_satbus R-8「RCS 真值通道」
    /// 臂控标志（`InputCmd::SetRcsEnabled` 存入、`rcs_state` 回读，缺省
    /// false 存量零回归）：激活序列「RCS 开启」与 HUD RCS 灯的 orbitx 侧
    /// 真值（架构文档 §4.4；标志存 WorkFlow 控制态，实现落 ActiveControl
    /// 变体字段——行为逐条一致，见交付说明实现注记）。
    WorkFlow {
        wf: Box<dyn WorkFlow>,
        rcs_enabled: bool,
    },
}

impl ActiveControl {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Base => "control:base",
            Self::Manual { .. } => "control:target",
            Self::WorkFlow { .. } => "workflow",
        }
    }

    pub fn tick(&mut self, asm: &mut Assembly, slice: &Slice, dt: f64) {
        match self {
            Self::Base => {}
            Self::Manual { controller, caps } => {
                let mut base = orbitx_controller::base::BaseController::new(asm, caps);
                orbitx_controller::base::Controller::tick(controller, &mut base, dt);
            }
            Self::WorkFlow { wf, .. } => wf.tick(asm, slice, dt),
        }
    }

    /// 图编排直驱轴注册表取走（OC↔OR 冻结接口 #3 的 runtime 侧委托；
    /// Manual/Base 恒空）。tick 冻结顺序：控制 tick → take → killrot tick。
    pub fn take_rcs_written(&mut self) -> Vec<(usize, orbitx_vessel::RotAxis)> {
        match self {
            Self::WorkFlow { wf, .. } => wf.take_rcs_written(),
            _ => Vec::new(),
        }
    }

    /// 图编排主节点激活事件取走（OC↔OR 冻结接口 #3；Manual/Base 恒空）。
    pub fn take_activated_events(&mut self) -> Vec<(String, u64)> {
        match self {
            Self::WorkFlow { wf, .. } => wf.take_activated_events(),
            _ => Vec::new(),
        }
    }

    /// v8 帆板事件取走（solar ActionDrive hold 型重入；Manual/Base 恒空）。
    pub fn take_solar_events(&mut self) -> Vec<(String, bool, u64)> {
        match self {
            Self::WorkFlow { wf, .. } => wf.take_solar_events(),
            _ => Vec::new(),
        }
    }

    /// 分离类输入通道（Separate/Jettison）后的 caps 重建通知：Manual 臂重建
    /// 自身 caps（与既有 Separate 臂同语义）；WorkFlow 臂经 trait 通知图重建。
    fn notify_separation(&mut self, asm: &Assembly) {
        match self {
            Self::Manual { caps, .. } => *caps = ControlCapability::for_primary(asm),
            Self::WorkFlow { wf, .. } => wf.after_separation(asm),
            Self::Base => {}
        }
    }

    /// RCS 臂控开关指令回显（黑匣子控制摘要等无装配上下文的轻量读）。
    pub fn rcs_enabled_cmd(&self) -> bool {
        match self {
            Self::Manual { controller, .. } => controller.rcs_enabled(),
            Self::WorkFlow { rcs_enabled, .. } => *rcs_enabled,
            Self::Base => false,
        }
    }

    pub fn apply_input(&mut self, asm: &mut Assembly, cmd: InputCmd) {
        match self {
            Self::Manual { controller, caps } => match cmd {
                InputCmd::SetThrottle { level } => {
                    let mode = controller.mode().with_throttle(level.clamp(0.0, 1.0));
                    controller.set_mode(mode);
                }
                InputCmd::SetAttitudeAxes { pitch, yaw, roll } => {
                    let thr = controller.mode().throttle();
                    controller.set_mode(TargetMode::PitchTo {
                        pitch,
                        yaw,
                        roll,
                        throttle: thr,
                    });
                    controller.reset_turn();
                }
                InputCmd::SetRcsEnabled { enabled } => {
                    controller.set_rcs_enabled(enabled);
                }
                InputCmd::Separate => {
                    // 2026-10-27 用户拍板：一次分离操作拆掉当前挂接的**所有**侧挂叶
                    // （一键全抛，此前逐个）。Assembly::vessels 保序（undock 只置
                    // detached），按 point 顺序 undock 安全；多次 undock 的
                    // pending_separations 累积，本步经一个 slice 事件整体下发。
                    // 无侧挂叶退化原语义：pick_separate_point（同轴底级）。
                    let mut ids = pick_all_strap_on_points(caps);
                    if ids.is_empty() {
                        ids = pick_separate_point(caps, asm).into_iter().collect();
                    }
                    if !ids.is_empty() {
                        let mut base = orbitx_controller::base::BaseController::new(asm, caps);
                        for id in &ids {
                            let _ = base.separate(id);
                        }
                        *caps = ControlCapability::for_primary(asm);
                    }
                }
                InputCmd::SetGravityTurn { enabled } => {
                    let thr = controller.mode().throttle();
                    if enabled {
                        controller.set_mode(TargetMode::gravity_turn(thr));
                        controller.reset_turn();
                    } else {
                        let (p, y, r) = match controller.mode() {
                            TargetMode::PitchTo {
                                pitch, yaw, roll, ..
                            } => (pitch, yaw, roll),
                            TargetMode::GravityTurn { .. } => {
                                (controller.pitch_cmd(), controller.yaw_cmd(), 0.0)
                            }
                            _ => (0.0, 0.0, 0.0),
                        };
                        controller.set_mode(TargetMode::PitchTo {
                            pitch: p,
                            yaw: y,
                            roll: r,
                            throttle: thr,
                        });
                        controller.reset_turn();
                    }
                }
                InputCmd::WorkflowIgnite => {}
                InputCmd::Jettison => {
                    // payload_satbus R-3 手动兜底通道：全抛罩瓣（按标记全局
                    // 解析；无罩瓣 = 零操作）。分离后重建 caps（同 Separate 臂）。
                    let jettisoned = orbitx_controller::separation::jettison_all(asm);
                    if !jettisoned.is_empty() {
                        self.notify_separation(asm);
                    }
                }
                InputCmd::ReleasePayload => {
                    // v8 星箭分离（用户设计「释放载荷」）：载荷体 undock + 焦点
                    // 自动切载荷（undock 前切 active）。罩门禁拒绝 = 无操作
                    //（GD UI 置灰为第一道；此为执行端把门）。分离后重建 caps。
                    match orbitx_controller::separation::release_payload(asm) {
                        Ok(released) if !released.is_empty() => {
                            self.notify_separation(asm);
                        }
                        Ok(_) => {}
                        Err(reason) => {
                            tracing::warn!("release_payload rejected: {reason}");
                        }
                    }
                }
                InputCmd::SetAttitudeNose {
                    azimuth,
                    elevation,
                    roll,
                } => {
                    let thr = controller.mode().throttle();
                    controller.set_mode(TargetMode::NoseTo {
                        azimuth,
                        elevation,
                        roll,
                        throttle: thr,
                    });
                    controller.reset_turn();
                }
            },
            Self::WorkFlow { wf, rcs_enabled } => {
                // 扩通道第一刀（R-3.5 / 03 §4.2）：Jettison 在 WorkFlow 控制态
                // 生效（Godot 激活序列补抛 / 手动兜底）。**不**复活 Separate 的
                // WorkFlow 臂——其兜底语义 pick_separate_point 会同轴拆级，违背
                // 「无罩瓣时空操作」；Jettison 按标记解析、无目标即空操作。
                match cmd {
                    InputCmd::WorkflowIgnite => wf.ignite(),
                    InputCmd::Jettison => {
                        let jettisoned = orbitx_controller::separation::jettison_all(asm);
                        if !jettisoned.is_empty() {
                            self.notify_separation(asm);
                        }
                    }
                    InputCmd::ReleasePayload => {
                        // v8（工作流控制态生效；图驱动器为阶段 3，命令通道先行）
                        match orbitx_controller::separation::release_payload(asm) {
                            Ok(released) if !released.is_empty() => {
                                self.notify_separation(asm);
                            }
                            Ok(_) => {}
                            Err(reason) => {
                                tracing::warn!("release_payload rejected: {reason}");
                            }
                        }
                    }
                    InputCmd::SetRcsEnabled { enabled } => {
                        // RCS 真值通道（R-8 / 03 §4.4）：WorkFlow 控制态存标志，
                        // `rcs_state` 回读；KillRot 臂控条件消费同一真值。
                        *rcs_enabled = enabled;
                    }
                    _ => {
                        // 其余输入（Separate/Throttle/…）在 WorkFlow 控制态维持
                        // 现状忽略（v13 语义零回归；Separate 可用性复核见交付
                        // 说明首日专项）。
                    }
                }
            }
            Self::Base => {}
        }
    }

    pub fn throttle_cmd(&self) -> f64 {
        match self {
            Self::Manual { controller, .. } => controller.mode().throttle(),
            Self::WorkFlow { wf, .. } => wf.throttle_cmd(),
            Self::Base => 0.0,
        }
    }

    /// Halt 停机动作（WorkFlow 图锁存；Base / Manual 恒 `None`）。
    pub fn halt_action(&self) -> Option<orbitx_controller::workflow::HaltAction> {
        match self {
            Self::WorkFlow { wf, .. } => wf.halt_action(),
            _ => None,
        }
    }

    /// Reset 接线：复位 halt 锁存与图调度状态（Base / Manual no-op）。
    pub fn reset_halt_state(&mut self) {
        if let Self::WorkFlow { wf, .. } = self {
            wf.reset_halt_state();
        }
    }

    /// RCS 姿态参与开关状态与船是否有 RCS 组（HUD 回显）。
    ///
    /// WorkFlow 臂：臂控标志回读（R-8 真值通道，缺省 false 存量零回归）+
    /// 装配扫描主簇 RCS 组（与 `ControlCapability::for_primary` 的
    /// `rcs_groups` 投影同口径——primary 簇 vessel 的 `thruster_groups`）。
    pub fn rcs_state(&self, asm: &Assembly) -> (bool, bool) {
        match self {
            Self::Manual { controller, caps } => {
                (controller.rcs_enabled(), !caps.rcs_groups.is_empty())
            }
            Self::WorkFlow { rcs_enabled, .. } => {
                let has_rcs = asm
                    .components
                    .iter()
                    .any(|c| {
                        asm.vessels
                            .get(c.vessel_index)
                            .is_some_and(|v| !v.thruster_groups.is_empty())
                    });
                (*rcs_enabled, has_rcs)
            }
            Self::Base => (false, false),
        }
    }

    pub fn attitude_targets(&self) -> (f64, f64, f64) {
        match self {
            Self::Manual { controller, .. } => {
                orbitx_controller::workflow::attitude_from_target(controller)
            }
            Self::WorkFlow { wf, .. } => wf.attitude_targets(),
            Self::Base => (0.0, 0.0, 0.0),
        }
    }

    /// 引导型姿态目标（`None` = 本拍无引导目标：纯直驱图程序 / 线性工作流）。
    /// HUD 依此区分「无目标」与「目标 = 竖直」。
    pub fn attitude_targets_opt(&self) -> Option<(f64, f64, f64)> {
        match self {
            Self::Manual { controller, .. } => Some(
                orbitx_controller::workflow::attitude_from_target(controller),
            ),
            Self::WorkFlow { wf, .. } => wf.attitude_targets_opt(),
            Self::Base => None,
        }
    }

    /// NoseTo 目标机头方向（惯性系单位向量；无则 None）。Manual 委托
    /// TargetController（每 tick 重算），WorkFlow 委托图编排飞控口。
    pub fn nose_target(&self) -> Option<[f64; 3]> {
        match self {
            Self::Manual { controller, .. } => controller.nose_cmd(),
            Self::WorkFlow { wf, .. } => wf.nose_target(),
            Self::Base => None,
        }
    }

    pub fn gravity_turn_enabled(&self) -> bool {
        matches!(
            self,
            Self::Manual {
                controller,
                ..
            } if matches!(controller.mode(), TargetMode::GravityTurn { .. })
        )
    }
}

/// 由已解析会话 + 历表数据路径构建运行态。
pub fn build_sim_bundle(
    session: &LoadedSession,
    ephemeris_data: &std::path::Path,
) -> Result<SimBundle, String> {
    let mut psys = PlanetarySystem::load(&session.scenario, ephemeris_data)?;
    psys.update();
    let surface = psys.primary_surface();

    // runtime 不内置默认发射场：无 lp 直接拒绝（load_session 已拦，此为后备）。
    let Some(ref lp) = session.launchpad else {
        return Err("必须指定 --launchpad <lp_xxx.toml>（runtime 不内置默认发射场）".into());
    };
    // 本轮仅主天体可摆放/飞行；非主天体发射场明确拒绝，不按主天体坐标解释。
    if !lp.is_primary {
        return Err(format!(
            "发射场位于天体 `{}`，非主天体摆放/触地尚未支持（当前主天体 `{}`）",
            lp.body_name, session.scenario.primary
        ));
    }

    let stages = rocket_to_stages(&session.rocket);
    let links = dock_links_from_config(&session.rocket);

    // 先开地表会话（含发射场覆盖），摆放才能读合成地面。
    // 包按绑定天体（cfg.body_name，缺省主天体）的 size 校验 R_elev。
    let surface_sess = if let Some(ref cfg) = session.surface {
        let bound_size = if cfg.body_name.is_empty() {
            surface.radius
        } else {
            psys.bodies()
                .iter()
                .find(|b| b.name == cfg.body_name)
                .map(|b| b.size)
                .ok_or_else(|| format!("地表包绑定天体 `{}` 不在天体表中", cfg.body_name))?
        };
        let mut sess = crate::surface_session::SurfaceSession::open(cfg.clone(), bound_size)?;
        sess.set_rot(surface.orientation.rot);
        Some(sess)
    } else {
        None
    };

    let elev_radius_m = surface_sess
        .as_ref()
        .map(|s| s.elev_radius_m)
        .unwrap_or(surface.radius);
    let init = {
        let pad = lp.pad();
        place::initial_state_on_pad(
            &stages,
            lp.config.latitude_deg,
            lp.config.longitude_deg,
            pad.axis_offset_m,
            pad.axis_dir,
            lp.heading_deg,
            elev_radius_m,
            lp.config.base_elevation_m,
            surface.orientation,
        )
    };
    let mut asm = make_assembly(&stages, init, &links);
    // payload_satbus R-7 默认 RCS 注入（03 §4.8，WB-18）：对 `rcs_max_thrust_n`
    // 非空级在装配构造后直接 `add_default_rcs`（**不经** `stage_spec_from_config`
    // ——其保持零改动）。size = 该级几何径向特征尺寸 `max_radius_m` 回退
    // `radius`（与 Godot 喷口镜像同源，WB-15 对拍口径）；vessels 与 stages
    // 下标一一对应（Assembly::with_dock_links 构造序）。
    inject_default_rcs(&mut asm, &stages, &session.rocket.stages);
    for v in &mut asm.vessels {
        if v.rdrag.length() < 1e-12 {
            v.rdrag = Vec3::new(1.0, 0.1, 1.0);
        }
    }

    // 底部归零：place 只按质心 + 半箭高近似，装配原点偏移使底部位置不可靠；
    // 沿底部径向平移全栈，使主组合体底部精确落在台位支持面。
    let support_radius_m = lp.support_radius_m(elev_radius_m);
    if let Some(bottom) = asm.primary_bottom_point() {
        let r = bottom.length().max(1e-9);
        let shift = bottom * ((support_radius_m - r) / r);
        if shift.length() > 1e-12 {
            for v in &mut asm.vessels {
                if !v.detached {
                    v.state.pos = v.state.pos + shift;
                }
            }
            asm.state.pos = asm.state.pos + shift;
        }
    }
    // 台架钉死量 = 归零后 root 船惯性位姿（含 lp heading），再存体固系。
    let pad_pos = asm.vessels[asm.root].state.pos;
    let pad_r = asm.vessels[asm.root].state.r;
    asm.atmosphere = atmosphere_from_config(surface.atmosphere.as_ref());
    asm.planet_radius = surface.radius;
    asm.sid_rot_period = surface.sid_rot_period;
    asm.planet_orientation = surface.orientation;
    // 底部归零后重算共转速度（位置变了）。
    let corot = surface_inertial_velocity(asm.state.pos, surface.orientation.omega);
    for v in &mut asm.vessels {
        if !v.detached {
            v.state.vel = corot;
        }
    }
    asm.state.vel = corot;

    let initial_fuel: Vec<f64> = asm.vessels.iter().map(|v| v.fuel_mass()).collect();
    let stage_display_order = compute_stage_display_order(&asm);

    let mu = GGRAV * surface.mass;
    let control = build_active_control(&session.control, &asm, mu)?;

    info!(
        rocket = %session.rocket.name,
        class = %session.rocket.class,
        control = control.label(),
        scenario = %session.scenario.name,
        ephemeris_data = %ephemeris_data.display(),
        earth_r = surface.radius,
        surface = surface_sess
            .as_ref()
            .map(|s| s.package_root().display().to_string())
            .unwrap_or_else(|| "(none)".into()),
        launchpad = session
            .launchpad
            .as_ref()
            .map(|lp| format!("{}:{}", lp.config.name, lp.pad_name))
            .unwrap_or_else(|| "(default)".into()),
        "sim bundle ready"
    );

    Ok(SimBundle {
        asm,
        structural: Default::default(),
        activated: crate::runtime::activated_queue::ActivatedQueue::new(),
        solar: crate::runtime::solar_queue::SolarQueue::default(),
        killrot: Default::default(),
        control,
        world: World::new(
            psys,
            session.rocket.name.clone(),
            session.rocket.class.clone(),
        ),
        earth_radius: surface.radius,
        pad: PadState::new(pad_pos, pad_r, surface.orientation.rot),
        pad_support_radius_m: support_radius_m,
        crash_msg: String::new(),
        landed_msg: String::new(),
        launch_failed_msg: String::new(),
        was_airborne: false,
        thrust_attempted: false,
        land_dwell: LandDwellState::default(),
        landed: LandedState::default(),
        initial_fuel,
        stage_display_order,
        last_slice: Slice::default(),
        acc_tracker: SpeedDiffTracker::default(),
        surface: surface_sess,
    })
}

/// payload_satbus R-7（03 §4.8 / WB-14/18）：对 `rcs_max_thrust_n` 非空级注入
/// 默认 12 喷口 RCS（6 旋转每台 max/2 + 6 平移每台 max/6、Isp 220 s、位置由
/// size 公式化——`add_default_rcs` 布局）。注入后 `caps.rcs_groups` 自动投影
/// （build_active_control 在其后构造，零改动口径）；`rcs_enabled` 缺省关
/// （WorkFlow 臂标志 false / target 模式 R 键关），上升段不耗模块燃料。
pub(crate) fn inject_default_rcs(
    asm: &mut Assembly,
    stage_specs: &[StageSpec],
    stage_cfgs: &[orbitx_config::StageConfig],
) {
    for (i, cfg_stage) in stage_cfgs.iter().enumerate() {
        let Some(max_thrust) = cfg_stage.rcs_max_thrust_n else {
            continue;
        };
        let Some(v) = asm.vessels.get_mut(i) else {
            continue;
        };
        // size = 该级几何径向特征尺寸：schema 2 `geometry.max_radius_m` 回退
        // schema 1 `radius`（StageSpec::geometry 统一入口，与底部/海拔同源）。
        let size = stage_specs
            .get(i)
            .map(|s| s.geometry().max_radius_m)
            .unwrap_or(cfg_stage.radius);
        orbitx_vessel::add_default_rcs(v, size, max_thrust);
    }
}

/// 级表显示序：芯级栈按 root 系 Y 降序（上→下），再侧挂按方位角。
///
/// 只读 `components` / strap-on 叶；不改 `vessels` 存储序。
pub fn compute_stage_display_order(asm: &Assembly) -> Vec<usize> {
    use orbitx_vessel::ThrustReadout;
    use std::collections::HashSet;

    let n = asm.vessels.len();
    if n == 0 {
        return Vec::new();
    }

    let strap: HashSet<usize> = asm.strap_on_leaf_indices().map(|(i, _)| i).collect();

    let mut y_of = vec![0.0_f64; n];
    let mut xz_of = vec![(0.0_f64, 0.0_f64); n];
    for c in &asm.components {
        if c.vessel_index < n {
            y_of[c.vessel_index] = c.rpos.y;
            xz_of[c.vessel_index] = (c.rpos.x, c.rpos.z);
        }
    }

    let mut stack: Vec<usize> = (0..n).filter(|i| !strap.contains(i)).collect();
    stack.sort_by(|&a, &b| {
        y_of[b]
            .partial_cmp(&y_of[a])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.cmp(&b))
    });

    let mut sides: Vec<usize> = strap.into_iter().collect();
    sides.sort_by(|&a, &b| {
        let (xa, za): (f64, f64) = xz_of[a];
        let (xb, zb): (f64, f64) = xz_of[b];
        let aa = za.atan2(xa);
        let ab = zb.atan2(xb);
        aa.partial_cmp(&ab)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.cmp(&b))
    });

    stack.extend(sides);
    stack
}

fn build_active_control(
    sc: &SessionControl,
    asm: &Assembly,
    mu: f64,
) -> Result<ActiveControl, String> {
    match sc {
        SessionControl::Control(ControlKindArg::Base) => Ok(ActiveControl::Base),
        SessionControl::Control(ControlKindArg::Target) => {
            // 冷启动油门 0。
            let controller = TargetController::new(TargetMode::VerticalHold { throttle: 0.0 });
            let caps = ControlCapability::for_primary(asm);
            Ok(ActiveControl::Manual { controller, caps })
        }
        SessionControl::WorkFlow { desc, .. } => match build_control(desc, asm, mu) {
            // rcs_enabled 缺省 false（R-8 真值通道缺省零回归；SetRcsEnabled 存入）。
            Control::WorkFlow(wf) => Ok(ActiveControl::WorkFlow {
                wf,
                rcs_enabled: false,
            }),
            Control::Controller(_) => Err("build_control returned Controller".into()),
        },
        SessionControl::Graph { ir, .. } => build_graph_workflow(ir, asm, mu).map(|wf| {
            ActiveControl::WorkFlow {
                wf,
                rcs_enabled: false,
            }
        }),
    }
}

/// 手动分离批量口（2026-10-27 用户拍板）：当前挂接的全部侧挂叶 point id。
fn pick_all_strap_on_points(caps: &ControlCapability) -> Vec<String> {
    use orbitx_controller::capability::SeparationKind;
    caps.separation_points
        .iter()
        .filter(|p| matches!(p.kind, SeparationKind::StrapOnLeaf { .. }))
        .map(|p| p.id.clone())
        .collect()
}

fn pick_separate_point(caps: &ControlCapability, asm: &Assembly) -> Option<String> {
    use orbitx_controller::capability::SeparationKind;
    // 优先空燃料侧挂。
    for pt in &caps.separation_points {
        if let SeparationKind::StrapOnLeaf { vessel, .. } = pt.kind {
            if vessel < asm.vessels.len() && asm.vessels[vessel].fuel_mass() < 1.0 {
                return Some(pt.id.clone());
            }
        }
    }
    for pt in &caps.separation_points {
        if matches!(pt.kind, SeparationKind::StrapOnLeaf { .. }) {
            return Some(pt.id.clone());
        }
    }
    caps.separation_points
        .iter()
        .find(|p| matches!(p.kind, SeparationKind::CoaxialStage))
        .map(|p| p.id.clone())
}

fn rocket_to_stages(config: &RocketConfig) -> Vec<StageSpec> {
    config.stages.iter().map(stage_spec_from_config).collect()
}

fn dock_links_from_config(config: &RocketConfig) -> Option<Vec<(usize, usize, usize, usize)>> {
    config.dock_links.as_ref().map(|links| {
        links
            .iter()
            .map(|l| (l.stage, l.port, l.remote_stage, l.remote_port))
            .collect()
    })
}

fn make_assembly(
    stages: &[StageSpec],
    init_state: StateVectors,
    links: &Option<Vec<(usize, usize, usize, usize)>>,
) -> Assembly {
    match links {
        Some(l) => Assembly::with_dock_links(stages, init_state, l),
        None => Assembly::new(stages, init_state),
    }
}

#[cfg(test)]
mod tests;
