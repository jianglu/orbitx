//! `TargetController`——目标导向控制算法（模式 b）。
//!
//! 用户期望航天器朝哪飞、推力多大（即现 cli 控制能力）。内部根据目标 + 当前姿态/状态 +
//! 部分遥测，经 `BaseController` 控制本步怎么飞。**不 own caps**（caps 由 Runtime/WorkFlow
//! 拥有），只 own 算法状态（`TargetMode`、重力转向 kick 进度等）。caps 变化由拥有者换，
//! `TargetController` 经 `base` 观察新 caps，算法状态保留。
//!
//! `TargetMode` 枚举：
//! - `VerticalHold { throttle }` → `apply_tvc(0, 0)`，保竖直。
//! - `PitchTo { pitch, yaw, roll, throttle }` → `apply_tvc(pitch, yaw)`，朝指定姿态；
//!   roll 仅为目标记录（TVC 无滚转轴），RCS 开启时由 tick 内 RCS 参与段执行。
//! - `ProgradeHold { throttle }` → 由速度方向反解 pitch/yaw 目标（保当前滚转）。
//! - `RetrogradeHold { throttle }` → 反向（`-prograde`）。
//! - `NoseTo { azimuth, elevation, roll, throttle }` → 罗盘方位/俯仰目标机头：
//!   azimuth 0=北顺时针（随星球自转每 tick 重投影当地罗盘架）、elevation
//!   仰角（±90° 极点塌缩就近极竖直）。每 tick 经
//!   `nose_dir_from_az_el` → `nose_target_angles_body` 反解 (pitch, yaw) 喂
//!   TVC——目标读数按当前体架相位对齐，「机头 = d̂ ⇔ 误差 = 0」对任意
//!   滚转（固定罗盘架目标会与体架读数相减漏进滚转，已弃用于控制路径）；
//!   roll 仅为目标记录（无滚转执行机构），派生方向经 `nose_cmd` 上行切片。
//! - `GravityTurn { throttle, kick_pitch, kick_yaw, kick_rate, min_alt, min_speed }` → 标准重力转向：
//!   高度或地面速度低于门槛时竖直；再按 `kick_rate` 把姿态指令爬到 `(kick_pitch, kick_yaw)`。
//!   播种段和其后都调用 `apply_tvc`：播种时跟随爬升指令，机头接近播种角且地速在播种方向同侧后，
//!   改为推力∥地面速度（无风时即空速，α≈0）。
//!
//! TVC 命令落在本体 caps 的第一个 tvc 组（单 body 通常仅一个）；无 tvc 组则跳过 TVC。
//! 油门策略按本体派生：`Primary` → `SyncPrimary`，`Detached` → `ActiveOnly`。

use crate::base::{BaseController, Controller};
use crate::capability::BodyRef;
use crate::throttle::ThrottlePolicy;
use orbitx_math::{cross, dot, Vec3};
use orbitx_vessel::{attitude as att, RotAxis};

/// 默认播种俯仰 [rad]。默认赤道台上向东落在偏航，俯仰保持 0。
pub const DEFAULT_KICK_PITCH: f64 = 0.0;
/// 默认播种偏航 [rad]（≈+5°）。默认赤道台上 body +X 为当地向东，正偏航把机头朝 +X。
pub const DEFAULT_KICK_YAW: f64 = 0.087_266;
/// 默认播种指令爬升速率 [rad/s]。
pub const DEFAULT_KICK_RATE: f64 = 0.05;
/// 开始 kick 的最低质心高度 [m]。150 m 箭长时尾部约在 425 m，高出塔身两百多米。
pub const DEFAULT_MIN_ALT: f64 = 500.0;
/// 开始 kick 的最低地面速度 [m/s]。
pub const DEFAULT_MIN_SPEED: f64 = 50.0;
/// 机头与最终播种角的接近阈值 [rad]（0.09°）。俯仰和偏航都落在此范围内才结束播种。
pub const SEED_NEAR: f64 = 0.09_f64.to_radians();

/// 目标导向模式。
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TargetMode {
    /// 保竖直（pitch/yaw 目标 = 0）。
    VerticalHold { throttle: f64 },
    /// 朝指定俯仰/偏航/滚转角 [rad]（竖直=0）。roll 仅为目标记录（TVC 无滚转轴），
    /// RCS 参与段开启时经 RCS 执行。
    PitchTo {
        pitch: f64,
        yaw: f64,
        roll: f64,
        throttle: f64,
    },
    /// 沿速度方向（prograde）。
    ProgradeHold { throttle: f64 },
    /// 反速度方向（retrograde）。
    RetrogradeHold { throttle: f64 },
    /// 罗盘机头指向：方位角 0=北顺时针 [rad]、仰角 [rad]（±90° 极点塌缩
    /// 就近极竖直）。随星球自转每 tick 重投影；roll 仅为目标记录。
    NoseTo {
        azimuth: f64,
        elevation: f64,
        roll: f64,
        throttle: f64,
    },
    /// 标准重力转向：过门槛后播种一次俯仰/偏航，再让推力对齐地面速度（α≈0）。
    GravityTurn {
        throttle: f64,
        /// 播种俯仰 [rad]。
        kick_pitch: f64,
        /// 播种偏航 [rad]。
        kick_yaw: f64,
        /// 播种指令沿 `(kick_pitch, kick_yaw)` 爬升的速率 [rad/s]。
        kick_rate: f64,
        /// 开始 kick 的最低质心高度 [m]。
        min_alt: f64,
        /// 开始 kick 的最低地面速度 [m/s]。
        min_speed: f64,
    },
}

impl TargetMode {
    /// 该模式的油门开度。
    pub fn throttle(&self) -> f64 {
        match *self {
            TargetMode::VerticalHold { throttle }
            | TargetMode::PitchTo { throttle, .. }
            | TargetMode::ProgradeHold { throttle }
            | TargetMode::RetrogradeHold { throttle }
            | TargetMode::NoseTo { throttle, .. }
            | TargetMode::GravityTurn { throttle, .. } => throttle,
        }
    }

    /// 替换油门，其它字段不变。
    pub fn with_throttle(self, throttle: f64) -> Self {
        match self {
            TargetMode::VerticalHold { .. } => TargetMode::VerticalHold { throttle },
            TargetMode::PitchTo { pitch, yaw, roll, .. } => TargetMode::PitchTo {
                pitch,
                yaw,
                roll,
                throttle,
            },
            TargetMode::ProgradeHold { .. } => TargetMode::ProgradeHold { throttle },
            TargetMode::RetrogradeHold { .. } => TargetMode::RetrogradeHold { throttle },
            TargetMode::NoseTo {
                azimuth,
                elevation,
                roll,
                ..
            } => TargetMode::NoseTo {
                azimuth,
                elevation,
                roll,
                throttle,
            },
            TargetMode::GravityTurn {
                kick_pitch,
                kick_yaw,
                kick_rate,
                min_alt,
                min_speed,
                ..
            } => TargetMode::GravityTurn {
                throttle,
                kick_pitch,
                kick_yaw,
                kick_rate,
                min_alt,
                min_speed,
            },
        }
    }

    /// 默认参数的标准重力转向。播种指向默认赤道台上的当地向东。
    pub fn gravity_turn(throttle: f64) -> Self {
        TargetMode::GravityTurn {
            throttle,
            kick_pitch: DEFAULT_KICK_PITCH,
            kick_yaw: DEFAULT_KICK_YAW,
            kick_rate: DEFAULT_KICK_RATE,
            min_alt: DEFAULT_MIN_ALT,
            min_speed: DEFAULT_MIN_SPEED,
        }
    }
}

/// 目标导向控制器。
pub struct TargetController {
    mode: TargetMode,
    /// GravityTurn 播种指令沿 `(kick_pitch, kick_yaw)` 已爬过的弧长 [rad]。
    turn_pitch: f64,
    /// Kick 是否完成（此后锁 prograde）。
    kick_done: bool,
    /// 本步实际下发的俯仰目标 [rad]（GravityTurn 按阶段更新）。
    pitch_cmd: f64,
    /// 本步实际下发的偏航目标 [rad]。
    yaw_cmd: f64,
    /// NoseTo 模式本步派生的机头方向（惯性系单位向量；切片上行用）。
    /// 非 NoseTo 模式每 tick 清 None——无状态残留。
    nose_cmd: Option<[f64; 3]>,
    /// RCS 姿态参与开关（客户端 R 键；Runtime 经 `set_rcs_enabled` 下发）。
    /// 开启且船有 RCS 组时，tick 内按姿态误差驱动 RCS 三轴辅助收敛。
    rcs_enabled: bool,
    /// 反指大角翻转机动（2026-12-08）：Some((通道 0=Pitch/X 1=Yaw/Y 2=Bank/Z,
    /// 符号 ±1)) = 单通道恒速翻转中。进入：机头-目标夹角 > 150°（nose_dir_error
    /// 反指邻域病态）；通道 = 世界系最小旋转轴的体架分量最大者（其余两轴速率
    /// 制动——多通道跟踪世界轴实测慢速离轴翻滚，体架需求随体姿漂移互馈）。
    /// 单轴旋转 = 主轴旋转（对称惯量欧拉耦合为零）+ 制动轴阻尼扰动 = 稳定。
    /// 退出：夹角 < 5° 交回常规级联（收拾残余偏差——单轴扫掠平面与目标的
    /// 轴失配残余 ≤ ~90°，良态可收敛）。
    flip_drive: Option<(u8, f64)>,
    /// 滚转误差连续化锁存（2026-12-08）：滚转目标与读数差 ±180° 时 wrap 符号
    /// 歧义（滚转空间的反指）——环路绕 ±180 边界来回打。连续化 = 本帧连续误差
    /// = 上帧连续误差 + wrap(本帧原始 − 上帧原始)（穿越 ±180 不换方向）。
    roll_err_cont: f64,
    roll_err_prev_raw: Option<f64>,
}

impl TargetController {
    pub fn new(mode: TargetMode) -> Self {
        Self {
            mode,
            turn_pitch: 0.0,
            kick_done: false,
            pitch_cmd: 0.0,
            yaw_cmd: 0.0,
            nose_cmd: None,
            rcs_enabled: false,
            flip_drive: None,
            roll_err_cont: 0.0,
            roll_err_prev_raw: None,
        }
    }

    pub fn mode(&self) -> TargetMode {
        self.mode
    }
    pub fn set_mode(&mut self, mode: TargetMode) {
        self.mode = mode;
        // 换目标/换模式：翻转通道选择作废（新目标重评估）；滚转连续化重置。
        self.flip_drive = None;
        self.roll_err_prev_raw = None;
    }
    pub fn rcs_enabled(&self) -> bool {
        self.rcs_enabled
    }
    pub fn set_rcs_enabled(&mut self, enabled: bool) {
        self.rcs_enabled = enabled;
    }
    /// 重力转向播种指令已爬过的弧长 [rad]。纯俯仰播种时等于俯仰指令。
    pub fn turn_pitch(&self) -> f64 {
        self.turn_pitch
    }
    pub fn kick_done(&self) -> bool {
        self.kick_done
    }
    /// 本步下发的俯仰目标 [rad]。
    pub fn pitch_cmd(&self) -> f64 {
        self.pitch_cmd
    }
    /// 本步下发的偏航目标 [rad]。
    pub fn yaw_cmd(&self) -> f64 {
        self.yaw_cmd
    }
    /// NoseTo 模式本步派生的机头方向（惯性系单位向量）；无目标/退化 None。
    pub fn nose_cmd(&self) -> Option<[f64; 3]> {
        self.nose_cmd
    }
    /// 重置重力转向进度（切模式时由拥有者调）。
    pub fn reset_turn(&mut self) {
        self.turn_pitch = 0.0;
        self.kick_done = false;
        self.pitch_cmd = 0.0;
        self.yaw_cmd = 0.0;
    }
}

/// 由本体派生默认油门策略。
fn default_policy(base: &BaseController) -> ThrottlePolicy {
    match base.caps().body {
        BodyRef::Primary => ThrottlePolicy::SyncPrimary,
        BodyRef::Detached(_) => ThrottlePolicy::ActiveOnly,
    }
}

/// 播种方向上的地速倾角 [rad]。同侧为正。
///
/// 水平地速在播种方向上的投影对垂直地速做 `atan2`。+俯仰沿 body −Z 的水平投影，
/// +偏航沿 body +X 的水平投影（默认赤道台上即当地向东）。
fn flight_path_along_seed(base: &BaseController, v_g: Vec3, kick_pitch: f64, kick_yaw: f64) -> f64 {
    if v_g.length2() < 1e-12 {
        return 0.0;
    }
    let pos = base.position();
    let r_mag = pos.length();
    if r_mag < 1e-3 {
        return 0.0;
    }
    let radial = pos * (1.0 / r_mag);
    let v_vert = dot(v_g, radial);
    let (bx, _by, bz) = base.body_axes();
    let pitch_h = horizontal(-bz, radial);
    let yaw_h = horizontal(bx, radial);
    let raw = pitch_h * kick_pitch + yaw_h * kick_yaw;
    if raw.length2() < 1e-18 {
        return 0.0;
    }
    let v_along = dot(v_g - radial * v_vert, raw.unit());
    v_along.atan2(v_vert)
}

fn horizontal(v: Vec3, radial: Vec3) -> Vec3 {
    v - radial * dot(v, radial)
}

fn attitude_near_seed(base: &BaseController, kick_pitch: f64, kick_yaw: f64) -> bool {
    let (p, y) = base.pitch_yaw_angles();
    (p - kick_pitch).abs() <= SEED_NEAR && (y - kick_yaw).abs() <= SEED_NEAR
}

/// 反解速度方向对应的 (pitch, yaw) 目标 [rad]。
pub(crate) fn prograde_target_angles(base: &BaseController, vel: Vec3) -> (f64, f64) {
    let pos = base.position();
    let r_mag = pos.length();
    if r_mag < 1e-3 {
        return (0.0, 0.0);
    }
    let radial = pos * (1.0 / r_mag);
    let d = vel.unit();
    let (bx, _by, _bz) = base.body_axes();
    let mut tx = bx - d * dot(bx, d);
    if tx.length2() < 1e-18 {
        tx = radial;
    }
    tx = tx.unit();
    let tz = cross(tx, d).unit();
    let p = dot(radial, tz).clamp(-1.0, 1.0);
    let y = (-dot(radial, tx)).clamp(-1.0, 1.0);
    (p.asin(), y.asin())
}

impl Controller for TargetController {
    fn tick(&mut self, base: &mut BaseController, dt: f64) {
        let throttle = self.mode.throttle();
        let policy = default_policy(base);
        base.set_throttle(policy, throttle);

        // nose_cmd 每 tick 重算：非 NoseTo 模式恒 None（切模式无残留）。
        self.nose_cmd = None;
        // 方向目标（TVC 方向口径）：大角度/水平姿态良定。未设置时走角度版
        // （近竖直小角度模式：PitchTo / GravityTurn kick）。
        let mut dir_target: Option<Vec3> = None;
        let (pitch_t, yaw_t, roll_t) = match self.mode {
            TargetMode::VerticalHold { .. } => {
                let pos = base.position();
                if pos.length2() > 1e-12 {
                    dir_target = Some(pos.unit());
                }
                (0.0, 0.0, 0.0)
            }
            TargetMode::PitchTo {
                pitch, yaw, roll, ..
            } => (pitch, yaw, roll),
            TargetMode::ProgradeHold { .. } => {
                let v = base.velocity();
                if v.length2() < 1e-12 {
                    (0.0, 0.0, 0.0)
                } else {
                    dir_target = Some(v.unit());
                    let (p, y) = prograde_target_angles(base, v);
                    (p, y, 0.0)
                }
            }
            TargetMode::RetrogradeHold { .. } => {
                let v = base.velocity();
                if v.length2() < 1e-12 {
                    (0.0, 0.0, 0.0)
                } else {
                    dir_target = Some(-v.unit());
                    let (p, y) = prograde_target_angles(base, v);
                    (-p, -y, 0.0)
                }
            }
            TargetMode::NoseTo {
                azimuth,
                elevation,
                roll,
                ..
            } => {
                // 罗盘 (az, el) → 当地惯性系 d̂（radial 随星球自转每 tick
                // 重投影）→ 体架相位对齐反解 TVC (pitch, yaw)。目标读数随
                // 当前滚转共轭旋转，保证「机头 = d̂ ⇔ PD 误差 = 0」对任意
                // 滚转——固定罗盘架目标（旧 `nose_target_angles`）与体架
                // 读数相减会把滚转漏进稳态方位/仰角（黑匣子 rocket_8562
                // 实测 −70°/−53° 伪平衡点，2026-11-09 修复）。
                // 控制执行走方向口径（d̂ 直接进 TVC），角度读数仅作遥测；
                // tip≈90° 时 asin 分解看不到方位差（C5 P4 task2h 实锤）。
                // 位置退化（原点）无当地架，保竖直。
                let pos = base.position();
                let r_mag = pos.length();
                if r_mag < 1e-3 {
                    (0.0, 0.0, roll)
                } else {
                    let radial = pos * (1.0 / r_mag);
                    let d = att::nose_dir_from_az_el(radial, azimuth, elevation);
                    let (bx, _by, bz) = base.body_axes();
                    let (p, y) = att::nose_target_angles_body(radial, d, bx, bz);
                    self.nose_cmd = Some([d.x, d.y, d.z]);
                    dir_target = Some(d);
                    (p, y, roll)
                }
            }
            TargetMode::GravityTurn {
                kick_pitch,
                kick_yaw,
                kick_rate,
                min_alt,
                min_speed,
                ..
            } => {
                let v_g = base.ground_velocity();
                let speed = v_g.length();
                if base.altitude() < min_alt || speed < min_speed {
                    (0.0, 0.0, 0.0)
                } else if !self.kick_done {
                    let mag = (kick_pitch * kick_pitch + kick_yaw * kick_yaw).sqrt();
                    self.turn_pitch =
                        (self.turn_pitch + kick_rate.max(0.0) * dt).clamp(0.0, mag.max(0.0));
                    let scale = if mag < 1e-12 {
                        0.0
                    } else {
                        self.turn_pitch / mag
                    };
                    let fp = flight_path_along_seed(base, v_g, kick_pitch, kick_yaw);
                    if attitude_near_seed(base, kick_pitch, kick_yaw) && fp > 0.0 {
                        self.kick_done = true;
                    }
                    (kick_pitch * scale, kick_yaw * scale, 0.0)
                } else if v_g.length2() < 1e-12 {
                    (0.0, 0.0, 0.0)
                } else {
                    dir_target = Some(v_g.unit());
                    let (p, y) = prograde_target_angles(base, v_g);
                    (p, y, 0.0)
                }
            }
        };
        self.pitch_cmd = pitch_t;
        self.yaw_cmd = yaw_t;

        // 堆叠语义 TVC（v6.2/WP1 修复）：控制当前级 + 侧挂的全部引擎
        // （`ThrustReadout::lit_thrusting_indices` 范围，`max_gimbal>0` 者执行）
        // ——旧 `tvc_groups.first()` 恒命中会话启动首组，分离后舵打在已分离
        // 船上（新主级无 TVC：yaw 不收敛/喷管无动画实锤）。
        match dir_target {
            Some(d) => base.apply_tvc_stack_dir(d, dt),
            None => base.apply_tvc_stack(pitch_t, yaw_t, dt),
        }

        // RCS 姿态参与段（2026-12-07 级联位置→速率环重写 + 本轮仲裁/比例化）：
        // need = 体轴剩余旋转分量（rad）：pitch/yaw 取 nose_dir_error 的**原值**
        // （(0,1,0)×d_body 的 X/Z 分量——本身即"需要的旋转"，无 Euler 符号歧义；
        // TVC 槽的取反版只服务万向节符号约定）；roll 取 r_err（绕体 Y）。
        // ω_des = clamp(K·need)；w_err = ω_des − ω_axis（同体轴直接相减，跨约定
        // 零映射）；**比例电平** level = t_sign(axis)·clamp(w_err/W_SAT, ±1)——
        // 速率误差线性映射（旧 ±1 满档 bang-bang 在速率死区边缘反复全档脉冲
        // 互咬 = 抖振根源；Orbiter killrot 同为连续电平 arot/mam 口径）。
        // t_sign 运行时实测（killrot::axis_pos_level_torque_sign 组净力矩投影），
        // 布局变化自校准（2026-12-07 RCS 装载 z 翻转后仍成立）。
        // **仲裁（TVC 主，RCS 专滚转 + 兜底）**：`tvc::stack_has_authority`（lit 集
        // 内存在带矢量且推力>0 的引擎，与 TVC 执行链同口径）为真 → pitch/yaw
        // 两轴归 TVC，RCS 仅驱动滚转（Yaw 通道 = 绕体 +Y，TVC 无滚转执行机构）；
        // TVC 不可用（熄火/无矢量/无组）→ RCS 三轴兜底。开关关或无组时三轴全 0
        // ——**每 tick 显式清零**（旧版 rcs_enabled=false 直接 skip，末次电平
        // 锁存 = 喷口持续点火）。
        let group_ids: Vec<String> = base
            .caps()
            .rcs_groups
            .iter()
            .map(|g| g.id.clone())
            .collect();
        if !group_ids.is_empty() && !self.rcs_enabled {
            // 开关关：三轴显式清零（防末次电平锁存）。
            for id in &group_ids {
                base.set_rcs(id, RotAxis::Pitch, 0.0);
                base.set_rcs(id, RotAxis::Bank, 0.0);
                base.set_rcs(id, RotAxis::Yaw, 0.0);
            }
        } else if !group_ids.is_empty() {
            const RCS_ANGLE_DEADZONE: f64 = 0.5_f64.to_radians();
            const RCS_W_MAX: f64 = 0.15; // 速率限幅 [rad/s]（≈8.6°/s，RCS 温和档）
            const RCS_K: f64 = 0.8; // 位置→速率增益 [1/s]
            const RCS_W_DEADZONE: f64 = 0.01; // 速率死区 [rad/s]
            const RCS_W_SAT: f64 = 0.25; // 电平饱和速率 [rad/s]：|w_err| 达此值即满档
            // 反指翻转机动阈值：进入 > 150°（反指锥）、退出 < 5°（常规级联
            // 末段精修）。单通道主轴旋转驱动（见状态字段注）。
            let rcs_flip_enter_cos = 150_f64.to_radians().cos();
            let rcs_flip_exit_cos = 5_f64.to_radians().cos();
            // 翻转速率：梯形剖面（2026-12-08 手感调优）——远段恒速
            // RCS_FLIP_W_MAX（0.3 rad/s ≈ 17°/s，plant 横向 α≈0.022 支撑，
            // 178° 翻转 ~24s → ~15s）；近段比例减速（K·angle_remaining），
            // <5° 退出时残速 ≈ K×5° ≈ 0.07 与常规环需求匹配 = 无过冲回摆。
            const RCS_FLIP_W_MAX: f64 = 0.3;
            let rcs_flip_w = |angle_remaining: f64| -> f64 {
                (RCS_K * angle_remaining).clamp(0.0, RCS_FLIP_W_MAX)
            };
            // 滚转误差连续化（2026-12-08）：wrap 到 [−π,π] 的原始误差在 ±180
            // 处符号歧义（滚转空间的反指——翻转机动后滚转读数恰落 ±180 时
            // 环路绕边界来回打）。连续化 = 上帧连续误差 + wrap(本帧原始差)，
            // 穿越 ±180 不换方向（长路径一致续航）。
            let r_err_raw = roll_t - base.roll_angle();
            let r_err_wrap = if r_err_raw > std::f64::consts::PI {
                r_err_raw - std::f64::consts::TAU
            } else if r_err_raw < -std::f64::consts::PI {
                r_err_raw + std::f64::consts::TAU
            } else {
                r_err_raw
            };
            let r_err = match self.roll_err_prev_raw {
                Some(prev) => self.roll_err_cont + (r_err_wrap - prev).clamp(
                    -std::f64::consts::PI,
                    std::f64::consts::PI,
                ),
                None => r_err_wrap,
            };
            self.roll_err_cont = r_err;
            self.roll_err_prev_raw = Some(r_err_wrap);
            // need（体轴剩余旋转；**左手运动学 Sense 已修正**，2026-12-08 三重
            // 机器实证：①翻转 ω.x>0 夹角 180→4.9 收敛 ②退出后 ω.x<0 发散
            // ③线性化 d(pitch)/dt=−ω.x——三者一致 ⇒ ω 通道正方向 = 机头向
            // −Z_body 倾，nose_dir_error 的 ep/ey（右手分解约定）**反号**：
            // dir 路径取 **(−ep,−ey)**（与 TVC apply_tvc_stack_dir 同款——
            // 旧注「只服务万向节符号」系误诊，实为运动学 Sense 修正）；
            // None 路径的 −(pitch_t−p_cur) 已是修正后符号（保持）。
            let (need_x, need_z) = match dir_target {
                Some(d) => {
                    let (ep, ey) = base.nose_dir_error(d);
                    (-ep, -ey)
                }
                None => {
                    let (p_cur, y_cur) = base.attitude_errors();
                    (-(pitch_t - p_cur), -(yaw_t - y_cur))
                }
            };
            // roll：机器验证 d(roll_angle)/dt = −ω.y ⇒ 闭合需 ω.y = −K·err
            //（旧 +K·need_y 使滚转读数背离目标 = 滚转通道同款反号）。
            let need_y = -r_err;
            // 角死区内清零需求（Hold 面收敛后 ω_des=0 → 持续刹车至静默，无抖振）。
            let nz = |v: f64| if v.abs() <= RCS_ANGLE_DEADZONE { 0.0 } else { v };
            let omega = base.omega();

            // —— 反指大角翻转机动状态机（dir 路径；None 无 d̂ 不适用）——
            // 进入：夹角 > 150°（nose_dir_error 反指邻域病态：误差方向随滚转
            // 1:1 旋转 + 逐轴 clamp 方向塌缩 = 持续摆动，2026-12-08 真机实锤）。
            // 通道 = 世界系最小旋转轴（cross(nose, d̂)；≈180° 退化回退「d̂ 垂直
            // 分量」→ 再退化体 +X，同 π 分支约定）的体架分量最大者。
            // 退出：夹角 < 5° 交回常规级联（收拾残余——单轴扫掠平面与目标的
            // 轴失配残余 ≤ ~90°，良态可收敛）。
            let (bx, by, bz) = base.body_axes();
            let angle_remaining = match dir_target {
                Some(d) => dot(by, d.unit()).clamp(-1.0, 1.0).acos(),
                None => 0.0,
            };
            if dir_target.is_none() {
                self.flip_drive = None;
            } else {
                let d = dir_target.unwrap().unit();
                let cos_a = dot(by, d); // 机头(+Y)·目标 的 cos
                if cos_a > rcs_flip_exit_cos {
                    // 退出：< 5° 交回常规级联。
                    self.flip_drive = None;
                } else if self.flip_drive.is_none() && cos_a < rcs_flip_enter_cos {
                    // 进入：世界系最小旋转轴 → 体架分量最大通道。
                    let mut axis_w = cross(by, d);
                    if axis_w.length2() < 1e-8 {
                        axis_w = d - by * dot(d, by);
                    }
                    if axis_w.length2() < 1e-8 {
                        axis_w = bx;
                    }
                    let comps = (dot(axis_w, bx), dot(axis_w, by), dot(axis_w, bz));
                    let (idx, sign) = if comps.0.abs() >= comps.1.abs()
                        && comps.0.abs() >= comps.2.abs()
                    {
                        (0u8, comps.0.signum())
                    } else if comps.1.abs() >= comps.2.abs() {
                        (1u8, comps.1.signum())
                    } else {
                        (2u8, comps.2.signum())
                    };
                    self.flip_drive = Some((idx, sign));
                }
            }

            // —— 三通道速率期望 ——
            // 翻转中：单通道 ±W_MAX 恒速旋转（主轴旋转，欧拉耦合为零）+ 其余
            // 两通道速率制动（wd=0 → 速率环阻尼全部扰动）。常规（< 5°）：need
            // 向量 × K，横向模长统一钳 W_MAX（方向保持——逐轴独立 clamp 在大
            // 误差多轴时把需求方向塌缩成 ±45° 对角线）；roll 纯量。
            let (wd_x, wd_y, wd_z) = if let Some((idx, sign)) = self.flip_drive {
                let w = sign * rcs_flip_w(angle_remaining);
                match idx {
                    1 => (0.0, w, 0.0),
                    2 => (0.0, 0.0, w),
                    _ => (w, 0.0, 0.0),
                }
            } else {
                let mut wdx = RCS_K * nz(need_x);
                let mut wdz = RCS_K * nz(need_z);
                let mag = (wdx * wdx + wdz * wdz).sqrt();
                if mag > RCS_W_MAX {
                    let f = RCS_W_MAX / mag;
                    wdx *= f;
                    wdz *= f;
                }
                (
                    wdx,
                    (RCS_K * nz(need_y)).clamp(-RCS_W_MAX, RCS_W_MAX),
                    wdz,
                )
            };
            // 速率环：有效电平 = ts · clamp(w_err/W_SAT)（比例，替换旧 ±1 满档）。
            let lvl = |w_des: f64, w: f64, ts: f64| -> f64 {
                let w_err = w_des - w;
                if w_err.abs() <= RCS_W_DEADZONE {
                    0.0
                } else {
                    ts * (w_err / RCS_W_SAT).clamp(-1.0, 1.0)
                }
            };
            // 仲裁判定：TVC 主 → pitch/yaw 兜底通道恒 0（滚转归 RCS 专属）。
            let tvc_main = base.tvc_stack_available();
            for id in group_ids.iter() {
                // t_sign 按**组所属体**实测（RCS 组可属非活跃体——如释放前的
                // 载荷体；用活跃体测会全 0 → 电平全零）。先只读收集三轴符号，
                // 再写电平（免 &mut 冲突）。
                let Some(g) = base
                    .caps()
                    .rcs_groups
                    .iter()
                    .find(|g| g.id == *id)
                else {
                    continue;
                };
                let Some(gv) = base.vessel_at(g.vessel_index) else {
                    continue;
                };
                let ts_p = crate::killrot::axis_pos_level_torque_sign(gv, RotAxis::Pitch);
                let ts_b = crate::killrot::axis_pos_level_torque_sign(gv, RotAxis::Bank);
                let ts_y = crate::killrot::axis_pos_level_torque_sign(gv, RotAxis::Yaw);
                let (lvl_p, lvl_b) = if tvc_main {
                    (0.0, 0.0)
                } else {
                    (lvl(wd_x, omega.x, ts_p), lvl(wd_z, omega.z, ts_b))
                };
                base.set_rcs(id, RotAxis::Pitch, lvl_p);
                base.set_rcs(id, RotAxis::Bank, lvl_b);
                base.set_rcs(id, RotAxis::Yaw, lvl(wd_y, omega.y, ts_y));
            }
        }
    }
}

#[cfg(test)]
mod tests;
