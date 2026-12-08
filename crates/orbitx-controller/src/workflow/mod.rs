//! `WorkFlow`——Godot 编辑的工作流 toml 解析 + 编排（模式 c/d）。
//!
//! WorkFlow 模式下 **WorkFlow 自管子控制器**（Runtime 不直接持多 Controller）。`WorkFlow`
//! trait tick 取 `&mut Assembly` 以便为多 body 构造 `BaseController`。
//!
//! - [`TargetWorkFlow`]（模式 c）：own 1 个 `TargetController`（主 body）+ 主 body caps，
//!   tick 按阶段条件设目标配置，构造主 body `BaseController` 调 `target.tick`。
//! - [`SuperWorkFlow`]（模式 d）：own 子控制器舰队 + 各 body caps，tick 按 toml 编排为每 body
//!   构造 `BaseController`、经 base 读遥测/姿态、精确命令各部件；分离时按编排重建 caps +
//!   派生子控制器（入轨自动驾驶）。
//! - [`GraphWorkFlow`]（图编排，`graph/`）：`[[nodes]]` + `[[edges]]` 图 IR 的 ACTIVE 调度器
//!   （点火 / 主节点三态 / 条件延时 / 驱动叶 / Halt 停机）。**与上面两套线性档平行实现**，
//!   未复用其逻辑；`orbitx-runtime` 按文件是否含 `[[nodes]]` 分流。竞赛 DLC 走本路径。
//!   两套实现的收敛属待办架构债，见 [`ROADMAP_WORKFLOW.md`](../../../../docs/ROADMAP_WORKFLOW.md)。
//!
//! caps 归属：WorkFlow 模式 → WorkFlow own；手动模式 → Runtime own。控制器不 own caps。
//!
//! ## TOML schema
//!
//! ### TargetWorkFlow（`kind = "target"`）
//! ```toml
//! kind = "target"
//! name = "falcon9-ascent"
//!
//! [[phases]]
//! mode = "vertical_hold"
//! throttle = 1.0
//! transition = { kind = "altitude", op = "gt", value = 10000.0 }
//!
//! [[phases]]
//! mode = "gravity_turn"
//! throttle = 1.0
//! kick_pitch = 0.0
//! kick_yaw = 0.087
//! kick_rate = 0.05
//! transition = { kind = "altitude", op = "gt", value = 80000.0 }
//!
//! [[phases]]
//! mode = "prograde_hold"
//! throttle = 1.0
//! # 末段可不写 transition（workflow 永驻该阶段，is_done 由上层判）
//! ```
//!
//! ### SuperWorkFlow（`kind = "super"`）
//! ```toml
//! kind = "super"
//! name = "falcon9-full"
//!
//! [[steps]]
//! action = "throttle"
//! group = "Core"
//! level = 1.0
//!
//! [[steps]]
//! action = "tvc"
//! group = "Core-tvc"
//! pitch = 0.0
//! yaw = 0.0
//!
//! [[steps]]
//! action = "wait"
//! duration = 5.0
//!
//! [[steps]]
//! action = "separate"
//! point = "Booster-sep-0"
//! ```

pub mod graph;
pub mod pred;
pub mod super_wf;
pub mod target_wf;

use serde::{Deserialize, Serialize};

use crate::target::TargetMode;

pub use pred::{PredOp, PredTerm};

/// 顶层工作流 tick 入口（编排，需 `&mut Assembly` 为多 body 构造 `BaseController`）。
/// `slice` 是上一步步进切片；第一步未就绪时遥测条件为假。
pub trait WorkFlow: Send {
    fn tick(
        &mut self,
        asm: &mut orbitx_vessel::Assembly,
        slice: &orbitx_protocol::mem::Slice,
        dt: f64,
    );
    fn is_done(&self) -> bool;
    /// 图编排点火（发射命令）。线性 phases/steps 工作流忽略。
    fn ignite(&mut self) {}
    /// Halt 停机动作（首次激活锁存；三开关语义见 WORKFLOW.md §5.5）。
    /// 线性 phases/steps 恒 `None`，runtime 零影响。
    fn halt_action(&self) -> Option<HaltAction> {
        None
    }
    /// Reset 接线：复位 halt 锁存与图调度状态（新会话可正常步进）。
    /// 线性 phases/steps no-op。
    fn reset_halt_state(&mut self) {}
    /// HUD：当前目标油门（无 Target 驱动时为 0）。
    fn throttle_cmd(&self) -> f64 {
        0.0
    }
    /// HUD：引导型姿态目标 [rad]（pitch / yaw / roll 的目标）。
    /// 返回 `None` = 本工作流无引导目标（纯直驱程序 / 线性 steps）——HUD 据此
    /// 显示「无目标」而不是把 (0,0,0)（= 竖直）当成真实目标。
    fn attitude_targets_opt(&self) -> Option<(f64, f64, f64)> {
        None
    }
    /// HUD：引导型姿态目标（旧接口，无目标时回落 (0,0,0)）。保留兼容；
    /// 消费方需区分「无目标 / 竖直目标」请用 [`Self::attitude_targets_opt`]。
    fn attitude_targets(&self) -> (f64, f64, f64) {
        self.attitude_targets_opt().unwrap_or((0.0, 0.0, 0.0))
    }
    /// HUD：NoseTo 目标机头方向（惯性系单位向量；无则 None）。
    fn nose_target(&self) -> Option<[f64; 3]> {
        None
    }

    /// RCS 直驱写入登记（OC↔OR **冻结接口 #3**，`payload_satbus` R-8）：本拍
    /// 图内 RCS 直驱写过的 `(vessel_index, RotAxis)`，取走即清空；KillRot 同拍
    /// 跳过这些轴（其余轴照写）。runtime 冻结顺序：控制 tick → 本方法 →
    /// killrot tick。线性 phases/steps 工作流恒空（缺省实现）。
    fn take_rcs_written(&mut self) -> Vec<(usize, orbitx_vessel::RotAxis)> {
        Vec::new()
    }

    /// 主节点激活事件（OC↔OR **冻结接口 #3**，`payload_satbus` R-6）：取走即
    /// 清空，元素 = `(stage 机制名, 产生步 step_index)`；runtime 入 TTL 队列
    /// 随切片下发（`stage_activated_events`，`born_t_ms` 由 runtime 权威派生，
    /// 消费端按 `(born_t_ms, stage)` 去重）。线性 phases/steps 工作流恒空
    /// （缺省实现）。
    fn take_activated_events(&mut self) -> Vec<(String, u64)> {
        Vec::new()
    }

    /// v8 帆板事件取走（solar 驱动命中；(vessel_name, deploy, born_step) 批量）。
    /// 线性路径无 solar 驱动 → 默认空（图编排覆写）。
    fn take_solar_events(&mut self) -> Vec<(String, bool, u64)> {
        Vec::new()
    }

    /// 分离类操作（Separate/Jettison 输入通道，03 §4.2）后的 caps 重建通知：
    /// 图编排重建主 caps + 归零油门回显锁存（旧锁存属于已抛掉舱段，与图内
    /// Separate 驱动分支同语义）；线性工作流 no-op（缺省实现）。仅输入通道
    /// 需要——图内驱动分支已各自重建。
    fn after_separation(&mut self, _asm: &orbitx_vessel::Assembly) {}
}

/// Halt 停机动作三开关（`NodeBody::Halt` 激活锁存产物；runtime 按
/// `RUNTIME.md`「停机收尾与 Halted 事件」分派）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HaltAction {
    /// 停全部控制输出（锁存后每拍持续断言清零，幂等）。
    pub shutdown_controls: bool,
    /// 停止仿真步进（切片停发）。
    pub stop_stepping: bool,
    /// 黑匣子 flush 收尾 + 上行 `Halted` 事件。
    pub save_recorder: bool,
}

/// 从 `TargetMode` + 控制器瞬时指令生成 HUD 姿态目标。
pub fn attitude_from_target(ctrl: &crate::target::TargetController) -> (f64, f64, f64) {
    match ctrl.mode() {
        TargetMode::VerticalHold { .. } => (0.0, 0.0, 0.0),
        TargetMode::PitchTo {
            pitch, yaw, roll, ..
        } => (pitch, yaw, roll),
        TargetMode::GravityTurn { .. } => (ctrl.pitch_cmd(), ctrl.yaw_cmd(), 0.0),
        TargetMode::ProgradeHold { .. } | TargetMode::RetrogradeHold { .. } => (0.0, 0.0, 0.0),
        TargetMode::NoseTo { roll, .. } => (ctrl.pitch_cmd(), ctrl.yaw_cmd(), roll),
    }
}

/// 工作流种类。
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum WorkFlowKind {
    Target,
    Super,
}

/// 工作流 TOML 描述（顶层）。
#[derive(Debug, Clone, Deserialize)]
pub struct WorkFlowDesc {
    pub kind: WorkFlowKind,
    pub name: String,
    #[serde(default)]
    pub phases: Option<Vec<PhaseDesc>>,
    #[serde(default)]
    pub steps: Option<Vec<StepDesc>>,
}

/// 驱动写入模式（WORKFLOW.md §5.7，设计文档 §10）：`target` = 绝对目标值
/// （**serde 缺省**，旧 wf 无字段零迁移零回归）；`delta` = 相对增量——激活时刻
/// 当前目标值 ± Δ，钳制（俯仰/仰角 ±90°、油门 0~1）在 orbitx 驱动激活写入处
/// 执行（graph `exec_drive` delta 分支）。纯参数语义：不新增驱动类型。
///
/// 载体（同构增字段）：[`TargetModeDesc::NoseTo`] / [`TargetModeDesc::PitchTo`]
/// / graph `ActionDrive::Throttle` 三处；键名 `write`（`mode` 已被
/// [`TargetModeDesc`] 的 serde tag 占用）。其余 TargetMode 变体无值输入项 /
/// 动态路径引导（§10.1 白名单），不带此字段。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WriteMode {
    /// 绝对目标值（现状语义）。
    Target,
    /// 相对增量（延时循环每次激活累加一次 Δ）。
    Delta,
}

/// 目标导向模式（TOML 友好；`#[serde(tag = "mode")]` 内联表示）。
#[derive(Debug, Clone, Deserialize, Serialize, PartialEq)]
#[serde(tag = "mode")]
pub enum TargetModeDesc {
    #[serde(rename = "vertical_hold")]
    VerticalHold { throttle: f64 },
    #[serde(rename = "pitch_to")]
    PitchTo {
        pitch: f64,
        yaw: f64,
        throttle: f64,
        /// 写入模式（[`WriteMode`]，WORKFLOW.md §5.7）：缺省 `target`（None）=
        /// pitch 为绝对目标值；`delta` = pitch 为增量量（激活写入处钳 ±90°）。
        /// 主标量集 = pitch（yaw / throttle 恒绝对，§10 增量口径）。
        #[serde(default, skip_serializing_if = "Option::is_none")]
        write: Option<WriteMode>,
    },
    #[serde(rename = "prograde_hold")]
    ProgradeHold { throttle: f64 },
    #[serde(rename = "retrograde_hold")]
    RetrogradeHold { throttle: f64 },
    /// 罗盘机头指向：方位 0=北顺时针 [rad]、仰角 [rad]。roll 无 TOML 入口
    /// （无滚转执行机构，映射恒 0.0 仅为目标记录）。
    #[serde(rename = "nose_to")]
    NoseTo {
        azimuth: f64,
        elevation: f64,
        throttle: f64,
        /// 写入模式（[`WriteMode`]，WORKFLOW.md §5.7）：缺省 `target`（None）=
        /// azimuth / elevation 为绝对目标值；`delta` = 二者均为增量量（激活写入
        /// 处仰角钳 ±90°；方位角为罗盘量不钳，增量填 0 表达纯俯仰）。
        /// 主标量集 = azimuth + elevation（throttle 恒绝对，§10 增量口径）。
        #[serde(default, skip_serializing_if = "Option::is_none")]
        write: Option<WriteMode>,
    },
    #[serde(rename = "gravity_turn")]
    GravityTurn {
        throttle: f64,
        #[serde(default = "default_kick_pitch")]
        kick_pitch: f64,
        #[serde(default = "default_kick_yaw")]
        kick_yaw: f64,
        #[serde(default = "default_kick_rate")]
        kick_rate: f64,
        #[serde(default = "default_min_alt")]
        min_alt: f64,
        #[serde(default = "default_min_speed")]
        min_speed: f64,
    },
}

fn default_kick_pitch() -> f64 {
    crate::target::DEFAULT_KICK_PITCH
}
fn default_kick_yaw() -> f64 {
    crate::target::DEFAULT_KICK_YAW
}
fn default_kick_rate() -> f64 {
    crate::target::DEFAULT_KICK_RATE
}
fn default_min_alt() -> f64 {
    crate::target::DEFAULT_MIN_ALT
}
fn default_min_speed() -> f64 {
    crate::target::DEFAULT_MIN_SPEED
}

impl TargetModeDesc {
    /// 转为运行时 `TargetMode`。
    pub fn to_mode(&self) -> TargetMode {
        self.clone().into()
    }
}

impl From<TargetModeDesc> for TargetMode {
    fn from(d: TargetModeDesc) -> Self {
        match d {
            TargetModeDesc::VerticalHold { throttle } => TargetMode::VerticalHold { throttle },
            // write 字段（WORKFLOW.md §5.7）不参与 TargetMode 转换——增量解析在
            // 图执行器激活写入处按 TargetController 当前值完成（graph::runtime），
            // 线性 phases 解析兼容该键但语义仍按绝对目标（增量仅图编排定义）。
            TargetModeDesc::PitchTo {
                pitch,
                yaw,
                throttle,
                ..
            } => TargetMode::PitchTo {
                pitch,
                yaw,
                roll: 0.0,
                throttle,
            },
            TargetModeDesc::ProgradeHold { throttle } => TargetMode::ProgradeHold { throttle },
            TargetModeDesc::RetrogradeHold { throttle } => TargetMode::RetrogradeHold { throttle },
            TargetModeDesc::NoseTo {
                azimuth,
                elevation,
                throttle,
                ..
            } => TargetMode::NoseTo {
                azimuth,
                elevation,
                roll: 0.0,
                throttle,
            },
            TargetModeDesc::GravityTurn {
                throttle,
                kick_pitch,
                kick_yaw,
                kick_rate,
                min_alt,
                min_speed,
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
}

/// 阶段过渡条件：与图 `terms[]` 元素同形的单条谓词（无 combine）。
pub type TransitionDesc = PredTerm;

/// TargetWorkFlow 阶段描述。
#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct PhaseDesc {
    #[serde(flatten)]
    pub mode: TargetModeDesc,
    /// 末段可省略（永驻）；非末段必须恰好一个条件。
    #[serde(default)]
    pub transition: Option<TransitionDesc>,
}

/// SuperWorkFlow 步骤（`#[serde(tag = "action")]` 内联表示）。
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(tag = "action")]
pub enum StepDesc {
    #[serde(rename = "throttle")]
    Throttle { group: String, level: f64 },
    #[serde(rename = "tvc")]
    Tvc { group: String, pitch: f64, yaw: f64 },
    #[serde(rename = "rcs")]
    Rcs {
        group: String,
        axis: String,
        level: f64,
    },
    #[serde(rename = "separate")]
    Separate { point: String },
    /// 抛罩步骤（`payload_satbus` R-3.4，03 §2.5 冻结）：单元变体无参数、
    /// **无 stage 绑定 = 全部罩瓣**（按 `is_fairing_shell && !detached` 全局
    /// 解析），语义同图驱动 `ActionDrive::Jettison`；无罩瓣空操作；重复
    /// 步骤天然幂等（已 detached 不再命中）。
    #[serde(rename = "jettison")]
    Jettison,
    /// v8 星箭分离（用户设计「释放载荷」）：语义同图驱动
    /// `ActionDrive::ReleasePayload`（is_payload_unit 全局首个 M3 + 罩门禁 +
    /// 焦点迁移）；无已挂载荷空操作；重复幂等。
    ReleasePayload,
    #[serde(rename = "wait")]
    Wait { duration: f64 },
}

use std::fmt;

/// 解析错误：toml 语法 + schema 校验。
#[derive(Debug)]
pub enum SchemaError {
    Parse(toml::de::Error),
    Validate(String),
}

impl fmt::Display for SchemaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SchemaError::Parse(e) => write!(f, "toml 解析失败: {e}"),
            SchemaError::Validate(msg) => write!(f, "schema 校验失败: {msg}"),
        }
    }
}

impl std::error::Error for SchemaError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            SchemaError::Parse(e) => Some(e),
            SchemaError::Validate(_) => None,
        }
    }
}

impl From<toml::de::Error> for SchemaError {
    fn from(e: toml::de::Error) -> Self {
        SchemaError::Parse(e)
    }
}

/// 解析工作流 TOML（含 kind 与 phases/steps 匹配校验）。
pub fn from_toml_str(s: &str) -> Result<WorkFlowDesc, SchemaError> {
    let desc: WorkFlowDesc = toml::from_str(s)?;
    validate(&desc)?;
    Ok(desc)
}

fn validate(desc: &WorkFlowDesc) -> Result<(), SchemaError> {
    if desc.name.trim().is_empty() {
        return Err(SchemaError::Validate("name 不能为空".into()));
    }
    match desc.kind {
        WorkFlowKind::Target => {
            let phases = desc
                .phases
                .as_ref()
                .ok_or_else(|| SchemaError::Validate("target 工作流需要 [[phases]]".into()))?;
            if desc.steps.is_some() {
                return Err(SchemaError::Validate(
                    "target 工作流不应含 [[steps]]".into(),
                ));
            }
            if phases.is_empty() {
                return Err(SchemaError::Validate("phases 不能为空".into()));
            }
            for (i, p) in phases.iter().enumerate() {
                let is_last = i == phases.len() - 1;
                match &p.transition {
                    None => {
                        if !is_last {
                            return Err(SchemaError::Validate(format!(
                                "phase[{i}] 非末段必须 transition"
                            )));
                        }
                    }
                    Some(t) => {
                        t.validate(&format!("phase[{i}] transition"))
                            .map_err(SchemaError::Validate)?;
                    }
                }
            }
        }
        WorkFlowKind::Super => {
            let steps = desc
                .steps
                .as_ref()
                .ok_or_else(|| SchemaError::Validate("super 工作流需要 [[steps]]".into()))?;
            if desc.phases.is_some() {
                return Err(SchemaError::Validate(
                    "super 工作流不应含 [[phases]]".into(),
                ));
            }
            if steps.is_empty() {
                return Err(SchemaError::Validate("steps 不能为空".into()));
            }
            for (i, s) in steps.iter().enumerate() {
                if let StepDesc::Wait { duration } = s {
                    if *duration < 0.0 {
                        return Err(SchemaError::Validate(format!(
                            "step[{i}] wait duration 不能为负"
                        )));
                    }
                }
                if let StepDesc::Throttle { level, .. } = s {
                    if !(0.0..=1.0).contains(level) {
                        return Err(SchemaError::Validate(format!(
                            "step[{i}] throttle level 须在 [0,1]，实际 {level}"
                        )));
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
