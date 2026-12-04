//! KillRot 消旋控制器（R-8；需求 v4 权威离散律，`payload_satbus` 起用）。
//!
//! **控制律（实现权威 = 需求 R-8 v4 量纲闭合离散律；orbiter `Vessel.cpp:3890-3917`
//! 字面公式仅行为参照，禁照抄——其第一项 `−ω·I·SimDT` 为角动量量纲、第二项
//! `(I_k−I_j)·ω_j·ω_k` 为力矩量纲，直接相加不闭合，实际行为近似 bang-bang）**：
//!
//! ```text
//! 主轴系（I = diag(I_x, I_y, I_z) 绝对惯量 [kg·m²]；ω 体体系 [rad/s]；dt = 物理步长）：
//!   τ_i = I_i·ω_i/dt + (I_k − I_j)·ω_j·ω_k        （(i,j,k) 为循环序）
//!   level_i = clamp(τ_i / τ_max_i, −1, +1)
//!   τ_max_i（MaxAngularMoment）= 旋转组推力和 × 力臂（`add_default_rcs` 布局下
//!                               = (max_thrust/2) × size）
//! 写 6 旋转组（经 [`orbitx_vessel::rcs::set_attitude_rot`]）；
//! |ω| < 1e-5 rad/s → 释放 6 组、退出（armed → idle，状态可读）。
//! ```
//!
//! 量纲闭合性（WB-2 机器证明级断言）：`I_i·ω_i/dt` [kg·m²·rad/s ÷ s = N·m] 与
//! `(I_k−I_j)·ω_j·ω_k` [kg·m²·rad²/s² = N·m] 同量纲方可相加；任取 ω/I/dt 按律写
//! level 一步后 ω′ ≈ 0。**符号如何闭合（数据驱动，不硬编码）**：律的 `τ_i` 语义
//! = 「一步归零所需动力学力矩的取反」（`τ_i = −T_req_i`，对三轴循环序逐轴成立，
//! 其中 `T_req_i = −I_iω_i/dt + (I_j−I_k)ω_jω_k` 由 orbitx 欧拉方程
//! `orbitx-dynamics::euler_inv_full` 反解）。写执行器时按布局**实测的正电平力矩
//! 方向符号** `s_i`（`axis_pos_level_torque_sign`，读正组首喷口 r×F 主导轴符号）
//! 把律映射为 level：`level_i = clamp(−s_i·τ_i / τ_max_i, ±1)`，使作用力矩恒
//! `T_i = s_i·level_i·τ_max_i = −τ_i = T_req_i`，一步归零。若布局/组配对约定
//! 调整（如 set_attitude_rot 正负组互换），符号自动跟随，律本体零改动。
//!
//! **触发与优先级（冻结）**：
//! 1. 臂控：`rcs_enabled == true` 且 vessel 存在 RCS 旋转组且未被销毁；
//! 2. TargetController 引导中不介入（宿主以 `attitude_targets_opt().is_some()`
//!    同源判定传入 [`KillRot::tick`] 的 `guidance_active`）——本拍整体 no-op；
//! 3. 直驱轴不覆盖：`GraphWorkFlow::take_rcs_written()` 返回的本拍
//!    `(vessel_index, axis)` 注册表命中轴跳过，其余轴照写；
//! 4. 燃料耗尽：RCS 无燃料无推力 → level 写入无效、模式保持 armed、无崩溃
//!    无错误刷屏（FM-7，声明性语义）。
//!
//! tick 挂接（宿主 = orbitx-runtime，INS-OR）：控制 tick 之后、结构判定之前；
//! 冻结顺序：控制 tick → `take_rcs_written()` → killrot tick。

use orbitx_math::{cross, Vec3};
use orbitx_vessel::rcs::{set_attitude_rot, RotAxis, ThrusterGroupType};
use orbitx_vessel::{Assembly, Vessel};

/// 退出阈值 [rad/s]（冻结）：全部 eligible vessel `|ω| < EXIT_OMEGA_RAD_S` 时
/// 释放 6 旋转组并 armed → idle。
pub const EXIT_OMEGA_RAD_S: f64 = 1e-5;

/// 消旋状态（slice 消费端以 `rcs_enabled && |ω|` 派生呈现，本状态为机制侧真值）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KillRotState {
    /// 未臂控 / 已收敛退出。
    #[default]
    Idle,
    /// 臂控中（每拍按律写 6 旋转组）。
    Armed,
}

/// KillRot 控制器实例（状态机：Idle ↔ Armed；执行器写入经
/// `set_attitude_rot` 直达 vessel，不经 caps 点表）。
#[derive(Debug, Default)]
pub struct KillRot {
    state: KillRotState,
}

impl KillRot {
    pub fn new() -> Self {
        Self::default()
    }

    /// 当前状态（armed / idle，供宿主 SimBundle / 遥测读取）。
    pub fn state(&self) -> KillRotState {
        self.state
    }

    /// 臂控（载荷激活序列「RCS 开启」时由宿主调用；幂等）。
    pub fn arm(&mut self) {
        self.state = KillRotState::Armed;
    }

    /// 显式撤防（会话重置等）；不写执行器。
    pub fn disarm(&mut self) {
        self.state = KillRotState::Idle;
    }

    /// 每拍执行（宿主在控制 tick 之后、结构判定之前调用）。
    ///
    /// - `rcs_enabled`：臂控条件（冻结优先级 1）；false → 本拍 no-op（armed
    ///   保持挂起，FM-5/7 语义）。
    /// - `guidance_active`：TargetController 引导中（冻结优先级 2）→ 本拍整体
    ///   no-op（不写、不退出判定）。
    /// - `rcs_written`：本拍直驱已写 `(vessel_index, axis)` 注册表（冻结优先级
    ///   3，`GraphWorkFlow::take_rcs_written()` 产物）——命中轴跳过，其余轴照写。
    pub fn tick(
        &mut self,
        asm: &mut Assembly,
        rcs_enabled: bool,
        guidance_active: bool,
        rcs_written: &[(usize, RotAxis)],
        dt: f64,
    ) {
        if self.state != KillRotState::Armed || !rcs_enabled || guidance_active || dt <= 0.0 {
            return;
        }
        let eligible: Vec<usize> = (0..asm.vessels.len())
            .filter(|&vi| is_eligible(&asm.vessels[vi]))
            .collect();
        if eligible.is_empty() {
            return;
        }

        // 退出判定（冻结）：全部 eligible `|ω| < 1e-5` → 释放 6 组 + armed → idle。
        let all_converged = eligible
            .iter()
            .all(|&vi| asm.vessels[vi].state.omega.length() < EXIT_OMEGA_RAD_S);
        if all_converged {
            for &vi in &eligible {
                release_rot_groups(&mut asm.vessels[vi]);
            }
            self.state = KillRotState::Idle;
            return;
        }

        for vi in eligible {
            // 直驱轴命中 → 该船该拍整体跳过？否——冻结口径为「命中轴跳过，
            // 其余轴照写」，故逐轴判。
            let v = &mut asm.vessels[vi];
            let omega = v.state.omega;
            let inertia = v.inertia_about_com();
            for axis in [RotAxis::Pitch, RotAxis::Yaw, RotAxis::Bank] {
                if rcs_written.iter().any(|&(wvi, waxis)| wvi == vi && waxis == axis) {
                    continue;
                }
                let tau_max = axis_torque_capacity(v, axis);
                if tau_max <= 0.0 {
                    continue;
                }
                let tau = axis_torque_demand(inertia, omega, dt, axis);
                // 律 → level 映射（符号数据驱动，见模块注释「符号如何闭合」）：
                // level = −s·τ/τ_max，使作用力矩 s·level·τ_max = −τ = T_req。
                let s = axis_pos_level_torque_sign(v, axis);
                let level = (-s * tau / tau_max).clamp(-1.0, 1.0);
                set_attitude_rot(v, axis, level);
            }
        }
    }
}

/// v4 权威离散律（纯函数，WB-2 机器证明的断言对象）。
///
/// 返回该轴力矩需求 `τ_i` [N·m]：`I_i·ω_i/dt + (I_k − I_j)·ω_j·ω_k`（(i,j,k)
/// 循环序；I = 绝对惯量对角线 [kg·m²]，ω 体体系 [rad/s]）。**注意返回值语义是
/// 「level 空间的力矩需求」**：正值经 `set_attitude_rot` 写正向组（执行器产生
/// 负轴动力学力矩，见模块注释符号推导）。
pub fn axis_torque_demand(inertia: Vec3, omega: Vec3, dt: f64, axis: RotAxis) -> f64 {
    match axis {
        // (i, j, k) = (x, y, z)
        RotAxis::Pitch => inertia.x * omega.x / dt + (inertia.z - inertia.y) * omega.y * omega.z,
        // (i, j, k) = (y, z, x)
        RotAxis::Yaw => inertia.y * omega.y / dt + (inertia.x - inertia.z) * omega.z * omega.x,
        // (i, j, k) = (z, x, y)
        RotAxis::Bank => inertia.z * omega.z / dt + (inertia.y - inertia.x) * omega.x * omega.y,
    }
}

/// 轴最大力矩容量 MaxAngularMoment [N·m]（冻结口径：旋转组推力和 × 力臂）。
///
/// 从 vessel 实际旋转组布局逐推进器计算 `Σ max_thrust × |r × d|`——
/// `add_default_rcs` 默认布局（单喷口力臂 = size、推力 = max/2）下恰为
/// `(max_thrust/2) × size`（WB-3 断言口径）。正负组取较大侧（对称布局相等）。
pub fn axis_torque_capacity(v: &Vessel, axis: RotAxis) -> f64 {
    let (pos, neg) = rot_groups(axis);
    pos_group_capacity(v, pos).max(pos_group_capacity(v, neg))
}

fn rot_groups(axis: RotAxis) -> (ThrusterGroupType, ThrusterGroupType) {
    match axis {
        RotAxis::Pitch => (ThrusterGroupType::AttPitchUp, ThrusterGroupType::AttPitchDown),
        RotAxis::Yaw => (ThrusterGroupType::AttYawRight, ThrusterGroupType::AttYawLeft),
        RotAxis::Bank => (ThrusterGroupType::AttBankRight, ThrusterGroupType::AttBankLeft),
    }
}

fn pos_group_capacity(v: &Vessel, group: ThrusterGroupType) -> f64 {
    let Some(g) = v
        .thruster_groups
        .iter()
        .find(|g| g.group_type == group)
    else {
        return 0.0;
    };
    g.thruster_indices
        .iter()
        .filter_map(|&i| v.thrusters.get(i))
        .map(|t| t.max_thrust * cross(t.pos, t.base_dir).length())
        .sum()
}

/// 该轴**正电平**的力矩方向符号 `s_i`（体轴代数符号；+1 = 正轴 / −1 = 负轴）。
///
/// 从布局读正组首喷口 `r × F` 的主导轴分量符号——与 [`axis_torque_capacity`]
/// 同一数据源（`add_default_rcs` 实布局），不硬编码组语义。律 → level 映射
/// 用它闭合符号（见模块注释）；默认布局下 Pitch → −1（PITCHUP 力矩 −X）、
/// Yaw → +1（YAWRIGHT 力矩 +Y）、Bank → −1（BANKRIGHT 力矩 −Z）。
fn axis_pos_level_torque_sign(v: &Vessel, axis: RotAxis) -> f64 {
    let (pos, _) = rot_groups(axis);
    let Some(g) = v.thruster_groups.iter().find(|g| g.group_type == pos) else {
        return 0.0;
    };
    let Some(&ti) = g.thruster_indices.first() else {
        return 0.0;
    };
    let Some(t) = v.thrusters.get(ti) else {
        return 0.0;
    };
    let c = cross(t.pos, t.base_dir);
    let (ax, ay, az) = (c.x.abs(), c.y.abs(), c.z.abs());
    if ax >= ay && ax >= az {
        c.x.signum()
    } else if ay >= az {
        c.y.signum()
    } else {
        c.z.signum()
    }
}

/// KillRot 作用对象：未分离、未坠毁、未损毁且存在 RCS 旋转组的 vessel
/// （冻结触发条件 1 的 per-vessel 部分）。
fn is_eligible(v: &Vessel) -> bool {
    !v.detached && !v.crashed && !v.destroyed && has_rot_groups(v)
}

fn has_rot_groups(v: &Vessel) -> bool {
    const ROT: [ThrusterGroupType; 6] = [
        ThrusterGroupType::AttPitchUp,
        ThrusterGroupType::AttPitchDown,
        ThrusterGroupType::AttYawRight,
        ThrusterGroupType::AttYawLeft,
        ThrusterGroupType::AttBankRight,
        ThrusterGroupType::AttBankLeft,
    ];
    ROT.iter()
        .any(|g| v.thruster_groups.iter().any(|g2| g2.group_type == *g))
}

/// 释放 6 旋转组（三轴 level 0 → 正负组双清零；`set_attitude_rot` 语义）。
fn release_rot_groups(v: &mut Vessel) {
    for axis in [RotAxis::Pitch, RotAxis::Yaw, RotAxis::Bank] {
        set_attitude_rot(v, axis, 0.0);
    }
}

#[cfg(test)]
mod tests;
