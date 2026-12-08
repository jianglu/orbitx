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
//! 2. TargetController 引导中不介入——**调用方折算**（runtime 传
//!    `rcs_enabled && !guided`，`attitude_targets_opt().is_some()` 同源判定）
//!    → 本拍整体 no-op（armed 挂起、不写不清）；
//! 3. 直驱轴不覆盖：`WorkFlow::take_rcs_written()` 返回的本拍
//!    `(vessel_index, axis)` 注册表命中轴跳过，其余轴照写；
//! 4. 燃料耗尽：RCS 无燃料无推力 → level 写入无效、模式保持 armed、无崩溃
//!    无错误刷屏（FM-7，声明性语义）。
//!
//! tick 挂接（宿主 = orbitx-runtime，INS-OR）：控制 tick 之后、结构判定之前；
//! 冻结顺序：控制 tick → `take_rcs_written()` → killrot tick。跨步状态
//! `KillRotState` 入宿主 `SimBundle`（Default = Idle；`tick` 电平触发自动
//! 臂控/退出）。

use orbitx_math::{cross, dot, Vec3};
use orbitx_vessel::rcs::{set_attitude_rot, RotAxis, ThrusterGroupType};
use orbitx_vessel::{Assembly, Vessel};

/// 退出阈值 [rad/s]（冻结）：全部 eligible vessel `|ω| < EXIT_OMEGA_RAD_S` 时
/// 释放 6 旋转组并 armed → idle。
pub const EXIT_OMEGA_RAD_S: f64 = 1e-5;

/// 消旋状态（宿主 `SimBundle.killrot` 持有，Default = Idle；slice 消费端以
/// `rcs_enabled && |ω|` 派生呈现，本状态为机制侧真值）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KillRotState {
    /// 未臂控 / 已收敛退出。
    #[default]
    Idle,
    /// 臂控中（每拍按律写 6 旋转组）。
    Armed,
}

/// 单拍 KillRot（宿主在控制 tick 之后、结构判定之前调用；冻结顺序 03
/// §8.2-R7：控制 tick → `take_rcs_written()` → 本函数）。
///
/// **臂控为电平触发**：`rcs_enabled == true` 即自动启用（契约「载荷激活 RCS
/// 开启时自动启用」，无需显式 arm）；收敛 / 失能即回 Idle。
///
/// - `rcs_enabled`：臂控使能（冻结优先级 1）。**引导门由调用方折算**——runtime
///   传 `rcs_enabled && !guided`（冻结优先级 2「TargetController 引导中不介入」
///   在调用点实现）；false → 本拍 no-op（armed 保持挂起，FM-5/7 语义；不释放
///   6 组——接管拍引导/手控同拍已写入的电平不被本模块清除）。
/// - `rcs_written`：本拍直驱已写 `(vessel_index, axis)` 注册表（冻结优先级 3，
///   `WorkFlow::take_rcs_written()` 产物）——命中轴跳过，其余轴照写。
pub fn tick(
    asm: &mut Assembly,
    state: &mut KillRotState,
    rcs_enabled: bool,
    rcs_written: &[(usize, RotAxis)],
    dt: f64,
) {
    if !rcs_enabled || dt <= 0.0 {
        // 失能 / 零步长：本拍 no-op（armed 挂起保持、不写不清——接管拍由
        // 引导/手控同拍写入的组电平不被清除）。
        return;
    }
    // 作用对象（冻结优先级 1 的 per-vessel 部分）：未分离、未坠毁、未损毁
    // 且存在 RCS 旋转组。
    let eligible: Vec<usize> = (0..asm.vessels.len())
        .filter(|&vi| is_eligible(&asm.vessels[vi]))
        .collect();
    if eligible.is_empty() {
        return;
    }

    // 退出判定（冻结）：全部 eligible `|ω| < 1e-5` → 释放 6 组 + armed → idle
    // （再启用自动重臂，收敛拍无写入、无抖动）。
    let all_converged = eligible
        .iter()
        .all(|&vi| asm.vessels[vi].state.omega.length() < EXIT_OMEGA_RAD_S);
    if all_converged {
        if *state == KillRotState::Armed {
            for &vi in &eligible {
                release_rot_groups(&mut asm.vessels[vi]);
            }
            *state = KillRotState::Idle;
        }
        return;
    }

    *state = KillRotState::Armed;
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
/// 正组电平 +1 的力矩符号（**组净力矩投影**，2026-12-07 幻影轴修复）。
///
/// 旧启发式读正组**首个**喷口 r×F 的主导分量——单口主导分量 ≠ 组净力矩轴：
/// 声明布局下切向环单口主导 +Z（耦合项），组净力矩却沿 Y（对侧耦合抵消、
/// 主导项同向叠加）→ 符号读到幻影轴，阻尼方向反转 = 发散（用户实测
/// ROL +412°/s）。改为 Σ(正组全部喷口 r×F) 投影到**通道力矩轴**
/// （Pitch→X、Yaw→Y、Bank→Z——通道名=力矩轴口径，与 target RCS 段
/// 同一口径）取符号；组缺失/零投影回退 0。
pub(crate) fn axis_pos_level_torque_sign(v: &Vessel, axis: RotAxis) -> f64 {
    // 诊断（2026-12-07 真机「喷而不动」教训）：回退 0 = 该通道**恒不出力**，
    // 在命令面（切片电平）完全不可见。限频告警（每 vessel×轴×原因 一次）。
    const MISSING: u64 = 0;
    const ZERO_PROJ: u64 = 1;
    let axis_idx = match axis {
        RotAxis::Pitch => 0u64,
        RotAxis::Yaw => 1,
        RotAxis::Bank => 2,
    };
    let key = (v.id << 8) | (axis_idx << 4);
    let warned = |cause: u64| -> bool {
        static WARNED: std::sync::OnceLock<std::sync::Mutex<std::collections::HashSet<u64>>> =
            std::sync::OnceLock::new();
        let m = WARNED.get_or_init(|| std::sync::Mutex::new(std::collections::HashSet::new()));
        let mut g = m.lock().unwrap_or_else(|e| e.into_inner());
        g.insert(key | cause)
    };
    let (pos, _) = rot_groups(axis);
    let Some(g) = v.thruster_groups.iter().find(|g| g.group_type == pos) else {
        if warned(MISSING) {
            tracing::warn!(
                "[rcs-diag] vessel '{}' (id {}): {:?} 通道的正组缺失 → 符号自校准回退 0 = 该通道恒不出力（该级无此 role 的 RCS 喷口）",
                v.name,
                v.id,
                axis
            );
        }
        return 0.0;
    };
    // 通道力矩轴：通道名 = 力矩轴（target RCS 段同口径）。
    let axis_vec = match axis {
        RotAxis::Pitch => Vec3::new(1.0, 0.0, 0.0),
        RotAxis::Yaw => Vec3::new(0.0, 1.0, 0.0),
        RotAxis::Bank => Vec3::new(0.0, 0.0, 1.0),
    };
    let mut net = Vec3::ZERO;
    for &ti in &g.thruster_indices {
        let Some(t) = v.thrusters.get(ti) else {
            continue;
        };
        // 推力 = base_dir 方向 × max_thrust（约定 A，F=+dir·thrust）。
        let f = t.base_dir * t.max_thrust;
        net = net + cross(t.pos, f);
    }
    let proj = dot(net, axis_vec);
    if proj.abs() < 1e-9 {
        if warned(ZERO_PROJ) {
            tracing::warn!(
                "[rcs-diag] vessel '{}' (id {}): {:?} 通道正组净力矩投影 ≈0 → 符号自校准回退 0 = 该通道恒不出力（常见原因：role 声明与喷口物理布局不匹配 / 装载坐标约定错位，见 RCS_FRAME_AUDIT）",
                v.name,
                v.id,
                axis
            );
        }
        return 0.0;
    }
    proj.signum()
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
