//! KillRot 消旋（payload_satbus R-8）——INS-OR 本地自测桩。
//!
//! ⚠️ 本模块为 INS-OR tick 挂接自测而设的**占位实现**（按架构文档 §4.4 v4
//! 权威离散律书写，行为可断言）；权威实现属 INS-OC（`orbitx-controller/src/
//! killrot/`，含 WB-2/3/4 单测），合并时以 OC 版本整体替换本文件。
//!
//! 控制律（v4，量纲闭合离散律；orbiter Vessel.cpp:3893 字面公式仅行为参照）：
//! ```text
//! τ_i = I_i·ω_i/dt + (I_k−I_j)·ω_j·ω_k      （(i,j,k) 循环序；绝对惯量 kg·m²）
//! level_i = clamp(τ_i / τ_max_i, −1, +1)
//! τ_max_i = 旋转正组推力和 × 力臂（add_default_rcs 布局 = (max/2)×size）
//! |ω| < 1e-5 rad/s → 释放 6 组、armed → idle
//! ```
//! 优先级：① rcs_enabled 门控（参数）；② TargetController 引导中 no-op
//! （调用方判定，见 runtime tick 挂接的冻结顺序）；③ 直驱轴不覆盖
//! （`rcs_written` 命中轴本拍跳过）；④ 燃料耗尽 = 写入无效模式挂起
//! （声明性，无特殊处理——无推力即无角加速度，模式保持 armed）。

use orbitx_vessel::{set_attitude_rot, set_group_level, Assembly, RotAxis, ThrusterGroupType, Vessel};

/// 消旋退出阈值 [rad/s]（显示阈值 0.01 远宽于此，避免长尾抖动）。
pub const EXIT_OMEGA_RAD_S: f64 = 1e-5;

/// KillRot 模式（armed/退出状态入 SimBundle，状态/事件可读）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum KillRotMode {
    /// 未启用 / 已收敛退出。
    #[default]
    Idle,
    /// RCS 已开启且未收敛，逐拍写 6 旋转组。
    Armed,
}

/// KillRot 跨步状态（SimBundle.killrot）。
#[derive(Debug, Default)]
pub struct KillRotState {
    pub mode: KillRotMode,
}

/// 单拍 KillRot（冻结顺序：控制 tick → take_rcs_written → killrot tick）。
///
/// `rcs_enabled` = WorkFlow/Manual 臂控 RCS 真值；引导中由调用方置 false。
/// `rcs_written` = 图内 RCS 直驱本拍写入登记（命中轴本拍跳过）。
pub fn tick(
    asm: &mut Assembly,
    state: &mut KillRotState,
    rcs_enabled: bool,
    rcs_written: &[(usize, RotAxis)],
    dt: f64,
) {
    // v1.3 终裁（架构文档 §4.4）：电平触发 + **失能挂起不释放**——rcs_enabled
    // 低电平挂起（不写组、不释放、mode 保持），收敛退出仍走下方 |ω| 判据。
    if !rcs_enabled || dt <= 0.0 {
        return;
    }
    // 考虑对象：有旋转组且未销毁未坠毁的 vessel。
    let candidates: Vec<usize> = asm
        .vessels
        .iter()
        .enumerate()
        .filter(|(_, v)| {
            !v.destroyed
                && !v.crashed
                && v.thruster_groups
                    .iter()
                    .any(|g| is_rot_group(g.group_type))
        })
        .map(|(vi, _)| vi)
        .collect();
    if candidates.is_empty() {
        return;
    }
    let max_omega = candidates
        .iter()
        .map(|&vi| asm.vessels[vi].state.omega.length())
        .fold(0.0_f64, f64::max);
    if max_omega < EXIT_OMEGA_RAD_S {
        release_if_armed(asm, state); // 收敛退出：释放 6 组、armed → idle
        return;
    }
    state.mode = KillRotMode::Armed;
    for vi in candidates {
        for (axis, level) in v4_levels(&asm.vessels[vi], dt) {
            // 直驱轴不覆盖：图内 RCS 直驱本拍写过的轴保持其写入。
            if rcs_written
                .iter()
                .any(|&(wvi, waxis)| wvi == vi && waxis == axis)
            {
                continue;
            }
            set_attitude_rot(&mut asm.vessels[vi], axis, level);
        }
    }
}

/// v4 权威律逐轴 level：τ_i = I_i·ω_i/dt + (I_k−I_j)·ω_j·ω_k（量纲闭合，
/// 两项均 N·m），level = clamp(τ_i/τ_max_i, ±1)。返回 [(轴, level)]。
fn v4_levels(v: &Vessel, dt: f64) -> Vec<(RotAxis, f64)> {
    let i = v.inertia_about_com(); // 绝对惯量对角线 [kg·m²]
    let w = v.state.omega;
    // (轴, I_i, ω_i, I_j, ω_j, I_k, ω_k)——(i,j,k) 循环序。
    let axes = [
        (RotAxis::Pitch, i.x, w.x, i.y, w.y, i.z, w.z),
        (RotAxis::Yaw, i.y, w.y, i.z, w.z, i.x, w.x),
        (RotAxis::Bank, i.z, w.z, i.x, w.x, i.y, w.y),
    ];
    axes.iter()
        .map(|&(axis, i_i, w_i, i_j, w_j, i_k, w_k)| {
            let tau = i_i * w_i / dt + (i_k - i_j) * w_j * w_k;
            let tau_max = axis_max_angular_moment(v, axis);
            let level = if tau_max > 1e-9 {
                (tau / tau_max).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            (axis, level)
        })
        .collect()
}

/// 轴向 MaxAngularMoment（payload_satbus 契约 v1.4 §4.8）：**声明推力 × 力臂**
/// ——组内逐喷口 Σ `max_thrust × |r×d|`（数据驱动，同组多喷口天然兼容；
/// 单喷口 |r⊥d| 退化为推力×力臂）。律本体零改动。
pub fn axis_max_angular_moment(v: &Vessel, axis: RotAxis) -> f64 {
    let group_type = match axis {
        RotAxis::Pitch => ThrusterGroupType::AttPitchUp,
        RotAxis::Yaw => ThrusterGroupType::AttYawRight,
        RotAxis::Bank => ThrusterGroupType::AttBankRight,
    };
    let Some(g) = v
        .thruster_groups
        .iter()
        .find(|g| g.group_type == group_type)
    else {
        return 0.0;
    };
    g.thruster_indices
        .iter()
        .filter_map(|&ti| v.thrusters.get(ti))
        .map(|t| {
            let f = t.base_dir * t.max_thrust;
            orbitx_math::cross(t.pos, f).length()
        })
        .sum()
}

fn is_rot_group(g: ThrusterGroupType) -> bool {
    matches!(
        g,
        ThrusterGroupType::AttPitchUp
            | ThrusterGroupType::AttPitchDown
            | ThrusterGroupType::AttYawLeft
            | ThrusterGroupType::AttYawRight
            | ThrusterGroupType::AttBankLeft
            | ThrusterGroupType::AttBankRight
    )
}

/// armed → idle 收敛退出：释放全部旋转组（幂等，重复释放无害）。
fn release_if_armed(asm: &mut Assembly, state: &mut KillRotState) {
    if state.mode != KillRotMode::Armed {
        return;
    }
    // 仅收敛退出调用（v1.3：失能挂起不释放）。
    state.mode = KillRotMode::Idle;
    for v in asm.vessels.iter_mut() {
        if v.destroyed {
            continue;
        }
        for g in v.thruster_groups.clone() {
            if is_rot_group(g.group_type) {
                set_group_level(v, g.group_type, 0.0);
            }
        }
    }
}

/// 律算术自证（桩内保底；权威 WB-2/3 用例属 INS-OC）：给定构型手算 level
/// 对照 + 满量程 bang-bang 一步冲量恰消该轴角动量（量纲闭合的机器证明）。
#[cfg(test)]
mod tests {
    use super::*;
    use orbitx_math::{StateVectors, Vec3};
    use orbitx_vessel::{add_default_rcs, StageSpec};

    fn one_vessel_with_rcs() -> Assembly {
        let spec = StageSpec {
            name: "mod",
            dry_mass: 3000.0,
            dry_inertia: orbitx_math::Vec3::new(8.0e4, 5.0e4, 5.0e4),
            length: 10.0,
            radius: 1.9,
            ..Default::default()
        };
        let mut asm = Assembly::new(&[spec], StateVectors::default());
        add_default_rcs(&mut asm.vessels[0], 2.0, 900.0);
        asm
    }

    #[test]
    fn level_matches_v4_law_dimensional_closure() {
        let mut asm = one_vessel_with_rcs();
        // 纯 Yaw 未饱和角速率：ω_y = 0.9·τ_max·dt/I_y → level = 0.9，
        // 一步冲量 level×τ_max×dt 恰等于 I_y·ω_y（量纲闭合的机器证明：
        // τ_i 首项 I·ω/dt 与冲量冲项同量纲方可相加/相消）。
        let i_y = asm.vessels[0].inertia_about_com().y;
        let dt = 0.02_f64;
        let tau_max = axis_max_angular_moment(&asm.vessels[0], RotAxis::Yaw);
        assert_eq!(tau_max, 450.0 * 2.0, "(max/2)×size = 450×2");
        let w_y = 0.9 * tau_max * dt / i_y;
        asm.vessels[0].state.omega = Vec3::new(0.0, w_y, 0.0);
        let levels = v4_levels(&asm.vessels[0], dt);
        let yaw_level = levels
            .iter()
            .find(|(a, _)| *a == RotAxis::Yaw)
            .map(|(_, l)| *l)
            .unwrap();
        assert!((yaw_level - 0.9).abs() < 1e-12, "level = τ/τ_max = 0.9，got {yaw_level}");
        let impulse = yaw_level * tau_max * dt;
        assert!(
            (impulse - i_y * w_y).abs() <= 1e-9 * i_y * w_y,
            "一步冲量恰消该轴角动量（量纲闭合）"
        );
        // 饱和口径：快速旋转 → |level| 钳 ±1（bang-bang，多拍收敛）。
        asm.vessels[0].state.omega = Vec3::new(0.0, 0.3, 0.0);
        let levels = v4_levels(&asm.vessels[0], dt);
        let yaw_level = levels
            .iter()
            .find(|(a, _)| *a == RotAxis::Yaw)
            .map(|(_, l)| *l)
            .unwrap();
        assert!((yaw_level - 1.0).abs() < 1e-12, "饱和取 +1，got {yaw_level}");
    }

    #[test]
    fn exit_threshold_releases_groups_and_returns_idle() {
        let mut asm = one_vessel_with_rcs();
        asm.vessels[0].state.omega = Vec3::new(0.0, 1e-9, 0.0);
        let mut st = KillRotState::default();
        st.mode = KillRotMode::Armed;
        tick(&mut asm, &mut st, true, &[], 0.02);
        assert_eq!(st.mode, KillRotMode::Idle, "|ω|<1e-5 应退出");
        assert!(
            asm.vessels[0]
                .thrusters
                .iter()
                .all(|t| t.level == 0.0 && t.level_cmd == 0.0),
            "退出应释放全部组"
        );
    }

    #[test]
    fn rcs_written_axis_not_overwritten() {
        let mut asm = one_vessel_with_rcs();
        asm.vessels[0].state.omega = Vec3::new(0.0, 0.3, 0.0);
        // 图内直驱已写 Yaw 轴（level 0.25）：KillRot 本拍不得覆盖 Yaw。
        orbitx_vessel::set_attitude_rot(&mut asm.vessels[0], RotAxis::Yaw, 0.25);
        let mut st = KillRotState::default();
        tick(&mut asm, &mut st, true, &[(0, RotAxis::Yaw)], 0.02);
        use orbitx_vessel::{get_group_level, ThrusterGroupType};
        assert!(
            (get_group_level(&asm.vessels[0], ThrusterGroupType::AttYawRight) - 0.25).abs() < 1e-12,
            "直驱轴登记命中该拍不覆盖"
        );
    }
}
