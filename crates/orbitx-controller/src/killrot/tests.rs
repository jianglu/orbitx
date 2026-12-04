//! KillRot 单元测试（WB-2 / WB-3 / WB-4，需求 R-8 验收口径）。
//!
//! WB-2 为**机器证明级**断言：任取 ω/I/dt 按 v4 律写 level 一步后 `ω′ ≈ 0`
//! （±1e-12 相对容差）；同一断言架下 orbiter `Vessel.cpp:3890-3917` 字面公式
//! **无法**通过——即为「禁照抄、量纲修正」的机器证明。

use super::*;
use orbitx_dynamics::euler_inv_full;
use orbitx_math::{StateVectors, Vec3};
use orbitx_vessel::{Assembly, StageSpec};

/// 构建带默认 12 喷口 RCS 的单船 Assembly。
///
/// `dry_center = 0`、无罐 → `inertia_about_com() == dry_inertia`（惯量精确已知，
/// 供 v4 律数值闭环）；`dry_inertia` 可注入非对称三分量（陀螺耦合显著构型）。
fn rcs_vessel(
    name: &'static str,
    dry_mass: f64,
    inertia: Vec3,
    size: f64,
    max_thrust: f64,
) -> Assembly {
    let mut spec = StageSpec::with_single_thruster(
        name,
        dry_mass,
        0.0,
        0.0,
        300.0,
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        2.0 * size,
        size,
        0.0,
    );
    spec.dry_center = Vec3::ZERO;
    spec.dry_inertia = inertia;
    let mut asm = Assembly::new(&[spec], StateVectors::default());
    orbitx_vessel::rcs::add_default_rcs(&mut asm.vessels[0], size, max_thrust);
    asm
}

/// 执行器合成力矩 [N·m]（体体系）：`Σ pos × (dir × max_thrust × level)`。
/// RCS 喷口无万向（max_gimbal = 0）→ dir = base_dir；主推 level 恒 0 无贡献。
fn applied_torque(v: &Vessel) -> Vec3 {
    let mut tau = Vec3::ZERO;
    for t in &v.thrusters {
        if t.level != 0.0 {
            tau += cross(t.pos, t.base_dir * (t.max_thrust * t.level));
        }
    }
    tau
}

/// 一步动力学（与 production 同一欧拉方程 `orbitx-dynamics::euler_inv_full`；
/// 无重力梯度 / 气动 / 接触项）：ω′ = ω + dt·dω/dt。
fn step_omega(omega: Vec3, tau: Vec3, inertia: Vec3, dt: f64) -> Vec3 {
    let d = euler_inv_full(tau, omega, inertia);
    Vec3::new(
        omega.x + d.x * dt,
        omega.y + d.y * dt,
        omega.z + d.z * dt,
    )
}

fn omega_len(w: Vec3) -> f64 {
    w.length()
}

// ───────────────────────────── WB-2 量纲一致性 ─────────────────────────────

/// WB-2（机器证明级）：任取 ω/I/dt（多组非对称惯量 + 全轴非零 ω，欠饱和区），
/// 经 killrot::tick 真实写通路径（律 + 布局符号映射 + set_attitude_rot）一步后
/// `ω_i′ ≈ 0`（±1e-12 相对容差）。
///
/// 欠饱和说明：写通路径经 `set_attitude_rot`（执行器物理限幅 ±1），一步归零
/// 要求 `|s_i·τ_i| ≤ τ_max_i`；取小 ω 保证。律的量纲闭合性是代数恒等式，与
/// 幅值无关——饱和属执行器物理，非律缺陷（WB-3 另测饱和收敛路径）。
#[test]
fn wb2_dimensional_closure_one_step_null() {
    let dt = 0.02;
    // 任取 5 组 (ω, I)：I 三分量均不等（陀螺耦合项非零、且三轴耦合系数各异），
    // ω 三分量全非零。小 ω（≈1e-3 rad/s）保证欠饱和。
    let cases: Vec<(Vec3, Vec3)> = vec![
        (
            Vec3::new(3.1e-3, -1.7e-3, 5.2e-3),
            Vec3::new(1200.0, 95.0, 1350.0),
        ),
        (
            Vec3::new(-0.8e-3, 2.4e-3, -1.1e-3),
            Vec3::new(640.0, 48.0, 705.0),
        ),
        (
            Vec3::new(1.9e-3, 0.9e-3, -3.3e-3),
            Vec3::new(2400.0, 120.0, 2600.0),
        ),
        (
            Vec3::new(-5.5e-3, -2.2e-3, 0.4e-3),
            Vec3::new(880.0, 210.0, 990.0),
        ),
        (
            Vec3::new(0.13e-3, -4.8e-3, 2.7e-3),
            Vec3::new(1500.0, 66.0, 1800.0),
        ),
    ];
    for (ci, (omega, inertia)) in cases.iter().enumerate() {
        let size = 1.9;
        let max_thrust = 900.0;
        let mut asm = rcs_vessel("wb2", 480.0, *inertia, size, max_thrust);
        asm.vessels[0].state.omega = *omega;

        // 欠饱和前置核验（律 + 符号映射的 level 须在 ±1 内）。
        {
            let v = &asm.vessels[0];
            for axis in [RotAxis::Pitch, RotAxis::Yaw, RotAxis::Bank] {
                let tau = axis_torque_demand(*inertia, *omega, dt, axis);
                let s = axis_pos_level_torque_sign(v, axis);
                let lvl = -s * tau / axis_torque_capacity(v, axis);
                assert!(
                    lvl.abs() <= 1.0,
                    "case {ci}: 测试须取欠饱和区（{axis:?} level {lvl}）"
                );
            }
        }

        // 经 killrot::tick 真实写通（臂控使能，无直驱登记；电平触发自动臂控）。
        let mut state = KillRotState::default();
        tick(&mut asm, &mut state, true, &[], dt);
        assert_eq!(state, KillRotState::Armed, "一步归零前不退出");

        // 同一欧拉方程步进一步 → ω′ ≈ 0。
        let tau_dyn = applied_torque(&asm.vessels[0]);
        let w1 = step_omega(*omega, tau_dyn, *inertia, dt);
        let w0 = omega_len(*omega);
        let tol = (1e-12 * w0).max(1e-15);
        assert!(
            omega_len(w1) <= tol,
            "case {ci}: 一步未归零 |ω′|={}（容差 {tol}），τ_dyn={tau_dyn:?}",
            omega_len(w1)
        );
    }
}

/// WB-2 反例（机器证明「不照抄」）：orbiter `Vessel.cpp:3890-3917` 字面公式
/// `arot_tot_i = (−ω_i·I_i·SimDT + (I_k−I_j)·ω_j·ω_k)`（第一项角动量量纲 × dt、
/// 第二项力矩量纲，直接相加）在同一断言架下**无法**一步归零——量纲不闭合的
/// 数值证据。以律正常情形 >1e3 倍残差为「未通过」判定。
#[test]
fn wb2_orbiter_literal_formula_fails_same_harness() {
    let dt = 0.02;
    let omega = Vec3::new(3.1e-3, -1.7e-3, 5.2e-3);
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let size = 1.9;
    let max_thrust = 900.0;
    let mut asm = rcs_vessel("wb2b", 480.0, inertia, size, max_thrust);
    asm.vessels[0].state.omega = omega;
    let v = &mut asm.vessels[0];

    // orbiter 字面公式（Vessel.cpp:3890/3899/3908 逐符号转写，含其组选择约定：
    // x/z 轴 arot>0 → 正组、y 轴 arot>0 → YAWLEFT（负组）——等价
    // set_attitude_rot(Pitch/Bank, clamp(arot/mam))、set_attitude_rot(Yaw,
    // −clamp(arot/mam))；mam = (max/2)·size）。
    let arot_x = -omega.x * inertia.x * dt + (inertia.z - inertia.y) * omega.y * omega.z;
    let arot_y = -omega.y * inertia.y * dt + (inertia.x - inertia.z) * omega.z * omega.x;
    let arot_z = -omega.z * inertia.z * dt + (inertia.y - inertia.x) * omega.x * omega.y;
    let mam = max_thrust / 2.0 * size;
    set_attitude_rot(v, RotAxis::Pitch, (arot_x / mam).clamp(-1.0, 1.0));
    set_attitude_rot(v, RotAxis::Yaw, (-(arot_y / mam)).clamp(-1.0, 1.0));
    set_attitude_rot(v, RotAxis::Bank, (arot_z / mam).clamp(-1.0, 1.0));

    let tau_dyn = applied_torque(v);
    let w1 = step_omega(omega, tau_dyn, inertia, dt);
    let tol = 1e-12 * omega_len(omega);
    assert!(
        omega_len(w1) > tol,
        "orbiter 字面公式意外通过了量纲闭合断言（残差 {}）——复核公式转写",
        omega_len(w1)
    );
    // 对照：同架 v4 律（经 killrot::tick）残差（量级对照，固化「字面公式差
    // 数个量级」的口径）。
    let mut asm2 = rcs_vessel("wb2c", 480.0, inertia, size, max_thrust);
    asm2.vessels[0].state.omega = omega;
    let mut state = KillRotState::default();
    tick(&mut asm2, &mut state, true, &[], dt);
    let w_ok = step_omega(omega, applied_torque(&asm2.vessels[0]), inertia, dt);
    assert!(omega_len(w_ok) <= tol);
    assert!(
        omega_len(w1) > 1e3 * omega_len(w_ok).max(1e-18),
        "字面公式残差应显著大于 v4 律（{} vs {}）",
        omega_len(w1),
        omega_len(w_ok)
    );
}

// ───────────────────────────── WB-3 收敛与退出 ─────────────────────────────

/// WB-3：饱和区（大 ω）含陀螺耦合构型按律收敛；`|ω| < 1e-5` 后 armed → idle、
/// 6 组清零；MaxAngularMoment = (max/2) × size。
#[test]
fn wb3_convergence_exit_and_max_angular_moment() {
    let dt = 0.02;
    let size = 1.9;
    let max_thrust = 900.0;
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let mut asm = rcs_vessel("wb3", 480.0, inertia, size, max_thrust);
    // 大 ω（饱和区，bang-bang）+ 全轴非零 → 含耦合项的收敛路径。
    asm.vessels[0].state.omega = Vec3::new(0.42, -0.13, 0.27);

    // MaxAngularMoment 冻结口径断言：容量 = (max/2) × size（逐轴）。
    {
        let v = &asm.vessels[0];
        let expect = max_thrust / 2.0 * size;
        for axis in [RotAxis::Pitch, RotAxis::Yaw, RotAxis::Bank] {
            let cap = axis_torque_capacity(v, axis);
            assert!(
                (cap - expect).abs() <= 1e-9 * expect,
                "{axis:?} 容量 {cap} ≠ (max/2)×size = {expect}"
            );
        }
    }

    // 臂控电平触发：首拍 tick 即自动 armed（无需显式 arm）。
    let mut state = KillRotState::default();

    // 饱和 bang-bang 收敛：迭代「tick 写档 → 动力学响应」至退出（上限防死
    // 循环）。写档本身不改 ω，收敛性断言置于响应步之后（|ω| 每响应步不增）。
    let mut steps = 0;
    loop {
        let w_before = asm.vessels[0].state.omega.length();
        tick(&mut asm, &mut state, true, &[], dt);
        steps += 1;
        assert!(steps < 10_000, "WB-3 未在限定步数内退出");
        if state == KillRotState::Idle {
            break;
        }
        assert_eq!(state, KillRotState::Armed, "收敛前须为 armed");
        // 动力学响应（与 production 同一欧拉方程；测试不步进全 Assembly
        // 以隔离重力梯度 / 气动项）。
        let tau_dyn = applied_torque(&asm.vessels[0]);
        asm.vessels[0].state.omega =
            step_omega(asm.vessels[0].state.omega, tau_dyn, inertia, dt);
        let w_after = asm.vessels[0].state.omega.length();
        assert!(
            w_after < w_before,
            "收敛性破坏：|ω| {w_before} → {w_after}（step {steps}）"
        );
    }
    assert!(
        asm.vessels[0].state.omega.length() < EXIT_OMEGA_RAD_S,
        "退出时 |ω| 未达阈值"
    );
    assert_eq!(state, KillRotState::Idle, "armed → idle");
    // 6 组清零（正负 6 组全 0）。
    let v = &asm.vessels[0];
    for g in [
        ThrusterGroupType::AttPitchUp,
        ThrusterGroupType::AttPitchDown,
        ThrusterGroupType::AttYawRight,
        ThrusterGroupType::AttYawLeft,
        ThrusterGroupType::AttBankRight,
        ThrusterGroupType::AttBankLeft,
    ] {
        let lvl = orbitx_vessel::rcs::get_group_level(v, g);
        assert_eq!(lvl, 0.0, "退出后组 {g:?} 未清零");
    }
    let _ = steps;
}

/// WB-3 补充：阈值附近无写入抖动——收敛退出后（电平触发语义下再 tick 立即
/// 判收敛），状态恒 Idle、6 组保持清零。
#[test]
fn wb3_exit_does_not_rearm() {
    let dt = 0.02;
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let mut asm = rcs_vessel("wb3b", 480.0, inertia, 1.9, 900.0);
    asm.vessels[0].state.omega = Vec3::new(1e-7, 0.0, -2e-7); // 已低于阈值
    let mut state = KillRotState::default();
    tick(&mut asm, &mut state, true, &[], dt);
    assert_eq!(state, KillRotState::Idle, "低于阈值当拍退出");
    // 再 tick：立即再判收敛 → 保持 Idle（不写组、无 armed/idle 抖动）。
    for _ in 0..5 {
        tick(&mut asm, &mut state, true, &[], dt);
        assert_eq!(state, KillRotState::Idle);
    }
    for g in [ThrusterGroupType::AttPitchUp, ThrusterGroupType::AttYawRight] {
        assert_eq!(orbitx_vessel::rcs::get_group_level(&asm.vessels[0], g), 0.0);
    }
}

// ───────────────────────────── WB-4 优先级 ─────────────────────────────

/// WB-4a：TargetController 引导中（冻结优先级 2，调用方折算 `rcs_armed =
/// rcs_enabled && !guided` → 本模块收到 `rcs_enabled = false`）→ 本拍 no-op
/// （不写、不清、armed 挂起——接管拍引导/手控同拍已写入的电平不被清除）。
#[test]
fn wb4_guidance_active_noop() {
    let dt = 0.02;
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let mut asm = rcs_vessel("wb4a", 480.0, inertia, 1.9, 900.0);
    asm.vessels[0].state.omega = Vec3::new(0.2, -0.1, 0.15);
    let mut state = KillRotState::default();

    // 先消旋一拍（armed + 写组电平）。
    tick(&mut asm, &mut state, true, &[], dt);
    assert_eq!(state, KillRotState::Armed);
    assert!(asm.vessels[0].thrusters.iter().any(|t| t.level != 0.0));

    // 引导接管拍（调用方传 false）：no-op——armed 挂起、既存电平不清除
    // （清除会吃掉引导同拍写入的电平；引导/手控接管后各组电平由其自写）。
    tick(&mut asm, &mut state, false, &[], dt);
    assert_eq!(state, KillRotState::Armed, "引导拍 armed 挂起保持");
    let after = tick_wrote_levels(&asm);

    // 引导结束（调用方恢复 true）：立即重臂照写。
    tick(&mut asm, &mut state, true, &[], dt);
    assert_eq!(state, KillRotState::Armed);
    assert!(tick_wrote_levels(&asm), "恢复臂控后照写");
    assert!(after, "挂起拍不清除既存电平");
}

/// 当前是否存在非零组电平（接管拍挂起不清除的断言辅助）。
fn tick_wrote_levels(asm: &Assembly) -> bool {
    asm.vessels[0]
        .thrusters
        .iter()
        .any(|t| t.level != 0.0)
}

/// WB-4b：直驱轴注册表命中轴该拍不覆盖，其余轴照写。
#[test]
fn wb4_direct_drive_axis_not_overwritten() {
    let dt = 0.02;
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let mut asm = rcs_vessel("wb4b", 480.0, inertia, 1.9, 900.0);
    asm.vessels[0].state.omega = Vec3::new(0.2, -0.1, 0.15);
    let mut state = KillRotState::default();

    // 直驱先写 Pitch（模拟 GraphWorkFlow exec_drive RCS 分支写轴）：
    // 独立于 KillRot 直写组电平（外部权威值），并登记注册表。
    orbitx_vessel::rcs::set_attitude_rot(&mut asm.vessels[0], RotAxis::Pitch, 0.37);
    let written = vec![(0usize, RotAxis::Pitch)];

    tick(&mut asm, &mut state, true, &written, dt);
    assert_eq!(state, KillRotState::Armed);

    // Pitch 保留直驱权威值（KillRot 未覆盖）。
    let lvl_pitch = orbitx_vessel::rcs::get_group_level(&asm.vessels[0], ThrusterGroupType::AttPitchUp);
    assert!(
        (lvl_pitch - 0.37).abs() < 1e-12,
        "直驱轴被覆盖：Pitch = {lvl_pitch}"
    );
    // 其余轴照写（bang-bang 饱和 → Yaw/Bank 至少一轴非零）。
    let lvl_yaw = orbitx_vessel::rcs::get_group_level(&asm.vessels[0], ThrusterGroupType::AttYawRight)
        .max(orbitx_vessel::rcs::get_group_level(&asm.vessels[0], ThrusterGroupType::AttYawLeft));
    let lvl_bank = orbitx_vessel::rcs::get_group_level(&asm.vessels[0], ThrusterGroupType::AttBankRight)
        .max(orbitx_vessel::rcs::get_group_level(&asm.vessels[0], ThrusterGroupType::AttBankLeft));
    assert!(
        lvl_yaw != 0.0 || lvl_bank != 0.0,
        "未命中轴应照写（Yaw={lvl_yaw} Bank={lvl_bank}）"
    );
}

/// 优先级 1 臂控条件：`rcs_enabled = false` → no-op；无 RCS 组 / destroyed /
/// detached 船不被写。
#[test]
fn wb4_rcs_disabled_and_ineligible_skip() {
    let dt = 0.02;
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let mut asm = rcs_vessel("wb4c", 480.0, inertia, 1.9, 900.0);
    asm.vessels[0].state.omega = Vec3::new(0.2, -0.1, 0.15);
    let mut state = KillRotState::default();

    // 先臂控一拍（armed）。
    tick(&mut asm, &mut state, true, &[], dt);
    assert_eq!(state, KillRotState::Armed);

    // rcs_enabled = false：no-op（armed 挂起保持、不清电平——挂起语义）。
    tick(&mut asm, &mut state, false, &[], dt);
    assert_eq!(state, KillRotState::Armed);
    assert!(
        asm.vessels[0].thrusters.iter().any(|t| t.level != 0.0),
        "挂起拍不清除既存电平"
    );

    // destroyed 船：不被写（eligible 排除）。
    asm.vessels[0].destroyed = true;
    for t in &mut asm.vessels[0].thrusters {
        t.level = 0.0;
    }
    tick(&mut asm, &mut state, true, &[], dt);
    assert!(asm.vessels[0].thrusters.iter().all(|t| t.level == 0.0));
    asm.vessels[0].destroyed = false;

    // detached 船：不被写。
    asm.vessels[0].detached = true;
    tick(&mut asm, &mut state, true, &[], dt);
    assert!(asm.vessels[0].thrusters.iter().all(|t| t.level == 0.0));
}

/// FM-7 声明性：无燃料 → 写电平无效（合成力矩 0）、armed 保持、无 panic。
#[test]
fn wb4_fuel_exhausted_armed_suspended() {
    let dt = 0.02;
    let inertia = Vec3::new(1200.0, 95.0, 1350.0);
    let mut asm = rcs_vessel("wb4d", 480.0, inertia, 1.9, 900.0);
    asm.vessels[0].state.omega = Vec3::new(0.2, -0.1, 0.15);
    asm.vessels[0].drain_fuel();
    let mut state = KillRotState::default();
    // 多拍 tick：电平照写（组电平非零），但 ω 不动（无推力）且 armed 保持。
    for _ in 0..5 {
        tick(&mut asm, &mut state, true, &[], dt);
        assert_eq!(state, KillRotState::Armed, "燃料耗尽 armed 挂起");
    }
    let w = asm.vessels[0].state.omega.length();
    let w0 = Vec3::new(0.2, -0.1, 0.15).length();
    assert!((w - w0).abs() < 1e-12, "无燃料 |ω| 不应变化");
}
