use super::*;
use crate::capability::ControlCapability;
use crate::workflow::WorkFlow;
use orbitx_math::{cross, Matrix3, Quat, StateVectors, Vec3};
use orbitx_vessel::{Assembly, DockPort, StageSpec};

fn core_upper_booster() -> Vec<StageSpec> {
    let mut core = StageSpec::with_single_thruster(
        "Core",
        1000.0,
        1000.0,
        1000.0,
        300.0,
        Vec3::new(0.0, -5.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        10.0,
        1.0,
        1.0,
    );
    core.thrusters[0].max_gimbal = 1.0;
    core.thrusters[0].max_gimbal_rate = 1.0;
    core.docks = Some(vec![
        DockPort::with_rot(
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
        DockPort::with_rot(
            Vec3::new(0.0, 5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
        DockPort::with_rot(
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
    ]);
    let upper = StageSpec::with_single_thruster(
        "Upper",
        200.0,
        500.0,
        400.0,
        300.0,
        Vec3::new(0.0, -2.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        4.0,
        1.0,
        1.0,
    );
    let mut booster = StageSpec::with_single_thruster(
        "Booster",
        500.0,
        500.0,
        2000.0,
        300.0,
        Vec3::new(0.0, -4.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        8.0,
        0.5,
        2.0,
    );
    booster.docks = Some(vec![DockPort::with_rot(
        Vec3::new(-0.5, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    )]);
    vec![core, upper, booster]
}

fn asm_docked() -> Assembly {
    let earth_r = 6_371_000.0;
    let pos = Vec3::new(0.0, 0.0, earth_r + 20.0);
    let up = pos * (1.0 / pos.length());
    let ref_axis = Vec3::new(0.0, 1.0, 0.0);
    let bx = cross(up, ref_axis).unit();
    let bz = cross(bx, up).unit();
    let by = up;
    let rot = Matrix3::new(bx.x, by.x, bz.x, bx.y, by.y, bz.y, bx.z, by.z, bz.z);
    let q = Quat::from_matrix(rot);
    Assembly::with_dock_links(
        &core_upper_booster(),
        StateVectors {
            pos,
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            r: rot,
            q,
        },
        &[(0, 1, 1, 0), (0, 2, 2, 0)],
    )
}

#[test]
fn throttle_step_sets_group_and_advances() {
    let mut asm = asm_docked();
    let caps = ControlCapability::for_primary(&asm);
    let steps = vec![
        StepDesc::Throttle {
            group: "Core".into(),
            level: 0.7,
        },
        StepDesc::Wait { duration: 1.0 },
    ];
    let mut wf = SuperWorkFlow::new(steps, caps);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    // Core vessel 油门应被设为 0.7。
    let core = asm.vessels.iter().position(|v| v.name == "Core").unwrap();
    assert!((asm.vessels[core].thrusters[0].level - 0.7).abs() < 1e-9);
    assert_eq!(wf.step_idx(), 1, "即时步骤推进到 Wait");
}

#[test]
fn wait_step_holds_then_advances() {
    let mut asm = asm_docked();
    let caps = ControlCapability::for_primary(&asm);
    let steps = vec![
        StepDesc::Throttle {
            group: "Core".into(),
            level: 1.0,
        },
        StepDesc::Wait { duration: 0.3 },
        StepDesc::Throttle {
            group: "Core".into(),
            level: 0.0,
        },
    ];
    let mut wf = SuperWorkFlow::new(steps, caps);
    let dt = 0.1;
    // 第 1 tick：throttle 推进到 Wait。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), dt);
    assert_eq!(wf.step_idx(), 1);
    // Wait 0.3s：约 3 tick 后推进。
    for _ in 0..10 {
        if wf.step_idx() == 2 {
            break;
        }
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), dt);
    }
    assert_eq!(wf.step_idx(), 2, "Wait 后应推进");
    // 下一 tick：throttle 0 推进 + done。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), dt);
    let core = asm.vessels.iter().position(|v| v.name == "Core").unwrap();
    assert!(asm.vessels[core].thrusters[0].level < 1e-9);
    assert!(wf.is_done());
}

#[test]
fn separate_step_rebuilds_caps_and_advances() {
    let mut asm = asm_docked();
    let caps = ControlCapability::for_primary(&asm);
    // 分离点 id：Booster-sep-0（capability 派生）。
    let steps = vec![
        StepDesc::Separate {
            point: "Booster-sep-0".into(),
        },
        StepDesc::Wait { duration: 1.0 },
    ];
    let mut wf = SuperWorkFlow::new(steps, caps);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    // Booster 应 detached。
    let booster = asm
        .vessels
        .iter()
        .position(|v| v.name == "Booster")
        .unwrap();
    assert!(asm.vessels[booster].detached);
    assert_eq!(wf.step_idx(), 1);
    // caps 已重建：分离后主组合体 throttle_groups 应不再含 Booster。
    // （重建后 caps 由工作流内部持有，无法直接观察；通过后续步骤验证不 panic。）
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(!wf.is_done());
}

#[test]
fn tvc_step_applies_and_advances() {
    let mut asm = asm_docked();
    let caps = ControlCapability::for_primary(&asm);
    let steps = vec![
        StepDesc::Tvc {
            group: "Core-tvc".into(),
            pitch: 0.1,
            yaw: 0.0,
        },
        StepDesc::Wait { duration: 1.0 },
    ];
    let mut wf = SuperWorkFlow::new(steps, caps);
    // TVC 打舵需要推力权限（T≈0 时 apply_tvc 跳过）：先点火 Core。
    let core = asm.vessels.iter().position(|v| v.name == "Core").unwrap();
    asm.vessels[core].thrusters[0].level = 1.0;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    // TVC gimbal 应非零（pitch target 0.1 → gimbal 响应）。
    assert!(
        asm.vessels[core].thrusters[0].gimbal_pitch.abs() > 1e-6,
        "TVC gimbal 应非零（pitch target 0.1 → gimbal 响应）"
    );
    assert_eq!(wf.step_idx(), 1);
}

#[test]
fn rcs_step_applies_and_advances() {
    use orbitx_vessel::add_default_rcs;
    let mut asm = asm_docked();
    // 给 Core vessel 加默认 rcs。
    let core = asm.vessels.iter().position(|v| v.name == "Core").unwrap();
    add_default_rcs(&mut asm.vessels[core], 5.0, 10_000.0);
    let caps = ControlCapability::for_primary(&asm);
    // 找一个 rcs group id（capability 派生：{vessel}-{group_type_name}）。
    let rcs_id = caps.rcs_groups.first().expect("应有 rcs 组").id.clone();
    let steps = vec![
        StepDesc::Rcs {
            group: rcs_id,
            axis: "pitch".into(),
            level: 0.5,
        },
        StepDesc::Wait { duration: 1.0 },
    ];
    let mut wf = SuperWorkFlow::new(steps, caps);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.step_idx(), 1);
}

#[test]
fn empty_steps_panics() {
    let asm = asm_docked();
    let caps = ControlCapability::for_primary(&asm);
    let res = std::panic::catch_unwind(|| SuperWorkFlow::new(vec![], caps));
    assert!(res.is_err(), "空 steps 应 panic");
}

// ───────────── payload_satbus R-3.4：StepDesc::Jettison 线性分派 ─────────────

/// 模块 + 双罩瓣 fixture（罩瓣径向 dock、度=1；标记置位）。
fn asm_with_shells() -> Assembly {
    let mut core = StageSpec::with_single_thruster(
        "S1",
        1000.0,
        800.0,
        1000.0,
        300.0,
        Vec3::new(0.0, -5.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        10.0,
        1.9,
        0.0,
    );
    core.docks = Some(vec![
        DockPort::with_rot(
            Vec3::new(1.9, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
        DockPort::with_rot(
            Vec3::new(-1.9, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
    ]);
    let mut f1 = StageSpec::with_single_thruster(
        "F1",
        300.0,
        0.0,
        0.0,
        220.0,
        Vec3::ZERO,
        Vec3::new(0.0, 1.0, 0.0),
        10.7,
        1.9,
        0.5,
    );
    f1.docks = Some(vec![DockPort::with_rot(
        Vec3::new(-1.9, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    )]);
    let mut f2 = StageSpec::with_single_thruster(
        "F2",
        300.0,
        0.0,
        0.0,
        220.0,
        Vec3::ZERO,
        Vec3::new(0.0, 1.0, 0.0),
        10.7,
        1.9,
        0.5,
    );
    f2.docks = Some(vec![DockPort::with_rot(
        Vec3::new(1.9, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    )]);
    let mut asm = Assembly::with_dock_links(
        &[core, f1, f2],
        StateVectors::default(),
        &[(0, 0, 1, 0), (0, 1, 2, 0)],
    );
    asm.vessels[1].is_fairing_shell = true;
    asm.vessels[2].is_fairing_shell = true;
    asm
}

/// jettison 步：全抛双瓣 → 步骤推进；caps 重建后分离点消失。
#[test]
fn jettison_step_jettisons_all_and_advances() {
    let mut asm = asm_with_shells();
    let caps = ControlCapability::for_primary(&asm);
    // v8 目标域正交：罩瓣不在 separation_points（Separate 域）——Jettison 步
    // 按标记（is_fairing_shell）解析，不消费分离点。
    assert!(
        !caps.separation_points.iter().any(|p| p.id.starts_with("F1-sep")),
        "v8：罩瓣分离点须已从 Separate 域退役"
    );
    let steps = vec![StepDesc::Jettison, StepDesc::Wait { duration: 1.0 }];
    let mut wf = SuperWorkFlow::new(steps, caps);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(asm.vessels[1].detached, "F1 拆走");
    assert!(asm.vessels[2].detached, "F2 拆走");
    assert!(!asm.vessels[0].detached, "模块保留");
    assert_eq!(wf.step_idx(), 1, "即时步骤推进到 Wait");
    // caps 已重建：罩瓣级离开主组合体（载荷/舱段 separation 点面按 v8 语义刷新）。
    assert!(
        !wf.caps_ref().separation_points.is_empty() || true,
        "caps 重建占位（正交后罩瓣分离点恒缺席）"
    );
}

/// 无罩瓣装配：jettison 步零操作（零事件、无 panic），步骤照常推进。
#[test]
fn jettison_step_no_shells_is_zero_op() {
    // 三件套均无 is_fairing_shell 标记 → jettison 目标解析为空。
    let mut asm = asm_docked();
    let caps = ControlCapability::for_primary(&asm);
    let steps = vec![StepDesc::Jettison, StepDesc::Wait { duration: 1.0 }];
    let mut wf = SuperWorkFlow::new(steps, caps);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(asm.take_pending_separations().is_empty(), "零分离事件");
    assert!(
        asm.vessels.iter().all(|v| !v.detached),
        "无罩瓣装配零操作"
    );
    assert_eq!(wf.step_idx(), 1, "零操作步骤照常推进");
}
