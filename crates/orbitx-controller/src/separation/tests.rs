use super::*;
use crate::capability::ControlCapability;
use orbitx_math::{StateVectors, Vec3};
use orbitx_vessel::{Assembly, DockPort, StageSpec};

fn core_upper_and_booster() -> (Vec<StageSpec>, Vec<(usize, usize, usize, usize)>) {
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
    (vec![core, upper, booster], vec![(0, 1, 1, 0), (0, 2, 2, 0)])
}

#[test]
fn perform_separate_strap_on_leaf_undocks_booster() {
    let (stages, links) = core_upper_and_booster();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let caps = ControlCapability::for_primary(&asm);
    let left = perform_separate(&mut asm, &caps, "Booster-sep-0");
    assert_eq!(left, vec![2]);
    assert!(asm.vessels[2].detached);
    assert!(!asm.vessels[0].detached);
}

#[test]
fn perform_separate_coaxial_stage() {
    let (stages, links) = core_upper_and_booster();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    // 先拆 booster，再同轴拆芯。
    let caps = ControlCapability::for_primary(&asm);
    perform_separate(&mut asm, &caps, "Booster-sep-0");
    let caps = ControlCapability::for_primary(&asm);
    let left = perform_separate(&mut asm, &caps, "stage-sep");
    // separate_stage 返回 [active]（新的活动级）。
    assert_eq!(left, vec![asm.active]);
    assert!(asm.vessels[0].detached);
}

#[test]
fn perform_separate_unknown_id_returns_empty() {
    let (stages, links) = core_upper_and_booster();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let caps = ControlCapability::for_primary(&asm);
    let left = perform_separate(&mut asm, &caps, "no-such-point");
    assert!(left.is_empty());
}

#[test]
fn should_auto_separate_when_booster_empty() {
    let (stages, links) = core_upper_and_booster();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    asm.vessels[2].drain_fuel();
    assert!(should_auto_separate(&asm));
}

#[test]
fn should_not_auto_separate_when_fueled() {
    let (stages, links) = core_upper_and_booster();
    let asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    assert!(!should_auto_separate(&asm));
}

#[test]
fn should_not_auto_separate_single_stage() {
    let spec = StageSpec::with_single_thruster(
        "solo",
        100.0,
        100.0,
        1000.0,
        300.0,
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        2.0,
        1.0,
        0.0,
    );
    let asm = Assembly::new(&[spec], StateVectors::default());
    assert!(!should_auto_separate(&asm));
}

// ───────────────────── WB-5 / WB-6：jettison_all ─────────────────────
// （payload_satbus R-3：全局标记解析 + 幂等 + 无罩瓣空操作）

/// 模块 + F1/F2 双罩瓣 fixture：罩瓣径向 dock 模块（度=1、互不相连），
/// `is_fairing_shell` 按投影语义置位（现场等价于 INS-OR 透传链产物）。
fn module_and_two_shells() -> Assembly {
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
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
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
    let mut asm =
        Assembly::with_dock_links(&[core, f1, f2], StateVectors::default(), &[(0, 1, 1, 0), (0, 2, 2, 0)]);
    asm.vessels[1].is_fairing_shell = true;
    asm.vessels[2].is_fairing_shell = true;
    asm
}

/// WB-5a：双罩瓣装配一次全抛——F1/F2 均 detached、返回含两者、
/// `pending_separations` 事件链复用（两瓣入队）。
#[test]
fn wb5_jettison_all_docks_both_shells() {
    let mut asm = module_and_two_shells();
    let hit = jettison_all(&mut asm);
    assert_eq!(hit.len(), 2, "两瓣均拆走，实际 {hit:?}");
    assert!(asm.vessels[1].detached, "F1 须 detached");
    assert!(asm.vessels[2].detached, "F2 须 detached");
    assert!(!asm.vessels[0].detached, "模块留在组合体");
    // 分离事件走现成链：两瓣进 pending_separations（宿主每步取走下发）。
    let events = asm.take_pending_separations();
    assert_eq!(events.len(), 2, "pending_separations 须含两瓣，实际 {events:?}");
}

/// WB-5b：重复触发幂等——已 detached 不再命中，零新事件零错误。
#[test]
fn wb5_jettison_all_repeat_is_noop() {
    let mut asm = module_and_two_shells();
    let first = jettison_all(&mut asm);
    assert_eq!(first.len(), 2);
    let _ = asm.take_pending_separations();
    let second = jettison_all(&mut asm);
    assert!(second.is_empty(), "重复触发须零命中");
    assert!(asm.take_pending_separations().is_empty(), "零新事件");
}

/// WB-5c：无罩瓣装配触发 → 空操作（零命中、零事件）；普通助推级即使
/// 未分离也不被误抛（仅 is_fairing_shell 命中）。
#[test]
fn wb5_jettison_all_without_shells_is_noop() {
    let (stages, links) = core_upper_and_booster();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let hit = jettison_all(&mut asm);
    assert!(hit.is_empty(), "无罩瓣须空操作");
    assert!(asm.take_pending_separations().is_empty());
    assert!(!asm.vessels[2].detached, "助推级不得被 jettison 误抛");
}

/// WB-6 补充（分离侧）：单瓣已抛（半抛）→ 再触发只补抛剩余瓣（FM-3 兜底
/// 语义的分离层支撑）。
#[test]
fn wb5_jettison_after_partial_completes_remaining() {
    let mut asm = module_and_two_shells();
    // 手工抛 F1（单瓣 undock：模块 port1 ↔ F1 port0）。
    let core_id = asm.vessels[0].id;
    let f1 = asm.undock(core_id, 1, 0.5);
    assert_eq!(f1, vec![1]);
    let _ = asm.take_pending_separations();
    // 再全抛：只命中 F2。
    let hit = jettison_all(&mut asm);
    assert_eq!(hit, vec![2], "半抛后补抛剩余瓣");
    assert!(asm.vessels[2].detached);
}
