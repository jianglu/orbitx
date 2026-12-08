use super::*;
use crate::capability::ControlCapability;
use orbitx_math::{dot, StateVectors, Vec3};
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
/// v8 分体 fixture：S1(芯) ← S2(舱段体) ← P1(载荷体 is_payload_unit) + F1/F2
/// （罩瓣级挂在 S2 侧，is_fairing_shell）。dock 链 = with_dock_links 顺序链。
fn bay_and_payload() -> Assembly {
    let mk = |name: &'static str, dry: f64, is_pu: bool, is_fs: bool, docks: usize| {
        let mut sp = StageSpec::with_single_thruster(
            name,
            dry,
            dry,
            dry * 1.2,
            300.0,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            0.0,
        );
        sp.is_payload_unit = is_pu;
        sp.is_fairing_shell = is_fs;
        if docks > 2 {
            // 真实 v8 舱段级口布置（2026-12-08 自洽化）：底口朝下/顶口朝上/
            // 两径向口 ±X 外向——旧值（全口 pos=0 且 dir 皆 [0,1,0]）几何
            // 不自洽，dock() 被迫翻转组件旋转，方向类断言世界系不可先验。
            sp.docks = Some(vec![
                DockPort::with_rot(
                    Vec3::new(0.0, -1.0, 0.0),
                    Vec3::new(0.0, -1.0, 0.0),
                    Vec3::new(0.0, 0.0, 1.0),
                ),
                DockPort::with_rot(
                    Vec3::new(0.0, 1.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                    Vec3::new(0.0, 0.0, 1.0),
                ),
                DockPort::with_rot(
                    Vec3::new(1.0, 0.0, 0.0),
                    Vec3::new(1.0, 0.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                ),
                DockPort::with_rot(
                    Vec3::new(-1.0, 0.0, 0.0),
                    Vec3::new(-1.0, 0.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                ),
            ]);
        }
        sp
    };
    let stages = vec![
        mk("S1", 1000.0, false, false, 2),
        mk("S2", 120.0, false, false, 4), // 底口+顶口(P1)+两径向口(F1/F2)
        mk("P1", 2691.4, true, false, 2),
        mk("F1", 1005.0, false, true, 2),
        mk("F2", 1005.0, false, true, 2),
    ];
    // 真实 v8 拓扑：S1↔S2（堆叠）、S2↔P1（堆叠）、S2↔F1、S2↔F2（罩瓣径向挂舱段级）
    let links = vec![(0, 1, 1, 0), (1, 1, 2, 0), (1, 2, 3, 0), (1, 3, 4, 0)];
    Assembly::with_dock_links(&stages, StateVectors::default(), &links)
}

/// v8 释放载荷：罩已抛 → P1 undock + 焦点自动切载荷（asm.active=P1）；
/// 拆走侧 = 旧箭体栈（bay）。
#[test]
fn v8_release_payload_focus_follows_payload() {
    let mut asm = bay_and_payload();
    // 先抛罩（罩瓣径向挂 S2：逐瓣单拆）
    let hit = jettison_all(&mut asm);
    assert_eq!(hit, vec![3, 4], "罩瓣全抛（F1/F2 拆走侧）");
    let _ = asm.take_pending_separations();
    asm.active = 0; // 释放前主控 = 底级（发射态）
    let released = release_payload(&mut asm).expect("罩已抛应放行");
    // 拆走侧 = 舱段体栈（bay）；载荷体 P1 保活
    assert!(!released.is_empty(), "载荷体拆走");
    let p_idx = asm
        .vessels
        .iter()
        .position(|v| v.is_payload_unit)
        .expect("载荷体 vessel 存在");
    assert!(!asm.vessels[p_idx].detached, "载荷体保活（未 detached）");
    assert_eq!(asm.active, p_idx, "焦点自动切载荷");
}

/// v8 释放载荷方向（2026-12-08 真机实证「S1 上飞穿载荷」回归锚）：
/// 从宿主侧 undock 后 leave 速度沿 −(宿主口 dir)（= 离载荷方向），载荷反冲
/// 反向——两侧互相远离，无合拢速度；相对分离速度模 = vsep；COM 系线动量
/// 守恒。断言全部位形无关（点积/模长/动量和），不假设世界轴向——fixture
/// 显式口朝向不自洽时 dock() 会翻转组件旋转，世界系排布不可先验。
#[test]
fn v8_release_payload_direction_mutual_recession() {
    let mut asm = bay_and_payload();
    let _ = jettison_all(&mut asm);
    let _ = asm.take_pending_separations();
    asm.active = 0; // 释放前主控 = 底级（发射态）
    // fixture 全级 separation_impulse 缺省 0（with_single_thruster 末位参）——
    // 方向断言需非零 vsep，取 v8 真机口径（session e2e 同值）。
    let p_setup = asm
        .vessels
        .iter()
        .position(|v| v.is_payload_unit)
        .expect("载荷体 vessel 存在");
    asm.vessels[p_setup].separation_impulse = 35.14;
    let released = release_payload(&mut asm).expect("罩已抛应放行");
    assert!(!released.is_empty(), "拆走侧非空");
    let p_idx = asm
        .vessels
        .iter()
        .position(|v| v.is_payload_unit)
        .expect("载荷体 vessel 存在");
    // 拆走侧旧栈任一成员（载荷必在 keep 侧，不在 released 中）
    let stack_idx = released[0];
    assert_ne!(stack_idx, p_idx, "载荷体不得在拆走侧");
    let v_stack = asm.vessels[stack_idx].state.vel;
    let v_payload = asm.vessels[p_idx].state.vel;
    let p_stack = asm.vessels[stack_idx].state.pos;
    let p_payload = asm.vessels[p_idx].state.pos;
    // **互相远离**（位形无关判据，2026-12-08「S1 上飞穿载荷」回归锚）：
    // d/dt|p_payload − p_stack| > 0 ⟺ dot(v_payload − v_stack, p_payload − p_stack) > 0。
    // 修复前旧栈拿 +sep_dir（朝载荷）合拢，此判据 < 0 必红；fixture 几何
    // 不自洽（S2 显式口全 [0,1,0]）经 dock() 组件翻转后载荷在世界系下方，
    // 故不得假设轴向符号，只验点积。
    let dp = p_payload - p_stack;
    let dv = v_payload - v_stack;
    assert!(
        dot(dp, dv) > 0.0,
        "释放后须互相远离（无合拢速度）：dp={dp:?} dv={dv:?} dot={}",
        dot(dp, dv)
    );
    // 相对分离速度模长 = vsep（质量比只分大小不改和）
    assert!(
        (dv.length() - 35.14).abs() < 1e-6,
        "相对分离速度 = separation_impulse，实得 {}",
        dv.length()
    );
    // COM 系线动量守恒：Σ(拆走侧 m·v) + 载荷 m·v ≈ 0（拆走侧各船同 v_leave，
    // 须全侧求和；mk 的质量参为干重，勿按单船近似）
    let mut momentum = asm.vessels[p_idx].state.vel * asm.vessels[p_idx].mass();
    for &i in &released {
        momentum = momentum + asm.vessels[i].state.vel * asm.vessels[i].mass();
    }
    assert!(
        momentum.length() < 1e-6,
        "线动量守恒（COM 系），残差 {momentum:?}"
    );
}

/// v8 门禁：罩未抛 → 拒绝（FAIRING_STILL_ON），载荷与焦点零变化。
#[test]
fn v8_release_payload_gate_rejects_with_fairing_on() {
    let mut asm = bay_and_payload();
    asm.active = 0;
    let err = release_payload(&mut asm).expect_err("罩未抛须拒绝");
    assert_eq!(err, "FAIRING_STILL_ON");
    assert_eq!(asm.active, 0, "焦点零变化");
    assert!(!asm.vessels[2].detached, "载荷体零变化");
    assert!(asm.take_pending_separations().is_empty(), "零分离事件");
}

/// v8 幂等（N9）：载荷已释放 → 再触发 Ok(空)。
#[test]
fn v8_release_payload_repeat_is_noop() {
    let mut asm = bay_and_payload();
    let _ = jettison_all(&mut asm);
    let _ = asm.take_pending_separations();
    let first = release_payload(&mut asm).expect("首释放放行");
    assert!(!first.is_empty());
    let _ = asm.take_pending_separations();
    let second = release_payload(&mut asm).expect("幂等不报错");
    assert!(second.is_empty(), "重复触发空操作");
}

/// v8 M3 单载荷语义：装配序首个未释放载荷体命中（多载荷装配首释放不动第二个）。
#[test]
fn v8_release_payload_first_unit_only() {
    let mk = |name: &'static str, is_pu: bool| {
        let mut sp = StageSpec::with_single_thruster(
            name,
            100.0,
            100.0,
            120.0,
            300.0,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            0.0,
        );
        sp.is_payload_unit = is_pu;
        sp
    };
    let stages = vec![mk("B", false), mk("PA", true), mk("PB", true)];
    let mut asm = Assembly::new(&stages, StateVectors::default());
    let released = release_payload(&mut asm).expect("放行");
    assert_eq!(released, vec![0], "首释放只拆 B↔PA（keep=含 active 的 PA，B 拆走侧）");
    // PA 保活且已 detached？——undock 拆走侧判定：keep = 含 active（PA）→
    // B 拆走。PA 在组合体保活。
    let pa_idx = asm
        .vessels
        .iter()
        .position(|v| v.name == "PA")
        .expect("PA 存在");
    assert!(!asm.vessels[pa_idx].detached, "PA 保活");
    let pb_idx = asm
        .vessels
        .iter()
        .position(|v| v.name == "PB")
        .expect("PB 存在");
    assert!(!asm.vessels[pb_idx].detached, "PB 未释放保活");
}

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
