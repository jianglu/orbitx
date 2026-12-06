use super::*;
use crate::workflow::graph::runtime::GraphWorkFlow;
use crate::workflow::WorkFlow;
use orbitx_math::{cross, Matrix3, Quat, StateVectors, Vec3};
use orbitx_protocol::mem::Slice;
use orbitx_vessel::{Assembly, DockPort, RotAxis, StageSpec, ThrusterSpec};

fn hold_spec(name: &'static str) -> StageSpec {
    StageSpec {
        name: name.into(),
        dry_mass: 10_000.0,
        thrusters: vec![ThrusterSpec {
            pos: Vec3::new(0.0, -15.0, 0.0),
            dir: Vec3::new(0.0, 1.0, 0.0),
            thrust: 800_000.0,
            isp: 300.0,
            max_gimbal: 0.15,
            max_gimbal_rate: 1.0,
            gimbal_axis: Vec3::new(1.0, 0.0, 0.0),
            ..Default::default()
        }],
        length: 30.0,
        radius: 1.5,
        ..Default::default()
    }
    .with_fuel(40_000.0)
}

fn launch_asm(name: &'static str) -> Assembly {
    let earth_r = 6_371_000.0;
    let pos = Vec3::new(0.0, 0.0, earth_r + 20.0);
    let up = pos * (1.0 / pos.length());
    let ref_axis = Vec3::new(0.0, 1.0, 0.0);
    let bx = cross(up, ref_axis).unit();
    let bz = cross(bx, up).unit();
    let by = up;
    let rot = Matrix3::new(bx.x, by.x, bz.x, bx.y, by.y, bz.y, bx.z, by.z, bz.z);
    let q = Quat::from_matrix(rot);
    let mut asm = Assembly::new(
        &[hold_spec(name)],
        StateVectors {
            pos,
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            r: rot,
            q,
        },
    );
    asm.planet_radius = earth_r;
    asm
}

fn two_stage() -> Assembly {
    let earth_r = 6_371_000.0;
    let pos = Vec3::new(0.0, 0.0, earth_r + 20.0);
    let up = pos * (1.0 / pos.length());
    let ref_axis = Vec3::new(0.0, 1.0, 0.0);
    let bx = cross(up, ref_axis).unit();
    let bz = cross(bx, up).unit();
    let by = up;
    let rot = Matrix3::new(bx.x, by.x, bz.x, bx.y, by.y, bz.y, bx.z, by.z, bz.z);
    let mut asm = Assembly::new(
        &[hold_spec("Core"), hold_spec("Upper")],
        StateVectors {
            pos,
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            r: rot,
            q: Quat::from_matrix(rot),
        },
    );
    asm.planet_radius = earth_r;
    asm
}

const MIN_TARGET: &str = r#"
schema = 1
kind = "target"
name = "demo"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#;

#[test]
fn parse_round_trip() {
    let ir = from_toml_str(MIN_TARGET, None).expect("parse");
    let text = ir.to_toml().expect("ser");
    let ir2 = from_toml_str(&text, None).expect("reparse");
    assert_eq!(ir, ir2);
}

#[test]
fn reject_ignite_fanout() {
    let s = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "m2"
type = "main"
stage = "hold"
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "ign0"
to = "m2"
"#;
    let err = from_toml_str(s, None).unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("恰好"), "{msg}");
}

#[test]
fn reject_flight_separate_and_activate_without_next() {
    let sep = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "d1"
type = "drive"
action = "separate"
point = "stage-sep"
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#;
    assert!(from_toml_str(sep, None).is_err());

    let act = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "Core"
[[nodes]]
id = "a1"
type = "activate"
invalidate_current = true
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "sep"
to = "a1"
"#;
    let err = from_toml_str(act, None).unwrap_err();
    assert!(err.to_string().contains("下一主"), "{}", err);
}

#[test]
fn ignite_once_and_idle_before() {
    let asm = launch_asm("hold");
    let ir = from_toml_str(MIN_TARGET, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    assert_eq!(wf.main_state("m1"), Some(MainState::Idle));
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.1);
    assert_eq!(wf.fires("d1"), 0, "IDLE 不发令");
    wf.ignite();
    assert!(wf.ignite_spent());
    assert_eq!(wf.main_state("m1"), Some(MainState::Active));
    wf.ignite();
    assert_eq!(wf.main_state("m1"), Some(MainState::Active));
}

#[test]
fn invalid_main_does_not_drive() {
    let asm = launch_asm("hold");
    let ir = from_toml_str(MIN_TARGET, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    wf.force_state("m1", MainState::Invalid);
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.1);
    assert_eq!(wf.fires("d1"), 0);
}

#[test]
fn condition_true_false_ports() {
    let s = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "c1"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "gt", value = 0.0 }]
[[nodes]]
id = "dt"
type = "drive"
mode = "vertical_hold"
throttle = 1.0
[[nodes]]
id = "df"
type = "drive"
mode = "vertical_hold"
throttle = 0.0
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "c1"
[[edges]]
from = "c1"
from_port = "true"
to = "dt"
[[edges]]
from = "c1"
from_port = "false"
to = "df"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.1);
    assert_eq!(wf.fires("df"), 1, "首拍 time=0 走 false");
    assert_eq!(wf.fires("dt"), 0);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.1);
    assert_eq!(wf.fires("dt"), 1, "次拍累计时间后走 true");
}

#[test]
fn delay_finite_and_infinite() {
    let finite = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "dly"
type = "delay"
count = 2
interval_s = 1.0
[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "dly"
[[edges]]
from = "dly"
to = "d1"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(finite, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    for _ in 0..5 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    }
    assert_eq!(wf.fires("dly"), 2);
    assert_eq!(wf.fires("d1"), 2);

    let infinite = finite.replace("count = 2", "count = 0");
    let ir = from_toml_str(&infinite, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    for _ in 0..5 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    }
    assert!(wf.fires("dly") >= 5, "无限延时应每拍脉冲");
}

#[test]
fn target_mode_hold_sets_throttle_cmd() {
    let asm = launch_asm("hold");
    let ir = from_toml_str(MIN_TARGET, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(
        cmd > 0.9,
        "vertical_hold throttle=1 应写入油门指令，实际 {cmd}"
    );
}

#[test]
fn multi_active_both_drive() {
    let s = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "Core"
[[nodes]]
id = "m2"
type = "main"
stage = "Upper"
[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0
[[nodes]]
id = "d2"
type = "drive"
mode = "vertical_hold"
throttle = 0.5
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
[[edges]]
from = "m2"
from_port = "flight"
to = "d2"
"#;
    let asm = two_stage();
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    wf.force_state("m2", MainState::Active);
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("d1"), 1);
    assert_eq!(wf.fires("d2"), 1);
}

#[test]
fn super_throttle_tvc_rcs() {
    let s = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "th"
type = "drive"
action = "throttle"
group = "hold"
level = 0.4
[[nodes]]
id = "tv"
type = "drive"
action = "tvc"
group = "hold-tvc"
pitch = 0.0
yaw = 0.0
[[nodes]]
id = "rc"
type = "drive"
action = "rcs"
group = "hold-pitch_up"
axis = "pitch"
level = 1.0
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "th"
[[edges]]
from = "m1"
from_port = "flight"
to = "tv"
[[edges]]
from = "m1"
from_port = "flight"
to = "rc"
"#;
    let mut asm = launch_asm("hold");
    orbitx_vessel::rcs::add_default_rcs(&mut asm.vessels[0], 5.0, 10_000.0);
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!((asm.vessels[0].thrusters[0].level_cmd - 0.4).abs() < 1e-6);
    assert_eq!(wf.fires("tv"), 1);
    assert_eq!(wf.fires("rc"), 1);
}

#[test]
fn separate_and_activate_once() {
    let s = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "Core"
[[nodes]]
id = "m2"
type = "main"
stage = "Upper"
[[nodes]]
id = "sep"
type = "drive"
action = "separate"
point = "stage-sep"
[[nodes]]
id = "act"
type = "activate"
invalidate_current = true
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "sep"
to = "sep"
[[edges]]
from = "m1"
from_port = "sep"
to = "act"
[[edges]]
from = "act"
from_port = "next"
to = "m2"
"#;
    let asm = two_stage();
    let n0 = asm.vessels.len();
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    for _ in 0..4 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    }
    assert_eq!(wf.fires("sep"), 1, "分离器一次有效");
    assert_eq!(wf.fires("act"), 1, "激活一次有效");
    assert!(asm.vessels.len() >= n0);
    assert_eq!(wf.main_state("m1"), Some(MainState::Invalid));
    assert_eq!(wf.main_state("m2"), Some(MainState::Active));
}

#[test]
fn activate_can_keep_current() {
    let s = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "Core"
[[nodes]]
id = "m2"
type = "main"
stage = "Upper"
[[nodes]]
id = "act"
type = "activate"
invalidate_current = false
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "sep"
to = "act"
[[edges]]
from = "act"
from_port = "next"
to = "m2"
"#;
    let asm = two_stage();
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.main_state("m1"), Some(MainState::Active));
    assert_eq!(wf.main_state("m2"), Some(MainState::Active));
}

#[test]
fn reject_activate_without_sep_capability() {
    let s = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "m2"
type = "main"
stage = "hold"
[[nodes]]
id = "act"
type = "activate"
invalidate_current = true
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "sep"
to = "act"
[[edges]]
from = "act"
from_port = "next"
to = "m2"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(s, None).unwrap();
    let err = match GraphWorkFlow::try_new(ir, &asm, 0.0) {
        Err(e) => e,
        Ok(_) => panic!("应拒绝无分离口的激活"),
    };
    assert!(
        err.to_string().contains("未露出") || err.to_string().contains("分离"),
        "{err}"
    );
}

// ---- Halt 停机指令（WORKFLOW.md §5.5 参数化原语）----

const HALT_TARGET: &str = r#"
schema = 1
kind = "target"
name = "halt"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0
[[nodes]]
id = "h1"
type = "halt"
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
[[edges]]
from = "m1"
from_port = "flight"
to = "h1"
"#;

/// Super 图双 halt 模板（C3b 多 halt 分时锁存用例）：前缀 hp（三关静默，
/// 出边 1 → 增量段入口 m2，合法拓扑见 super_halt_topology_end_and_prefix）
/// + 末段 he（缺省全真，出边 0）。m2 经 hp 出边可达， ignite 恰连 m1。
const HALT_SUPER_TWO: &str = r#"
schema = 1
kind = "super"
name = "halt_two"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "hold"
level = 1.0

[[nodes]]
id = "hp"
type = "halt"
shutdown_controls = false
stop_stepping = false
save_recorder = false

[[nodes]]
id = "m2"
type = "main"
stage = "hold"

[[nodes]]
id = "d2"
type = "drive"
action = "throttle"
group = "hold"
level = 1.0

[[nodes]]
id = "he"
type = "halt"

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"

[[edges]]
from = "m1"
from_port = "flight"
to = "hp"

[[edges]]
from = "hp"
to = "m2"

[[edges]]
from = "m2"
from_port = "flight"
to = "d2"

[[edges]]
from = "m2"
from_port = "flight"
to = "he"
"#;

#[test]
fn halt_parse_defaults_are_all_true() {
    // 旧文件不含三字段 → 解析为缺省全真 = 真停机（向后兼容，schema 维持 1）。
    let ir = from_toml_str(HALT_TARGET, None).unwrap();
    let h = ir
        .nodes
        .iter()
        .find(|n| matches!(n.body, NodeBody::Halt { .. }))
        .expect("halt 节点");
    match &h.body {
        NodeBody::Halt {
            shutdown_controls,
            stop_stepping,
            save_recorder,
            ..
        } => {
            assert!(*shutdown_controls && *stop_stepping && *save_recorder);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn halt_parse_explicit_params_round_trip() {
    let s = HALT_TARGET.replace(
        "type = \"halt\"",
        "type = \"halt\"\nshutdown_controls = true\nstop_stepping = false\nsave_recorder = false",
    );
    let ir = from_toml_str(&s, None).unwrap();
    let h = ir
        .nodes
        .iter()
        .find(|n| matches!(n.body, NodeBody::Halt { .. }))
        .unwrap();
    match &h.body {
        NodeBody::Halt {
            shutdown_controls,
            stop_stepping,
            save_recorder,
            ..
        } => {
            assert!(*shutdown_controls && !*stop_stepping && !*save_recorder);
        }
        other => panic!("unexpected {other:?}"),
    }
    let text = ir.to_toml().unwrap();
    let ir2 = from_toml_str(&text, None).unwrap();
    assert_eq!(ir, ir2);
}

#[test]
fn halt_parse_title_round_trip() {
    // title = 呈现标识能力字段（WORKFLOW.md §5.5）：解析保留 + round-trip 不丢；
    // 旧文件形态（无 title）→ None，序列化跳过该键（skip_serializing_if）。
    let s = HALT_TARGET.replace(
        "type = \"halt\"",
        "type = \"halt\"\ntitle = \"发射入轨·目标完成\"",
    );
    let ir = from_toml_str(&s, None).unwrap();
    let h = ir
        .nodes
        .iter()
        .find(|n| matches!(n.body, NodeBody::Halt { .. }))
        .unwrap();
    match &h.body {
        NodeBody::Halt { title, .. } => {
            assert_eq!(title.as_deref(), Some("发射入轨·目标完成"));
        }
        other => panic!("unexpected {other:?}"),
    }
    let text = ir.to_toml().unwrap();
    assert!(text.contains("title = \"发射入轨·目标完成\""), "{text}");
    let ir2 = from_toml_str(&text, None).unwrap();
    assert_eq!(ir, ir2);

    let ir_plain = from_toml_str(HALT_TARGET, None).unwrap();
    let h_plain = ir_plain
        .nodes
        .iter()
        .find(|n| matches!(n.body, NodeBody::Halt { .. }))
        .unwrap();
    match &h_plain.body {
        NodeBody::Halt { title, .. } => assert!(title.is_none(), "旧文件无 title = None"),
        other => panic!("unexpected {other:?}"),
    }
    assert!(
        !ir_plain.to_toml().unwrap().contains("title"),
        "None 不应输出 title 键"
    );
}

#[test]
fn halt_all_off_latches_silent_action() {
    // 三全关（零指令）：同样锁存 HaltAction{false,false,false}——runtime 分派
    // 两个 if 均不命中 → 零收尾动作、无 Halted 上行（端到端固化见 orbitx-runtime
    // host/tests.rs halt_all_off_is_silent）；执行流走出边锚点（前缀边界切换）
    // 属 C5 修订，不在本断言范围。shutdown_controls=false → 控制输出不清零。
    let s = HALT_TARGET.replace(
        "type = \"halt\"",
        "type = \"halt\"\nshutdown_controls = false\nstop_stepping = false\nsave_recorder = false",
    );
    let asm = launch_asm("hold");
    let ir = from_toml_str(&s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let act = wf
        .halt_action()
        .expect("三全关同样锁存（动作内容 = 零指令）");
    assert!(!act.shutdown_controls && !act.stop_stepping && !act.save_recorder);
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd > 0.9, "零指令不清零：drive 输出保持，实际 {cmd}");
}

#[test]
fn reject_target_halt_with_outgoing_edge() {
    let s = HALT_TARGET.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"",
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"\n[[edges]]\nfrom = \"h1\"\nto = \"d1\"",
    );
    let err = from_toml_str(&s, None).unwrap_err();
    assert!(err.to_string().contains("出边数须为 0"), "{err}");
}

#[test]
fn reject_drive_source_to_halt() {
    // 入边闭集：驱动 → halt 拒连（驱动本不允许出边；halt 只接受
    // 主节点口 / 条件 / 延时来源）。
    let s = HALT_TARGET.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"",
        "[[nodes]]\nid = \"d2\"\ntype = \"drive\"\naction = \"throttle\"\ngroup = \"hold\"\nlevel = 0.5\n[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"\n[[edges]]\nfrom = \"d2\"\nto = \"h1\"",
    );
    assert!(from_toml_str(&s, None).is_err());
}

#[test]
fn condition_to_halt_is_accepted() {
    // 条件 true 口 → halt：闭集合法来源。
    let s = HALT_TARGET.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"",
        "[[nodes]]\nid = \"c1\"\ntype = \"condition\"\ncombine = \"and\"\nterms = [{ kind = \"time\", op = \"gt\", value = 0.0 }]\n[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"c1\"\n[[edges]]\nfrom = \"c1\"\nfrom_port = \"true\"\nto = \"h1\"",
    );
    from_toml_str(&s, None).unwrap_or_else(|e| panic!("条件→halt 应合法：{e}"));
}

#[test]
fn reject_delay_source_to_halt_via_bad_port() {
    // 延时来源合法但端口错（非 out）→ 端口检查拒。
    let s = HALT_TARGET.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"",
        "[[nodes]]\nid = \"dl\"\ntype = \"delay\"\ncount = 1\ninterval_s = 1.0\n[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"dl\"\n[[edges]]\nfrom = \"dl\"\nfrom_port = \"true\"\nto = \"h1\"",
    );
    let err = from_toml_str(&s, None).unwrap_err();
    assert!(err.to_string().contains("不允许端口"), "{err}");
}

#[test]
fn delay_to_halt_is_accepted() {
    // 延时 out → halt：合法来源。
    let s = HALT_TARGET.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"h1\"",
        "[[nodes]]\nid = \"dl\"\ntype = \"delay\"\ncount = 1\ninterval_s = 0.0\n[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"dl\"\n[[edges]]\nfrom = \"dl\"\nto = \"h1\"",
    );
    from_toml_str(&s, None).unwrap_or_else(|e| panic!("延时→halt 应合法：{e}"));
}

#[test]
fn super_halt_topology_end_and_prefix() {
    // Super：恰好一个末段（出边 0）+ 前缀（出边 1 → 主节点）。
    let base = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "hp"
type = "halt"
[[nodes]]
id = "he"
type = "halt"
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "hp"
[[edges]]
from = "hp"
to = "m1"
[[edges]]
from = "m1"
from_port = "sep"
to = "he"
"#;
    // hold 级无分离口 → sep 接线被拒（域检查先于 halt 拓扑）；换 flight 口挂末段。
    let ok = base.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"sep\"\nto = \"he\"",
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"he\"",
    );
    from_toml_str(&ok, None).unwrap_or_else(|e| panic!("super 前缀+末段 halt 应合法：{e}"));

    // 两个末段 → 拒。
    let bad = base.replace("[[edges]]\nfrom = \"hp\"\nto = \"m1\"", "");
    let err = from_toml_str(&bad, None).unwrap_err();
    assert!(err.to_string().contains("末段停机"), "{err}");

    // 前缀出边 2 条 → 拒。
    let bad2 = base.replace(
        "[[edges]]\nfrom = \"hp\"\nto = \"m1\"",
        "[[edges]]\nfrom = \"hp\"\nto = \"m1\"\n[[edges]]\nfrom = \"hp\"\nto = \"m1\"",
    );
    let err2 = from_toml_str(&bad2, None).unwrap_err();
    assert!(err2.to_string().contains("出边须恰好 1"), "{err2}");

    // 前缀出边指向非主节点 → 拒（d2 本身合法挂在 flight 口下）。
    let bad3 = base.replace(
        "[[edges]]\nfrom = \"hp\"\nto = \"m1\"",
        "[[nodes]]\nid = \"d2\"\ntype = \"drive\"\naction = \"throttle\"\ngroup = \"hold\"\nlevel = 0.5\n[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"d2\"\n[[edges]]\nfrom = \"hp\"\nto = \"d2\"",
    );
    let err3 = from_toml_str(&bad3, None).unwrap_err();
    assert!(err3.to_string().contains("指向主节点"), "{err3}");
}

#[test]
fn halt_activation_latches_params_and_zeroes_output() {
    // 激活当拍：drive 先写油门，锁存后 tick 尾清零 → level_cmd = 0；
    // 后续拍 drive 再次写入，锁存断言持续清零；参数经 halt_action() 透传。
    let s = HALT_TARGET.replace(
        "type = \"halt\"",
        "type = \"halt\"\nshutdown_controls = true\nstop_stepping = false\nsave_recorder = true",
    );
    let asm = launch_asm("hold");
    let ir = from_toml_str(&s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    assert!(wf.halt_action().is_none(), "未激活 = None");
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("h1"), 1, "首次激活计数 1 次");
    let act = wf.halt_action().expect("激活后锁存");
    assert!(act.shutdown_controls);
    assert!(!act.stop_stepping, "参数透传 stop_stepping=false");
    assert!(act.save_recorder, "参数透传 save_recorder=true");
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd < 1e-9, "激活当拍清零，实际 {cmd}");
    // 锁存后续拍仍为零（drive 每拍重写 → tick 尾断言覆盖）。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let cmd2 = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd2 < 1e-9, "锁存后每拍持续清零，实际 {cmd2}");
    assert_eq!(wf.fires("h1"), 1, "锁存幂等：不重复计数");
}

#[test]
fn halt_shutdown_controls_false_keeps_drive_output() {
    // shutdown_controls=false：不清零（任务二形态：禁停控制）。
    let s = HALT_TARGET.replace(
        "type = \"halt\"",
        "type = \"halt\"\nshutdown_controls = false\nstop_stepping = true\nsave_recorder = false",
    );
    let asm = launch_asm("hold");
    let ir = from_toml_str(&s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let act = wf.halt_action().expect("锁存");
    assert!(!act.shutdown_controls && act.stop_stepping && !act.save_recorder);
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd > 0.9, "未清零：drive 输出保持，实际 {cmd}");
}

#[test]
fn halt_reset_state_reenables_stepping() {
    // Reset 接线：复位锁存与图状态（fires 清零、重新可点火）；重跑同一张图
    // halt 仍会再次锁存并清零——行为可重复，旧锁存不再泄漏进新会话。
    let asm = launch_asm("hold");
    let ir = from_toml_str(HALT_TARGET, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(wf.halt_action().is_some());
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd < 1e-9);
    wf.reset_state();
    assert!(wf.halt_action().is_none(), "复位后锁存清空");
    assert_eq!(wf.fires("h1"), 0, "复位后触发计数清零");
    // 重新点火：图从头执行，halt 仍在图中 → 再次锁存 + 清零（无旧锁存泄漏）。
    wf.ignite();
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("h1"), 1, "重新点火后 halt 再次锁存");
    let act = wf.halt_action().expect("重新锁存");
    assert!(act.shutdown_controls && act.stop_stepping && act.save_recorder);
    let cmd2 = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd2 < 1e-9, "再次停机清零，实际 {cmd2}");
}

#[test]
fn halt_multi_activation_refreshes_latch() {
    // C3b 分时锁存经 C5 修订（WORKFLOW.md §5.5）：前缀 hp 出边 1 = 边界锚点，
    // **不再锁存**（零停机动作，三关静默参数不消费）；末段 he（出边 0）激活
    // 锁存全真——「前缀锁存 + 末段覆盖刷新」旧形态作废，本用例改写为真实
    // 图执行流边界切换（C5 前 force_state 等价模拟）。
    // 单文件 super 整图 = 合成图（前缀 hp 图内出边 → m2 合法拓扑）。
    let asm = launch_asm("hold");
    let ir = from_toml_str(HALT_SUPER_TWO, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 任务一段：hp 边界锚点当拍激活——不锁存（三关静默参数被忽略）、不清零；
    // 同拍 m2 已激活（快照口径 m1 子树 d1 仍发令一拍）。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("hp"), 1, "边界锚点首次激活计数");
    assert!(wf.halt_action().is_none(), "边界锚点不锁存（零停机动作）");
    assert_eq!(wf.fires("he"), 0, "末段未激活未计数");
    assert_eq!(wf.main_state("m1"), Some(MainState::Invalid), "前缀失效");
    assert_eq!(wf.main_state("m2"), Some(MainState::Active), "增量段激活");
    // 任务二段：d2 直驱 + he 末段激活锁存全真（真停机）。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let act2 = wf.halt_action().expect("末段激活锁存");
    assert!(
        act2.shutdown_controls && act2.stop_stepping && act2.save_recorder,
        "末段取值（缺省全真）：{act2:?}"
    );
    let cmd2 = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd2 < 1e-9, "末段 shutdown_controls 清零生效，实际 {cmd2}");
    assert_eq!(wf.fires("hp"), 1, "前缀计数不变（幂等）");
    assert_eq!(wf.fires("he"), 1, "末段首次激活计数 1 次");
}

#[test]
fn no_halt_workflow_has_none_action() {
    // 无 halt 的自由程序照常运行（零回归）：halt_action 恒 None。
    let asm = launch_asm("hold");
    let ir = from_toml_str(MIN_TARGET, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(wf.halt_action().is_none());
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd > 0.9);
}

// ---- v13 口域统一（Target 飞控口放开直驱；Super 飞控口放开 TargetMode）----

#[test]
fn target_direct_drives_execute() {
    // Target 图飞控口下 throttle/tvc/rcs 直驱合法（v13 口域统一）且执行生效：
    // 执行器 exec_drive 双语义本就统一，校验层不再是闸门。
    let s = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "th"
type = "drive"
action = "throttle"
group = "hold"
level = 0.4
[[nodes]]
id = "tv"
type = "drive"
action = "tvc"
group = "hold-tvc"
pitch = 0.0
yaw = 0.0
[[nodes]]
id = "rc"
type = "drive"
action = "rcs"
group = "hold-pitch_up"
axis = "pitch"
level = 1.0
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "th"
[[edges]]
from = "m1"
from_port = "flight"
to = "tv"
[[edges]]
from = "m1"
from_port = "flight"
to = "rc"
"#;
    let mut asm = launch_asm("hold");
    orbitx_vessel::rcs::add_default_rcs(&mut asm.vessels[0], 5.0, 10_000.0);
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!((asm.vessels[0].thrusters[0].level_cmd - 0.4).abs() < 1e-6);
    assert_eq!(wf.fires("tv"), 1);
    assert_eq!(wf.fires("rc"), 1);
}

#[test]
fn reject_separate_on_flight_both_kinds() {
    // 口域统一后唯一保留的飞控口拒绝臂：分离器仍限 sep 口（两 kind 同一臂）。
    for kind in ["target", "super"] {
        let s = format!(
            r#"
schema = 1
kind = "{kind}"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "d1"
type = "drive"
action = "separate"
point = "stage-sep"
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#
        );
        let err = from_toml_str(&s, None).unwrap_err();
        assert!(
            err.to_string().contains("飞控口不能挂分离器"),
            "kind={kind}：{err}"
        );
    }
}

#[test]
fn super_prefix_mode_drive_end_to_end() {
    // seed 链守护（任务二）：wf_super 前缀 = wf_target 快照原样复制，含 mode
    // 驱动——v13 前校验拒「Super 飞控口不能挂 TargetMode」，发射时 parse 失败。
    // 端到端：parse + try_new + 前缀段 tick（mode 驱动执行）+ 边界切换（C5 起
    // 走真实图执行流——hp 边界锚点切换，见 halt_multi_activation_refreshes_latch）。
    let s = HALT_SUPER_TWO.replace(
        "id = \"d1\"\ntype = \"drive\"\naction = \"throttle\"\ngroup = \"hold\"\nlevel = 1.0",
        "id = \"d1\"\ntype = \"drive\"\nmode = \"prograde_hold\"\nthrottle = 1.0",
    );
    let asm = launch_asm("hold");
    let ir = from_toml_str(&s, None).unwrap_or_else(|e| panic!("seed 前缀 mode 驱动应合法：{e}"));
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 任务一段：d1 mode 驱动执行（prograde_hold throttle 1.0 → 油门满）；hp
    // 边界锚点当拍切换（不锁存、不清零），m2 激活。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("hp"), 1, "前缀 halt 当拍边界切换");
    assert!(wf.halt_action().is_none(), "边界锚点不锁存");
    let cmd1 = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd1 > 0.9, "前缀 mode 驱动执行（当拍快照），实际 {cmd1}");
    assert_eq!(wf.main_state("m2"), Some(MainState::Active));
    // 任务二段：d2 直驱 + he（缺省全真）末段锁存 → 清零。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let act2 = wf.halt_action().expect("末段激活锁存");
    assert!(
        act2.shutdown_controls && act2.stop_stepping && act2.save_recorder,
        "末段取值：{act2:?}"
    );
    assert_eq!(wf.fires("he"), 1, "末段首次激活计数 1 次");
}

#[test]
fn guidance_conditions_unlimited_nested_chain_ok() {
    // 2026-11-15 去规则化：撤销 v13「飞控口引导条件 ≤1」静态校验——条件每拍
    // 只走一支（visit 按当拍真值选口），嵌套 else-if 分段引导同拍并发上界 1，
    // 运行时无互抢；分段发射程序（实编 wf_target 形态）曾被误拒，现应放行。
    let chain = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "c1"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "lt", value = 1.0 }]
[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
throttle = 1.0
azimuth = 0.0
elevation = 1.0
[[nodes]]
id = "c2"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "gte", value = 0.0 }]
[[nodes]]
id = "d2"
type = "drive"
mode = "vertical_hold"
throttle = 0.3
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "c1"
[[edges]]
from = "c1"
from_port = "true"
to = "d1"
[[edges]]
from = "c1"
from_port = "false"
to = "c2"
[[edges]]
from = "c2"
from_port = "true"
to = "d2"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(chain, None).unwrap_or_else(|e| panic!("嵌套分段引导链应放行：{e}"));
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 首拍：c1 真（time 0 < 1）→ d1 nose_to；c2 未被 visit（挂 c1 假分支）。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("d1"), 1, "前段引导发令");
    assert_eq!(wf.fires("d2"), 0, "后段未接管");
    // 30 拍（1.5 s > c1 阈值 1.0）：c1 转假 → c2 真 → d2 vertical_hold 接管，
    // d1 本拍不再 visit——互斥链每拍恰好一支引导发令。
    for _ in 0..29 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    }
    assert!(wf.fires("d2") >= 1, "后段引导接管");
    assert!(
        (wf.throttle_cmd() - 0.3).abs() < 1e-9,
        "后段模式生效，throttle_cmd={}",
        wf.throttle_cmd()
    );
    assert_eq!(
        wf.target_mode_sets_last_tick(),
        1,
        "互斥链每拍至多一个引导发令"
    );
}

#[test]
fn parallel_guidance_leaves_last_wins_with_warn() {
    // 并挂双引导条件（同拍都真）不拒：运行时 set_mode 互覆，同拍仅**遍历序
    // 最后者生效**（先 visit 叶当拍被覆盖，为死代码）；本拍第 2 次引导发令
    // 打 WARN（target_mode_sets==2，每拍至多一条）——去规则化后的排障
    // 可观察性（WORKFLOW.md 同拍混用写序注记）。
    let two_mode = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "c1"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "gt", value = 0.0 }]
[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
throttle = 1.0
azimuth = 0.0
elevation = 1.0
[[nodes]]
id = "c2"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "gt", value = 0.0 }]
[[nodes]]
id = "d2"
type = "drive"
mode = "vertical_hold"
throttle = 0.3
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "c1"
[[edges]]
from = "m1"
from_port = "flight"
to = "c2"
[[edges]]
from = "c1"
from_port = "true"
to = "d1"
[[edges]]
from = "c2"
from_port = "true"
to = "d2"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(two_mode, None).unwrap_or_else(|e| panic!("并挂双引导条件应放行：{e}"));
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 首拍 time=0 走 false（先例 condition_true_false_ports），次拍两条件同真：
    // children 边序 c1 先 c2 后 → d1 先 visit、d2 后 visit。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(
        wf.target_mode_sets_last_tick(),
        2,
        "同拍双引导发令计数（WARN 触发）"
    );
    assert_eq!(wf.fires("d1"), 1, "先 visit 叶发令（当拍被覆盖）");
    assert_eq!(wf.fires("d2"), 1, "后 visit 叶发令");
    assert!(
        (wf.throttle_cmd() - 0.3).abs() < 1e-9,
        "遍历序最后者（d2 vertical_hold 0.3）胜出，throttle_cmd={}",
        wf.throttle_cmd()
    );
}

#[test]
fn mode_condition_coexists_with_direct_drive() {
    // 直驱条件与引导条件共存合法（无额度概念）：mode 驱动执行、恒假直驱
    // 条件不发令（原 v13 测试 b 语义保留）。
    let mixed = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "c1"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "gt", value = 0.0 }]
[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0
[[nodes]]
id = "c2"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "gt", value = 1000000000.0 }]
[[nodes]]
id = "d2"
type = "drive"
action = "throttle"
group = "hold"
level = 0.4
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "c1"
[[edges]]
from = "m1"
from_port = "flight"
to = "c2"
[[edges]]
from = "c1"
from_port = "true"
to = "d1"
[[edges]]
from = "c2"
from_port = "true"
to = "d2"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(&mixed, None).unwrap_or_else(|e| panic!("mode+直驱条件应共存：{e}"));
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 首拍 time=0 走 false（先例 condition_true_false_ports），次拍累计后走 true。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("d1"), 1, "mode 条件真分支发令");
    assert_eq!(wf.fires("d2"), 0, "直驱条件恒假不发令");
    assert_eq!(wf.target_mode_sets_last_tick(), 1, "仅引导发令计数");
    let cmd = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd > 0.9, "mode 驱动执行不被恒假直驱分支覆盖，实际 {cmd}");
}

#[test]
fn target_throttle_level_range_still_enforced() {
    // 口域统一 ≠ 放弃数值校验：Target 图 throttle level 越界仍拒（节点循环
    // 内 kind 无关校验，守护「放开不等于不校验」）。
    let s = r#"
schema = 1
kind = "target"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "hold"
level = 1.5
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#;
    let err = from_toml_str(s, None).unwrap_err();
    assert!(err.to_string().contains("level"), "{err}");
}

#[test]
fn mode_drive_on_actuatorless_stage() {
    // 级口投影统一（v13）：flight 口两 kind 恒露出——seed 前缀 mode 驱动可能
    // 挂在无执行器级（纯分离/滑行级），投影不得因 kind 收窄，否则 seeded
    // wf_super 发射时误报「级 Coast 未露出 flight 口」。
    let coast = StageSpec {
        name: "Coast".into(),
        dry_mass: 5_000.0,
        thrusters: vec![],
        length: 10.0,
        radius: 1.5,
        ..Default::default()
    }
    .with_fuel(1_000.0);
    let earth_r = 6_371_000.0;
    let pos = Vec3::new(0.0, 0.0, earth_r + 20.0);
    let up = pos * (1.0 / pos.length());
    let ref_axis = Vec3::new(0.0, 1.0, 0.0);
    let bx = cross(up, ref_axis).unit();
    let bz = cross(bx, up).unit();
    let rot = Matrix3::new(bx.x, up.x, bz.x, bx.y, up.y, bz.y, bx.z, up.z, bz.z);
    let mut asm = Assembly::new(
        &[hold_spec("hold"), coast],
        StateVectors {
            pos,
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            r: rot,
            q: Quat::from_matrix(rot),
        },
    );
    asm.planet_radius = earth_r;
    let s = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "Coast"
[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#;
    // try_new 内部走 stage_ports_from_assembly 投影校验（ports=Some）。
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0)
        .unwrap_or_else(|e| panic!("无执行器级 mode 驱动应合法（flight 口恒露出）：{e}"));
    wf.ignite();
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("d1"), 1, "无执行器级 mode 驱动照常发令");
}

// ---- C5 DLC 叠加合成（WORKFLOW.md §8.1 / §9.1；P1）----

/// 基础图（super 口径：恰 1 末段停机 + 前缀停机 1 出边指向增量段入口；
/// `entry_link.halt` 所指）。Target 口径合成夹具见 [`TARGET_BASE_TOML`]。
const BASE_TOML: &str = r#"
schema = 1
kind = "super"
name = "base"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0

[[nodes]]
id = "hp"
type = "halt"

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"

[[edges]]
from = "m1"
from_port = "flight"
to = "hp"
"#;

/// 叠加文件（super 口径，引用头 + 增量段；不含基础图任何节点）。
const ADDON_TOML: &str = r#"
schema = 1
kind = "super"
name = "addon"
base = "base.toml"

[entry_link]
halt = "hp"
to = "m2"

[[nodes]]
id = "m2"
type = "main"
stage = "hold"

[[nodes]]
id = "d2"
type = "drive"
action = "throttle"
group = "hold"
level = 1.0

[[nodes]]
id = "he"
type = "halt"

[[edges]]
from = "m2"
from_port = "flight"
to = "d2"

[[edges]]
from = "m2"
from_port = "flight"
to = "he"
"#;

fn base_ir() -> GraphIr {
    from_toml_str(BASE_TOML, None).unwrap()
}

fn addon_ir() -> GraphIr {
    // 叠加文件含 base/entry_link 键，from_toml_str 直解析即拒（防护）——
    // compose 测试用裸解析构造（合法消费路径 = load_composed 内部裸解析）。
    toml::from_str::<GraphIr>(ADDON_TOML).unwrap()
}

/// 裸解析叠加 TOML（compose 测试专用，同 addon_ir 注记）。
fn raw_addon(toml_text: &str) -> GraphIr {
    toml::from_str::<GraphIr>(toml_text).unwrap()
}

#[test]
fn compose_merges_and_expands_entry_link() {
    let composed = compose(base_ir(), addon_ir(), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .expect("合成");
    // 产出 kind 沿用两层共同控制模式（v20：kind 由组别级别决定，层只分
    // base/addon），base/entry_link 剥离。
    assert_eq!(composed.kind, WorkFlowKind::Super);
    assert!(composed.base.is_none());
    assert!(composed.entry_link.is_none());
    assert_eq!(composed.nodes.len(), 7, "基础 4 + 增量 3");
    // entry_link 展开为真实边界边（from_port = "out"）。
    assert!(composed.edges.iter().any(|e| {
        e.from == "hp" && e.to == "m2" && e.from_port == "out"
    }));
    // 基础与增量边均在（基础边不丢、增量边不丢）。
    assert!(composed.edges.iter().any(|e| e.from == "m1" && e.to == "d1"));
    assert!(composed.edges.iter().any(|e| e.from == "m2" && e.to == "he"));
    // 合成图通过整体校验（super 口径：end=he 唯一、prefix=hp 出边 1）。
    validate(&composed, None).expect("合成图整体校验");
}

#[test]
fn compose_rejects_kind_mismatch_between_layers() {
    // 两层控制模式不同 → 拒（kind 由组别级别决定，层只分 base/addon）。
    let target_addon = ADDON_TOML.replace("kind = \"super\"", "kind = \"target\"");
    let err = compose(base_ir(), raw_addon(&target_addon), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("控制模式须一致"), "{err}");
    // 反向（target 基础层 + super 叠加层）同样拒（跨类型拼接）。
    let target_base = BASE_TOML.replace("kind = \"super\"", "kind = \"target\"");
    let err2 = compose(raw_addon(&target_base), addon_ir(), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err2.to_string().contains("控制模式须一致"), "{err2}");
}

#[test]
fn compose_rejects_chain_stacking() {
    // 基础层自身已是叠加形态（带 base 键）→ 拒（链式叠加不支持）。
    let err = compose(addon_ir(), addon_ir(), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("链式叠加不支持"), "{err}");
}

#[test]
fn compose_rejects_multi_halt_base() {
    // 基础图多 halt → 拒（多余 Halt = 真停机残留提前终局 + from 引用歧义）。
    let mut base = base_ir();
    base.nodes.push(GraphNode {
        id: "hx".into(),
        body: NodeBody::Halt {
            shutdown_controls: true,
            stop_stepping: true,
            save_recorder: true,
            title: None,
        },
        x: 0.0,
        y: 0.0,
    });
    base.edges.push(GraphEdge {
        from: "m1".into(),
        to: "hx".into(),
        from_port: "flight".into(),
    });
    let err = compose(base, addon_ir(), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("恰好 1 个停机节点"), "{err}");
}

#[test]
fn compose_rejects_entry_link_type_mismatch() {
    // from 非 halt（是 main）→ 拒。
    let err = compose(base_ir(), addon_ir(), &EntryLink {
        halt: "m1".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("须为停机节点"), "{err}");
    // to 非 main（是 drive）→ 拒。
    let err2 = compose(base_ir(), addon_ir(), &EntryLink {
        halt: "hp".into(),
        to: "d2".into(),
    })
    .unwrap_err();
    assert!(err2.to_string().contains("须为主节点"), "{err2}");
    // from 不存在 → 拒。
    let err3 = compose(base_ir(), addon_ir(), &EntryLink {
        halt: "nope".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err3.to_string().contains("不在基础图中"), "{err3}");
    // to 不存在 → 拒。
    let err4 = compose(base_ir(), addon_ir(), &EntryLink {
        halt: "hp".into(),
        to: "nope".into(),
    })
    .unwrap_err();
    assert!(err4.to_string().contains("不在叠加文件中"), "{err4}");
}

#[test]
fn compose_rejects_id_collision_and_cross_file_edge() {
    // 节点 id 跨文件冲突 → 拒。
    let addon_dup = ADDON_TOML.replace("id = \"m2\"\ntype = \"main\"\nstage = \"hold\"", "id = \"m1\"\ntype = \"main\"\nstage = \"hold\"");
    let addon_dup = addon_dup.replace("from = \"m2\"", "from = \"m1\"").replace("to = \"m2\"", "to = \"m1\"");
    let err = compose(base_ir(), raw_addon(&addon_dup), &EntryLink {
        halt: "hp".into(),
        to: "m1".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("与基础图冲突"), "{err}");

    // 叠加段边引用基础图节点（d2 → m1）→ 拒（跨文件边仅 entry_link 合成产生）。
    let cross = ADDON_TOML.replace(
        "[[edges]]\nfrom = \"m2\"\nfrom_port = \"flight\"\nto = \"he\"",
        "[[edges]]\nfrom = \"m2\"\nfrom_port = \"flight\"\nto = \"he\"\n[[edges]]\nfrom = \"d2\"\nto = \"m1\"",
    );
    let err2 = compose(base_ir(), raw_addon(&cross), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err2.to_string().contains("引用了基础图节点"), "{err2}");
}

#[test]
fn compose_rejects_addon_ignite() {
    // 叠加段含点火节点 → 拒（点火由基础图提供，合成图 ignite 唯一性）。
    let addon_ignite = ADDON_TOML.replace(
        "[[nodes]]\nid = \"m2\"",
        "[[nodes]]\nid = \"ig2\"\ntype = \"ignite\"\n\n[[nodes]]\nid = \"m2\"",
    );
    let err = compose(base_ir(), raw_addon(&addon_ignite), &EntryLink {
        halt: "hp".into(),
        to: "m2".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("点火"), "{err}");
    assert!(err.to_string().contains("ig2"), "{err}");
}

#[test]
fn from_toml_str_rejects_addon_keys() {
    // 直解析读到 base/entry_link → 拒（叠加文件须经 load_composed）。
    let err = from_toml_str(ADDON_TOML, None).unwrap_err();
    assert!(err.to_string().contains("load_composed"), "{err}");
}

// —— Target 合成态（WORKFLOW.md §5.5 合成图口径，2026-12-01 校验层缺口修复）——
//
// 漏测实锤：C5 合成夹具 BASE_TOML / ADDON_TOML 全部 kind = "super"，
// target+target 合成路径零覆盖——v6 重配平后初中/高中 workflow_level = "basic"
// （全部 Target），任务二叠加 = Target+Target 合成，曾被「Target 图停机出边须
// 为 0」100% 拒载（校验层缺口，非 compose 设计错：entry_link 语义 = 前缀停机
// 1 出边指向增量段入口，与单文件 Target「Halt = 末端」护栏是两期产物）。

/// Target 基础图（单文件口径合法：halt 出边 0 = 唯一末段；`entry_link.halt` 所指）。
const TARGET_BASE_TOML: &str = r#"
schema = 1
kind = "target"
name = "target_base"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0

[[nodes]]
id = "hp"
type = "halt"

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"

[[edges]]
from = "m1"
from_port = "flight"
to = "hp"
"#;

/// Target 叠加文件（引用头 + 增量段；不含基础图任何节点）。
const TARGET_ADDON_TOML: &str = r#"
schema = 1
kind = "target"
name = "target_addon"
base = "target_base.toml"

[entry_link]
halt = "hp"
to = "m2"

[[nodes]]
id = "m2"
type = "main"
stage = "hold"

[[nodes]]
id = "d2"
type = "drive"
action = "throttle"
group = "hold"
level = 1.0

[[nodes]]
id = "he"
type = "halt"

[[edges]]
from = "m2"
from_port = "flight"
to = "d2"

[[edges]]
from = "m2"
from_port = "flight"
to = "he"
"#;

/// Target 单文件整图（halt 出边 1 = 单文件护栏违例样本）。
const TARGET_SINGLE_HALT_OUT_TOML: &str = r#"
schema = 1
kind = "target"
name = "target_guard"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d1"
type = "drive"
mode = "vertical_hold"
throttle = 1.0

[[nodes]]
id = "m2"
type = "main"
stage = "hold"

[[nodes]]
id = "hp"
type = "halt"

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"

[[edges]]
from = "m1"
from_port = "flight"
to = "hp"

[[edges]]
from = "hp"
from_port = "out"
to = "m2"
"#;

#[test]
fn composed_target_addon_loads_end_to_end() {
    // T2（核心新增，修复前必红 = 回归证明）：target+target 合成端到端。
    // 修复前 load_composed 合成后整体校验走单文件 Target 口径（全部 halt
    // 出边 = 0），基础 halt 被 entry_link 展开出边 1 即拒——初中/高中任务二
    // 100% 拒载的直接根因。
    let dir = temp_dir_unique("target_compose_ok");
    std::fs::write(dir.join("target_base.toml"), TARGET_BASE_TOML).unwrap();
    std::fs::write(dir.join("target_addon.toml"), TARGET_ADDON_TOML).unwrap();

    // 基础文件按单文件口径独立合法（halt 出边 0）。
    let base = load_composed(&dir.join("target_base.toml"), None).expect("target 基础文件直载");
    assert_eq!(base.kind, WorkFlowKind::Target);

    // 叠加合成：kind 沿用 Target；entry_link 展开为 hp→m2 真实边界边；
    // hp 出边 1（前缀）、he 出边 0（末段）。
    let composed = load_composed(&dir.join("target_addon.toml"), None).expect("target 合成加载");
    assert_eq!(composed.kind, WorkFlowKind::Target);
    assert!(composed.base.is_none() && composed.entry_link.is_none());
    assert_eq!(composed.nodes.len(), 7, "基础 4 + 增量 3");
    assert!(
        composed
            .edges
            .iter()
            .any(|e| e.from == "hp" && e.to == "m2" && e.from_port == "out"),
        "entry_link 展开为 hp→m2 边界边"
    );
    let hp_out = composed
        .edges
        .iter()
        .filter(|e| e.from == "hp" && e.from_port == "out")
        .count();
    assert_eq!(hp_out, 1, "前缀停机恰 1 出边");
    assert!(!composed.edges.iter().any(|e| e.from == "he"), "末段停机出边 0");

    // 会话构建口径对拍（runtime / wf_probe 同链）：try_new 重验按合成口径，
    // Target 合成图不再被单文件护栏误拒。
    let asm = launch_asm("hold");
    GraphWorkFlow::try_new(composed, &asm, 0.0).expect("合成图会话构建（runtime 重验口径）");

    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn target_single_file_halt_out_edge_still_rejected() {
    // T5 护栏回归：单文件 Target 整图 halt 出边 1 → 单文件口径仍拒（终局
    // 护栏不变，防 post-goal 续行改变竞赛停机语义；合成态放开不外溢单文件）。
    let err = from_toml_str(TARGET_SINGLE_HALT_OUT_TOML, None).unwrap_err();
    assert!(err.to_string().contains("出边数须为 0"), "{err}");
}

#[test]
fn composed_base_file_keeps_single_file_strict() {
    // T6：load_composed 的基础文件在合成前按单文件口径单独校验——Target 基础
    // 文件 halt 出边 1 仍拒（合成口径不回灌基础层）。
    let dir = temp_dir_unique("target_base_strict");
    let bad_base = TARGET_BASE_TOML.replace(
        "[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"hp\"",
        "[[nodes]]\nid = \"m2\"\ntype = \"main\"\nstage = \"hold\"\n\n[[edges]]\nfrom = \"m1\"\nfrom_port = \"flight\"\nto = \"hp\"\n\n[[edges]]\nfrom = \"hp\"\nfrom_port = \"out\"\nto = \"m2\"",
    );
    std::fs::write(dir.join("target_base.toml"), bad_base).unwrap();
    std::fs::write(dir.join("target_addon.toml"), TARGET_ADDON_TOML).unwrap();
    let err = load_composed(&dir.join("target_addon.toml"), None).unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("基础文件") && msg.contains("校验失败"), "{msg}");
    assert!(msg.contains("出边数须为 0"), "{msg}");
    std::fs::remove_dir_all(&dir).ok();
}

fn target_base_ir() -> GraphIr {
    from_toml_str(TARGET_BASE_TOML, None).unwrap()
}

#[test]
fn composed_target_prefix_halt_must_point_to_main() {
    // T3：target 合成图前缀停机出边须指向主节点——两层防线各自把关：
    // ① compose 层：entry_link.to 非 Main（drive）→ 拒；
    // ② validate_composed 层：手工构造合成图绕过 compose（前缀 halt 出边指向
    //    drive）→ 拒（合成口径与 super 同款规则）。
    let err = compose(target_base_ir(), raw_addon(TARGET_ADDON_TOML), &EntryLink {
        halt: "hp".into(),
        to: "d2".into(),
    })
    .unwrap_err();
    assert!(err.to_string().contains("须为主节点"), "{err}");

    let composed_toml = r#"
schema = 1
kind = "target"
name = "target_bad_prefix"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "hp"
type = "halt"

[[nodes]]
id = "m2"
type = "main"
stage = "hold"

[[nodes]]
id = "d2"
type = "drive"
action = "throttle"
group = "hold"
level = 1.0

[[nodes]]
id = "he"
type = "halt"

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "hp"

[[edges]]
from = "hp"
from_port = "out"
to = "d2"

[[edges]]
from = "m2"
from_port = "flight"
to = "d2"

[[edges]]
from = "m2"
from_port = "flight"
to = "he"
"#;
    // 裸解析构造（无 base/entry_link 键；单文件口径会以「出边数须为 0」拒——
    // 此处强制合成口径，验证「须指向主节点」分支）。
    let composed: GraphIr = toml::from_str(composed_toml).unwrap();
    let err2 = validate_composed(&composed, None).unwrap_err();
    assert!(err2.to_string().contains("须指向主节点"), "{err2}");
}

#[test]
fn composed_target_double_end_halt_rejected() {
    // T4：target 合成图双末段停机拒（合成口径与 super 同规则：恰 1 末段）。
    let dir = temp_dir_unique("target_double_end");
    std::fs::write(dir.join("target_base.toml"), TARGET_BASE_TOML).unwrap();
    let addon2 = TARGET_ADDON_TOML.replace(
        "[[nodes]]\nid = \"he\"\ntype = \"halt\"\n",
        "[[nodes]]\nid = \"he1\"\ntype = \"halt\"\n\n[[nodes]]\nid = \"he2\"\ntype = \"halt\"\n",
    );
    let addon2 = addon2.replace(
        "[[edges]]\nfrom = \"m2\"\nfrom_port = \"flight\"\nto = \"he\"",
        "[[edges]]\nfrom = \"m2\"\nfrom_port = \"flight\"\nto = \"he1\"\n\n[[edges]]\nfrom = \"m2\"\nfrom_port = \"flight\"\nto = \"he2\"",
    );
    std::fs::write(dir.join("target_addon.toml"), addon2).unwrap();
    let err = load_composed(&dir.join("target_addon.toml"), None).unwrap_err();
    assert!(err.to_string().contains("恰好一个末段停机"), "{err}");
    std::fs::remove_dir_all(&dir).ok();
}

fn temp_dir_unique(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "orbitx_c5_test_{}_{}_{}",
        tag,
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn load_composed_single_file_and_addon() {
    let dir = temp_dir_unique("compose_ok");
    std::fs::write(dir.join("base.toml"), BASE_TOML).unwrap();
    std::fs::write(dir.join("addon.toml"), ADDON_TOML).unwrap();

    // 单文件无 base → 直载（等价 from_toml_str 语义）。
    let direct = load_composed(&dir.join("base.toml"), None).expect("单文件直载");
    assert_eq!(direct.kind, WorkFlowKind::Super);

    // 叠加文件 → 同目录拼接合成。
    let composed = load_composed(&dir.join("addon.toml"), None).expect("合成加载");
    assert_eq!(composed.kind, WorkFlowKind::Super);
    assert!(composed.base.is_none());
    assert_eq!(composed.nodes.len(), 7);
    assert!(composed.edges.iter().any(|e| e.from == "hp" && e.to == "m2"));

    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn load_composed_error_paths_carry_file_names() {
    let dir = temp_dir_unique("compose_err");
    // 基础文件缺失 → 错误带两文件名。
    std::fs::write(dir.join("orphan.toml"), ADDON_TOML).unwrap();
    let err = load_composed(&dir.join("orphan.toml"), None).unwrap_err();
    assert!(
        err.to_string().contains("orphan.toml") && err.to_string().contains("base.toml"),
        "{err}"
    );

    // 有 base 缺 entry_link → 拒。
    let no_link = ADDON_TOML.replace("[entry_link]\nhalt = \"hp\"\nto = \"m2\"\n\n", "");
    std::fs::write(dir.join("base.toml"), BASE_TOML).unwrap();
    std::fs::write(dir.join("nolink.toml"), &no_link).unwrap();
    let err2 = load_composed(&dir.join("nolink.toml"), None).unwrap_err();
    assert!(err2.to_string().contains("缺 entry_link"), "{err2}");

    // 基础文件自身非法（schema ≠ 1）→ 错误定位到基础文件。
    let bad_base = BASE_TOML.replace("schema = 1", "schema = 2");
    std::fs::write(dir.join("badbase.toml"), &bad_base).unwrap();
    std::fs::write(dir.join("withbad.toml"), ADDON_TOML.replace("base = \"base.toml\"", "base = \"badbase.toml\"")).unwrap();
    let err3 = load_composed(&dir.join("withbad.toml"), None).unwrap_err();
    assert!(err3.to_string().contains("badbase.toml"), "{err3}");

    // base 引用路径逃逸（../ 形态）→ 拒（加固①：base 须为同目录裸文件名，
    // 防 Path::join 对相对/绝对路径逃出叠加文件所在目录）。
    std::fs::write(
        dir.join("escape.toml"),
        ADDON_TOML.replace("base = \"base.toml\"", "base = \"../escape.toml\""),
    )
    .unwrap();
    let err4 = load_composed(&dir.join("escape.toml"), None).unwrap_err();
    assert!(err4.to_string().contains("同目录文件名"), "{err4}");

    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn composed_boundary_switch_end_to_end() {
    // C5 端到端：引导段执行 → 边界锚点切换（零停机动作）→ 增量段直驱接管
    // → 末段仅停控制。三开关忽略断言：hp 三参数缺省全真（前缀参数行禁编辑），
    // 切换不锁存（halt_action None）= 未消费 → 未停步进 / 未存匣 / 不发 Halted。
    let composed = {
        let dir = temp_dir_unique("e2e");
        std::fs::write(dir.join("base.toml"), BASE_TOML).unwrap();
        std::fs::write(dir.join("addon.toml"), ADDON_TOML).unwrap();
        load_composed(&dir.join("addon.toml"), None).expect("合成")
    };
    let asm = launch_asm("hold");
    let mut wf = GraphWorkFlow::try_new(composed, &asm, 0.0).expect("try_new");
    assert!(wf.halt_action().is_none(), "未点火无锁存");
    wf.ignite();
    assert_eq!(wf.main_state("m1"), Some(MainState::Active));

    let mut asm = asm;
    // 首拍：m1 子树执行——d1 mode 驱动先 visit（快照口径，当拍仍发令），
    // hp 边界锚点后 visit：fires=1、不锁存、m1 失效、m2 激活。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("hp"), 1, "边界锚点激活计数");
    assert!(wf.halt_action().is_none(), "边界锚点零停机动作（三开关不消费）");
    assert_eq!(wf.fires("d1"), 1, "一拍延迟口径：当拍前缀叶执行完");
    assert_eq!(wf.fires("d2"), 0);
    assert_eq!(wf.main_state("m1"), Some(MainState::Invalid), "前缀失效");
    assert_eq!(wf.main_state("m2"), Some(MainState::Active), "增量段入口激活");
    let cmd1 = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd1 > 0.9, "切换当拍不清零（滑行保持最后值），实际 {cmd1}");

    // 次拍：active 快照仅 m2——d2 直驱发令 + he 末段锁存全真 → tick 尾清零。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("d1"), 1, "前缀已失效不再发令");
    assert_eq!(wf.fires("d2"), 1, "增量段直驱接管");
    assert_eq!(wf.fires("hp"), 1, "边界锚点幂等不重复计数");
    assert_eq!(wf.fires("he"), 1, "末段停机首次激活");
    let act = wf.halt_action().expect("末段真停机锁存");
    assert!(act.shutdown_controls && act.stop_stepping && act.save_recorder);
    let cmd2 = asm.vessels[0].thrusters[0].level_cmd;
    assert!(cmd2 < 1e-9, "末段 shutdown_controls 清零生效，实际 {cmd2}");
}

#[test]
fn composed_reset_reruns_full_flow() {
    // 合成图 reset 接线：复位后重新点火全流程可重跑（边界锚点 / 末段锁存
    // 无旧状态泄漏）。
    let dir = temp_dir_unique("reset");
    std::fs::write(dir.join("base.toml"), BASE_TOML).unwrap();
    std::fs::write(dir.join("addon.toml"), ADDON_TOML).unwrap();
    let composed = load_composed(&dir.join("addon.toml"), None).unwrap();
    std::fs::remove_dir_all(&dir).ok();
    let asm = launch_asm("hold");
    let mut wf = GraphWorkFlow::try_new(composed, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(wf.halt_action().is_some());
    wf.reset_state();
    assert!(wf.halt_action().is_none());
    assert_eq!(wf.fires("hp"), 0);
    assert_eq!(wf.fires("he"), 0);
    assert_eq!(wf.main_state("m1"), Some(MainState::Idle));
    wf.ignite();
    assert_eq!(wf.main_state("m1"), Some(MainState::Active));
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("hp"), 1, "重跑再次边界切换");
}

// —— HUD 油门回显口径（2026-11-21）：`throttle_cmd()` = 最近一次下发的指令 ——
//
// 真机缺陷回归：直驱节点只写执行器（`base.set_group_throttle`）、从不碰 `self.target`，
// 旧实现 `throttle_cmd()` 只读 target → 竞赛 super 组别（只许 action="throttle"）恒报 0，
// HUD 节流阀手柄停在 0% 而引擎实际满推。

/// Super 图单级油门直驱模板（level 由调用方替换）。
const DRIVE_THROTTLE_SUPER: &str = r#"
schema = 1
kind = "super"
name = "drive_throttle"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "hold"
level = 0.4

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#;

#[test]
fn drive_throttle_reports_last_throttle() {
    // 本 bug 直接回归：直驱油门必须进 HUD 回显，而不是恒 0。
    let asm = launch_asm("hold");
    let ir = from_toml_str(DRIVE_THROTTLE_SUPER, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    assert_eq!(wf.throttle_cmd(), 0.0, "点火前无指令");
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(
        (wf.throttle_cmd() - 0.4).abs() < 1e-9,
        "直驱 throttle=0.4 应上行报 0.4，实得 {}",
        wf.throttle_cmd()
    );
    // 与真实执行器写入一致（单一真相源对拍）。
    assert!((asm.vessels[0].thrusters[0].level_cmd - 0.4).abs() < 1e-6);
}

#[test]
fn drive_throttle_latches_after_condition_false() {
    // 锁存语义：条件转假后直驱不再发令，但执行器写入持续生效（无自动衰减）
    // → 回显必须保持最后值，不得归零（否则 HUD 在引擎仍推时报 0）。
    let s = r#"
schema = 1
kind = "super"
name = "latched"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "c1"
type = "condition"
combine = "and"
terms = [{ kind = "time", op = "lt", value = 0.2 }]

[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "hold"
level = 0.4

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "c1"

[[edges]]
from = "c1"
from_port = "true"
to = "d1"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 首拍 time 0 < 0.2 真 → 发令 0.4。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!((wf.throttle_cmd() - 0.4).abs() < 1e-9);
    // 累计过 0.2s 后条件转假：不再发令，但回显保持。
    for _ in 0..5 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    }
    assert!(
        (wf.throttle_cmd() - 0.4).abs() < 1e-9,
        "条件转假后应锁存最后指令 0.4，实得 {}",
        wf.throttle_cmd()
    );
}

#[test]
fn shutdown_zeroes_last_throttle() {
    // 真停机（shutdown_controls 缺省 true）后 HUD 不得再报推力。
    let asm = launch_asm("hold");
    let ir = from_toml_str(HALT_TARGET, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(wf.halt_action().is_some(), "同拍激活停机");
    assert_eq!(wf.throttle_cmd(), 0.0, "停机清零后回显应为 0");
}

#[test]
fn halt_without_shutdown_controls_keeps_last_throttle() {
    // 反向边界：shutdown_controls=false（控制没关、引擎仍推）→ 回显必须保持。
    // 勿"顺手"把清零提到 halt_latch.is_some()，那样会在引擎仍推时报 0。
    let s = HALT_TARGET.replace(
        "type = \"halt\"",
        "type = \"halt\"\nshutdown_controls = false",
    );
    let asm = launch_asm("hold");
    let ir = from_toml_str(&s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    let act = wf.halt_action().expect("锁存");
    assert!(!act.shutdown_controls);
    assert!(
        wf.throttle_cmd() > 0.9,
        "未关控制应保持满推回显，实得 {}",
        wf.throttle_cmd()
    );
}

#[test]
fn separate_zeroes_last_throttle() {
    // 分离后焦点船换了：旧锁存值属于已抛掉的舱段 → 归零。
    let s = r#"
schema = 1
kind = "super"
name = "sep_zero"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "Core"

[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "Core"
level = 1.0

[[nodes]]
id = "sep"
type = "drive"
action = "separate"
point = "stage-sep"

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d1"

[[edges]]
from = "m1"
from_port = "sep"
to = "sep"
"#;
    let asm = two_stage();
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 口遍历序 flight（写 1.0）→ sep（清零）：同拍终值应为 0。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert_eq!(wf.fires("sep"), 1, "分离器一次有效");
    assert_eq!(wf.throttle_cmd(), 0.0, "分离后回显归零");
}

#[test]
fn target_mode_and_drive_last_write_wins() {
    // 同拍引导 + 直驱：回显按执行序最后写入者胜（= 真实执行器写入序）。
    // 边序 d_mode 先 d_thr 后 → 直驱值胜出。
    let s = r#"
schema = 1
kind = "target"
name = "last_wins"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m1"
type = "main"
stage = "hold"

[[nodes]]
id = "d_mode"
type = "drive"
mode = "vertical_hold"
throttle = 0.2

[[nodes]]
id = "d_thr"
type = "drive"
action = "throttle"
group = "hold"
level = 0.7

[[edges]]
from = "ign0"
to = "m1"

[[edges]]
from = "m1"
from_port = "flight"
to = "d_mode"

[[edges]]
from = "m1"
from_port = "flight"
to = "d_thr"
"#;
    let asm = launch_asm("hold");
    let ir = from_toml_str(s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!(
        (wf.throttle_cmd() - 0.7).abs() < 1e-9,
        "遍历序最后者（直驱 0.7）胜出，实得 {}",
        wf.throttle_cmd()
    );
}

#[test]
fn reset_zeroes_last_throttle() {
    let asm = launch_asm("hold");
    let ir = from_toml_str(DRIVE_THROTTLE_SUPER, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 0.05);
    assert!((wf.throttle_cmd() - 0.4).abs() < 1e-9);
    wf.reset_state();
    assert_eq!(wf.throttle_cmd(), 0.0, "reset 后新会话从零开始");
}

// ===== 编排驱动器「目标值 / 增量值」写入模式（WORKFLOW.md §5.7，设计文档 §10）=====

use orbitx_vessel::attitude::nose_dir_from_az_el;

/// 单主节点骨架：delay(count=N, interval_s=0) → 一个增量驱动叶（`<delta_block>`
/// 须含 `[[nodes]]` 头且 id = "d1"）。
fn single_delay_delta_graph(delta_block: &str, count: u32) -> String {
    format!(
        r#"
schema = 1
kind = "target"
name = "delta-seg"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "dly"
type = "delay"
count = {count}
interval_s = 0.0
{delta_block}
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "dly"
[[edges]]
from = "dly"
to = "d1"
"#
    )
}

/// 两段式骨架：前段（Core）绝对引导 `d0` + activate 交棒 → 后段（Upper）
/// delay(count=N, interval_s=0) → 增量驱动叶 `d1`（教学增量律形态，§10.5）。
fn two_stage_delta_graph(abs_block: &str, delta_block: &str, count: u32) -> String {
    format!(
        r#"
schema = 1
kind = "super"
name = "delta-seg"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "Core"
{abs_block}
[[nodes]]
id = "a1"
type = "activate"
invalidate_current = true
[[nodes]]
id = "m2"
type = "main"
stage = "Upper"
[[nodes]]
id = "dly"
type = "delay"
count = {count}
interval_s = 0.0
{delta_block}
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d0"
[[edges]]
from = "m1"
from_port = "sep"
to = "a1"
[[edges]]
from = "a1"
from_port = "next"
to = "m2"
[[edges]]
from = "m2"
from_port = "flight"
to = "dly"
[[edges]]
from = "dly"
to = "d1"
"#
    )
}

fn nose_is(nose: Option<[f64; 3]>, expect: Vec3) -> bool {
    let Some(n) = nose else {
        return false;
    };
    (n[0] - expect.x).abs() < 1e-12 && (n[1] - expect.y).abs() < 1e-12 && (n[2] - expect.z).abs() < 1e-12
}

#[test]
fn drive_write_missing_field_defaults_target() {
    // 旧 wf 零迁移（§10.4）：无 write 字段 → serde 解析 None（= target 语义），
    // 且激活写入为绝对目标值——延时循环三次激活幂等（不累加）。
    let s = single_delay_delta_graph(
        r#"[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = 0.3
throttle = 0.4"#,
        3,
    );
    let ir = from_toml_str(&s, None).unwrap();
    let NodeBody::Drive { spec } = &ir.nodes[3].body else {
        panic!("第 4 个节点应为 drive");
    };
    let DriveSpec::Target(TargetModeDesc::NoseTo { write, .. }) = spec else {
        panic!("应为 nose_to 引导，实得 {spec:?}");
    };
    assert_eq!(*write, None, "缺 write 字段须解析为 None（= target）");

    let asm = launch_asm("hold");
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    for _ in 0..3 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    }
    assert_eq!(wf.fires("d1"), 3);
    let radial = asm.vessels[0].state.pos;
    let expect = nose_dir_from_az_el(radial, 0.0, 0.3);
    assert!(
        nose_is(wf.nose_target(), expect),
        "绝对模式三次激活后仰角应仍为 0.3（不累加）"
    );
    assert!((wf.throttle_cmd() - 0.4).abs() < 1e-9);
}

#[test]
fn nose_to_delta_accumulates_per_delay_fire() {
    // 增量循环端到端（§10.5 爬升律）：默认竖直基准（异型模式回退 0）起，
    // 仰角每次激活 +0.2；azimuth 增量 0 = 纯俯仰（方位不变）；throttle 恒绝对。
    let s = single_delay_delta_graph(
        r#"[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = 0.2
throttle = 0.6
write = "delta""#,
        3,
    );
    let asm = launch_asm("hold");
    let ir = from_toml_str(&s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    let radial = asm.vessels[0].state.pos;
    for k in 1..=3u32 {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
        let expect = nose_dir_from_az_el(radial, 0.0, 0.2 * k as f64);
        assert!(
            nose_is(wf.nose_target(), expect),
            "第 {k} 次激活后仰角应累加至 {:.2}",
            0.2 * k as f64
        );
    }
    assert!((wf.throttle_cmd() - 0.6).abs() < 1e-9, "增量主标量集不含 throttle");
}

#[test]
fn throttle_delta_accumulates_per_delay_activation() {
    // §10.5 油门阶梯端到端：前段绝对目标 1.0 → activate 交棒 → 延时循环
    // 增量 −0.15：每次激活累加一次 Δ（0.85 → 0.70 → 0.55），次数耗尽即止。
    let s = two_stage_delta_graph(
        r#"[[nodes]]
id = "d0"
type = "drive"
mode = "vertical_hold"
throttle = 1.0"#,
        r#"[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "Core"
level = -0.15
write = "delta""#,
        3,
    );
    let asm = two_stage();
    let ir = from_toml_str(&s, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    // 拍 1：前段绝对目标写入 + 激活交棒。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    assert_eq!(wf.main_state("m1"), Some(MainState::Invalid));
    assert_eq!(wf.main_state("m2"), Some(MainState::Active));
    assert!((wf.throttle_cmd() - 1.0).abs() < 1e-9);
    // 拍 2–4：延时循环三次激活，每次累加一次 Δ。
    for (i, expect) in [0.85, 0.70, 0.55].into_iter().enumerate() {
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
        assert_eq!(wf.fires("d1"), (i + 1) as u32);
        assert!(
            (wf.throttle_cmd() - expect).abs() < 1e-9,
            "第 {} 次激活后应累加至 {expect}，实得 {}",
            i + 1,
            wf.throttle_cmd()
        );
    }
    // 次数耗尽：不再激活，锁存保持。
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    assert_eq!(wf.fires("d1"), 3);
    assert!((wf.throttle_cmd() - 0.55).abs() < 1e-9);
}

#[test]
fn delta_write_clamps_pitch_elevation_throttle_endpoints() {
    const HALF_PI: f64 = std::f64::consts::FRAC_PI_2;

    // pitch_to：0 基准 ± 2 rad → 钳 ±90°（yaw 恒绝对）。
    for (delta, expect) in [(2.0, HALF_PI), (-2.0, -HALF_PI)] {
        let s = single_delay_delta_graph(
            &format!(
                r#"[[nodes]]
id = "d1"
type = "drive"
mode = "pitch_to"
pitch = {delta}
yaw = -0.1
throttle = 0.5
write = "delta""#
            ),
            1,
        );
        let asm = launch_asm("hold");
        let ir = from_toml_str(&s, None).unwrap();
        let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
        wf.ignite();
        let mut asm = asm;
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
        let Some((p, y, r)) = wf.attitude_targets_opt() else {
            panic!("pitch_to 增量激活后 attitude_targets 应有值");
        };
        assert!(
            (p - expect).abs() < 1e-12 && (y + 0.1).abs() < 1e-12 && r == 0.0,
            "pitch 增量 {delta} 应钳至 {expect}，实得 ({p},{y},{r})"
        );
    }

    // nose_to：0 基准 ± 10 rad → 钳 ±90°（天顶 / 天底；方位增量 0）。
    for (delta, expect) in [(10.0, HALF_PI), (-10.0, -HALF_PI)] {
        let s = single_delay_delta_graph(
            &format!(
                r#"[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = {delta}
throttle = 0.5
write = "delta""#
            ),
            1,
        );
        let asm = launch_asm("hold");
        let ir = from_toml_str(&s, None).unwrap();
        let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
        wf.ignite();
        let mut asm = asm;
        wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
        let radial = asm.vessels[0].state.pos;
        let expect_dir = nose_dir_from_az_el(radial, 0.0, expect);
        assert!(
            nose_is(wf.nose_target(), expect_dir),
            "elevation 增量 {delta} 应钳至 {expect} rad"
        );
    }

    // throttle：+0.7 × 2 次激活 → 钳 1.0；−0.6 → 钳 0.0。
    for (delta, expect) in [(0.7, 1.0), (-0.6, 0.0)] {
        let s = single_delay_delta_graph(
            &format!(
                r#"[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "hold"
level = {delta}
write = "delta""#
            ),
            2,
        );
        let asm = launch_asm("hold");
        let ir = from_toml_str(&s, None).unwrap();
        let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
        wf.ignite();
        let mut asm = asm;
        for _ in 0..2 {
            wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
        }
        assert!(
            (wf.throttle_cmd() - expect).abs() < 1e-9,
            "throttle 增量 {delta} × 2 次激活应钳至 {expect}，实得 {}",
            wf.throttle_cmd()
        );
    }
}

#[test]
fn validate_throttle_delta_level_passes_negative_and_over_unit() {
    let mk = |level: &str, write: &str| {
        format!(
            r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "d1"
type = "drive"
action = "throttle"
group = "hold"
level = {level}
{write}
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
"#
        )
    };
    // write=delta：level 为增量量（可负 / 可越 [0,1]）——validate 放行。
    assert!(from_toml_str(&mk("-0.15", "write = \"delta\""), None).is_ok());
    assert!(from_toml_str(&mk("1.5", "write = \"delta\""), None).is_ok());
    // target（缺省 = None）：保持绝对值口径 [0,1]。
    let err = from_toml_str(&mk("-0.15", ""), None).unwrap_err();
    assert!(err.to_string().contains("[0,1]"), "{err}");
    // 显式 write="target" 同绝对值口径。
    let err = from_toml_str(&mk("-0.15", "write = \"target\""), None).unwrap_err();
    assert!(err.to_string().contains("[0,1]"), "{err}");
    // 非法枚举值解析拒绝。
    assert!(from_toml_str(&mk("0.5", "write = \"deltaX\""), None).is_err());
}

#[test]
fn write_key_round_trip_fidelity() {
    // §10.4 round-trip 保真：write 键随节点数据落盘 / 加载往返不丢不失真；
    // 无 write 的旧文件落盘零新增键（serde skip）。
    let s = r#"
schema = 1
kind = "super"
name = "rt"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "hold"
[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
azimuth = 0.1
elevation = -0.2
throttle = 0.6
write = "delta"
[[nodes]]
id = "d2"
type = "drive"
mode = "pitch_to"
pitch = 0.3
yaw = 0.05
throttle = 0.7
write = "delta"
[[nodes]]
id = "d3"
type = "drive"
action = "throttle"
group = "hold"
level = -0.15
write = "delta"
[[nodes]]
id = "d4"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = 0.3
throttle = 0.4
write = "target"
[[nodes]]
id = "d5"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = 0.3
throttle = 0.4
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d1"
[[edges]]
from = "m1"
from_port = "flight"
to = "d2"
[[edges]]
from = "m1"
from_port = "flight"
to = "d3"
[[edges]]
from = "m1"
from_port = "flight"
to = "d4"
[[edges]]
from = "m1"
from_port = "flight"
to = "d5"
"#;
    let ir = from_toml_str(s, None).unwrap();
    let text = ir.to_toml().unwrap();
    assert!(text.contains("write = \"delta\""), "落盘须携带 write 键");
    assert!(text.contains("write = \"target\""), "显式 target 亦落盘");
    let ir2 = from_toml_str(&text, None).unwrap();
    assert_eq!(ir, ir2, "round-trip 保真");

    // serde 字段逐点核对。
    let mut delta_count = 0usize;
    for n in &ir.nodes {
        if let NodeBody::Drive { spec } = &n.body {
            match spec {
                DriveSpec::Target(TargetModeDesc::NoseTo { write, .. })
                | DriveSpec::Target(TargetModeDesc::PitchTo { write, .. }) => {
                    if *write == Some(WriteMode::Delta) {
                        delta_count += 1;
                    }
                }
                DriveSpec::Action(ActionDrive::Throttle { write, .. }) => {
                    assert_eq!(*write, Some(WriteMode::Delta), "d3 须为 delta");
                }
                _ => {}
            }
        }
    }
    assert_eq!(delta_count, 2, "nose_to / pitch_to 各一 delta");
    // d4 显式 target / d5 缺省 None 语义相同、落盘形态各自保真。
    let ir3 = from_toml_str(MIN_TARGET, None).unwrap();
    let text3 = ir3.to_toml().unwrap();
    assert!(!text3.contains("write"), "旧文件落盘不得新增 write 键");
}

#[test]
fn delta_base_falls_back_to_zero_across_modes() {
    // 「当前值」口径 = TargetController.mode() 上次激活写入的目标值；异型模式
    // 无对应标量 → 基准回退 0，不跨模式借值。
    // 前段 pitch_to 绝对 pitch=0.5 → 交棒 → nose_to 增量 el+0.1 → 仰角 0.1（非 0.6）。
    let s1 = two_stage_delta_graph(
        r#"[[nodes]]
id = "d0"
type = "drive"
mode = "pitch_to"
pitch = 0.5
yaw = 0.0
throttle = 0.8"#,
        r#"[[nodes]]
id = "d1"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = 0.1
throttle = 0.5
write = "delta""#,
        1,
    );
    let asm = two_stage();
    let ir = from_toml_str(&s1, None).unwrap();
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let mut asm = asm;
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    wf.tick(&mut asm, &orbitx_protocol::mem::Slice::default(), 1.0);
    let radial = asm.vessels[0].state.pos;
    let expect = nose_dir_from_az_el(radial, 0.0, 0.1);
    assert!(
        nose_is(wf.nose_target(), expect),
        "异型基准应回退 0：仰角 0.1 而非 0.5+0.1"
    );

    // 前段 nose_to 绝对 el=0.6 → 交棒 → pitch_to 增量 pitch+0.1 → pitch 0.1（非 0.7）。
    let s2 = two_stage_delta_graph(
        r#"[[nodes]]
id = "d0"
type = "drive"
mode = "nose_to"
azimuth = 0.0
elevation = 0.6
throttle = 0.8"#,
        r#"[[nodes]]
id = "d1"
type = "drive"
mode = "pitch_to"
pitch = 0.1
yaw = 0.05
throttle = 0.5
write = "delta""#,
        1,
    );
    let ir2 = from_toml_str(&s2, None).unwrap();
    let mut wf2 = GraphWorkFlow::try_new(ir2, &asm, 0.0).unwrap();
    wf2.ignite();
    let mut asm2 = asm;
    wf2.tick(&mut asm2, &orbitx_protocol::mem::Slice::default(), 1.0);
    wf2.tick(&mut asm2, &orbitx_protocol::mem::Slice::default(), 1.0);
    let Some((p, y, r)) = wf2.attitude_targets_opt() else {
        panic!("pitch_to 增量激活后 attitude_targets 应有值");
    };
    assert!(
        (p - 0.1).abs() < 1e-12 && (y - 0.05).abs() < 1e-12 && r == 0.0,
        "异型基准应回退 0：pitch 0.1 而非 0.6+0.1，实得 ({p},{y},{r})"
    );
}

// ───────────────── payload_satbus R-3/R-6：Jettison 功能口 + 激活事件 ─────────────────

/// 模块 + F1/F2 罩瓣 fixture（径向 dock、度=1、互不相连；罩瓣标记置位）。
fn module_two_shells_and_booster() -> Assembly {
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
        DockPort::with_rot(
            Vec3::new(0.0, 5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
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
    let mut booster = StageSpec::with_single_thruster(
        "B1",
        800.0,
        600.0,
        900.0,
        290.0,
        Vec3::new(0.0, -4.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        8.0,
        1.5,
        1.0,
    );
    booster.docks = Some(vec![DockPort::with_rot(
        Vec3::new(0.0, -4.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    )]);
    let mut asm = Assembly::with_dock_links(
        &[core, f1, f2, booster],
        StateVectors::default(),
        &[(0, 1, 1, 0), (0, 2, 2, 0), (0, 3, 3, 0)],
    );
    asm.vessels[1].is_fairing_shell = true;
    asm.vessels[2].is_fairing_shell = true;
    asm
}

/// 功能口 jettison 图（挂在指定主节点 stage 下）。
fn jettison_graph(host_stage: &str) -> String {
    format!(
        r#"
schema = 1
kind = "super"
name = "jettison-demo"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m0"
type = "main"
stage = "{host_stage}"

[[nodes]]
id = "dj"
type = "drive"
action = "jettison"

[[edges]]
from = "ign0"
to = "m0"

[[edges]]
from = "m0"
from_port = "function"
to = "dj"
"#
    )
}

/// WB-6：stage_ports 投影——含未抛罩瓣装配 → **所有级** function:true；
/// 无罩瓣装配维持全 false（v13 零回归）。
#[test]
fn jettison_stage_ports_projection_by_shell_presence() {
    let asm = module_two_shells_and_booster();
    let ports = stage_ports_from_assembly(&asm);
    assert_eq!(ports.len(), 4);
    for (name, p) in &ports {
        assert!(p.function, "级 {name} 须露出 function 口（装配含罩瓣）");
    }

    // 全抛后（罩瓣 detached）→ function 回落 false（口面随能力投影）。
    let mut asm = asm;
    crate::separation::jettison_all(&mut asm);
    let ports = stage_ports_from_assembly(&asm);
    for (name, p) in &ports {
        assert!(
            !p.function,
            "级 {name} 在全抛后 function 口须回落 false"
        );
    }

    // 无罩瓣装配（两(v)级无标记）→ 全 false（v13 现状零回归）。
    let asm = two_stage();
    let ports = stage_ports_from_assembly(&asm);
    for (name, p) in &ports {
        assert!(!p.function, "级 {name} 无罩瓣不得露 function 口");
    }
}

/// 功能口 v1.1：只接 jettison（其余驱动含 TargetMode 一律拒绝，文案冻结）；
/// flight 口拒 jettison；sep 口拒 jettison。
/// v8 分体 fixture：S1 ← S2 ← P1(is_payload_unit) + F1/F2(is_fairing_shell)。
fn bay_payload_ports_and_graph() -> (HashMap<String, StagePorts>, &'static str) {
    // 直接构造五级 v8 装配（与 separation tests bay_and_payload 同构键面）。
    let mk = |name: &'static str, is_pu: bool, is_fs: bool| {
        let mut sp = StageSpec::with_single_thruster(
            name,
            500.0,
            500.0,
            600.0,
            300.0,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            0.0,
        );
        sp.is_payload_unit = is_pu;
        sp.is_fairing_shell = is_fs;
        sp
    };
    let mut s2 = mk("S2", false, false);
    s2.docks = Some((0..4)
        .map(|_| {
            DockPort::with_rot(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            )
        })
        .collect());
    let stages = vec![
        mk("S1", false, false),
        s2,
        mk("P1", true, false),
        mk("F1", false, true),
        mk("F2", false, true),
    ];
    let mut asm = Assembly::with_dock_links(
        &stages,
        StateVectors::default(),
        &[(0, 1, 1, 0), (1, 1, 2, 0), (1, 2, 3, 0), (1, 3, 4, 0)],
    );
    let ports = stage_ports_from_assembly(&asm);
    // 图：ignite → S1 main →(function)→ release_payload 驱动叶
    let graph = r#"
schema = 1
kind = "super"
name = "v8rel"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m1"
type = "main"
stage = "S1"
[[nodes]]
id = "rp"
type = "drive"
action = "release_payload"
[[edges]]
from = "ign0"
to = "m1"
[[edges]]
from = "m1"
from_port = "function"
to = "rp"
"#;
    (ports, graph)
}

/// v8 功能口挂释放载荷驱动 → 校验通过；挂飞控/分离口 → 拒（三处文案）。
fn release_payload_drive_domain_rules() {
    use crate::workflow::graph::GraphIr;
    let (ports, graph) = bay_payload_ports_and_graph();
    from_toml_str(&graph, Some(&ports)).expect("功能口接释放载荷须通过");

    // 飞控口挂释放载荷 → 拒。
    let bad_flight = graph.replace(
        r#"[[edges]]
from = "m1"
from_port = "function"
to = "rp""#,
        r#"[[edges]]
from = "m1"
from_port = "flight"
to = "rp""#,
    );
    let err = from_toml_str(&bad_flight, Some(&ports)).unwrap_err();
    assert!(
        err.to_string().contains("释放载荷驱动器请挂级段功能口"),
        "{err}"
    );

    // 分离口挂释放载荷 → 拒。
    let bad_sep = graph.replace(
        r#"from_port = "function"
to = "rp""#,
        r#"from_port = "sep"
to = "rp""#,
    );
    let err2 = from_toml_str(&bad_sep, Some(&ports)).unwrap_err();
    assert!(err2.to_string().contains("分离口只能挂分离器驱动"), "{err2}");
}

#[test]
/// v8 激活出口：release 命中后沿出边激活载荷级 main（载荷体驱动器自此生效）。
#[test]
fn release_payload_exit_activates_payload_main() {
    let (ports, graph) = bay_payload_ports_and_graph();
    // 图追加：rp 出边 → mp2（P1 载荷级 main 卡）
    let graph_with_exit = format!(
        "{}\n[[nodes]]\nid = \"mp2\"\ntype = \"main\"\nstage = \"P1\"\n[[edges]]\nfrom = \"rp\"\nto = \"mp2\"\n",
        graph
    );
    let ir = from_toml_str(&graph_with_exit, Some(&ports)).expect("出边校验通过");
    let mk = |name: &'static str, is_pu: bool, is_fs: bool| {
        let mut sp = StageSpec::with_single_thruster(
            name,
            500.0,
            500.0,
            600.0,
            300.0,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            0.0,
        );
        sp.is_payload_unit = is_pu;
        sp.is_fairing_shell = is_fs;
        sp
    };
    let mut s2 = mk("S2", false, false);
    s2.docks = Some((0..4)
        .map(|_| {
            DockPort::with_rot(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            )
        })
        .collect());
    let stages = vec![
        mk("S1", false, false),
        s2,
        mk("P1", true, false),
        mk("F1", false, true),
        mk("F2", false, true),
    ];
    let mut asm = Assembly::with_dock_links(
        &stages,
        StateVectors::default(),
        &[(0, 1, 1, 0), (1, 1, 2, 0), (1, 2, 3, 0), (1, 3, 4, 0)],
    );
    asm.active = 0;
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let slice = Slice::default();
    // 罩未抛：门禁拒 → 出边不激活（mp2 保持 Idle）
    for _ in 0..2 {
        wf.tick(&mut asm, &slice, 0.05);
    }
    assert_eq!(
        wf.main_state("mp2"),
        Some(crate::workflow::graph::MainState::Idle),
        "罩未抛激活出口不得触发"
    );
    // 抛罩 → release 命中 → mp2 激活
    crate::separation::jettison_all(&mut asm);
    let _ = asm.take_pending_separations();
    for _ in 0..2 {
        wf.tick(&mut asm, &slice, 0.05);
    }
    assert_eq!(
        wf.main_state("mp2"),
        Some(crate::workflow::graph::MainState::Active),
        "释放命中后激活出口触发载荷级 main"
    );
    // 出边反向校验：出边连到非载荷级 → 校验拒（同 fixture 换 S2）
    let bad_exit = format!(
        "{}\n[[nodes]]\nid = \"mp2\"\ntype = \"main\"\nstage = \"S2\"\n[[edges]]\nfrom = \"rp\"\nto = \"mp2\"\n",
        graph
    );
    let err = from_toml_str(&bad_exit, Some(&ports)).unwrap_err();
    assert!(
        err.to_string().contains("只能连接载荷体级段"),
        "非载荷体目标须拒：{err}"
    );
}

fn release_payload_drive_executes_and_moves_focus() {
    let (ports, graph) = bay_payload_ports_and_graph();
    let ir = from_toml_str(&graph, Some(&ports)).expect("校验通过");
    // 构五级装配并落 active 到 S1（点火态）
    let mk = |name: &'static str, is_pu: bool, is_fs: bool| {
        let mut sp = StageSpec::with_single_thruster(
            name,
            500.0,
            500.0,
            600.0,
            300.0,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            0.0,
        );
        sp.is_payload_unit = is_pu;
        sp.is_fairing_shell = is_fs;
        sp
    };
    let mut s2 = mk("S2", false, false);
    s2.docks = Some((0..4)
        .map(|_| {
            DockPort::with_rot(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            )
        })
        .collect());
    let stages = vec![
        mk("S1", false, false),
        s2,
        mk("P1", true, false),
        mk("F1", false, true),
        mk("F2", false, true),
    ];
    let mut asm = Assembly::with_dock_links(
        &stages,
        StateVectors::default(),
        &[(0, 1, 1, 0), (1, 1, 2, 0), (1, 2, 3, 0), (1, 3, 4, 0)],
    );
    asm.active = 0;
    // 罩门禁：罩未抛先发 release → 拒（无操作），载荷与焦点零变化
    let mut wf = GraphWorkFlow::try_new(ir.clone(), &asm, 0.0).unwrap();
    wf.ignite();
    let slice = Slice::default();
    for _ in 0..3 {
        wf.tick(&mut asm, &slice, 0.05);
    }
    assert!(!asm.vessels[2].detached, "罩未抛载荷不得释放");
    // 抛罩 → 再发 release → 焦点切载荷
    crate::separation::jettison_all(&mut asm);
    let _ = asm.take_pending_separations();
    let mut wf2 = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf2.ignite();
    for _ in 0..3 {
        wf2.tick(&mut asm, &slice, 0.05);
    }
    let p_idx = asm
        .vessels
        .iter()
        .position(|v| v.is_payload_unit)
        .expect("P1 存在");
    assert_eq!(asm.active, p_idx, "焦点自动切载荷");
    assert!(!asm.vessels[p_idx].detached, "载荷体保活");
}

#[test]
fn jettison_drive_domain_rules() {
    let asm = module_two_shells_and_booster();
    let ports = stage_ports_from_assembly(&asm);

    // function + jettison → Ok。
    from_toml_str(&jettison_graph("S1"), Some(&ports)).expect("function 口接抛罩须通过");

    // function 口挂其他驱动 → 拒（v13 教义修订文案）。
    let bad_throttle = r#"
schema = 1
kind = "super"
name = "x"
[[nodes]]
id = "ign0"
type = "ignite"
[[nodes]]
id = "m0"
type = "main"
stage = "S1"
[[nodes]]
id = "dt"
type = "drive"
action = "throttle"
group = "S1"
level = 0.5
[[edges]]
from = "ign0"
to = "m0"
[[edges]]
from = "m0"
from_port = "function"
to = "dt"
"#;
    let err = from_toml_str(bad_throttle, Some(&ports)).unwrap_err();
    assert!(
        err.to_string().contains("功能口只接受「抛罩/释放载荷/帆板展开/收起」驱动器"),
        "文案须为 v1.1 教义：{err}"
    );

    // function 口挂 TargetMode → 拒。
    let bad_target = jettison_graph("S1").replace("action = \"jettison\"", "mode = \"vertical_hold\"\nthrottle = 1.0");
    let err = from_toml_str(&bad_target, Some(&ports)).unwrap_err();
    assert!(err.to_string().contains("功能口只接受「抛罩/释放载荷/帆板展开/收起」驱动器"), "{err}");

    // flight 口挂 jettison → 拒。
    let bad_flight = jettison_graph("S1").replace("from_port = \"function\"", "from_port = \"flight\"");
    let err = from_toml_str(&bad_flight, Some(&ports)).unwrap_err();
    assert!(
        err.to_string().contains("抛罩驱动器请挂级段功能口"),
        "flight 口拒抛罩文案：{err}"
    );

    // sep 口挂 jettison → 拒。
    let bad_sep = jettison_graph("S1").replace("from_port = \"function\"", "from_port = \"sep\"");
    let err = from_toml_str(&bad_sep, Some(&ports)).unwrap_err();
    assert!(
        err.to_string().contains("分离口只能挂分离器驱动"),
        "sep 口拒抛罩：{err}"
    );

    // 无罩瓣装配：function 口全 false → 接线在投影门被拒（v13 现状零回归）。
    let plain = two_stage();
    let plain_ports = stage_ports_from_assembly(&plain);
    let err = from_toml_str(&jettison_graph("Core"), Some(&plain_ports)).unwrap_err();
    assert!(err.to_string().contains("未露出 function 口"), "{err}");
}

/// WB-6（图 IR fixture ×3 挂载位）：S1 模块级 / F1 罩瓣级 / B1 助推级功能口
/// 触发 → F1 与 F2 均拆走（全局解析）；命中后 once_spent 锁存（重复 tick
/// 不再执行）；caps 重建（罩瓣分离点消失）。
#[test]
fn wb6_jettison_from_any_stage_function_port() {
    for host in ["S1", "F1", "B1"] {
        let mut asm = module_two_shells_and_booster();
        let ports = stage_ports_from_assembly(&asm);
        let mut wf = GraphWorkFlow::try_new(
            from_toml_str(&jettison_graph(host), Some(&ports)).expect("parse"),
            &asm,
            3.986e14,
        )
        .unwrap_or_else(|e| panic!("host {host}: {e}"));
        wf.ignite();
        assert_eq!(wf.main_state("m0"), Some(MainState::Active), "host {host}");

        // 首拍：全抛 F1/F2。
        let slice = Slice::default();
        wf.tick(&mut asm, &slice, 0.02);
        assert!(asm.vessels[1].detached, "host {host}: F1 须拆走");
        assert!(asm.vessels[2].detached, "host {host}: F2 须拆走");
        assert!(!asm.vessels[0].detached, "host {host}: 模块须保留");
        assert!(!asm.vessels[3].detached, "host {host}: 助推不受 jettison 影响");

        // once_spent 锁存：重复 tick 不再执行（fires 不再增长）。
        let fires_after_hit = wf.fires("dj");
        assert!(fires_after_hit >= 1, "host {host}: 驱动须已执行");
        wf.tick(&mut asm, &slice, 0.02);
        assert_eq!(
            wf.fires("dj"),
            fires_after_hit,
            "host {host}: 锁存后驱动不得重入"
        );

        // caps 重建：罩瓣分离点已消失（F1-sep-* 不再投影）。
        assert!(
            !wf
                .caps_ref()
                .separation_points
                .iter()
                .any(|p| p.id.starts_with("F1-sep")),
            "host {host}: caps 须已重建（罩瓣分离点消失）"
        );
    }
}

/// WB-16（OC 侧）：主节点首次迁移 Active 记录激活事件，take 取走即清空；
/// 同一激活不重复发射（set_active 早退 + Activate once_spent 双保险）。
#[test]
fn wb16_activation_events_emitted_once_and_drained() {
    let mut asm = module_two_shells_and_booster();
    // 激活链：m0(S1) --sep--> act --next--> m2(F1)（Activate 只能挂 sep 口）。
    let ir_text = r#"
schema = 1
kind = "super"
name = "activate-demo"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m0"
type = "main"
stage = "S1"

[[nodes]]
id = "act"
type = "activate"
invalidate_current = true

[[nodes]]
id = "m2"
type = "main"
stage = "F1"

[[edges]]
from = "ign0"
to = "m0"

[[edges]]
from = "m0"
from_port = "sep"
to = "act"

[[edges]]
from = "act"
from_port = "next"
to = "m2"
"#;
    let ports = stage_ports_from_assembly(&asm);
    let mut wf =
        GraphWorkFlow::try_new(from_toml_str(ir_text, Some(&ports)).expect("parse"), &asm, 3.986e14)
            .expect("try_new");

    let mut slice = Slice::default();
    slice.step_index = 42;
    // 先走一片（last_step_index 锚到当前切片；点火前无激活 → 无事件）。
    wf.tick(&mut asm, &slice, 0.02);
    assert!(wf.take_activated_events().is_empty(), "点火前零事件");
    wf.ignite();
    // 首拍迁移：m0(S1) 激活 → 事件 ("S1", 42)。
    let events = wf.take_activated_events();
    assert_eq!(events, vec![("S1".to_string(), 42)], "首激活事件");

    // 触发 Activate → m2(F1) 激活 → 事件 ("F1", 42)。
    wf.tick(&mut asm, &slice, 0.02);
    let events = wf.take_activated_events();
    assert_eq!(events, vec![("F1".to_string(), 42)], "Activate 迁移事件");
    assert_eq!(
        wf.take_activated_events(),
        Vec::new(),
        "取走即清空（宿主 TTL 队列镜像 separation_queue）"
    );

    // 同一激活不重复：重复 tick 无新事件。
    wf.tick(&mut asm, &slice, 0.02);
    assert!(
        wf.take_activated_events().is_empty(),
        "重复激活不得重复发射"
    );
}

/// WB-4（注册表侧）：图 RCS 直驱写轴登记 `(vessel_index, axis)`，
/// `take_rcs_written` 取走即清空、tick 起点重建（=「本拍」语义）。
/// 直驱经一次性 delay 门控：delay(count=1) 首拍放行 → 第二拍无直驱 → 注册表空。
#[test]
fn wb4_graph_rcs_direct_drive_registers_axis() {
    let mut asm = two_stage();
    // 给 Core 加默认 RCS（12 喷口 → caps.rcs_groups 投影）。
    orbitx_vessel::rcs::add_default_rcs(&mut asm.vessels[0], 1.5, 900.0);
    let ir_text = r#"
schema = 1
kind = "super"
name = "rcs-demo"

[[nodes]]
id = "ign0"
type = "ignite"

[[nodes]]
id = "m0"
type = "main"
stage = "Core"

[[nodes]]
id = "dly"
type = "delay"
count = 1
interval_s = 0.0

[[nodes]]
id = "dr"
type = "drive"
action = "rcs"
group = "Core-bank_right"
axis = "bank"
level = 0.4

[[edges]]
from = "ign0"
to = "m0"

[[edges]]
from = "m0"
from_port = "flight"
to = "dly"

[[edges]]
from = "dly"
to = "dr"
"#;
    let mut wf =
        GraphWorkFlow::try_new(from_toml_str(ir_text, None).expect("parse"), &asm, 3.986e14)
            .expect("try_new");
    wf.ignite();
    let slice = Slice::default();
    wf.tick(&mut asm, &slice, 0.02);

    let written = wf.take_rcs_written();
    assert_eq!(
        written,
        vec![(0usize, RotAxis::Bank)],
        "直驱写轴须登记 (vessel 0, bank)"
    );
    // 取走即清空。
    assert!(wf.take_rcs_written().is_empty());
    // 下拍：delay(count=1) 已耗尽 → 无直驱 → tick 起点重建后注册表为空
    // （陈旧条目不跨拍存活）。
    wf.tick(&mut asm, &slice, 0.02);
    assert!(wf.take_rcs_written().is_empty(), "无直驱拍注册表为空");
}


// ───────────── v8 solar 驱动（帆板展开/收起；Function 域 + hold 型事件） ─────────────

/// v8 solar fixture：bay 装配 + 功能口挂帆板展开/收起双驱动叶。
fn solar_ports_and_graph() -> (HashMap<String, StagePorts>, String) {
    let (ports, graph) = bay_payload_ports_and_graph();
    // release_payload 叶替换为 solar_deploy / solar_retract 双叶
    let solar_graph = graph
        .replace(
            r#"[[nodes]]
id = "rp"
type = "drive"
action = "release_payload""#,
            r#"[[nodes]]
id = "sd"
type = "drive"
action = "solar_deploy"
[[nodes]]
id = "sr"
type = "drive"
action = "solar_retract""#,
        )
        .replace(
            r#"[[edges]]
from = "m1"
from_port = "function"
to = "rp""#,
            r#"[[edges]]
from = "m1"
from_port = "function"
to = "sd"
[[edges]]
from = "m1"
from_port = "function"
to = "sr""#,
        );
    (ports, solar_graph)
}

#[test]
fn solar_drive_domain_rules() {
    use crate::workflow::graph::GraphIr;
    let (ports, graph) = solar_ports_and_graph();
    from_toml_str(&graph, Some(&ports)).expect("功能口接帆板驱动须通过");

    // 飞控口挂帆板驱动 → 拒（文案冻结）。
    let bad_flight = graph.replace(
        r#"from_port = "function"
to = "sd""#,
        r#"from_port = "flight"
to = "sd""#,
    );
    let err = from_toml_str(&bad_flight, Some(&ports)).unwrap_err();
    assert!(
        err.to_string().contains("帆板驱动器请挂级段功能口"),
        "{err}"
    );

    // 白名单外动作挂功能口仍拒（回归守卫；throttle 形态 = 直驱带 group/level）。
    let bad_throttle = graph.replace(
        r#"id = "sd"
type = "drive"
action = "solar_deploy""#,
        r#"id = "sd"
type = "drive"
action = "throttle"
group = "S1"
level = 0.5"#,
    );
    let err2 = from_toml_str(&bad_throttle, Some(&ports)).unwrap_err();
    assert!(
        err2.to_string().contains("功能口只接受"),
        "白名单外动作挂功能口须拒：{err2}"
    );
}

#[test]
fn solar_drive_executes_and_drains() {
    use crate::workflow::graph::{GraphWorkFlow, MainState};
    let (ports, graph) = solar_ports_and_graph();
    let ir = from_toml_str(&graph, Some(&ports)).expect("校验通过");
    let mk = |name: &'static str, is_pu: bool, is_fs: bool| {
        let mut sp = StageSpec::with_single_thruster(
            name,
            500.0,
            500.0,
            600.0,
            300.0,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            0.0,
        );
        sp.is_payload_unit = is_pu;
        sp.is_fairing_shell = is_fs;
        sp
    };
    let mut s2 = mk("S2", false, false);
    s2.docks = Some((0..4)
        .map(|_| {
            DockPort::with_rot(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            )
        })
        .collect());
    let stages = vec![
        mk("S1", false, false),
        s2,
        mk("P1", true, false),
        mk("F1", false, true),
        mk("F2", false, true),
    ];
    let mut asm = Assembly::with_dock_links(
        &stages,
        StateVectors::default(),
        &[(0, 1, 1, 0), (1, 1, 2, 0), (1, 2, 3, 0), (1, 3, 4, 0)],
    );
    asm.active = 0;
    let mut wf = GraphWorkFlow::try_new(ir, &asm, 0.0).unwrap();
    wf.ignite();
    let slice = Slice::default();
    // hold 型：功能口扇出到两叶——同拍原始事件两条（deploy+retract 并发的
    // 表决收敛在 runtime SolarQueue「同级后写胜出」，controller 层保真转发）。
    wf.tick(&mut asm, &slice, 0.05);
    let evs = wf.take_solar_events();
    assert_eq!(evs.len(), 2, "功能口扇出两叶各一条：{evs:?}");
    assert_eq!(evs[0].0, "P1", "目标 = 全局首个载荷体级名");
    assert!(evs[0].1, "deploy 叶 = true");
    assert!(!evs[1].1, "retract 叶 = false");

    // take 排水：二次取走 = 空（tick 排水链的消费端契约）。
    assert!(wf.take_solar_events().is_empty(), "取走后须清空");

    // 继续拍：hold 型重入再产出（消费端按级名后写胜出幂等）。
    wf.tick(&mut asm, &slice, 0.05);
    assert_eq!(wf.take_solar_events().len(), 2, "hold 型每拍重入");

    // 收起驱动叶命中 → deploy = false 倒播事件（单叶图：sd 节点连同边整体
    // 退役——悬空驱动节点本身即校验错误，须整卡移除）。
    let sr_only = bay_payload_ports_and_graph()
        .1
        .replace(
            r#"[[nodes]]
id = "rp"
type = "drive"
action = "release_payload""#,
            r#"[[nodes]]
id = "sr"
type = "drive"
action = "solar_retract""#,
        )
        .replace(
            r#"[[edges]]
from = "m1"
from_port = "function"
to = "rp""#,
            r#"[[edges]]
from = "m1"
from_port = "function"
to = "sr""#,
        );
    let ir2 = from_toml_str(&sr_only, Some(&ports)).expect("校验通过");
    let mut wf2 = GraphWorkFlow::try_new(ir2, &asm, 0.0).unwrap();
    wf2.ignite();
    wf2.tick(&mut asm, &slice, 0.05);
    let evs3 = wf2.take_solar_events();
    assert_eq!(evs3.len(), 1);
    assert!(!evs3[0].1, "retract 臂 deploy = false");
    let _ = MainState::Idle; // 保持 import 使用
}
