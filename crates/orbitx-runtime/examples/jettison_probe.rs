//! 抛罩方向实证探针：真实会话链（load_session/build_sim_bundle）构建装配，
//! Manual Jettison 后采样两瓣世界系 z 向速度/位置——断言各瓣向外（F1 z↑、
//! F2 z↓），不交叉。
use orbitx_controller::capability::ControlCapability;
use orbitx_controller::target::{TargetController, TargetMode};
use orbitx_runtime::cli::{load_session, SessionSpec};
use orbitx_runtime::session::{build_sim_bundle, ActiveControl};
use orbitx_runtime::runtime::clock::Clock;
use orbitx_runtime::runtime::separation_queue::SeparationQueue;
use orbitx_runtime::runtime::tick::tick;
use orbitx_runtime::input::InputCmd;

fn main() {
    let rocket = std::env::args().nth(1).expect("usage: jettison_probe <sim.toml>");
    let spec = SessionSpec {
        rocket: Some(rocket),
        scenario: Some("earth".into()),
        scenario_toml: None,
        launchpad: Some("/Users/kerwin/Project/Kerwin/Game/Godot/SimRocket/sim-rocket/launchpads/lp_default.toml".into()),
        launchpad_toml: None,
        pad: None,
        heading_deg: None,
        mjd: None,
        surface_package: None,
        surface_working_max_level: None,
        control: Some("target".into()),
        workflow: None,
        session_context: Default::default(),
        recorder_schema_expected: None,
    };
    let ephemeris = orbitx_environment::resolve_ephemeris_data(None);
    let session = load_session(&spec, &ephemeris).expect("load");
    let mut sim = build_sim_bundle(&session, &ephemeris).expect("bundle");
    sim.control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold { throttle: 0.0 }),
        caps: ControlCapability::for_primary(&sim.asm),
    };
    // 记录罩瓣 vessel 下标 + 初始**体侧向外向单位向量**（壳 COM − 底级 COM，
    // 世界系）——后续采样沿该向量投影，增长=向外，转负=交叉。
    let stack_vi = sim
        .asm
        .vessels
        .iter()
        .position(|v| !v.is_fairing_shell && !v.detached)
        .expect("stack");
    let shells: Vec<(usize, String)> = sim
        .asm
        .vessels
        .iter()
        .enumerate()
        .filter(|(_, v)| v.is_fairing_shell)
        .map(|(i, v)| (i, v.name.clone()))
        .collect();
    println!("shells: {:?}", shells);
    let stack_pos0 = sim.asm.vessels[stack_vi].state.pos;
    let mut outward: Vec<(usize, [f64; 3])> = Vec::new();
    for &(vi, ref nm) in &shells {
        let d = sim.asm.vessels[vi].state.pos - stack_pos0;
        let len = (d.x * d.x + d.y * d.y + d.z * d.z).sqrt().max(1e-9);
        let n = [d.x / len, d.y / len, d.z / len];
        let lat = [d.x, d.y, d.z];
        println!("  {} pre: dist={:.3} d_world=({:.3},{:.3},{:.3})", nm, len, lat[0], lat[1], lat[2]);
        outward.push((vi, n));
    }

    sim.control.apply_input(&mut sim.asm, InputCmd::Jettison);
    let mut clock = Clock::new(20);
    let mut queue = SeparationQueue::new();
    for step in 0..100usize {
        let out = tick(&mut clock, &mut sim, true, &mut queue);
        let _ = out;
        if step % 20 == 19 {
            let sp = sim.asm.vessels[stack_vi].state.pos;
            for &(vi, ref nm) in &shells {
                let v = &sim.asm.vessels[vi];
                let d = v.state.pos - sp;
                let n = &outward.iter().find(|(i, _)| *i == vi).unwrap().1;
                let proj = d.x * n[0] + d.y * n[1] + d.z * n[2];
                println!("  {} t={:.2}s side_proj={:.3} detached={}", nm, clock.sim_t_secs(), proj, v.detached);
            }
        }
    }
    // 判定（帧不变量）：两瓣相互距离——外摆 = 距离从装配值 ~2.7m 增长；
    // 交叉 = 距离缩短。惯性系平移/旋转地球不污染相对距离。
    if shells.len() == 2 {
        let (a, b) = (shells[0].0, shells[1].0);
        let d = sim.asm.vessels[a].state.pos - sim.asm.vessels[b].state.pos;
        let dist = (d.x * d.x + d.y * d.y + d.z * d.z).sqrt();
        println!("  两瓣距离 final={:.3}（装配 ≈2.67；增长=外摆 / 缩短=交叉）", dist);
        println!("JETTISON_DIRECTION={}", if dist > 2.8 { "OUTWARD_OK" } else { "CROSSED" });
    }
}
