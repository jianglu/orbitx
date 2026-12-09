//! 抛罩方向实证探针：真实会话链（load_session/build_sim_bundle）构建装配，
//! Manual Jettison 后采样两瓣世界系 z 向速度/位置——断言各瓣向外（F1 z↑、
//! F2 z↓），不交叉。
use orbitx_math::{mul as mat_mul, Vec3 as MVec3};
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
    // 燃烧/滑行对照开关：SIMROCKET_JETT_THROTTLE=1 → 分离后上级持续点火。
    let jett_throttle = std::env::var("SIMROCKET_JETT_THROTTLE").unwrap_or_default() == "1";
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
    // 燃烧/滑行对照（SIMROCKET_JETT_THROTTLE=1 → 上级点火）：分离后罩瓣弹道
    // 体落后箭体 ½at² 的量化（真机「释放瞬间罩瓣比箭体低不少」归因判别）。
    println!(
        "  探针模式：{}",
        if jett_throttle { "燃烧态（throttle=1）" } else { "滑行态（throttle=0）" }
    );
    sim.control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold {
            throttle: if jett_throttle { 1.0 } else { 0.0 },
        }),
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
    for (i, v) in sim.asm.vessels.iter().enumerate() {
        println!(
            "  [M] v{} ({}) mass={:.1} impulse={:.4} tumble={:?} detached={}",
            i, v.name, v.mass(), v.separation_impulse, v.separation_tumble_rad_s, v.detached,
        );
    }
    // 装载初架（未步进）：各 vessel rot 矩阵——验证 dock 对齐构造的初始体架。
    for (i, v) in sim.asm.vessels.iter().enumerate() {
        let a = v.state.r.as_array();
        println!(
            "  [R0] load v{} ({}) rot=[{:.4},{:.4},{:.4};{:.4},{:.4},{:.4};{:.4},{:.4},{:.4}] pos=({:.3},{:.3},{:.3})",
            i, v.name, a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8],
            v.state.pos.x, v.state.pos.y, v.state.pos.z,
        );
    }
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
    // t=0 密集采样：体架系下相对位/速（rotᵀ·d）——分离瞬间速度异常定位。
    {
        let m_arr = sim.asm.vessels[stack_vi].state.r.as_array();
        let m_t = |v: [f64; 3]| -> [f64; 3] {
            // rotᵀ·v（体架系分量）
            let mut o = [0.0; 3];
            for c in 0..3 {
                o[c] = m_arr[c] * v[0] + m_arr[3 + c] * v[1] + m_arr[6 + c] * v[2];
            }
            o
        };
        for (tag, vi) in [("F1", shells[0].0), ("F2", shells[1].0)] {
            let d = sim.asm.vessels[vi].state.pos - sim.asm.vessels[stack_vi].state.pos;
            let dv = sim.asm.vessels[vi].state.vel - sim.asm.vessels[stack_vi].state.vel;
            let db = m_t([d.x, d.y, d.z]);
            let dvb = m_t([dv.x, dv.y, dv.z]);
            println!(
                "  t=0 体架系 {}: d轴=({:.3},{:.3},{:.3}) dv轴=({:.3},{:.3},{:.3})",
                tag, db[0], db[1], db[2], dvb[0], dvb[1], dvb[2],
            );
        }
        let f1v = &sim.asm.vessels[shells[0].0].state.vel;
        let f2v = &sim.asm.vessels[shells[1].0].state.vel;
        let stv = &sim.asm.vessels[stack_vi].state.vel;
        println!(
            "  t=0 世界系 F1 vel=({:.3},{:.3},{:.3}) F2 vel=({:.3},{:.3},{:.3}) STACK vel=({:.3},{:.3},{:.3})",
            f1v.x, f1v.y, f1v.z, f2v.x, f2v.y, f2v.z, stv.x, stv.y, stv.z,
        );
    }
    // t=0 基线姿态采样（writeback 后、翻滚积分前）——区分「分离瞬间姿态
    // 已分叉（writeback/BFS bug）」vs「镜像翻滚自然发散（设计行为）」。
    {
        let la = |vi: usize| -> [f64; 3] {
            let y = mat_mul(sim.asm.vessels[vi].state.r, MVec3::new(0.0, 1.0, 0.0));
            [y.x, y.y, y.z]
        };
        let a = la(shells[0].0);
        let b = la(shells[1].0);
        let dd = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let stack_la = mat_mul(sim.asm.vessels[stack_vi].state.r, MVec3::new(0.0, 1.0, 0.0));
        let stack_ra = mat_mul(sim.asm.vessels[stack_vi].state.r, MVec3::new(0.0, 0.0, 1.0));
        let d1 = a[0] * stack_la.x + a[1] * stack_la.y + a[2] * stack_la.z;
        let d2 = b[0] * stack_la.x + b[1] * stack_la.y + b[2] * stack_la.z;
        let r1 = a[0] * stack_ra.x + a[1] * stack_ra.y + a[2] * stack_ra.z;
        let r2 = b[0] * stack_ra.x + b[1] * stack_ra.y + b[2] * stack_ra.z;
        println!(
            "  姿态取证 t=0（翻滚积分前）F1长轴=({:.4},{:.4},{:.4}) F2长轴=({:.4},{:.4},{:.4}) 互dot={:.4} | 箭体长轴=({:.4},{:.4},{:.4}) F1·箭体={:.4} F2·箭体={:.4} | F1径·箭体径={:.4} F2径·箭体径={:.4}",
            a[0], a[1], a[2], b[0], b[1], b[2], dd,
            stack_la.x, stack_la.y, stack_la.z, d1, d2, r1, r2
        );
        // 分离瞬间全矩阵（F1/F2/箭体）——直接对账体架差。
        for tag_vi in [("t0-F1", shells[0].0), ("t0-F2", shells[1].0), ("t0-STACK", stack_vi)] {
            let a = sim.asm.vessels[tag_vi.1].state.r.as_array();
            println!(
                "  [R] {} v{} rot=[{:.4},{:.4},{:.4};{:.4},{:.4},{:.4};{:.4},{:.4},{:.4}]",
                tag_vi.0, tag_vi.1, a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8],
            );
        }
    }
    let mut clock = Clock::new(20);
    let mut queue = SeparationQueue::new();
    // t=0 基线快照（预测 t=0.02 位置用）
    let p0 = sim.asm.vessels[shells[0].0].state.pos;
    let v0 = sim.asm.vessels[shells[0].0].state.vel;
    let ps0 = sim.asm.vessels[stack_vi].state.pos;
    let vs0 = sim.asm.vessels[stack_vi].state.vel;
    // 早期逐拍追踪（前 10 拍 0.02s 粒度）：分离后箭体姿态/罩瓣径距演化。
    for step in 0..10usize {
        let _ = tick(&mut clock, &mut sim, true, &mut queue);
        let pf = sim.asm.vessels[shells[0].0].state.pos;
        let vf = sim.asm.vessels[shells[0].0].state.vel;
        if step == 0 {
            let pred = p0 + v0 * 0.02;
            println!(
                "  [早] t=0.02 预测pos=({:.3},{:.3},{:.3}) 实测pos=({:.3},{:.3},{:.3}) 差=({:.3},{:.3},{:.3})",
                pred.x, pred.y, pred.z, pf.x, pf.y, pf.z,
                pf.x - pred.x, pf.y - pred.y, pf.z - pred.z,
            );
            println!(
                "  [早] t=0.02 v0=({:.3},{:.3},{:.3}) 实测vel=({:.3},{:.3},{:.3})",
                v0.x, v0.y, v0.z, vf.x, vf.y, vf.z,
            );
            let dfs = sim.asm.vessels[stack_vi].state.pos;
            println!(
                "  [早] t=0.02 S1 pos0=({:.3},{:.3},{:.3}) 实测=({:.3},{:.3},{:.3}) 跳=({:.3},{:.3},{:.3}) |v0|相对={:.3}",
                ps0.x, ps0.y, ps0.z, dfs.x, dfs.y, dfs.z,
                dfs.x - ps0.x, dfs.y - ps0.y, dfs.z - ps0.z,
                (sim.asm.vessels[stack_vi].state.vel - vs0).length(),
            );
        }
        let la = mat_mul(sim.asm.vessels[stack_vi].state.r, MVec3::new(0.0, 1.0, 0.0));
        let om = &sim.asm.vessels[stack_vi].state.omega;
        let d = sim.asm.vessels[shells[0].0].state.pos - sim.asm.vessels[stack_vi].state.pos;
        let axial = d.x * la.x + d.y * la.y + d.z * la.z;
        let rad = (d.x - axial * la.x, d.y - axial * la.y, d.z - axial * la.z);
        let rad_len = (rad.0 * rad.0 + rad.1 * rad.1 + rad.2 * rad.2).sqrt();
        println!(
            "  [早] t={:.3}s 箭体长轴=({:.4},{:.4},{:.4}) ω=({:.4},{:.4},{:.4}) F1径距={:.3}",
            clock.sim_t_secs(), la.x, la.y, la.z, om.x, om.y, om.z, rad_len
        );
    }
    for step in 0..100usize {
        let out = tick(&mut clock, &mut sim, true, &mut queue);
        let _ = out;
        if step % 10 == 9 {
            let sp = sim.asm.vessels[stack_vi].state.pos;
            // 箭体长轴（当前姿态）：罩瓣相对箭体位移的轴向投影 = 燃烧落后量
            // （弹道体在加速箭体坐标系里沿 −长轴滑移，真机「罩瓣偏低」）。
            let la = mat_mul(sim.asm.vessels[stack_vi].state.r, MVec3::new(0.0, 1.0, 0.0));
            for &(vi, ref nm) in &shells {
                let v = &sim.asm.vessels[vi];
                let d = v.state.pos - sp;
                let n = &outward.iter().find(|(i, _)| *i == vi).unwrap().1;
                let proj = d.x * n[0] + d.y * n[1] + d.z * n[2];
                let axial = d.x * la.x + d.y * la.y + d.z * la.z;
                let rad = (
                    d.x - axial * la.x,
                    d.y - axial * la.y,
                    d.z - axial * la.z,
                );
                let rad_len = (rad.0 * rad.0 + rad.1 * rad.1 + rad.2 * rad.2).sqrt();
                println!(
                    "  {} t={:.2}s side_proj={:.3} 轴向={:.3} 径距={:.3} detached={}",
                    nm, clock.sim_t_secs(), proj, axial, rad_len, v.detached
                );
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

    // —— 姿态取证（2026-12-08「一正一反」）：两瓣长轴（体 +Y → 世界）点积
    // 判据——对称抛罩下两瓣体架同源（dock 并行退化 R=I），任意时刻长轴应
    // 完全同向（dot≈+1）；dot < 0.9 = 姿态分叉（orbitx BFS/writeback 深挖
    // 信号；dot ≈ −1 = 恰 180° 翻转）。
    let long_axis = |asm: &orbitx_vessel::Assembly, vi: usize| -> [f64; 3] {
        let y = mat_mul(asm.vessels[vi].state.r, MVec3::new(0.0, 1.0, 0.0));
        [y.x, y.y, y.z]
    };
    // 径向轴（体 +Z → 世界）：滚转 180° 检测用——长轴相同而径向反 = 体架差
    // 一个绕长轴的 180°（「一正一反」/「两瓣都反」的候选机理）。
    let radial_axis = |asm: &orbitx_vessel::Assembly, vi: usize| -> [f64; 3] {
        let z = mat_mul(asm.vessels[vi].state.r, MVec3::new(0.0, 0.0, 1.0));
        [z.x, z.y, z.z]
    };
    let dump_r = |tag: String, asm: &orbitx_vessel::Assembly, vi: usize| {
        let r = &asm.vessels[vi].state.r;
        let a = r.as_array();
        println!(
            "  [R] {} v{} rot=[{:.4},{:.4},{:.4};{:.4},{:.4},{:.4};{:.4},{:.4},{:.4}] vel=({:.3},{:.3},{:.3}) ω=({:.4},{:.4},{:.4})",
            tag, vi, a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8],
            asm.vessels[vi].state.vel.x, asm.vessels[vi].state.vel.y, asm.vessels[vi].state.vel.z,
            asm.vessels[vi].state.omega.x, asm.vessels[vi].state.omega.y, asm.vessels[vi].state.omega.z,
        );
    };
    dump_r("t0-F1".into(), &sim.asm, shells[0].0);
    dump_r("t0-F2".into(), &sim.asm, shells[1].0);
    let la0 = long_axis(&sim.asm, shells[0].0);
    let la1 = long_axis(&sim.asm, shells[1].0);
    let dot01 = la0[0] * la1[0] + la0[1] * la1[1] + la0[2] * la1[2];
    let ra0 = radial_axis(&sim.asm, shells[0].0);
    let ra1 = radial_axis(&sim.asm, shells[1].0);
    let rdot01 = ra0[0] * ra1[0] + ra0[1] * ra1[1] + ra0[2] * ra1[2];
    println!(
        "  姿态取证 t=+.02s F1长轴=({:.4},{:.4},{:.4}) F2长轴=({:.4},{:.4},{:.4}) dot={:.4} | F1径=({:.4},{:.4},{:.4}) F2径=({:.4},{:.4},{:.4}) 径dot={:.4}",
        la0[0], la0[1], la0[2], la1[0], la1[1], la1[2], dot01,
        ra0[0], ra0[1], ra0[2], ra1[0], ra1[1], ra1[2], rdot01
    );
    dump_r("t1-F1".into(), &sim.asm, shells[0].0);
    dump_r("t1-F2".into(), &sim.asm, shells[1].0);
    let mut worst_dot = dot01;
    for step in 0..100usize {
        let _ = tick(&mut clock, &mut sim, true, &mut queue);
        if step % 25 == 24 {
            let la0 = long_axis(&sim.asm, shells[0].0);
            let la1 = long_axis(&sim.asm, shells[1].0);
            let dd = la0[0] * la1[0] + la0[1] * la1[1] + la0[2] * la1[2];
            worst_dot = worst_dot.min(dd);
            let ra0 = radial_axis(&sim.asm, shells[0].0);
            let ra1 = radial_axis(&sim.asm, shells[1].0);
            let rd = ra0[0] * ra1[0] + ra0[1] * ra1[1] + ra0[2] * ra1[2];
            println!(
                "  姿态取证 t={:.2}s F1长轴=({:.4},{:.4},{:.4}) F2长轴=({:.4},{:.4},{:.4}) dot={:.4} | 径dot={:.4}",
                clock.sim_t_secs(), la0[0], la0[1], la0[2], la1[0], la1[1], la1[2], dd, rd
            );
        }
    }
    println!(
        "JETTISON_ATTITUDE={}",
        if worst_dot > 0.99 { "SYMMETRIC_OK" } else { "ATTITUDE_DIVERGED" }
    );
}
