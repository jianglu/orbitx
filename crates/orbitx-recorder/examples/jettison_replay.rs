//! 抛罩方向黑匣子回放：读用户染色飞行的 .orec 段，取 F1/F2 分离瞬间前后
//! 轨迹，帧自由判据 = 各瓣位移在「分离瞬间两瓣连线轴」上的投影（外摆双正 /
//! 交叉一负）。
use orbitx_recorder::segment::decode_segment;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir = args.get(1).cloned().expect("usage: jettison_replay <record_dir>");
    let mut segs: Vec<String> = std::fs::read_dir(&dir)
        .expect("dir")
        .filter_map(|e| {
            let p = e.ok()?.path();
            let n = p.file_name()?.to_string_lossy().to_string();
            n.starts_with("seg_").then(|| p.to_string_lossy().to_string())
        })
        .collect();
    segs.sort();

    let mut names: Vec<(u32, String)> = Vec::new();
    let mut tracked: Option<(u32, u32, [f64; 3], [f64; 3])> = None; // (f1,f2,axis@det,ignore)
    let mut axis = [0.0f64; 3];
    let mut f1_0 = [0.0f64; 3];
    let mut f2_0 = [0.0f64; 3];
    let mut det_t = 0u64;
    let mut samples: Vec<(u64, f64, f64)> = Vec::new();

    for seg in &segs {
        let frames = match decode_segment(std::path::Path::new(seg)) {
            Ok(f) => f,
            Err(_) => continue,
        };
        for fr in frames {
            match fr {
                orbitx_recorder::RecorderFrame::SessionStart(s) => {
                    names = s
                        .vessels
                        .iter()
                        .map(|v| (v.index, v.name.clone()))
                        .collect();
                    println!("session vessels: {:?}", names);
                }
                orbitx_recorder::RecorderFrame::Step(step) => {
                    let body = |idx: u32| -> Option<[f64; 3]> {
                        step.bodies
                            .iter()
                            .find(|b| b.index == idx)
                            .map(|b| b.state.pos)
                    };
                    let f1 = names.iter().find(|(_, n)| n == "F1").map(|(i, _)| *i);
                    let f2 = names.iter().find(|(_, n)| n == "F2").map(|(i, _)| *i);
                    let (Some(i1), Some(i2)) = (f1, f2) else { continue };
                    if tracked.is_none() && !step.separated.is_empty() {
                        // 分离步：锁定轴与零点
                        if let (Some(a), Some(b)) = (body(i1), body(i2)) {
                            let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
                            let len =
                                (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-9);
                            axis = [d[0] / len, d[1] / len, d[2] / len];
                            f1_0 = a;
                            f2_0 = b;
                            det_t = step.sim_t;
                            tracked = Some((i1, i2, axis, [0.0; 3]));
                            println!(
                                "分离 @ sim_t={}ms axis=({:.4},{:.4},{:.4}) |F1F2|0={:.3}",
                                det_t, axis[0], axis[1], axis[2], len
                            );
                        }
                    }
                    // 体固系侧向取证：F1/F2 在 S1 体固系的 x/y/z 偏移——
                    // 对照 scene.toml（F1=+z 1.34 / F2=−z）：z 号反了 = 运行时
                    // 布局把体放到了视觉对面 → detach 瞬间节点吸附跳边（交叉根因）。
                    if !step.separated.is_empty() {
                        if let (Some(s1b), Some(f1b), Some(f2b)) = (
                            step.bodies.iter().find(|b| b.index == 0),
                            step.bodies.iter().find(|b| b.index == i1),
                            step.bodies.iter().find(|b| b.index == i2),
                        ) {
                            let rel = |b: &orbitx_recorder::VesselBody| {
                                let d = [
                                    b.state.pos[0] - s1b.state.pos[0],
                                    b.state.pos[1] - s1b.state.pos[1],
                                    b.state.pos[2] - s1b.state.pos[2],
                                ];
                                let r = &s1b.state.rot;
                                // 体固系 = rᵀ·d（行主序 rot：world = r·body）
                                [
                                    r[0] * d[0] + r[3] * d[1] + r[6] * d[2],
                                    r[1] * d[0] + r[4] * d[1] + r[7] * d[2],
                                    r[2] * d[0] + r[5] * d[1] + r[8] * d[2],
                                ]
                            };
                            let rf = rel(f1b);
                            let rb = rel(f2b);
                            println!(
                                "体固系偏移 S1→F1=({:.3},{:.3},{:.3}) S1→F2=({:.3},{:.3},{:.3})",
                                rf[0], rf[1], rf[2], rb[0], rb[1], rb[2]
                            );
                        }
                    }
                    // 姿态取证：分离步 + 首拍打印 F1/F2 旋转矩阵（9 元素行主序）
                    // ——若含 180° 翻转（对角含 −1），detach 瞬间视觉吸附即整瓣翻转。
                    if tracked.is_some() && step.sim_t == det_t {
                        for (idx, nm) in [(i1, "F1"), (i2, "F2")] {
                            if let Some(b) = step.bodies.iter().find(|b| b.index == idx) {
                                let r = &b.state.rot;
                                println!(
                                    "{} rot=[{:.3},{:.3},{:.3} | {:.3},{:.3},{:.3} | {:.3},{:.3},{:.3}]",
                                    nm, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]
                                );
                            }
                        }
                    }
                    if tracked.is_some() && step.sim_t >= det_t && step.sim_t <= det_t + 3000 {
                        if let (Some(a), Some(b)) = (body(i1), body(i2)) {
                            let d1 = [
                                a[0] - f1_0[0],
                                a[1] - f1_0[1],
                                a[2] - f1_0[2],
                            ];
                            let d2 = [
                                b[0] - f2_0[0],
                                b[1] - f2_0[1],
                                b[2] - f2_0[2],
                            ];
                            let s1 = d1[0] * axis[0] + d1[1] * axis[1] + d1[2] * axis[2];
                            let s2 = -(d2[0] * axis[0] + d2[1] * axis[1] + d2[2] * axis[2]);
                            if step.sim_t % 200 < 20 {
                                println!(
                                    "t+{}ms  红(F1)·axis={:+.3}  蓝(F2)·own={:+.3}",
                                    step.sim_t - det_t,
                                    s1,
                                    s2
                                );
                                samples.push((step.sim_t - det_t, s1, s2));
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    if let Some(last) = samples.last() {
        let ok = last.1 > 0.5 && last.2 > 0.5;
        println!(
            "VERDICT {}（红投影 {:+.2} / 蓝投影 {:+.2}；双正=各自向外，一负=交叉）",
            if ok { "OUTWARD_OK" } else { "CROSSED" },
            last.1,
            last.2
        );
    } else {
        println!("未捕获分离段");
    }
}
