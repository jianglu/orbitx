//! 录像对账：F1/S1 位置差随时间曲线——定位真机「抛罩瞬间下移 5.26m」的
//! 发生时刻（分离步前后 + 全程采样）。只读，不改仿真。
use orbitx_recorder::SessionReader;
use std::collections::HashMap;
use std::path::PathBuf;

fn main() {
    let dir = std::env::args().nth(1).expect("usage: record_dump <record_dir>");
    let reader = SessionReader::open(&PathBuf::from(&dir)).expect("open record");
    let frames = reader.frames().expect("frames");

    let mut idx_by_name: HashMap<String, u32> = HashMap::new();
    let mut sep_printed = false;
    let mut last_bucket = 0u64;
    for f in &frames {
        match f {
            orbitx_recorder::RecorderFrame::SessionStart(s) => {
                for v in &s.vessels {
                    idx_by_name.insert(v.name.clone(), v.index);
                }
                println!("session: vessels={:?} sim_dt={}", idx_by_name, s.sim_dt_ms);
            }
            orbitx_recorder::RecorderFrame::Step(st) => {
                // 分离步：前后各打一条 d(F1,S1)/d(F2,S1)
                if !st.separated.is_empty() && !sep_printed {
                    sep_printed = true;
                    println!("=== 分离步 sim_t={} separated={:?} ===", st.sim_t, st.separated);
                    for b in &st.bodies {
                        let a = b.state.rot;
                        println!(
                            "  [sep帧] v{} ({}) det={} pos=({:.3},{:.3},{:.3}) vel=({:.3},{:.3},{:.3}) rot=[{:.4},{:.4},{:.4};{:.4},{:.4},{:.4};{:.4},{:.4},{:.4}]",
                            b.index, b.name, b.detached,
                            b.state.pos[0], b.state.pos[1], b.state.pos[2],
                            b.state.vel[0], b.state.vel[1], b.state.vel[2],
                            a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8],
                        );
                    }
                }
                if st.sim_t >= 431_900 && st.sim_t <= 432_200 {
                    for b in &st.bodies {
                        if b.index == 0 || b.index == 2 {
                            println!(
                                "  [细] t={:.3} v{} det={} pos=({:.3},{:.3},{:.3}) vel=({:.3},{:.3},{:.3})",
                                st.sim_t as f64 / 1000.0, b.index, b.detached,
                                b.state.pos[0], b.state.pos[1], b.state.pos[2],
                                b.state.vel[0], b.state.vel[1], b.state.vel[2],
                            );
                        }
                    }
                }
                if !st.separated.is_empty() || st.sim_t / 5000 > last_bucket {
                    last_bucket = st.sim_t / 5000;
                    let get = |name: &str| -> Option<[f64; 3]> {
                        let i = *idx_by_name.get(name)?;
                        st.bodies.iter().find(|b| b.index == i).map(|b| b.state.pos)
                    };
                    let (Some(s1), Some(f1), Some(f2)) = (get("S1"), get("F1"), get("F2")) else {
                        continue;
                    };
                    let d1 = [
                        f1[0] - s1[0],
                        f1[1] - s1[1],
                        f1[2] - s1[2],
                    ];
                    let d2 = [
                        f2[0] - s1[0],
                        f2[1] - s1[1],
                        f2[2] - s1[2],
                    ];
                    let n1 = (d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2]).sqrt();
                    let n2 = (d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2]).sqrt();
                    println!(
                        "  t={:.2}s d(F1,S1)=({:.3},{:.3},{:.3}) |{:.3}|  d(F2,S1)=|{:.3}|",
                        st.sim_t as f64 / 1000.0,
                        d1[0], d1[1], d1[2], n1, n2,
                    );
                }
            }
            _ => {}
        }
    }
}
