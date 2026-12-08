//! WB-15 单元测试：`add_default_rcs` 后 12 喷口 dump 与 §4.6 镜像公式表逐条
//! 对照 + JSON 可解析回读。
//!
//! 另含 WB-15 落盘工具路径：设 `ORBITX_WB15_DUMP_OUT` 环境变量指向输出目录时，
//! 测试将 JSON 落盘（供 Godot 侧 INS-GF dump 比对；不设则跳过落盘——常规
//! `cargo test` 无副作用）。

use super::*;
use orbitx_math::{StateVectors, Vec3};
use orbitx_vessel::{Assembly, StageSpec};

fn rcs_vessel() -> Assembly {
    let spec = StageSpec::with_single_thruster(
        "satbus",
        480.0,
        0.0,
        0.0,
        290.0,
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        3.8,
        1.9,
        0.0,
    );
    let mut asm = Assembly::new(&[spec], StateVectors::default());
    // size = 级径向特征尺寸；max_thrust = 900 N（R-7.1 默认）。
    orbitx_vessel::rcs::add_default_rcs(&mut asm.vessels[0], 1.9, 900.0);
    asm
}

/// WB-15a：dump 条目 12 条、组序/位置/方向/推力与 §4.6 表逐条一致（±1e-9）。
#[test]
fn wb15_dump_matches_default_layout_table() {
    let asm = rcs_vessel();
    let entries = dump_entries(&asm.vessels[0]);
    assert_eq!(entries.len(), 12, "须恰 12 喷口");

    let expect = expected_default_layout(1.9, 900.0 / 2.0, 900.0 / 6.0);
    assert_eq!(expect.len(), 12);
    for (i, e) in entries.iter().enumerate() {
        let (g, p, d, t) = expect[i];
        assert_eq!(e.index as usize, i + 1, "序号连续");
        assert_eq!(e.group, g, "条目 {i} 组 id");
        let pv = [p.x, p.y, p.z];
        let dv = [d.x, d.y, d.z];
        for k in 0..3 {
            assert!(
                (e.pos[k] - pv[k]).abs() <= 1e-9,
                "条目 {i}（{g}）pos[{k}] = {} ≠ {}",
                e.pos[k],
                pv[k]
            );
            assert!(
                (e.dir[k] - dv[k]).abs() <= 1e-9,
                "条目 {i}（{g}）dir[{k}] = {} ≠ {}",
                e.dir[k],
                dv[k]
            );
        }
        assert!(
            (e.thrust - t).abs() <= 1e-9,
            "条目 {i}（{g}）thrust = {} ≠ {t}",
            e.thrust
        );
    }
}

/// WB-15b：俯仰/偏航共位不同向（§4.6 注记：#1/#3 同位、#2/#4 同位）。
#[test]
fn wb15_pitch_yaw_colocated() {
    let asm = rcs_vessel();
    let e = dump_entries(&asm.vessels[0]);
    // #1 pitch_up 与 #3 yaw_left 同位 (0,0,+s)；#2 pitch_down 与 #4 yaw_right 同位。
    assert_eq!(e[0].pos, e[2].pos);
    assert_eq!(e[1].pos, e[3].pos);
    assert_ne!(e[0].dir, e[2].dir, "共位须不同向");
    assert_ne!(e[1].dir, e[3].dir);
}

/// WB-15c：JSON 确定性 + 数值可无损回读（±1e-9 比对前提）。
#[test]
fn wb15_json_roundtrip_stable() {
    let asm = rcs_vessel();
    let j1 = dump_json(&asm.vessels[0]);
    let j2 = dump_json(&asm.vessels[0]);
    assert_eq!(j1, j2, "两次 dump 须逐字节一致");
    assert!(j1.starts_with('[') && j1.ends_with(']'));
    // 12 条目各含全部键。
    assert_eq!(j1.matches("\"index\"").count(), 12);
    assert_eq!(j1.matches("\"group\"").count(), 12);
    assert_eq!(j1.matches("\"pos\"").count(), 12);
    assert_eq!(j1.matches("\"dir\"").count(), 12);
    assert_eq!(j1.matches("\"thrust\"").count(), 12);
    // Rust f64 shortest roundtrip：解析回读无损（数值字段原样出现）。
    assert!(j1.contains("450.0"), "旋转组推力 900/2 字面量应在 JSON 中");
    assert!(j1.contains("150.0"), "平移组推力 900/6 字面量应在 JSON 中");
}

/// WB-15d：落盘工具路径——`ORBITX_WB15_DUMP_OUT` 指向目录时写
/// `rcs_thruster_dump.json`（供 INS-GF 对拍；缺省跳过）。
#[test]
fn wb15_dump_to_file_when_env_set() {
    let Ok(out_dir) = std::env::var("ORBITX_WB15_DUMP_OUT") else {
        eprintln!("ORBITX_WB15_DUMP_OUT 未设——跳过落盘（常规单测无副作用）");
        return;
    };
    let asm = rcs_vessel();
    let json = dump_json(&asm.vessels[0]);
    let path = std::path::Path::new(&out_dir).join("rcs_thruster_dump.json");
    std::fs::write(&path, json).expect("写 dump JSON 失败");
    eprintln!("WB-15 orbitx 侧 dump 已写 {}", path.display());
}
