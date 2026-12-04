use super::*;
use crate::stage::StageSpec;
use orbitx_math::{cross, Matrix3, Quat, StateVectors};

fn make_vessel_with_rcs() -> Vessel {
    let mut v = Vessel::from_spec(
        0,
        &StageSpec {
            name: "test",
            dry_mass: 5000.0,
            thrusters: vec![],
            length: 10.0,
            radius: 1.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(5000.0),
        StateVectors {
            pos: Vec3::new(0.0, 0.0, 6_371_000.0),
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            r: Matrix3::IDENTITY,
            q: Quat::IDENTITY,
        },
    );
    add_default_rcs(&mut v, 5.0, 10_000.0);
    v
}

#[test]
fn default_rcs_layout_12_thrusters() {
    let v = make_vessel_with_rcs();
    assert_eq!(v.thrusters.len(), 12, "should have 12 RCS thrusters");
    assert_eq!(
        v.thruster_groups.len(),
        12,
        "should have 12 thruster groups"
    );
}

/// 六旋转组力矩方向断言（2026-12-04 力矩方向修复的封堵网洞；正确叉乘序
/// τ = r×F，原测试 F×r 顺序颠倒恰好掩盖了「六组力矩同号 → 单向执行器」
/// 的移植退化）。组语义：俯仰→X 轴、偏航→Y 轴、滚转→Z 轴，正/负组力矩
/// 反向成对——每轴双向可执行。
#[test]
fn rcs_rotation_groups_torque_directions() {
    let v = make_vessel_with_rcs();
    // (组, 主导轴, 期望符号)：修复后布局
    // PitchUp(z=+s,+Y)→−X / PitchDown(z=−s,+Y)→+X
    // YawLeft(z=+s,−X)→−Y / YawRight(z=−s,−X)→+Y
    // BankLeft(x=+s,+Y)→+Z / BankRight(x=−s,+Y)→−Z
    let cases = [
        (ThrusterGroupType::AttPitchUp, 0, -1.0),
        (ThrusterGroupType::AttPitchDown, 0, 1.0),
        (ThrusterGroupType::AttYawLeft, 1, -1.0),
        (ThrusterGroupType::AttYawRight, 1, 1.0),
        (ThrusterGroupType::AttBankLeft, 2, 1.0),
        (ThrusterGroupType::AttBankRight, 2, -1.0),
    ];
    let mut taus = Vec::new();
    for (gt, axis, sign) in cases {
        let group = v
            .thruster_groups
            .iter()
            .find(|g| g.group_type == gt)
            .unwrap();
        let mut tau = Vec3::ZERO;
        for &idx in &group.thruster_indices {
            let t = &v.thrusters[idx];
            let f = t.base_dir * t.max_thrust;
            tau = tau + cross(t.pos, f); // τ = r×F（力矩正确叉乘序）
        }
        let comp = [tau.x, tau.y, tau.z][axis];
        assert!(
            comp * sign > 1.0,
            "{gt:?} 应产生轴 {axis} 符号 {sign} 的力矩，got {tau:?}"
        );
        // 主导性：本轴分量远大于其余两轴（力偶无净力泄漏到别的轴）。
        for (ai, a) in [tau.x, tau.y, tau.z].iter().enumerate() {
            if ai != axis {
                assert!(
                    a.abs() < 1e-9,
                    "{gt:?} 不应产生轴 {ai} 分量，got {tau:?}"
                );
            }
        }
        taus.push((gt, tau));
    }
    // 正/负组反向成对（同轴双向执行器成立）。
    let pairs = [
        (ThrusterGroupType::AttPitchUp, ThrusterGroupType::AttPitchDown),
        (ThrusterGroupType::AttYawLeft, ThrusterGroupType::AttYawRight),
        (ThrusterGroupType::AttBankLeft, ThrusterGroupType::AttBankRight),
    ];
    for (pos, neg) in pairs {
        let tp = taus.iter().find(|(g, _)| *g == pos).unwrap().1;
        let tn = taus.iter().find(|(g, _)| *g == neg).unwrap().1;
        assert!(
            (tp + tn).length() < 1e-9,
            "{pos:?} 与 {neg:?} 力矩应反向成对：{tp:?} vs {tn:?}"
        );
    }
}

#[test]
fn rcs_translation_produces_no_torque() {
    let v = make_vessel_with_rcs();
    for gt in [
        ThrusterGroupType::AttRight,
        ThrusterGroupType::AttUp,
        ThrusterGroupType::AttForward,
    ] {
        let group = v
            .thruster_groups
            .iter()
            .find(|g| g.group_type == gt)
            .unwrap();
        let idx = group.thruster_indices[0];
        let t = &v.thrusters[idx];
        let f = t.base_dir * t.max_thrust;
        let tau = cross(f, t.pos);
        assert!(
            tau.length() < 1e-9,
            "translation group {:?} should not produce torque: {:?}",
            gt,
            tau
        );
    }
}

#[test]
fn group_level_clamps_0_to_1() {
    let mut v = make_vessel_with_rcs();
    set_group_level(&mut v, ThrusterGroupType::AttPitchUp, 2.0);
    let level = get_group_level(&v, ThrusterGroupType::AttPitchUp);
    assert!(level <= 1.0, "level should clamp to 1.0: {level}");
    set_group_level(&mut v, ThrusterGroupType::AttPitchUp, -1.0);
    let level = get_group_level(&v, ThrusterGroupType::AttPitchUp);
    assert!(level >= 0.0, "level should clamp to 0.0: {level}");
}

#[test]
fn set_attitude_rot_pitch() {
    let mut v = make_vessel_with_rcs();
    set_attitude_rot(&mut v, RotAxis::Pitch, 0.5);
    assert!((get_group_level(&v, ThrusterGroupType::AttPitchUp) - 0.5).abs() < 1e-10);
    assert!(get_group_level(&v, ThrusterGroupType::AttPitchDown).abs() < 1e-10);
    set_attitude_rot(&mut v, RotAxis::Pitch, -0.3);
    assert!(get_group_level(&v, ThrusterGroupType::AttPitchUp).abs() < 1e-10);
    assert!((get_group_level(&v, ThrusterGroupType::AttPitchDown) - 0.3).abs() < 1e-10);
}

#[test]
fn set_attitude_lin_y() {
    let mut v = make_vessel_with_rcs();
    set_attitude_lin(&mut v, LinAxis::Y, 0.8);
    assert!((get_group_level(&v, ThrusterGroupType::AttUp) - 0.8).abs() < 1e-10);
    assert!(get_group_level(&v, ThrusterGroupType::AttDown).abs() < 1e-10);
}
