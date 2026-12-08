#[cfg(test)]
mod tests {
    use crate::*;
    use orbitx_math::{StateVectors, Vec3};

    fn falcon9() -> Vec<StageSpec> {
        presets::falcon9()
    }

    fn tvc_thruster(thrust: f64, pos: Vec3, max_gimbal: f64, max_gimbal_rate: f64) -> ThrusterSpec {
        ThrusterSpec {
            pos,
            dir: Vec3::new(0.0, 1.0, 0.0),
            thrust,
            isp: 300.0,
            max_gimbal,
            max_gimbal_rate,
            gimbal_axis: Vec3::new(1.0, 0.0, 0.0),
            ..Default::default()
        }
    }

    /// 断言两个 Assembly 的活动级状态在所有分量上逐位（bit）相等。
    ///
    /// 这是可复现性的严格标准：确定性意味着完全相同的浮点位模式，而非仅
    /// 容差内接近。比较 pos/vel/omega（各 3 分量）+ q（4 分量）= 13 个 f64。
    fn assert_states_identical(a: &Assembly, b: &Assembly, ctx: &str) {
        let s1 = a.vessels[a.active].state;
        let s2 = b.vessels[b.active].state;
        let pairs = [
            ("pos.x", s1.pos.x, s2.pos.x),
            ("pos.y", s1.pos.y, s2.pos.y),
            ("pos.z", s1.pos.z, s2.pos.z),
            ("vel.x", s1.vel.x, s2.vel.x),
            ("vel.y", s1.vel.y, s2.vel.y),
            ("vel.z", s1.vel.z, s2.vel.z),
            ("omega.x", s1.omega.x, s2.omega.x),
            ("omega.y", s1.omega.y, s2.omega.y),
            ("omega.z", s1.omega.z, s2.omega.z),
            ("q.vx", s1.q.vx, s2.q.vx),
            ("q.vy", s1.q.vy, s2.q.vy),
            ("q.vz", s1.q.vz, s2.q.vz),
            ("q.s", s1.q.s, s2.q.s),
        ];
        for (name, v1, v2) in pairs {
            assert_eq!(
                v1.to_bits(),
                v2.to_bits(),
                "{ctx}: {name} 不一致: {v1} vs {v2}"
            );
        }
    }

    /// 断言两个 Assembly 的燃料质量逐位相等（所有级）。
    fn assert_fuel_identical(a: &Assembly, b: &Assembly, ctx: &str) {
        assert_eq!(a.vessels.len(), b.vessels.len(), "{ctx}: 级数不一致");
        for (i, (va, vb)) in a.vessels.iter().zip(b.vessels.iter()).enumerate() {
            assert_eq!(
                va.fuel_mass().to_bits(),
                vb.fuel_mass().to_bits(),
                "{ctx}: 第{i}级燃料不一致: {} vs {}",
                va.fuel_mass(),
                vb.fuel_mass()
            );
        }
    }

    #[test]
    fn total_mass() {
        let asm = Assembly::new(&falcon9(), StateVectors::default());
        // S1: 25600 + 411000 = 436600
        // S2: 4000 + 107500 = 111500
        // Payload: 22800
        let expected = 436_600.0 + 111_500.0 + 22_800.0;
        assert!(
            (asm.total_mass() - expected).abs() < 0.1,
            "总质量: {} vs 期望 {}",
            asm.total_mass(),
            expected
        );
    }

    #[test]
    fn falcon9_s1_loads_grid_fins() {
        let spec = falcon9();
        assert_eq!(spec[0].lifting_surfaces.len(), 4);
        assert_eq!(
            spec[0].lifting_surfaces[0].kind,
            orbitx_dynamics::FinKind::Grid
        );
        let asm = Assembly::new(&spec, StateVectors::default());
        assert_eq!(asm.vessels[0].lifting_surfaces.len(), 4);
    }

    #[test]
    fn stage_count() {
        let asm = Assembly::new(&falcon9(), StateVectors::default());
        assert_eq!(asm.stage_count(), 3);
    }

    #[test]
    fn separation_reduces_stages() {
        let mut asm = Assembly::new(&falcon9(), StateVectors::default());
        assert_eq!(asm.stage_count(), 3);
        asm.separate_stage();
        assert_eq!(asm.stage_count(), 2);
        assert_eq!(asm.active_name(), "F9-S2");
    }

    #[test]
    fn double_separation() {
        let mut asm = Assembly::new(&falcon9(), StateVectors::default());
        asm.separate_stage();
        asm.separate_stage();
        assert_eq!(asm.stage_count(), 1);
        assert_eq!(asm.active_name(), "Payload");
    }

    #[test]
    fn no_separation_when_one_stage() {
        let mut asm = Assembly::new(&falcon9(), StateVectors::default());
        asm.separate_stage();
        asm.separate_stage();
        let active = asm.active;
        asm.separate_stage(); // 不应崩溃
        assert_eq!(asm.active, active);
        assert_eq!(asm.stage_count(), 1);
    }

    #[test]
    fn fuel_consumption() {
        let mut asm = Assembly::new(&falcon9(), StateVectors::default());
        // 本测试验证瞬时满推下的真空质量流；关掉斜坡以免平均开度 < 1。
        for v in &mut asm.vessels {
            for t in &mut v.thrusters {
                t.throttle_rate = 0.0;
            }
        }
        asm.set_throttle(1.0);
        let fuel_before = asm.total_fuel();
        // 1 秒，无引力。
        asm.step(1.0, StepEnv::primary0(&[]));
        let fuel_after = asm.total_fuel();
        assert!(
            fuel_after < fuel_before,
            "燃料应减少: {} -> {}",
            fuel_before,
            fuel_after
        );
        // 真空：9 × Merlin 914 kN / Isp 311 s（无大气时 p=0）
        let thrust_vac = 9.0 * 914_000.0;
        let expected_rate = thrust_vac / (311.0 * thruster::G0);
        let actual_rate = fuel_before - fuel_after;
        let rel_err = (actual_rate - expected_rate).abs() / expected_rate;
        // RK4 积分 + 燃料在步末一次性扣除，与连续消耗有轻微差异。
        assert!(
            rel_err < 0.15,
            "消耗率误差 {rel_err}: {actual_rate} vs {expected_rate}"
        );
    }

    #[test]
    fn dock_connections() {
        let asm = Assembly::new(&falcon9(), StateVectors::default());
        // S1 顶端口应连接到 S2 底端口。
        let s1 = &asm.vessels[0];
        let s2 = &asm.vessels[1];
        assert!(s1.docks[1].connected_to.is_some(), "S1 顶端口应已连接");
        assert!(s2.docks[0].connected_to.is_some(), "S2 底端口应已连接");
        // 验证连接目标是正确的 ID。
        let (s1_conn_id, _) = s1.docks[1].connected_to.unwrap();
        assert_eq!(s1_conn_id, s2.id);
    }

    #[test]
    fn separation_breaks_docks() {
        let mut asm = Assembly::new(&falcon9(), StateVectors::default());
        asm.separate_stage();
        // S1 应被标记为 detached。
        assert!(asm.vessels[0].detached);
        // S2 底端口应断开。
        let s2 = &asm.vessels[1];
        assert!(s2.docks[0].connected_to.is_none(), "S2 底端口应已断开");
    }

    #[test]
    fn throttle_clamps() {
        let mut asm = Assembly::new(&falcon9(), StateVectors::default());
        asm.set_throttle(1.5); // 超范围
        for v in &asm.vessels {
            if !v.detached {
                for t in &v.thrusters {
                    assert!(t.level_cmd <= 1.0);
                    assert!(t.level <= 1.0);
                }
            }
        }
    }

    #[test]
    fn saturn_v_mass() {
        let specs = presets::saturn_v();
        let asm = Assembly::new(&specs, StateVectors::default());
        // S-IC: 130000 + 2150000 = 2280000
        // S-II: 36000 + 440000 = 476000
        // S-IVB: 10000 + 110000 = 120000
        // CSM-LM: 45000
        let expected = 2_280_000.0 + 476_000.0 + 120_000.0 + 45_000.0;
        assert!(
            (asm.total_mass() - expected).abs() < 0.1,
            "Saturn V 总质量: {} vs 期望 {}",
            asm.total_mass(),
            expected
        );
    }

    #[test]
    fn composite_pmi_is_axisymmetric() {
        // Falcon 9 各级都是圆截面（pmi.x == pmi.z），同轴堆叠后组合体也应
        // 保持 pmi.x == pmi.z（绕纵轴对称）。
        let asm = Assembly::new(&falcon9(), StateVectors::default());
        let pmi = asm.composite_pmi();
        assert!(
            (pmi.x - pmi.z).abs() < 1.0,
            "组合体应保持轴向对称: pmi.x={} pmi.z={}",
            pmi.x,
            pmi.z
        );
        // 轴向惯量（Y）应远小于横向（X/Z），因为火箭细长。
        assert!(
            pmi.y < pmi.x,
            "轴向惯量应小于横向: pmi.y={} pmi.x={}",
            pmi.y,
            pmi.x
        );
    }

    #[test]
    fn gimbal_deflection_produces_angular_acceleration() {
        // 端到端：施加 gimbal 偏转 → 推力偏心 → 产生力矩 → 角速度变化。
        // 单级火箭，全油门，gimbal 设为最大偏转，积分若干步后角速度应非零。
        use orbitx_math::{Matrix3, Quat, Vec3};
        let spec = StageSpec {
            name: "test",
            dry_mass: 1000.0,
            thrusters: vec![tvc_thruster(
                200_000.0,
                Vec3::new(0.0, -5.0, 0.0),
                0.2,
                100.0,
            )],
            length: 10.0,
            radius: 1.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(5000.0);
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 6_371_000.0),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        asm.set_throttle(1.0);
        // 设置 gimbal 到最大偏转。
        for v in &mut asm.vessels {
            for t in &mut v.thrusters {
                t.set_gimbal(0.2);
            }
        }
        let omega_before = asm.vessels[0].state.omega.x;
        // 积分 0.5 秒（无引力体，纯推力力矩）。
        asm.step(0.5, StepEnv::primary0(&[]));
        let omega_after = asm.vessels[0].state.omega.x;
        assert!(
            omega_after.abs() > omega_before.abs(),
            "gimbal 偏转应产生角加速度: ω_before={} ω_after={}",
            omega_before,
            omega_after
        );
        assert!(
            omega_after.abs() > 1e-6,
            "角速度应明显非零: {}",
            omega_after
        );
    }

    #[test]
    fn no_gimbal_no_angular_motion() {
        // 对照组：gimbal=0（推力对准质心）→ 无力矩 → 角速度保持零。
        use orbitx_math::{Matrix3, Quat, Vec3};
        let spec = StageSpec {
            name: "test",
            dry_mass: 1000.0,
            thrusters: vec![tvc_thruster(200_000.0, Vec3::new(0.0, -5.0, 0.0), 0.2, 0.0)],
            length: 10.0,
            radius: 1.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(5000.0);
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 6_371_000.0),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        asm.set_throttle(1.0);
        // gimbal 保持 0（默认）。
        asm.step(0.5, StepEnv::primary0(&[]));
        let omega = asm.vessels[0].state.omega;
        assert!(
            omega.length() < 1e-9,
            "无 gimbal 偏转时角速度应为零: {:?}",
            omega
        );
    }

    /// 端到端：发射台垂直姿态 + engine_dir=+Y + 推力 → 火箭应沿径向向上加速。
    /// 验证推力方向链路：base_dir(+Y) 经 launch_attitude 旋转 → 世界 +Z（径向）。
    #[test]
    fn vertical_thrust_accelerates_upward() {
        use orbitx_math::{cross, dot, mul, Matrix3, Quat, Vec3};
        let spec = StageSpec::with_single_thruster(
            "test",
            1000.0,
            5000.0,
            200_000.0,
            300.0,
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            10.0,
            1.0,
            0.0,
        );
        // 发射点在 +Z 轴：pos=(0,0,Re)，径向 up=+Z。
        let pos = Vec3::new(0.0, 0.0, 6_371_000.0);
        let up = pos * (1.0 / pos.length());
        // 构造 launch_attitude：体 +Y 对齐 up（+Z）。
        let ref_axis = Vec3::new(0.0, 1.0, 0.0);
        let bx = cross(up, ref_axis).unit();
        let bz = cross(bx, up).unit();
        let by = up;
        let rot = Matrix3::new(bx.x, by.x, bz.x, bx.y, by.y, bz.y, bx.z, by.z, bz.z);
        let q = Quat::from_matrix(rot);

        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos,
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: rot,
                q,
            },
        );
        asm.set_throttle(1.0);
        asm.step(1.0, StepEnv::primary0(&[])); // 无引力，纯推力

        let vel = asm.vessels[0].state.vel;
        let v_radial = dot(vel, up);
        // 推力 200kN / 质量 6000kg ≈ 33 m/s² × 1s → 径向速度应明显为正。
        assert!(
            v_radial > 10.0,
            "火箭应沿径向向上加速，v_radial={}",
            v_radial
        );
        // 切向分量应接近零（无水平漂移）。
        let v_tan = vel - up * v_radial;
        assert!(v_tan.length() < 1.0, "不应有显著水平速度: {:?}", v_tan);
        // 角速度应保持零（推力对准质心）。
        assert!(
            asm.vessels[0].state.omega.length() < 1e-6,
            "垂直推力不应产生角速度"
        );
        let _ = mul;
    }

    /// TVC 方向：正 gimbal 偏转应使火箭俯仰角增大（姿态前倾）。
    /// 验证控制闭环符号正确——若反了，重力转向会让火箭朝错误方向翻滚。
    #[test]
    fn tvc_positive_gimbal_increases_pitch() {
        use orbitx_math::{cross, dot, mul, Matrix3, Quat, Vec3};
        let spec = StageSpec {
            name: "test",
            dry_mass: 1000.0,
            thrusters: vec![tvc_thruster(
                200_000.0,
                Vec3::new(0.0, -5.0, 0.0),
                0.2,
                100.0,
            )],
            length: 10.0,
            radius: 1.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(5000.0);
        let pos = Vec3::new(0.0, 0.0, 6_371_000.0);
        let up = pos * (1.0 / pos.length());
        let ref_axis = Vec3::new(0.0, 1.0, 0.0);
        let bx = cross(up, ref_axis).unit();
        let bz = cross(bx, up).unit();
        let by = up;
        let rot = Matrix3::new(bx.x, by.x, bz.x, bx.y, by.y, bz.y, bx.z, by.z, bz.z);
        let q = Quat::from_matrix(rot);

        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos,
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: rot,
                q,
            },
        );
        asm.set_throttle(1.0);

        // 当前俯仰角（体 +Y 与径向的夹角）。
        let pitch_of = |a: &Assembly| -> f64 {
            let s = a.vessels[0].state;
            let body_y_world = mul(s.r, Vec3::new(0.0, 1.0, 0.0));
            let radial = s.pos * (1.0 / s.pos.length());
            dot(body_y_world, radial).clamp(-1.0, 1.0).acos()
        };

        let pitch0 = pitch_of(&asm);
        // 正 gimbal 偏转。
        for v in &mut asm.vessels {
            for t in &mut v.thrusters {
                t.set_gimbal(0.15);
            }
        }
        // 积分若干步让姿态演化。
        for _ in 0..10 {
            asm.step(0.05, StepEnv::primary0(&[]));
        }
        let pitch1 = pitch_of(&asm);
        assert!(
            pitch1 > pitch0,
            "正 gimbal 应增大俯仰角: {} -> {}",
            pitch0.to_degrees(),
            pitch1.to_degrees()
        );
        let _ = pitch0;
    }

    /// 可复现性：相同初始条件 + 固定步长，两次运行的最终状态必须逐位相等。
    /// 这依赖物理层是纯函数、单线程、无随机源——逐符号移植 Orbiter 的核心保证。
    #[test]
    fn fixed_dt_is_deterministic() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::Vec3;
        let mk = || {
            let mut a = Assembly::new(&falcon9(), StateVectors::default());
            a.set_throttle(1.0);
            a
        };
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05_f64;

        let mut a1 = mk();
        let mut a2 = mk();
        for _ in 0..100 {
            a1.step(dt, StepEnv::primary0(&[earth.clone()]));
            a2.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        assert_states_identical(&a1, &a2, "固定步长垂直飞行");
        assert_fuel_identical(&a1, &a2, "固定步长垂直飞行");
    }

    /// TVC 活跃（gimbal 偏转驱动姿态演化）下仍需逐位可复现。
    /// 这是最严格的确定性场景——刚体姿态动力学路径必须完全一致。
    #[test]
    fn tvc_active_is_deterministic() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::{cross, dot, mul, Matrix3, Quat, Vec3};
        let mk = || {
            let pos = Vec3::new(0.0, 0.0, 6_371_000.0);
            let up = pos * (1.0 / pos.length());
            let bx = cross(up, Vec3::new(0.0, 1.0, 0.0)).unit();
            let bz = cross(bx, up).unit();
            let rot = Matrix3::new(bx.x, up.x, bz.x, bx.y, up.y, bz.y, bx.z, up.z, bz.z);
            let q = Quat::from_matrix(rot);
            let mut a = Assembly::new(
                &falcon9(),
                StateVectors {
                    pos,
                    vel: Vec3::ZERO,
                    omega: Vec3::ZERO,
                    r: rot,
                    q,
                },
            );
            a.set_throttle(1.0);
            // 固定 gimbal 偏转，驱动 TVC 力矩。
            for v in &mut a.vessels {
                for t in &mut v.thrusters {
                    t.set_gimbal(0.08);
                }
            }
            a
        };
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05_f64;

        let mut a1 = mk();
        let mut a2 = mk();
        for _ in 0..60 {
            a1.step(dt, StepEnv::primary0(&[earth.clone()]));
            a2.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        assert_states_identical(&a1, &a2, "TVC 活跃姿态演化");
    }

    /// 变步长序列（模拟 time_scale 切换）的可复现性。
    /// 相同的 dt 序列 → 相同结果，即使步长在过程中变化。
    #[test]
    fn variable_dt_sequence_is_deterministic() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::Vec3;
        let mk = || {
            let mut a = Assembly::new(&falcon9(), StateVectors::default());
            a.set_throttle(1.0);
            a
        };
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        // 变步长序列：模拟 1x → 2x → 0.5x 切换。
        let dt_seq = [0.05, 0.05, 0.1, 0.1, 0.025, 0.05, 0.1, 0.025, 0.05, 0.05];

        let mut a1 = mk();
        let mut a2 = mk();
        for &dt in &dt_seq {
            for _ in 0..10 {
                a1.step(dt, StepEnv::primary0(&[earth.clone()]));
                a2.step(dt, StepEnv::primary0(&[earth.clone()]));
            }
        }
        assert_states_identical(&a1, &a2, "变步长序列");
        assert_fuel_identical(&a1, &a2, "变步长序列");
    }

    /// 级分离后的确定性：separate_stage 不引入随机性，分离后轨迹仍可复现。
    #[test]
    fn staging_is_deterministic() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::Vec3;
        let mk = || {
            let mut a = Assembly::new(&falcon9(), StateVectors::default());
            a.set_throttle(1.0);
            a
        };
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05_f64;

        let mut a1 = mk();
        let mut a2 = mk();
        for i in 0..200 {
            a1.step(dt, StepEnv::primary0(&[earth.clone()]));
            a2.step(dt, StepEnv::primary0(&[earth.clone()]));
            // 在相同时机分离。
            if i == 50 || i == 120 {
                a1.separate_stage();
                a2.separate_stage();
            }
        }
        assert_eq!(a1.stage_count(), a2.stage_count(), "分离后级数不一致");
        assert_eq!(a1.active, a2.active, "活动级索引不一致");
        assert_states_identical(&a1, &a2, "级分离后");
    }

    /// 所有内置预设火箭都需满足可复现性。
    #[test]
    fn all_presets_are_deterministic() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::Vec3;
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05_f64;
        let presets: Vec<(&str, Vec<StageSpec>)> = vec![
            ("Falcon9", presets::falcon9()),
            ("SaturnV", presets::saturn_v()),
        ];
        for (name, spec) in presets {
            let mk = || {
                let mut a = Assembly::new(&spec, StateVectors::default());
                a.set_throttle(1.0);
                a
            };
            let mut a1 = mk();
            let mut a2 = mk();
            for _ in 0..80 {
                a1.step(dt, StepEnv::primary0(&[earth.clone()]));
                a2.step(dt, StepEnv::primary0(&[earth.clone()]));
            }
            assert_states_identical(&a1, &a2, name);
            assert_fuel_identical(&a1, &a2, name);
        }
    }

    /// 重置（重新创建 Assembly）后从相同初始条件出发，轨迹必须可复现。
    /// 验证 Assembly::new 本身不依赖任何全局/随机状态。
    #[test]
    fn rebuild_produces_identical_trajectory() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::Vec3;
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05_f64;
        let spec = falcon9();

        // 第一次运行。
        let mut a1 = Assembly::new(&spec, StateVectors::default());
        a1.set_throttle(1.0);
        for _ in 0..50 {
            a1.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        let snapshot = a1.vessels[0].state;

        // 重新创建并运行（模拟 reset）。
        let mut a2 = Assembly::new(&spec, StateVectors::default());
        a2.set_throttle(1.0);
        for _ in 0..50 {
            a2.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        assert_states_identical(&a1, &a2, "重建后轨迹");
        let _ = snapshot;
    }

    // ── P1 集成/端到端测试 ──────────────────────────────────────────

    /// Falcon 9 完整上升（含气动），不崩溃。
    #[test]
    fn falcon9_full_ascent_with_aero() {
        use crate::aero::{DragElement, ExponentialAtmosphere};
        use crate::touchdown::TouchdownVertex;
        use orbitx_dynamics::GravBody;
        use orbitx_math::{cross, dot, Matrix3, Quat, Vec3};

        let pos = Vec3::new(0.0, 0.0, 6_371_000.0);
        let up = pos * (1.0 / pos.length());
        let ref_axis = Vec3::new(0.0, 1.0, 0.0);
        let bx = cross(up, ref_axis).unit();
        let bz = cross(bx, up).unit();
        let rot = Matrix3::new(bx.x, up.x, bz.x, bx.y, up.y, bz.y, bx.z, up.z, bz.z);
        let q = Quat::from_matrix(rot);

        let mut asm = Assembly::new(
            &falcon9(),
            StateVectors {
                pos,
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: rot,
                q,
            },
        );
        // 配置气动：简单阻力元件。
        for v in &mut asm.vessels {
            v.dragels.push(DragElement::constant(Vec3::ZERO, 0.3, 10.0));
            v.cross_section = Vec3::new(1.0, 10.0, 1.0);
            v.rdrag = Vec3::new(1.0, 0.1, 1.0);
        }
        asm.atmosphere = Some(Box::new(ExponentialAtmosphere::earth()));
        asm.planet_radius = 6_371_000.0;

        asm.set_throttle(1.0);
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05;

        // 运行 200 步（10 秒）——不应崩溃。
        for _ in 0..200 {
            asm.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        // 高度应增加（推力 > 重力 + 阻力）。
        let alt = asm.vessels[asm.active].state.pos.length() - 6_371_000.0;
        assert!(alt > 0.0, "F9 应已离开发射台: alt = {alt} m");
    }

    /// 再入时气动减速：有阻力 vs 无阻力对照。
    #[test]
    fn reentry_deceleration() {
        use crate::aero::{DragElement, ExponentialAtmosphere};
        use orbitx_dynamics::GravBody;
        use orbitx_math::{Matrix3, Quat, Vec3};

        // 单级，无推力，从 30 km 以 1000 m/s 水平速度。
        let spec = StageSpec {
            name: "reentry",
            dry_mass: 10000.0,
            thrusters: vec![],
            length: 10.0,
            radius: 2.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(0.0);
        let init_state = StateVectors {
            pos: Vec3::new(0.0, 0.0, 6_371_000.0 + 30_000.0),
            vel: Vec3::new(1000.0, 0.0, -50.0),
            omega: Vec3::ZERO,
            r: Matrix3::IDENTITY,
            q: Quat::IDENTITY,
        };

        // 有阻力版本。
        let mut asm_aero = Assembly::new(&[spec.clone()], init_state);
        asm_aero.vessels[0]
            .dragels
            .push(DragElement::constant(Vec3::ZERO, 0.5, 5.0));
        asm_aero.vessels[0].cross_section = Vec3::new(1.0, 5.0, 1.0);
        asm_aero.vessels[0].rdrag = Vec3::new(1.0, 0.1, 1.0);
        asm_aero.atmosphere = Some(Box::new(ExponentialAtmosphere::earth()));
        asm_aero.planet_radius = 6_371_000.0;

        // 无阻力版本。
        let mut asm_no_aero = Assembly::new(&[spec.clone()], init_state);
        // 不配置大气。

        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.01;

        for _ in 0..3000 {
            asm_aero.step(dt, StepEnv::primary0(&[earth.clone()]));
            asm_no_aero.step(dt, StepEnv::primary0(&[earth.clone()]));
            let alt = asm_aero.vessels[0].state.pos.length() - 6_371_000.0;
            if alt < 0.0 || alt > 200_000.0 {
                break;
            }
        }
        // 有阻力版本速度应低于无阻力版本。
        let v_aero = asm_aero.vessels[0].state.vel.length();
        let v_no_aero = asm_no_aero.vessels[0].state.vel.length();
        assert!(
            v_aero < v_no_aero,
            "有阻力应比无阻力慢: v_aero={v_aero:.0} v_no_aero={v_no_aero:.0}"
        );
    }

    /// RCS 姿态控制产生角速度。
    #[test]
    fn rcs_attitude_hold() {
        use crate::rcs::{add_default_rcs, set_attitude_rot, RotAxis};
        use orbitx_dynamics::GravBody;
        use orbitx_math::{Matrix3, Quat, Vec3};

        let spec = StageSpec {
            name: "rcs-test",
            dry_mass: 5000.0,
            thrusters: vec![],
            length: 10.0,
            radius: 1.0,
            separation_impulse: 0.0,
            // 独立高压气源（2026-12-07 v1.5）：RCS 推力受气源门控，无气零推。
            rcs_gas_kg: 100.0,
            ..Default::default()
        }
        .with_fuel(5000.0);
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 6_371_000.0),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        add_default_rcs(&mut asm.vessels[0], 5.0, 10_000.0);
        set_attitude_rot(&mut asm.vessels[0], RotAxis::Pitch, 1.0);

        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.05;
        for _ in 0..20 {
            asm.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        let omega = asm.vessels[0].state.omega;
        // RCS 俯仰应产生角速度。
        assert!(
            omega.x.abs() > 1e-6,
            "RCS 应产生角速度: omega = {:?}",
            omega
        );
        // 有气出力 → 门控系数冻结 1.0（有效电平口径 = 指令 × 系数）。
        assert!(
            (asm.vessels[0].rcs_gas_scale_frozen - 1.0).abs() < 1e-9,
            "有气时门控系数应为 1.0，got {}",
            asm.vessels[0].rcs_gas_scale_frozen
        );
    }

    /// RCS 门控系数冻结（2026-12-07 有效电平口径）：无气装载 + 指令非零 →
    /// 系数冻结 0.0（切片有效电平 = 指令 × 0 = 气柱不显；死态有据可查）。
    #[test]
    fn rcs_gas_scale_zero_when_no_gas() {
        use crate::stage::StageSpec;
        use crate::rcs::{add_default_rcs, set_attitude_rot};
        use crate::RotAxis;
        use orbitx_dynamics::GravBody;
        use orbitx_math::{Matrix3, Quat, StateVectors, Vec3};

        let spec = StageSpec {
            name: "rcs-nogas",
            dry_mass: 5000.0,
            thrusters: vec![],
            length: 10.0,
            radius: 1.0,
            separation_impulse: 0.0,
            // 无气装载（rcs_gas_kg 缺省 0）——真机「喷而不动」复现态。
            rcs_gas_kg: 0.0,
            ..Default::default()
        }
        .with_fuel(5000.0);
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 6_371_000.0),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        add_default_rcs(&mut asm.vessels[0], 5.0, 10_000.0);
        set_attitude_rot(&mut asm.vessels[0], RotAxis::Pitch, 1.0);

        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        asm.step(0.05, StepEnv::primary0(&[earth.clone()]));
        // 指令非零（level 1.0 写在组上）但门控系数 0 = 物理推力恒零。
        assert!(
            asm.vessels[0].rcs_gas_scale_frozen.abs() < 1e-12,
            "无气时门控系数应冻结 0.0，got {}",
            asm.vessels[0].rcs_gas_scale_frozen
        );
    }

    /// 级内罐池按质量比例分摊消耗。
    #[test]
    fn multi_tank_pool_proportional_consumption() {
        use crate::fuel::PropellantTank;
        use orbitx_dynamics::GravBody;
        use orbitx_math::{Matrix3, Quat, Vec3};

        let spec = StageSpec::with_single_thruster(
            "multi-tank",
            5000.0,
            0.0,
            100_000.0,
            300.0,
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            10.0,
            1.0,
            0.0,
        );
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 6_371_000.0),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        let i0 = Vec3::new(1.0e3, 1.0e2, 1.0e3);
        asm.vessels[0].tanks = vec![
            PropellantTank::new(0, 500.0, Vec3::new(0.0, 1.0, 0.0), i0, 1.0),
            PropellantTank::new(1, 300.0, Vec3::new(0.0, -1.0, 0.0), i0, 1.0),
        ];
        asm.vessels[0].refresh_pmi();

        asm.set_throttle(1.0);
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let m0 = asm.vessels[0].tanks[0].mass;
        let m1 = asm.vessels[0].tanks[1].mass;
        asm.step(1.0, StepEnv::primary0(&[earth.clone()]));

        let d0 = m0 - asm.vessels[0].tanks[0].mass;
        let d1 = m1 - asm.vessels[0].tanks[1].mass;
        assert!(d0 > 0.0 && d1 > 0.0, "两罐均应消耗: d0={d0} d1={d1}");
        // 比例 ≈ 500:300
        let ratio = d0 / d1;
        assert!(
            (ratio - 500.0 / 300.0).abs() < 0.05,
            "应按质量比例分摊: ratio={ratio}"
        );
    }

    /// 燃料不足时整级推力统一折扣。
    #[test]
    fn fuel_limited_thrust_scale() {
        use orbitx_math::Vec3;
        let spec = StageSpec::with_single_thruster(
            "starve",
            1000.0,
            1.0, // 仅 1 kg 燃料
            100_000.0,
            300.0,
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            10.0,
            1.0,
            0.0,
        );
        let mut v = Vessel::from_spec(0, &spec, StateVectors::default());
        v.set_throttle(1.0);
        let dt = 1.0; // 名义耗油远大于 1 kg → s < 1
        let s = v.fuel_thrust_scale(0.0, dt);
        assert!(s > 0.0 && s < 1.0, "应折扣: s={s}");
        let mdot = v.mass_flow_rate(0.0);
        assert!((s * mdot * dt - v.fuel_mass()).abs() < 1e-9);
    }

    /// 真空火箭方程 Δv 回归（整步冻结、固定 dt）。
    #[test]
    fn rocket_equation_delta_v() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::{Matrix3, Quat, Vec3};

        let isp = 300.0;
        let dry = 1000.0;
        let fuel = 1000.0;
        let thrust = 50_000.0;
        let spec = StageSpec::with_single_thruster(
            "dv",
            dry,
            fuel,
            thrust,
            isp,
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            10.0,
            1.0,
            0.0,
        );
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 1.0e12), // 远离引力体，近似真空自由空间
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        asm.set_throttle(1.0);
        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 1.0, // 可忽略
            size: 1.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let m0 = asm.vessels[0].mass();
        let dt = 0.02;
        for _ in 0..500 {
            // 烧完约一半燃料
            if asm.vessels[0].fuel_mass() < fuel * 0.5 {
                break;
            }
            asm.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        let m1 = asm.vessels[0].mass();
        let dv = asm.vessels[0].state.vel.length();
        let g0 = 9.80665;
        let expected = isp * g0 * (m0 / m1).ln();
        assert!(
            (dv - expected).abs() / expected < 0.05,
            "Δv={dv} expected≈{expected} (5% band)"
        );
    }

    /// 烧耗后质心向干质心漂移。
    #[test]
    fn com_drifts_toward_dry_center() {
        use orbitx_math::Vec3;
        let spec = StageSpec::with_single_thruster(
            "com",
            1000.0,
            4000.0,
            100_000.0,
            300.0,
            Vec3::new(0.0, -5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            10.0,
            1.0,
            0.0,
        );
        let mut v = Vessel::from_spec(0, &spec, StateVectors::default());
        let com0 = v.com_body();
        assert!(com0.length() < 1e-6, "满载 COM 应近原点: {com0:?}");
        let _ = v.consume_fuel_pool(3000.0);
        let com1 = v.com_body();
        assert!(com1.y < -0.1, "烧耗后 COM 应偏向干质心(-Y): {com1:?}");
    }

    /// 着陆触点使下沉停止。
    #[test]
    fn landing_touchdown_stops_descent() {
        use crate::touchdown::{compute_surface_forces, TouchdownVertex};
        use orbitx_dynamics::GravBody;
        use orbitx_math::{Matrix3, Quat, Vec3};

        let spec = StageSpec {
            name: "lander",
            dry_mass: 2000.0,
            thrusters: vec![],
            length: 10.0,
            radius: 2.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(0.0);
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, 6_371_000.0 + 5.0), // 5 m 高度
                vel: Vec3::new(0.0, 0.0, -2.0),              // 2 m/s 下沉
                omega: Vec3::ZERO,
                r: Matrix3::IDENTITY,
                q: Quat::IDENTITY,
            },
        );
        asm.planet_radius = 6_371_000.0;
        asm.ground = crate::GroundContact::Sphere {
            radius_m: 6_371_000.0,
        };
        // 添加着陆架。
        asm.vessels[0].touchdown_points =
            crate::touchdown::make_landing_gear(2.0, -5.0, 5e5, 1e4, 0.5);

        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: 6_371_000.0,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        let dt = 0.01;

        // 运行 500 步（5 秒）——着陆后应稳定（触点力在 step 内）。
        for _ in 0..500 {
            asm.step(dt, StepEnv::primary0(&[earth.clone()]));
        }
        // 最终下沉速度应很小（< 0.5 m/s）。
        let vz = asm.vessels[0].state.vel.z;
        assert!(vz > -0.5, "着陆后下沉速度应很小: vz = {vz:.3}");
    }

    /// 空 touchdown_points 时步进合成默认底环，接触应有力。
    #[test]
    fn empty_touchdown_synthesizes_contact_force() {
        use orbitx_dynamics::GravBody;
        use orbitx_math::{cross, Matrix3, Quat, Vec3};

        let spec = StageSpec {
            name: "bare",
            dry_mass: 2000.0,
            thrusters: vec![],
            length: 10.0,
            radius: 2.0,
            separation_impulse: 0.0,
            ..Default::default()
        }
        .with_fuel(0.0);
        let r = 6_371_000.0;
        // 体 +Y 对齐径向 +Z：质心高出球面 4 m → 底环 y=−5 穿地约 1 m。
        let up = Vec3::new(0.0, 0.0, 1.0);
        let bx = cross(up, Vec3::new(0.0, 1.0, 0.0)).unit();
        let bz = cross(bx, up).unit();
        let att = Matrix3::new(bx.x, up.x, bz.x, bx.y, up.y, bz.y, bx.z, up.z, bz.z);
        let mut asm = Assembly::new(
            &[spec],
            StateVectors {
                pos: Vec3::new(0.0, 0.0, r + 4.0),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                r: att,
                q: Quat::from_matrix(att),
            },
        );
        asm.planet_radius = r;
        asm.ground = crate::GroundContact::Sphere { radius_m: r };
        assert!(asm.vessels[0].touchdown_points.is_empty());

        let earth = GravBody {
            pos: Vec3::ZERO,
            mass: 5.972e24,
            size: r,
            jcoeff: vec![],
            rotation: None,
            pines: None,
        };
        asm.step(0.01, StepEnv::primary0(&[earth]));
        let c = &asm.last_surface_contact;
        assert!(c.in_contact, "synthetic tips should contact");
        assert!(
            c.max_normal_force > 0.0,
            "expected non-zero normal force, got {}",
            c.max_normal_force
        );
        assert!(c.max_penetration < 0.0, "expected penetration");
    }

    #[test]
    fn bottom_clearance_uses_vessel_bottom_not_cg() {
        // 单级长 20 m，竖立于北极（径向 +Y，体 +Y 与径向一致）。
        let stage = StageSpec {
            name: "core",
            dry_mass: 1_000.0,
            length: 20.0,
            radius: 1.5,
            ..Default::default()
        };
        let r = 6_371_000.0;
        // 质心高出球面 10 m → 底部恰贴地：间隙 0（质心口径会误报 10 m）。
        let mut asm = Assembly::new(
            &[stage],
            StateVectors {
                pos: Vec3::new(0.0, r + 10.0, 0.0),
                ..Default::default()
            },
        );
        asm.ground = crate::GroundContact::Sphere { radius_m: r };
        let c = asm.bottom_clearance().unwrap();
        assert!(c.abs() < 1e-6, "bottom clearance {c}");
        assert!((asm.vessel_bottom_clearance(0).unwrap() - c).abs() < 1e-12);
        // 整体下沉 5 m → 间隙 −5
        for v in &mut asm.vessels {
            v.state.pos.y -= 5.0;
        }
        asm.state.pos.y -= 5.0;
        let c = asm.bottom_clearance().unwrap();
        assert!((c + 5.0).abs() < 1e-6, "sunk clearance {c}");
        // Off → None
        asm.ground = crate::GroundContact::Off;
        assert!(asm.bottom_clearance().is_none());
    }
}
