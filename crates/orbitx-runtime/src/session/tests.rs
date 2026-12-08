use crate::cli::{test_runtime_args, ControlKindArg, SessionControl};
use crate::runtime::clock::Clock;
use crate::runtime::separation_queue::SeparationQueue;
use crate::runtime::tick::{self, TickOutcome};
use crate::session::build_sim_bundle;
use crate::session::SpeedDiffTracker;
use orbitx_math::{StateVectors, Vec3};
use orbitx_vessel::StageSpec;

/// 用户主目录：macOS/Linux 读 `HOME`，Windows 回落 `USERPROFILE`。
fn user_home() -> std::path::PathBuf {
    std::env::var("HOME")
        .or_else(|_| std::env::var("USERPROFILE"))
        .map(Into::into)
        .expect("HOME/USERPROFILE 均未设置")
}

const LP_TWO_PADS: &str = r#"
schema = 2
name = "Test Cape"
body = "Earth"
latitude_deg = 28.5
longitude_deg = -80.5
base_elevation_m = 1.4

[[pads]]
name = "A"

[[pads]]
name = "B"
axis_offset_m = [500.0, 0.0, 0.0]
heading_deg = 45.0
"#;

fn write_lp(dir: &std::path::Path, body: &str) -> std::path::PathBuf {
    let path = dir.join("lp_test.toml");
    std::fs::write(&path, body).unwrap();
    path
}

#[test]
fn wenchang_idle_then_ramp_liftoff_no_false_landed() {
    let mut queue = SeparationQueue::new();
    use crate::runtime::tick::TickOutcome;
    // 复现用户交互：文昌怠速 5 s → ↑ 渐进拉满油门 → 观察是否误判着陆。
    let rocket = user_home()
        .join("Library/Application Support/WLCY/SimRocket/spacecraft/sc_b827cb4b/sim.toml");
    if !rocket.is_file() {
        eprintln!("skip repro: user rocket missing");
        return;
    }
    let pkg = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../simrocket_earth/packages/physical");
    let mut args = test_runtime_args("falcon9");
    args.rocket = Some((rocket).display().to_string());
    args.surface_package = Some(pkg);
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    // 怠速 5 s（250 tick @20 ms）
    for _ in 0..250 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
    }
    eprintln!(
        "after idle: clearance={:?} launched={} alt_slice={:.2}",
        sim.asm.bottom_clearance(),
        sim.pad.launched,
        sim.last_slice.focus.altitude
    );

    // 油门 3 s 线性拉满（150 tick），其后保持，总时长到 T+20 s
    for i in 0..750u64 {
        if i < 150 {
            let level = (i as f64 + 1.0) / 150.0;
            sim.control
                .apply_input(&mut sim.asm, crate::input::InputCmd::SetThrottle { level });
        }
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
        if i % 25 == 0 || !sim.landed_msg.is_empty() || !sim.crash_msg.is_empty() {
            let bp = sim.asm.primary_bottom_point().unwrap();
            let (lat, lon) = orbitx_vessel::geocentric_lat_lon_deg_orient(
                sim.asm.state.pos,
                sim.asm.planet_orientation.rot,
            );
            eprintln!(
                "t={:.2} thr_i={i} clearance={:?} bottom_r={:.1} lat={lat:.5} lon={lon:.5} launched={} airborne={} landed={:?} crash={:?} failed={:?}",
                clock.sim_t_ms() as f64 / 1000.0,
                sim.asm.bottom_clearance(),
                bp.length() - sim.earth_radius,
                sim.pad.launched,
                sim.was_airborne,
                sim.landed_msg,
                sim.crash_msg,
                sim.launch_failed_msg,
            );
        }
        if !sim.landed_msg.is_empty() || !sim.crash_msg.is_empty() {
            break;
        }
        let _ = TickOutcome::Stepped {
            slice: sim.last_slice.clone(),
            new_separations: Vec::new(),
        };
    }
    assert!(
        sim.landed_msg.is_empty(),
        "false landed: {}",
        sim.landed_msg
    );
    assert!(sim.crash_msg.is_empty(), "false crash: {}", sim.crash_msg);
    assert!(
        sim.launch_failed_msg.is_empty(),
        "false launch_failed: {}",
        sim.launch_failed_msg
    );
    assert!(sim.pad.launched);
    // 爬升脱离后应解锁离地（底部相对地形间隙曾 >1 m）
    assert!(
        sim.was_airborne,
        "should have become airborne after climb-out"
    );
}

#[test]
fn launchpad_places_at_pad_a_by_default() {
    let dir = tempfile::tempdir().unwrap();
    let mut args = test_runtime_args("falcon9");
    args.launchpad = Some(write_lp(dir.path(), LP_TWO_PADS));
    let session = args.load_session().unwrap();
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let pos = sim.asm.state.pos;
    let (lat, lon) =
        orbitx_vessel::geocentric_lat_lon_deg_orient(pos, sim.asm.planet_orientation.rot);
    assert!((lat - 28.5).abs() < 1e-6, "lat {lat}");
    assert!((lon - -80.5).abs() < 1e-6, "lon {lon}");
    // 质心相对各自支持面的高度应一致（同一装配原点偏移；两 lp 的 axis_z
    // 不同——lp_default 5.22 / fixture 0——差值已由 support 吸收）
    let alt = pos.length() - sim.earth_radius;
    let args_d = test_runtime_args("falcon9");
    let session_d = args_d.load_session().unwrap();
    let sim_d = build_sim_bundle(&session_d, &args_d.ephemeris_data).expect("bundle");
    let alt_d = sim_d.asm.state.pos.length() - sim_d.earth_radius;
    let rel = alt - (sim.pad_support_radius_m - sim.earth_radius);
    let rel_d = alt_d - (sim_d.pad_support_radius_m - sim_d.earth_radius);
    assert!(
        (rel - rel_d).abs() < 1e-3,
        "cg-above-support {rel} vs default-placement {rel_d}"
    );
}

#[test]
fn launchpad_pad_b_offset_and_heading_override() {
    let dir = tempfile::tempdir().unwrap();
    let mut args = test_runtime_args("falcon9");
    args.launchpad = Some(write_lp(dir.path(), LP_TWO_PADS));
    args.pad = Some("B".into());
    let session = args.load_session().unwrap();
    assert_eq!(session.launchpad.as_ref().unwrap().heading_deg, 45.0);
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let (lat, lon) = orbitx_vessel::geocentric_lat_lon_deg_orient(
        sim.asm.state.pos,
        sim.asm.planet_orientation.rot,
    );
    // 东移 500 m：经度增大、纬度近不变
    assert!(lon > -80.5 && lon < -80.49, "lon {lon}");
    assert!((lat - 28.5).abs() < 1e-3, "lat {lat}");

    // --heading-deg 覆盖台位朝向
    let mut args2 = test_runtime_args("falcon9");
    args2.launchpad = Some(write_lp(dir.path(), LP_TWO_PADS));
    args2.pad = Some("B".into());
    args2.heading_deg = Some(10.0);
    let session2 = args2.load_session().unwrap();
    assert_eq!(session2.launchpad.unwrap().heading_deg, 10.0);
}

#[test]
fn default_launchpad_is_wenchang_and_land() {
    // test_runtime_args 默认指向单源 sim-rocket/launchpads/lp_default.toml
    // （显示名「默认发射场」，场区内容为海南文昌坐标）。
    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let lp = session.launchpad.as_ref().unwrap();
    assert_eq!(lp.config.name, "默认发射场");
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let (lat, lon) = orbitx_vessel::geocentric_lat_lon_deg_orient(
        sim.asm.state.pos,
        sim.asm.planet_orientation.rot,
    );
    assert!((lat - 19.614).abs() < 1e-3, "lat {lat}");
    assert!((lon - 110.930).abs() < 1e-3, "lon {lon}");

    // 带共享物理地表包时文昌点须为陆地。
    let pkg = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../simrocket_earth/packages/physical");
    let Some(pkg) = (pkg.join("manifest.toml").is_file().then_some(pkg)) else {
        eprintln!("skip wenchang land check: packages/physical missing");
        return;
    };
    let mut args2 = test_runtime_args("falcon9");
    args2.surface_package = Some(pkg);
    let session2 = args2.load_session().unwrap();
    let sim2 = build_sim_bundle(&session2, &args2.ephemeris_data).expect("bundle");
    let contact = sim2.surface.as_ref().unwrap().placement_contact();
    assert_eq!(
        contact.surface_kind_at_world(sim2.asm.state.pos),
        Some(orbitx_vessel::SurfaceKind::Land),
        "wenchang must be land in surface package"
    );
}

#[test]
fn first_slice_altitude_is_bottom_elevation() {
    let mut queue = SeparationQueue::new();
    use crate::runtime::tick::TickOutcome;
    // 文昌默认（Falcon 9 多级组合）：底部归零后底部落在支持面。
    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let bottom = sim.asm.primary_bottom_point().unwrap();
    assert!(
        (bottom.length() - sim.pad_support_radius_m).abs() < 0.1,
        "bottom on support: |bottom| {} vs {}",
        bottom.length(),
        sim.pad_support_radius_m
    );

    // 带地表包（生产口径）首帧 Slice 高度 = 底部海拔 = 场坪海拔 1.4 + 台架高
    // 5.22（lp_default axis_offset_m[2]，2026-10-28 起台架模型 5.22；组合体
    // 约束收敛后最低触点为助推器底，与主级同落支持面）。
    let pkg = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../simrocket_earth/packages/physical");
    let Some(pkg) = (pkg.join("manifest.toml").is_file().then_some(pkg)) else {
        eprintln!("skip first-slice altitude: packages/physical missing");
        return;
    };
    let mut args2 = test_runtime_args("falcon9");
    args2.surface_package = Some(pkg);
    let session2 = args2.load_session().unwrap();
    let mut sim2 = build_sim_bundle(&session2, &args2.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);
    let slice = match tick::tick(&mut clock, &mut sim2, false, &mut queue) {
        TickOutcome::Stepped { slice, .. } => slice,
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    let pad_alt = 1.4 + 5.22;
    assert!(
        (slice.focus.altitude - pad_alt).abs() < 0.5,
        "pad focus altitude (elevation) {}",
        slice.focus.altitude
    );
    // launchpad.alt_m 与 focus.altitude 同源（组合体底海拔；2026-10-28 实测：
    // dock 约束首 tick 收敛后组合体最低点 = 台架顶 base+axis）。
    assert!(
        (slice.launchpad.alt_m - pad_alt).abs() < 0.5,
        "pad launchpad alt (elevation) {}",
        slice.launchpad.alt_m
    );
}

#[test]
fn pad_mount_height_offsets_support() {
    // 台位 axis_offset_m[2] = 台架高度 25 m：底部落在 R + base + 25 支持面。
    let dir = tempfile::tempdir().unwrap();
    let lp = LP_TWO_PADS.replace(
        "axis_offset_m = [500.0, 0.0, 0.0]",
        "axis_offset_m = [500.0, 0.0, 25.0]",
    );
    let mut args = test_runtime_args("falcon9");
    args.launchpad = Some(write_lp(dir.path(), &lp));
    args.pad = Some("B".into());
    let session = args.load_session().unwrap();
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let bottom = sim.asm.primary_bottom_point().unwrap();
    let expect = sim.earth_radius + 1.4 + 25.0;
    assert!(
        (bottom.length() - expect).abs() < 0.1,
        "mounted bottom |p| {} vs support {expect}",
        bottom.length()
    );
    assert!((sim.pad_support_radius_m - expect).abs() < 1e-9);
}

#[test]
fn non_primary_launchpad_bundle_rejected() {
    let dir = tempfile::tempdir().unwrap();
    let scn = dir.path().join("scenario_test.toml");
    std::fs::write(
        &scn,
        r#"
name = "TestSys"
mjd = 51544.5
primary = "Earth"

[[bodies]]
name = "Earth"
mass = 5.973698968e24
size = 6371010.0

[[bodies]]
name = "Moon"
mass = 7.34767309e22
size = 1737100.0
dynamics = false
fixed_pos = [3.844e8, 0.0, 0.0]
"#,
    )
    .unwrap();
    let mut args = test_runtime_args("falcon9");
    args.scenario = Some((scn).display().to_string());
    args.launchpad = Some(write_lp(
        dir.path(),
        "schema=2\nname='M'\nbody='Moon'\nlatitude_deg=0.0\nlongitude_deg=0.0\nbase_elevation_m=0.0\n[[pads]]\nname='P'\n",
    ));
    let session = args.load_session().unwrap();
    let err = match build_sim_bundle(&session, &args.ephemeris_data) {
        Ok(_) => panic!("expected non-primary launchpad rejection"),
        Err(e) => e,
    };
    assert!(err.contains("非主天体"), "{err}");
    assert!(err.contains("Moon"), "{err}");
}

#[test]
fn launchpad_with_override_uses_composite_ground() {
    let pkg = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../simrocket_earth/packages/physical");
    if !pkg.join("manifest.toml").is_file() {
        eprintln!("skip launchpad_with_override: packages/physical missing");
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    // 网格 11×11 @100 m 全 120 m；台位在原点（印度洋全球接触高 ≈ 0）
    let mut bytes = Vec::new();
    for _ in 0..121 {
        bytes.extend_from_slice(&120.0f32.to_le_bytes());
    }
    std::fs::write(dir.path().join("grid.f32"), bytes).unwrap();
    let lp = r#"
schema = 2
name = "Ocean Pad"
body = "Earth"
latitude_deg = 0.0
longitude_deg = 90.0
base_elevation_m = 120.0
elevation_override = "grid.f32"
grid_cell_m = 100.0
grid_width = 11
grid_height = 11

[[pads]]
name = "P1"
"#;
    let mut args = test_runtime_args("falcon9");
    args.launchpad = Some(write_lp(dir.path(), lp));
    args.surface_package = Some(pkg);
    let session = args.load_session().unwrap();
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let sess = sim.surface.as_ref().expect("surface session");
    assert!(sess.has_override());
    let contact = sess.placement_contact();
    let pos = sim.asm.state.pos;
    let r_ground = contact.radius_at_world(pos).unwrap();
    // 合成地面半径应 = R_elev + 120（覆盖台面，base=120 截平 no-op）
    assert!(
        (r_ground - (sess.elev_radius_m + 120.0)).abs() < 1e-3,
        "composite ground radius {r_ground}"
    );
    // 底部归零：主组合体底部应落在支持面（= 合成地面，台架高 0），间隙 ≈ 0
    let bottom = sim.asm.primary_bottom_point().unwrap();
    let clearance = bottom.length() - contact.radius_at_world(bottom).unwrap();
    assert!(clearance.abs() < 0.1, "bottom clearance {clearance}");
    // 对照默认文昌（无包）：底部落在支持面（base 1.4 + 台架 axis 5.22），间隙同样 ≈ 0
    let args_d = test_runtime_args("falcon9");
    let session_d = args_d.load_session().unwrap();
    let sim_d = build_sim_bundle(&session_d, &args_d.ephemeris_data).expect("bundle");
    let bottom_d = sim_d.asm.primary_bottom_point().unwrap();
    let support_d = sim_d.pad_support_radius_m;
    assert!(
        (bottom_d.length() - support_d).abs() < 0.1,
        "default bottom |p| {} vs support {support_d}",
        bottom_d.length()
    );
    // 台面在足迹内 → 陆地（全球包此处为海洋）
    assert_eq!(
        contact.surface_kind_at_world(pos),
        Some(orbitx_vessel::SurfaceKind::Land)
    );
}

#[test]
fn builds_falcon9_bundle() {
    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    assert_eq!(sim.world.rocket_class, "Falcon9");
    assert!(sim.asm.vessels.len() >= 2);
    assert!(matches!(
        session.control,
        SessionControl::Control(ControlKindArg::Target)
    ));
}

#[test]
fn target_climb_increases_altitude() {
    let mut queue = SeparationQueue::new();
    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    sim.control.apply_input(
        &mut sim.asm,
        crate::input::InputCmd::SetThrottle { level: 1.0 },
    );
    let mut clock = Clock::new(20);
    let alt0 = sim.asm.state.pos.length() - sim.earth_radius;

    for _ in 0..500 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
    }

    let alt1 = sim.asm.state.pos.length() - sim.earth_radius;
    assert!(
        alt1 > alt0 + 10.0,
        "expected climb: alt0={alt0} alt1={alt1} summary steps={}",
        clock.step_index()
    );
}

#[test]
fn slice_detached_empty_when_intact_then_filled_after_separate() {
    let mut queue = SeparationQueue::new();
    use crate::runtime::tick::TickOutcome;

    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    let intact = match tick::tick(&mut clock, &mut sim, false, &mut queue) {
        TickOutcome::Stepped { slice, .. } => slice,
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    assert!(
        intact.detached.is_empty(),
        "intact stack must not list detached FocusTelem"
    );
    assert!(intact.focus.is_primary);
    assert!(intact.focus.omega[0].is_finite());

    sim.control
        .apply_input(&mut sim.asm, crate::input::InputCmd::Separate);

    let (after, after_new) = match tick::tick(&mut clock, &mut sim, false, &mut queue) {
        TickOutcome::Stepped {
            slice,
            new_separations,
            ..
        } => (slice, new_separations),
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    assert!(
        !after.detached.is_empty(),
        "after separate Slice.detached must be non-empty"
    );
    assert!(after.focus.is_primary);
    for d in &after.detached {
        assert!(!d.is_primary);
        assert!(!d.display_name.is_empty());
    }
    // 分离事件（P45 TTL 队列）：当步事件入队，切片携带队列快照——
    // separated_vessels（并集）当步非空；separated_events 携带事件级
    // born_t_ms（= 产生步 sim_t，权威派生）。falcon9 底级 = vessel 0。
    assert_eq!(
        after.separated_vessels,
        vec![0],
        "separation step must report the detached vessel index"
    );
    assert_eq!(after.separated_events.len(), 1, "queue snapshot in slice");
    assert_eq!(after.separated_events[0].vessels, vec![0]);
    assert_eq!(
        after.separated_events[0].born_t_ms, after.sim_t,
        "born_t_ms derives from the producing step"
    );
    // 黑匣子产生步口径：当步 new_separations 恰一个事件（一次性记录）。
    assert_eq!(after_new.len(), 1);
    assert_eq!(after_new[0].born_step, after.step_index);
    assert_eq!(after_new[0].vessels, vec![0]);

    // 窗口内重发：下一步切片仍携带同一事件（born 不变），但 new_separations
    // 归零（不是产生步，黑匣子不重记）。
    let (next_slice, next_new) = match tick::tick(&mut clock, &mut sim, false, &mut queue) {
        TickOutcome::Stepped {
            slice,
            new_separations,
            ..
        } => (slice, new_separations),
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    assert_eq!(
        next_slice.separated_vessels,
        vec![0],
        "TTL window: event is re-sent every slice until dequeue"
    );
    assert_eq!(
        next_slice.separated_events[0].born_t_ms, after.separated_events[0].born_t_ms,
        "born_t_ms stays pinned to the producing step"
    );
    assert!(
        next_new.is_empty(),
        "black box records the producing step only"
    );

    // 出队：连跑到窗口外（warp=1 → 16 步）后队列清空。
    for _ in 0..20 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
    }
    let drained = match tick::tick(&mut clock, &mut sim, false, &mut queue) {
        TickOutcome::Stepped { slice, .. } => slice,
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    assert!(
        drained.separated_vessels.is_empty() && drained.separated_events.is_empty(),
        "event dequeues after the TTL window"
    );
}

/// 芯级 + 3 侧挂叶（一次分离全拆用）：三台助推各以单个径向口挂芯级。
fn core_with_three_boosters() -> (Vec<StageSpec>, Vec<(usize, usize, usize, usize)>) {
    use orbitx_vessel::DockPort;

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
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
        DockPort::with_rot(
            Vec3::new(-2.0, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
        DockPort::with_rot(
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.0, 0.0, 1.0),
        ),
    ]);
    let mk_booster = |name: &'static str, dock_dir: Vec3| {
        let mut b = StageSpec::with_single_thruster(
            name,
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
        b.docks = Some(vec![DockPort::with_rot(
            Vec3::new(0.0, 0.0, 0.0),
            dock_dir,
            Vec3::new(0.0, 0.0, 1.0),
        )]);
        b
    };
    let b1 = mk_booster("B1", Vec3::new(-1.0, 0.0, 0.0));
    let b2 = mk_booster("B2", Vec3::new(1.0, 0.0, 0.0));
    let b3 = mk_booster("B3", Vec3::new(0.0, 0.0, -1.0));
    (
        vec![core, b1, b2, b3],
        vec![(0, 0, 1, 0), (0, 1, 2, 0), (0, 2, 3, 0)],
    )
}

#[test]
/// v8 分体目标域正交：Separate（空格）不得拆罩瓣——罩瓣分离专属 Jettison
/// 通道（用户裁决 2026-12-07：手动控制空格不应能控制整流罩释放）。
#[test]
fn separate_does_not_detach_fairing_shells() {
    use crate::session::ActiveControl;
    use orbitx_controller::capability::ControlCapability;
    use orbitx_controller::target::{TargetController, TargetMode};
    use orbitx_vessel::{Assembly, DockPort, StageSpec};

    // S1(芯) ← S2(舱段体) ← P1(载荷体) + F1/F2 径向挂 S2（v8 bay_and_payload 同构）。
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
    let stages = vec![mk("S1", false, false), s2, mk("P1", true, false), mk("F1", false, true), mk("F2", false, true)];
    let links = vec![(0, 1, 1, 0), (1, 1, 2, 0), (1, 2, 3, 0), (1, 3, 4, 0)];
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let mut control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold { throttle: 0.0 }),
        caps: ControlCapability::for_primary(&asm),
    };
    control.apply_input(&mut asm, crate::input::InputCmd::Separate);
    let fairing_detached = asm
        .vessels
        .iter()
        .filter(|v| v.is_fairing_shell)
        .filter(|v| v.detached)
        .count();
    assert_eq!(
        fairing_detached, 0,
        "Separate 不得拆罩瓣（目标域正交）"
    );
}

#[test]
fn separate_coaxial_fallback_skips_fairing_docks_user_topology() {
    use crate::session::ActiveControl;
    use orbitx_controller::capability::ControlCapability;
    use orbitx_controller::target::{TargetController, TargetMode};
    use orbitx_vessel::{Assembly, DockPort};
    use orbitx_vessel::stage::StageSpec;

    // 用户实测拓扑（2026-12-06 sc_cache）：S1 底级同时挂罩瓣径向口与轴向
    // 延续口，且**罩瓣口排在前面**（dock_links：S1:0↔F1、S1:1↔F2、
    // S1:2↔P1）——无分离器（v8 勘误），舱段体跟对 S1。空格（无侧挂叶
    // 退化同轴底级）必须走非罩瓣延续口（S1↔P1），不得顺序命中罩瓣口。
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
    let dock = || DockPort::with_rot(
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    // 罩瓣口在前的 dock 序（S1: port0↔F1、port1↔F2、port2↔P1）
    let mut s1 = mk("S1", false, false);
    s1.docks = Some((0..3).map(|_| dock()).collect());
    let mut p1 = mk("P1", true, false);
    p1.docks = Some(vec![dock()]);
    let mut f1 = mk("F1", false, true);
    f1.docks = Some(vec![dock()]);
    let mut f2 = mk("F2", false, true);
    f2.docks = Some(vec![dock()]);
    let stages = vec![s1, p1, f1, f2];
    let links = vec![(0, 0, 2, 0), (0, 1, 3, 0), (0, 2, 1, 0)];
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let mut control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold { throttle: 0.0 }),
        caps: ControlCapability::for_primary(&asm),
    };
    control.apply_input(&mut asm, crate::input::InputCmd::Separate);

    // v8 分体语义（用户裁定 2026-12-06「单级+载荷舱空格必须零动作」）：
    // 载荷体/罩瓣是模块内部结构，不构成级间分离点——S1↔P1 分界不可被
    // 手动 Separate 触及（载荷释放走 release_payload 专属通道）。全船
    // 零 detached、主控不变、链路原样。
    let any_detached = asm.vessels.iter().filter(|v| v.detached).count();
    assert_eq!(any_detached, 0, "单级+载荷舱空格必须零动作（全船零分离）");
    assert_eq!(asm.active, 0, "主控不得迁移");
    for (vi, vname) in [(0usize, "S1"), (1, "P1"), (2, "F1"), (3, "F2")] {
        assert!(
            asm.vessels[vi].docks[0].connected_to.is_some(),
            "{} 的 dock 链不得被切断",
            vname
        );
    }
}

#[test]
fn separate_coaxial_still_works_on_real_stage_boundary() {
    use crate::session::ActiveControl;
    use orbitx_controller::capability::ControlCapability;
    use orbitx_controller::target::{TargetController, TargetMode};
    use orbitx_vessel::{Assembly, DockPort};
    use orbitx_vessel::stage::StageSpec;

    // 真实级间边界（芯级↔二级 + 顶挂载荷体 + 径向罩瓣）：空格 = 同轴底级
    // 分离（S1 拆走），载荷/罩瓣不动——回归守卫（勿把正常多级火箭的
    // 级间分离也禁掉）。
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
    let dock = || {
        DockPort::with_rot(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
    };
    let mut s1 = mk("S1", false, false);
    s1.docks = Some(vec![dock()]);
    let mut s2 = mk("S2", false, false);
    s2.docks = Some(vec![dock(), dock()]);
    let mut p1 = mk("P1", true, false);
    p1.docks = Some(vec![dock()]);
    let mut f1 = mk("F1", false, true);
    f1.docks = Some(vec![dock()]);
    let stages = vec![s1, s2, p1, f1];
    let links = vec![(0, 0, 1, 0), (1, 1, 2, 0), (1, 0, 3, 0)];
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let mut control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold { throttle: 0.0 }),
        caps: ControlCapability::for_primary(&asm),
    };
    control.apply_input(&mut asm, crate::input::InputCmd::Separate);

    assert!(asm.vessels[0].detached, "S1 底级应被同轴分离拆走");
    assert!(!asm.vessels[1].detached && !asm.vessels[2].detached, "二级与载荷体保留");
    assert!(!asm.vessels[3].detached, "罩瓣不随手动分离（Jettison 专属）");
    assert_eq!(asm.active, 1, "主控切到二级");
}

fn separate_drops_all_strap_on_leaves_in_one_command() {
    use crate::session::ActiveControl;
    use orbitx_controller::capability::ControlCapability;
    use orbitx_controller::target::{TargetController, TargetMode};
    use orbitx_vessel::Assembly;

    // 2026-10-27 用户拍板：一次 Separate 拆掉当前挂接的全部侧挂叶（此前逐个）。
    let (stages, links) = core_with_three_boosters();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    let mut control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold { throttle: 0.0 }),
        caps: ControlCapability::for_primary(&asm),
    };
    control.apply_input(&mut asm, crate::input::InputCmd::Separate);
    assert_eq!(
        asm.vessels.iter().filter(|v| v.detached).count(),
        3,
        "one Separate must undock all three strap-on leaves"
    );
    // caps 已重建：侧挂叶全走后无剩余分离点（仅剩单船，无同轴底级）。
    let ActiveControl::Manual { caps, .. } = &control else {
        panic!("expected Manual control");
    };
    assert!(
        caps.separation_points.is_empty(),
        "caps must be rebuilt after batch separation"
    );
}

#[test]
fn falcon9_stage_display_order_top_to_bottom() {
    let mut queue = SeparationQueue::new();
    use crate::runtime::tick::TickOutcome;

    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");

    let names: Vec<&str> = sim
        .stage_display_order
        .iter()
        .map(|&i| sim.asm.vessels[i].name.as_str())
        .collect();
    assert_eq!(names, vec!["Payload", "F9-S2", "F9-S1"]);

    let mut clock = Clock::new(20);
    let slice = match tick::tick(&mut clock, &mut sim, false, &mut queue) {
        TickOutcome::Stepped { slice, .. } => slice,
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    let telem_names: Vec<&str> = slice.stages.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(telem_names, vec!["Payload", "F9-S2", "F9-S1"]);
    assert_eq!(slice.stages[0].vessel_index, 2);
    assert_eq!(slice.stages[2].vessel_index, 0);
}

#[test]
fn lm2f_stage_display_order_stack_then_boosters() {
    let args = test_runtime_args("lm2f");
    let session = args.load_session().unwrap();
    let sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");

    let names: Vec<&str> = sim
        .stage_display_order
        .iter()
        .map(|&i| sim.asm.vessels[i].name.as_str())
        .collect();
    assert!(names.len() >= 7, "expected 7 stages, got {names:?}");
    assert_eq!(&names[..3], &["Shenzhou", "CZ2F-S2", "CZ2F-S1"]);
    let boosters = &names[3..];
    assert_eq!(boosters.len(), 4);
    for b in [
        "CZ2F-Booster-PX",
        "CZ2F-Booster-MX",
        "CZ2F-Booster-PZ",
        "CZ2F-Booster-MZ",
    ] {
        assert!(
            boosters.contains(&b),
            "missing {b} in boosters {boosters:?}"
        );
    }
}

#[test]
#[ignore = "手动性能采样：cargo test -p orbitx-runtime --release profile_tick -- --ignored --nocapture"]
fn profile_tick_wall_time_after_launch() {
    let mut queue = SeparationQueue::new();
    use crate::runtime::tick::TickOutcome;
    use std::time::Instant;

    for rocket in ["falcon9", "lm2f"] {
        let args = test_runtime_args(rocket);
        let session = args.load_session().unwrap();
        let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
        sim.control.apply_input(
            &mut sim.asm,
            crate::input::InputCmd::SetThrottle { level: 1.0 },
        );
        let mut clock = Clock::new(20);

        // 暖机直到起飞。
        let mut launched = false;
        for _ in 0..5_000 {
            let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
            if sim.pad.launched {
                launched = true;
                break;
            }
        }
        assert!(launched, "{rocket}: failed to launch");

        const N: usize = 2_000;
        let mut samples_us = Vec::with_capacity(N);
        let mut phase = PhaseAccum::default();

        for _ in 0..N {
            let t0 = Instant::now();
            // 分段计时（与 tick 同序，避免双倍步进）。
            let dt = clock.sim_dt_secs();

            let a = Instant::now();
            sim.control.tick(&mut sim.asm, &sim.last_slice, dt);
            phase.control_ns += a.elapsed().as_nanos() as u64;

            let a = Instant::now();
            sim.world.psys.update();
            let surface = sim.world.psys.primary_surface();
            sim.earth_radius = surface.radius;
            sim.asm.planet_radius = surface.radius;
            sim.asm.sid_rot_period = surface.sid_rot_period;
            sim.asm.planet_orientation = surface.orientation;
            let grav = sim.world.psys.grav_bodies();
            let primary = sim.world.psys.primary_grav_index();
            phase.env_ns += a.elapsed().as_nanos() as u64;

            let a = Instant::now();
            sim.asm
                .step(dt, orbitx_vessel::StepEnv::new(&grav, primary));
            phase.asm_ns += a.elapsed().as_nanos() as u64;

            let a = Instant::now();
            let thr_level = crate::pad::max_thrusting_level(&sim.asm);
            let eff_thrust = crate::pad::effective_thrust(&sim.asm);
            crate::pad::after_step(&mut sim.asm, &mut sim.pad, thr_level, eff_thrust);
            let _ = crate::crash::apply_contact_checks(
                &mut sim.asm,
                sim.pad.launched,
                false,
                false,
                eff_thrust,
                &mut sim.land_dwell,
                &mut sim.landed,
                clock.sim_t_ms() as f64 / 1000.0,
            );
            if sim.landed.active {
                crate::crash::apply_landed_nail(&mut sim.asm, &sim.landed);
            }
            sim.world.psys.advance(dt / 86_400.0);
            clock.advance_fixed_step();
            phase.pad_crash_ns += a.elapsed().as_nanos() as u64;

            let a = Instant::now();
            // 走完整 tick 的 slice 路径：再调一次 tick 会双倍步进，故只测完整 tick 的另一批样本。
            let _ = a;
            samples_us.push(t0.elapsed().as_nanos() as u64);
        }

        // 完整 tick（含 build_slice）另采一批。
        let mut full_us = Vec::with_capacity(N);
        for _ in 0..N {
            let t0 = Instant::now();
            match tick::tick(&mut clock, &mut sim, false, &mut queue) {
                TickOutcome::Stepped { .. } => {}
                TickOutcome::Skipped => panic!("unexpected skip"),
            }
            full_us.push(t0.elapsed().as_nanos() as u64);
        }

        let report = |label: &str, v: &mut [u64]| {
            v.sort_unstable();
            let n = v.len() as f64;
            let sum: u64 = v.iter().sum();
            let mean = sum as f64 / n;
            let p50 = v[v.len() / 2] as f64;
            let p95 = v[((v.len() as f64) * 0.95) as usize] as f64;
            let max = *v.last().unwrap() as f64;
            eprintln!(
                "{rocket} {label}: mean={:.1}µs p50={:.1}µs p95={:.1}µs max={:.1}µs (n={})",
                mean / 1e3,
                p50 / 1e3,
                p95 / 1e3,
                max / 1e3,
                v.len()
            );
        };

        eprintln!(
            "{rocket} phases (mean over {N}): control={:.1}µs env={:.1}µs asm.step={:.1}µs pad+crash+advance={:.1}µs",
            phase.control_ns as f64 / N as f64 / 1e3,
            phase.env_ns as f64 / N as f64 / 1e3,
            phase.asm_ns as f64 / N as f64 / 1e3,
            phase.pad_crash_ns as f64 / N as f64 / 1e3,
        );
        report("phased(no slice)", &mut samples_us);
        report("full tick(+slice)", &mut full_us);
        eprintln!(
            "{rocket} budget: sim_dt=20ms → headroom ≈ {:.1}% if wall≈p95 full",
            {
                full_us.sort_unstable();
                let p95 = full_us[((full_us.len() as f64) * 0.95) as usize] as f64 / 1e6; // ms
                (1.0 - p95 / 20.0) * 100.0
            }
        );
    }
}

#[test]
fn acc_tracker_diff_semantics() {
    let mut t = SpeedDiffTracker::default();
    // 序列起锚：首片无差分，仅记忆。
    assert_eq!(t.diff(0, 20_000, 100.0), 0.0);
    // 正常步进：dt=20ms、dv=+0.16 → a=+8.0（点火段典型量级）。
    assert!((t.diff(0, 20_020, 100.16) - 8.0).abs() < 1e-9);
    // 焦点切换：vessel_index 变 → 重锚 0.0（新级速度序列起锚）。
    assert_eq!(t.diff(1, 20_040, 50.0), 0.0);
    // 新序列恢复差分：dt=20ms、dv=+0.1 → +5.0。
    assert!((t.diff(1, 20_060, 50.1) - 5.0).abs() < 1e-9);
    // sim_t 不前进（预发射 hold / 切片重喂）→ 0.0 重锚。
    assert_eq!(t.diff(1, 20_060, 50.1), 0.0);
    // sim_t 回退（防御，正常步进不应发生）→ 0.0 重锚。
    assert_eq!(t.diff(1, 20_050, 50.0), 0.0);
    // 回退重锚后再前进：以重锚点为基准正常差分（dt=20ms、dv=+0.2）。
    assert!((t.diff(1, 20_070, 50.2) - 10.0).abs() < 1e-9);
}

#[test]
fn build_slice_fills_solar_orientation_and_rot() {
    let mut queue = SeparationQueue::new();
    let args = test_runtime_args("lm7");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);
    let slice = match tick::tick(&mut clock, &mut sim, false, &mut queue) {
        TickOutcome::Stepped { slice, .. } => slice,
        TickOutcome::Skipped => panic!("expected stepped"),
    };
    let sun_n = (slice.sun_direction[0].powi(2)
        + slice.sun_direction[1].powi(2)
        + slice.sun_direction[2].powi(2))
    .sqrt();
    assert!(
        (sun_n - 1.0).abs() < 1e-9,
        "sun_direction not unit: {sun_n}"
    );
    let focus = slice.focus.pos;
    let rel = slice.earth_position_rel_focus;
    assert!(
        (rel[0] + focus[0]).abs() < 1e-6
            && (rel[1] + focus[1]).abs() < 1e-6
            && (rel[2] + focus[2]).abs() < 1e-6,
        "earth_position_rel_focus should be -focus.pos"
    );
    let pr = slice.planet_rot;
    assert_eq!(pr.len(), 9);
    // 正交：列范数 ≈ 1
    for c in 0..3 {
        let n = (pr[c].powi(2) + pr[3 + c].powi(2) + pr[6 + c].powi(2)).sqrt();
        assert!((n - 1.0).abs() < 1e-6, "planet_rot col {c} norm {n}");
    }
    let flat = [
        sim.asm.state.r.m11,
        sim.asm.state.r.m12,
        sim.asm.state.r.m13,
        sim.asm.state.r.m21,
        sim.asm.state.r.m22,
        sim.asm.state.r.m23,
        sim.asm.state.r.m31,
        sim.asm.state.r.m32,
        sim.asm.state.r.m33,
    ];
    for i in 0..9 {
        assert!(
            (slice.focus.rot[i] - flat[i]).abs() < 1e-12,
            "focus.rot[{i}] mismatch"
        );
    }
    assert!((slice.earth_obliquity_deg - 23.44).abs() < 0.1);
}

#[derive(Default)]
struct PhaseAccum {
    control_ns: u64,
    env_ns: u64,
    asm_ns: u64,
    pad_crash_ns: u64,
}

/// 发射门禁 e2e：hold 期 gate_allows 只放行首步（状态冻结）；Launch 解禁后
/// 满 油门应点火 → 台架释放 → 爬升。用户船 sc_b827cb4b（缺文件则 skip）。
#[test]
fn launch_gate_holds_then_releases_on_launch() {
    let mut queue = SeparationQueue::new();
    use crate::input::InputCmd;
    use crate::runtime::gate_allows;

    let rocket = user_home()
        .join("Library/Application Support/WLCY/SimRocket/spacecraft/sc_b827cb4b/sim.toml");
    if !rocket.is_file() {
        eprintln!("skip repro: user rocket missing");
        return;
    }
    let pkg = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../simrocket_earth/packages/physical");
    let mut args = test_runtime_args("falcon9");
    args.rocket = Some((rocket).display().to_string());
    args.surface_package = Some(pkg);
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    // hold 期：client-step 持续发 Step，gate 只放行首步。
    let mut gate_open = false;
    let mut stepped_once = false;
    let mut steps = 0;
    for _ in 0..20 {
        if gate_allows(gate_open, &mut stepped_once) {
            steps += 1;
        }
    }
    assert_eq!(steps, 1, "hold 期只放行首步");
    for _ in 0..steps {
        tick::tick(&mut clock, &mut sim, gate_open, &mut queue);
    }
    let hold_step = sim.last_slice.step_index;
    assert!(!sim.pad.launched, "hold 期不应离台");
    assert!(!sim.last_slice.stepping, "hold 期切片 stepping=false");

    // Launch：gate 解禁 → 满油门 3 s（150 tick @20 ms）。
    gate_open = true;
    for _ in 0..150 {
        sim.control
            .apply_input(&mut sim.asm, InputCmd::SetThrottle { level: 1.0 });
        tick::tick(&mut clock, &mut sim, gate_open, &mut queue);
    }
    let alt = sim.last_slice.focus.altitude;
    eprintln!(
        "after launch: hold_step={hold_step} step={} alt={alt:.2} launched={} twr={:.2}",
        sim.last_slice.step_index, sim.pad.launched, sim.last_slice.focus.twr
    );
    assert!(
        sim.last_slice.focus.twr > 1.0,
        "满油门 twr 应 >1（船自身 TWR 足）"
    );
    assert!(sim.pad.launched, "有效推力超门槛应释放台架");
    assert!(alt > 10.0, "应已爬升（alt={alt:.2}）");
    assert!(sim.last_slice.stepping, "Launch 后切片 stepping=true");
}

/// 体固经纬（切片/HUD 同口径）：船惯性位 × 当前体固→惯性 rot。
fn pad_test_body_lat_lon(sim: &crate::session::SimBundle) -> (f64, f64) {
    use orbitx_vessel::geocentric_lat_lon_deg_orient;
    geocentric_lat_lon_deg_orient(sim.asm.state.pos, sim.asm.planet_orientation.rot)
}

/// 共转判责（2026-10-26「起飞后相对地面横向移动」）：
/// ① 钉台期体固经纬恒定（钉点随地球转）；
/// ② 离台初速 = 当地共转速度（ω·r·cosλ，文昌 ≈438 m/s）；
/// ③ 释放后无推力抛体 60 s，体固经纬漂移仅为离心-引力纬向不平衡
///    （文昌理论 ~1e-4 °/min），与「地球转、船不转」的 bug 级横漂
///    （≈4°/min，438 m/s）相差 4 个量级——超阈即 orbitx 步进丢共转。
#[test]
fn pad_release_co_rotates_no_lateral_drift() {
    let mut queue = SeparationQueue::new();
    let mut args = test_runtime_args("falcon9");
    args.surface_package = None; // 球形地面：CI 无地表包可跑
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    let (lat0, lon0) = pad_test_body_lat_lon(&sim);

    // ① 钉台 5 s：体固经纬必须恒定。
    for _ in 0..250 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
    }
    let (lat_h, lon_h) = pad_test_body_lat_lon(&sim);
    assert!(
        (lat_h - lat0).abs() < 1e-6,
        "钉台期纬度漂移 {}",
        (lat_h - lat0).abs()
    );
    assert!(
        (lon_h - lon0).abs() < 1e-6,
        "钉台期经度漂移 {}",
        (lon_h - lon0).abs()
    );

    // ② 共转初速。
    let v0 = sim.asm.state.vel.length();
    let v_exp = 7.292_115e-5_f64 * sim.asm.state.pos.length() * lat0.to_radians().cos();
    assert!(
        (v0 - v_exp).abs() / v_exp < 0.02,
        "共转初速偏差: v0={v0:.2} expect={v_exp:.2}"
    );

    // ③ 释放 + 300 m/s 上抛（滞空 ~60 s 全程空中验证），无推力抛体。
    sim.pad.launched = true;
    let up = sim.asm.state.pos.unit();
    sim.asm.state.vel = sim.asm.state.vel + up * 300.0;
    let mut lon_max = 0.0_f64;
    let mut lat_max = 0.0_f64;
    let mut lo_end = 0.0_f64;
    let mut la_end = 0.0_f64;
    for _ in 0..3000 {
        let _ = tick::tick(&mut clock, &mut sim, true, &mut queue);
        if clock.paused() {
            break; // 坠毁终局：位置冻结，漂移上限仍有效
        }
        let (la, lo) = pad_test_body_lat_lon(&sim);
        lon_max = lon_max.max((lo - lon0).abs());
        lat_max = lat_max.max((la - lat0).abs());
        lo_end = lo;
        la_end = la;
    }
    assert!(
        lon_max < 0.02,
        "释放后经度漂移 {:+.5}°（≈{:.0} m）→ orbitx 步进丢共转",
        (lo_end - lon0),
        (lo_end - lon0).abs() * 111_320.0 * lat0.to_radians().cos()
    );
    assert!(lat_max < 0.02, "释放后纬度漂移 {:.5}°", lat_max);
    eprintln!(
        "co-rot diag: lon_drift={:+.6}° lat_drift={:+.6}° omega={:?} v0={v0:.2}",
        lo_end - lon0,
        la_end - lat0,
        sim.asm.planet_orientation.omega,
    );
}

/// 并联助推 TOML（新 exporter dock dir 语义）：三枚助推挂芯级**下半部**
/// 侧向（B 口在自身质心高度、S1 口在 y=−3 侧面 → 质心连线斜向），dock
/// 口方向为贴合面法线（⊥ 纵轴、两口反向共线，Orbiter approach direction）。
const PARALLEL_ROCKET_TOML: &str = r#"
name = "parallel-test"
class = "parallel_test"

[[stages]]
name = "S1"
dry_mass = 60000.0
dry_center = [0.0, 0.0, 0.0]
dry_inertia = [2000000.0, 6000000.0, 2000000.0]
length = 20.0
radius = 2.0
separation_impulse = 4.0

[[stages.tanks]]
id = 0
max_mass = 120000.0
mass = 120000.0
pos = [0.0, 0.0, 0.0]
inertia = [1000000.0, 3000000.0, 1000000.0]
efficiency = 1.0

[[stages.thrusters]]
pos = [0.0, -10.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 900000.0
isp = 300.0
thrust_sl = 900000.0
isp_sl = 280.0

[[stages.docks]]
pos = [2.0, -3.0, 0.0]
dir = [1.0, 0.0, 0.0]
rot = [0.0, 0.0, 1.0]

[[stages.docks]]
pos = [-2.0, -3.0, 0.0]
dir = [-1.0, 0.0, 0.0]
rot = [0.0, 0.0, 1.0]

[[stages.docks]]
pos = [0.0, -3.0, 2.0]
dir = [0.0, 0.0, 1.0]
rot = [1.0, 0.0, 0.0]

[[stages]]
name = "B1"
dry_mass = 12000.0
dry_center = [0.0, 0.0, 0.0]
dry_inertia = [300000.0, 900000.0, 300000.0]
length = 12.0
radius = 1.5
separation_impulse = 4.0

[[stages.tanks]]
id = 0
max_mass = 60000.0
mass = 60000.0
pos = [0.0, 0.0, 0.0]
inertia = [200000.0, 600000.0, 200000.0]
efficiency = 1.0

[[stages.thrusters]]
pos = [0.0, -6.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 1500000.0
isp = 290.0
thrust_sl = 1500000.0
isp_sl = 270.0

[[stages.docks]]
pos = [-1.5, 0.0, 0.0]
dir = [-1.0, 0.0, 0.0]
rot = [0.0, 0.0, 1.0]

[[stages]]
name = "B2"
dry_mass = 12000.0
dry_center = [0.0, 0.0, 0.0]
dry_inertia = [300000.0, 900000.0, 300000.0]
length = 12.0
radius = 1.5
separation_impulse = 4.0

[[stages.tanks]]
id = 0
max_mass = 60000.0
mass = 60000.0
pos = [0.0, 0.0, 0.0]
inertia = [200000.0, 600000.0, 200000.0]
efficiency = 1.0

[[stages.thrusters]]
pos = [0.0, -6.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 1500000.0
isp = 290.0
thrust_sl = 1500000.0
isp_sl = 270.0

[[stages.docks]]
pos = [1.5, 0.0, 0.0]
dir = [1.0, 0.0, 0.0]
rot = [0.0, 0.0, 1.0]

[[stages]]
name = "B3"
dry_mass = 12000.0
dry_center = [0.0, 0.0, 0.0]
dry_inertia = [300000.0, 900000.0, 300000.0]
length = 12.0
radius = 1.5
separation_impulse = 4.0

[[stages.tanks]]
id = 0
max_mass = 60000.0
mass = 60000.0
pos = [0.0, 0.0, 0.0]
inertia = [200000.0, 600000.0, 200000.0]
efficiency = 1.0

[[stages.thrusters]]
pos = [0.0, -6.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 1500000.0
isp = 290.0
thrust_sl = 1500000.0
isp_sl = 270.0

[[stages.docks]]
pos = [0.0, 0.0, -1.5]
dir = [0.0, 0.0, -1.0]
rot = [1.0, 0.0, 0.0]

[[dock_links]]
stage = 0
port = 0
remote_stage = 1
remote_port = 0

[[dock_links]]
stage = 0
port = 1
remote_stage = 2
remote_port = 0

[[dock_links]]
stage = 0
port = 2
remote_stage = 3
remote_port = 0
"#;

/// 并联助推点火全链回归（2026-10-26「侧挂助推没有推力」）：
/// exporter 的径向 dock 口方向已改为贴合面法线（纯径向进近方向，对齐
/// Orbiter approach direction）——本测试以新语义 TOML 验证：
/// ① 下部挂接助推被识别为侧挂叶并进 lit 集；
/// ② SyncPrimary（target 档油门策略）点亮芯级 + 全部侧挂叶；
/// ③ 台架在点火 10 s 窗口内释放并爬升（修复前 TWR 0.25 < 1.05，
///    触发「点火 10 s 推力未超过重量的 1.05 倍」发射失败）。
#[test]
fn parallel_boosters_ignite_and_release_pad() {
    let mut queue = SeparationQueue::new();
    use crate::input::InputCmd;
    use orbitx_vessel::ThrustReadout;

    let dir = tempfile::tempdir().unwrap();
    let rocket_path = dir.path().join("rocket_parallel.toml");
    std::fs::write(&rocket_path, PARALLEL_ROCKET_TOML).unwrap();

    let mut args = test_runtime_args(rocket_path.to_str().unwrap());
    args.surface_package = None; // 球形地面：CI 无地表包可跑
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    // ① 侧挂叶识别（下部挂接几何 + 纯径向 dock dir）。
    let strap: Vec<usize> = sim.asm.strap_on_leaf_indices().map(|(i, _)| i).collect();
    assert_eq!(strap.len(), 3, "strap-on leaves: {strap:?}");
    let lit: Vec<usize> = sim.asm.lit_thrusting_indices().collect();
    for b in &strap {
        assert!(lit.contains(b), "booster {b} not in lit set: {lit:?}");
    }

    // ② SyncPrimary 点火（target 档油门策略，真实会话路径）：油门在
    // controller tick 时落盘，先步进两拍再断言。
    sim.control
        .apply_input(&mut sim.asm, InputCmd::SetThrottle { level: 1.0 });
    for _ in 0..2 {
        let _ = tick::tick(&mut clock, &mut sim, true, &mut queue);
    }
    for (vi, _) in sim.asm.strap_on_leaf_indices() {
        let lv = sim.asm.vessels[vi].thrusters[0].level;
        assert!(lv > 0.99, "booster {vi} throttle {lv}");
    }
    let core_lv = sim.asm.vessels[sim.asm.active].thrusters[0].level;
    assert!(core_lv > 0.99, "core throttle {core_lv}");

    // ③ 台架释放：点火 10 s 窗口内（20 ms 步 → 500 步内）。
    let r0 = sim.asm.state.pos.length();
    let mut launched_at = None;
    for step in 0..500 {
        let _ = tick::tick(&mut clock, &mut sim, true, &mut queue);
        if !sim.launch_failed_msg.is_empty() {
            panic!("发射失败: {}", sim.launch_failed_msg);
        }
        if sim.pad.launched {
            launched_at = Some(step);
            break;
        }
    }
    let step = launched_at.unwrap_or_else(|| panic!("点火 10 s 内未释放台架"));
    for _ in 0..200 {
        let _ = tick::tick(&mut clock, &mut sim, true, &mut queue);
    }
    let alt_gain = sim.asm.state.pos.length() - r0;
    // 4 s 爬升：TWR≈1.39 → 净加速 ~3.8 m/s²，量级 ~30 m；下限只要求
    // 「确实离台爬升、未坠回」。
    assert!(alt_gain > 10.0, "释放后未爬升: {alt_gain:.1} m");
    eprintln!("parallel diag: launched@step={step} alt_gain={alt_gain:.1} m");
}

/// 用户真实装配（sc_cache/sim.toml 快照）：侧挂分离后主火箭稳定性回归。
///（2026-10-27 实机失控：分离前 rot 稳 0.075 → 分离后 8s 涨到 0.485。）
///
/// 根因（已修，本测试守护）：`add_component_force_and_moment` 力矩平移项
/// 叉积反序（`F×r` 应为 `r×F`，P4.0 引入）——组合体上所有 gimbal TVC 力矩
/// 反号，主推沿轴分量不受影响故爬升段稳定，分离后气动失稳力矩（body_cop
/// =AABB 中心 + 质心上移）与反号 TVC 叠加 → 0.5°→14° 攻角发散。
/// 单船平移项≈0，故 tvc 单测从未暴露。
///
/// SC_NO_TVC=1 跑为关推力对照（纯气动+重力，应同样稳定）；SC_TVC_DEBUG=1
/// 打印 apply_tvc 逐帧指令（配合幅值诊断块定位控制链问题）。
#[test]
fn sc_cache_strap_on_separation_stability() {
    let mut queue = SeparationQueue::new();
    use crate::runtime::tick::TickOutcome;

    let rocket_path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/sc_cache_sim.toml"
    );
    let args = test_runtime_args(rocket_path);
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    sim.control.apply_input(
        &mut sim.asm,
        crate::input::InputCmd::SetThrottle { level: 1.0 },
    );
    let mut clock = Clock::new(20);

    let mut launched = false;
    for _ in 0..5_000 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
        if sim.pad.launched {
            launched = true;
            break;
        }
    }
    assert!(launched, "failed to launch");

    // 爬升到用户实机分离时机（日志 alt≈4.2 km）再分离；期间监控攻角增长。
    for i in 0..2_000 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
        if (sim.asm.state.pos.length() - 6_371_000.0) > 4_200.0 {
            break;
        }
        if i % 100 == 99 {
            let vel = sim.asm.state.vel;
            let by = sim.asm.state.r.col(1);
            let ca = (vel.length() > 1.0)
                .then(|| {
                    orbitx_math::dot(vel.unit(), by)
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees()
                })
                .unwrap_or(0.0);
            eprintln!(
                "[爬升] t={:.1}s alt={:.0} m |v|={:.1} 攻角={ca:.3}° |omega|={:.6}",
                (i + 1) as f64 * 0.05,
                sim.asm.state.pos.length() - 6_371_000.0,
                vel.length(),
                sim.asm.state.omega.length()
            );
        }
    }
    let r00_pre = sim.asm.state.r.m11;
    let pre = sim.asm.state.omega.length();
    let pre_alt = sim.asm.state.pos.length();
    eprintln!(
        "[复现] 分离前: |omega|={pre:.5} rad/s rot[0][0]={r00_pre:.4} alt={:.0} m",
        pre_alt - 6_371_000.0
    );

    sim.control
        .apply_input(&mut sim.asm, crate::input::InputCmd::Separate);
    let detached = sim.asm.vessels.iter().filter(|v| v.detached).count();
    eprintln!("[复现] 分离后 detached={detached}");

    // 幅值诊断：分离后 I、TVC 权限、气动失稳力矩量级对比。
    {
        let pmi = sim.asm.composite_pmi();
        let m = sim.asm.total_mass();
        eprintln!(
            "[幅值] pmi=({:.2},{:.2},{:.2}) m={:.0} I_x={:.3e} I_z={:.3e}",
            pmi.x,
            pmi.y,
            pmi.z,
            m,
            pmi.x * m,
            pmi.z * m
        );
        let caps = match &sim.control {
            crate::session::ActiveControl::Manual { caps, .. } => caps,
            _ => {
                eprintln!("[幅值] 非 Manual 控制，跳过 TVC 权限诊断");
                return;
            }
        };
        if let Some(g) = caps.tvc_groups.first() {
            let mut authority = 0.0;
            for &(tvvi, ti) in &g.thrusters {
                let v = &sim.asm.vessels[tvvi];
                let c = sim
                    .asm
                    .components
                    .iter()
                    .find(|c| c.vessel_index == tvvi)
                    .unwrap();
                let t = &v.thrusters[ti];
                let r = c.rpos + orbitx_math::mul(c.rrot, t.pos);
                authority += t.current_thrust(0.0) * r.y.abs();
                eprintln!(
                    "[幅值] tvvi={tvvi} ti={ti} thrust={:.3e} r.y={:.2} level={:.2}",
                    t.current_thrust(0.0),
                    r.y,
                    t.level
                );
            }
            eprintln!("[幅值] authority(ΣT·L)={authority:.3e} group_id={}", g.id);
        }
        let q = 0.5 * 1.225 * 360.0_f64.powi(2) * (-sim.asm.state.pos.z / 8000.0).exp();
        eprintln!("[幅值] 估算动压 q={q:.1} Pa（Q8000 近似）");
    }

    // 对照组：关推力（无 TVC 力矩、无推力加速度），纯气动+重力。
    if std::env::var("SC_NO_TVC").is_ok() {
        sim.control.apply_input(
            &mut sim.asm,
            crate::input::InputCmd::SetThrottle { level: 0.0 },
        );
        eprintln!("[对照] TVC 已关闭（throttle=0）");
    }

    // 诊断：分离瞬间的横速（反冲不对称性）与攻角演化。
    let vel0 = sim.asm.state.vel;
    let up = sim.asm.state.pos.unit();
    let body_y = sim.asm.state.r.col(1);
    eprintln!(
        "[诊断] vel0=({:.1},{:.1},{:.1}) |v|={:.2} up=({:.3},{:.3},{:.3}) body_y=({:.3},{:.3},{:.3})",
        vel0.get(0),
        vel0.get(1),
        vel0.get(2),
        vel0.length(),
        up.get(0),
        up.get(1),
        up.get(2),
        body_y.get(0),
        body_y.get(1),
        body_y.get(2)
    );
    let r0 = sim.asm.state.r;
    // 真实空速（惯性 vel − 行星牵连）与大气系攻角。
    let w_earth = sim.asm.planet_orientation.omega;
    let wind0 = orbitx_math::cross(w_earth, sim.asm.state.pos);
    let vair0 = vel0 - wind0;
    let ca0 = (vair0.length() > 1.0)
        .then(|| {
            orbitx_math::dot(vair0.unit(), body_y)
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees()
        })
        .unwrap_or(0.0);
    let tilt = orbitx_math::dot(body_y, up)
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees();
    eprintln!(
        "[诊断] |v|={:.2} |vair|={:.2} 攻角(大气系)={ca0:.3}° 体轴-竖直倾角={tilt:.3}°",
        vel0.length(),
        vair0.length()
    );

    // 分离后 30 s（600 步）：监控主组合体角速度与姿态演化（临时长程验证）。
    let mut max_omega = pre;
    for i in 0..600 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
        let w = sim.asm.state.omega.length();
        max_omega = max_omega.max(w);
        if i % 40 == 39 {
            let va = sim.asm.state.vel - orbitx_math::cross(w_earth, sim.asm.state.pos);
            let by2 = sim.asm.state.r.col(1);
            let ca = (va.length() > 1.0)
                .then(|| {
                    orbitx_math::dot(va.unit(), by2)
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees()
                })
                .unwrap_or(0.0);
            eprintln!(
                "[复现] t+{:.1}s: |omega|={w:.5} rad/s rot[0][0]={:.4} 攻角(大气系)={ca:.3}° |vair|={:.1}",
                (i + 1) as f64 * 0.05,
                sim.asm.state.r.m11,
                va.length()
            );
        }
    }
    eprintln!(
        "[复现] 30s 内 max|omega|={max_omega:.5}（分离前 {pre:.5}）alt={:.0} m",
        sim.asm.state.pos.length() - pre_alt
    );
    assert!(detached >= 3, "侧挂应被拆走: detached={detached}");
    assert!(
        max_omega < 0.05,
        "分离后主组合体应保持稳定: max|omega|={max_omega:.5}"
    );
}

#[test]
fn focus_thrust_dir_tracks_gimbal_cmd() {
    let mut queue = SeparationQueue::new();
    // WP1 回归（2026-10-29）：thrust_dir = 跨全簇推进器推力加权合成方向
    //（体轴）；PitchTo 指令下 gimbal 以速率逼近 → 方向偏离 +Y。混合簇里
    // 只读单台的旧口径（首台固定喷管 gimbal 恒 0）由此守护。
    use crate::input::InputCmd;
    use crate::runtime::tick::TickOutcome;

    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    sim.control
        .apply_input(&mut sim.asm, InputCmd::SetThrottle { level: 1.0 });
    sim.control.apply_input(
        &mut sim.asm,
        InputCmd::SetAttitudeAxes {
            pitch: 0.3,
            yaw: 0.0,
            roll: 0.0,
        },
    );

    // 步进 ~2s：gimbal 0.12 rad/s 逼近指令（max_angle 0.122 内），合成方向
    // 随之偏出 +Y。PD 稳态跟踪下 cmd→0（阻尼项抵消比例项，ω≈0.11 rad/s
    // 维持转动）——断言取**全程最大偏差**（瞬态饱和段），勿取末值。
    let mut max_dev = 0.0_f64;
    let mut dir = [0.0_f64, 1.0, 0.0];
    for _ in 0..100 {
        if let TickOutcome::Stepped { slice, .. } =
            tick::tick(&mut clock, &mut sim, false, &mut queue)
        {
            dir = slice.focus.thrust_dir;
            let dev = 1.0 - dir[1]; // 1 − cos(偏角)，小角近似
            if dev > max_dev {
                max_dev = dev;
            }
        }
    }
    assert!(
        max_dev > 1e-3,
        "thrust_dir must deviate during gimbal transient, max_dev={max_dev} (final {dir:?})"
    );
    // 单位向量守卫。
    let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    assert!(
        (len - 1.0).abs() < 1e-6,
        "thrust_dir must be unit, len={len}"
    );
}

#[test]
fn focus_thrust_dir_tracks_gimbal_after_separation() {
    let mut queue = SeparationQueue::new();
    // WP1 + 堆叠语义回归（2026-10-29）：分离后新主级（S2）的 TVC 必须接管
    // ——旧 `tvc_groups.first()` 恒命中 S1 组，分离后 S2 无 TVC（yaw 不收敛/
    // 喷管无动画实锤）。Separate → SetAttitudeAxes → 断言 focus（=S2）的
    // thrust_dir 瞬态偏离 +Y。
    use crate::input::InputCmd;
    use crate::runtime::tick::TickOutcome;

    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);

    sim.control
        .apply_input(&mut sim.asm, InputCmd::SetThrottle { level: 1.0 });
    // 点火起飞数步（建立在飞状态），随后级间分离。
    for _ in 0..50 {
        let _ = tick::tick(&mut clock, &mut sim, false, &mut queue);
    }
    sim.control.apply_input(&mut sim.asm, InputCmd::Separate);
    sim.control.apply_input(
        &mut sim.asm,
        InputCmd::SetAttitudeAxes {
            pitch: 0.3,
            yaw: 0.0,
            roll: 0.0,
        },
    );

    // 分离后步进 ~2s：新主级（S2）TVC 接管，合成方向瞬态偏离 +Y。
    let mut max_dev = 0.0_f64;
    let mut dir = [0.0_f64, 1.0, 0.0];
    for _ in 0..100 {
        if let TickOutcome::Stepped { slice, .. } =
            tick::tick(&mut clock, &mut sim, false, &mut queue)
        {
            dir = slice.focus.thrust_dir;
            let dev = 1.0 - dir[1];
            if dev > max_dev {
                max_dev = dev;
            }
        }
    }
    assert!(
        max_dev > 1e-3,
        "分离后新主级 thrust_dir must track gimbal cmd, max_dev={max_dev} (final {dir:?})"
    );
}

#[test]
fn set_attitude_nose_dispatch_and_slice_passthrough() {
    // M3 端到端：SetAttitudeNose → TargetMode::NoseTo → slice.nose_target
    // 顶层透传（体固系 3 元素单位向量）；切回 SetAttitudeAxes 后清空。
    use crate::input::InputCmd;
    use crate::runtime::tick::TickOutcome;

    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);
    let mut queue = SeparationQueue::new();

    sim.control
        .apply_input(&mut sim.asm, InputCmd::SetThrottle { level: 1.0 });
    sim.control.apply_input(
        &mut sim.asm,
        InputCmd::SetAttitudeNose {
            azimuth: 0.5,
            elevation: 0.3,
            roll: 0.0,
        },
    );

    let mut saw_nose = false;
    for _ in 0..40 {
        if let TickOutcome::Stepped { slice, .. } =
            tick::tick(&mut clock, &mut sim, false, &mut queue)
        {
            if slice.nose_target.len() == 3 {
                let len = (slice.nose_target[0] * slice.nose_target[0]
                    + slice.nose_target[1] * slice.nose_target[1]
                    + slice.nose_target[2] * slice.nose_target[2])
                    .sqrt();
                assert!(
                    (len - 1.0).abs() < 1e-9,
                    "nose_target 应为单位向量: len={len}"
                );
                saw_nose = true;
            } else {
                assert!(
                    slice.nose_target.is_empty(),
                    "nose_target 只能是 3 元素或空: {:?}",
                    slice.nose_target
                );
            }
        }
    }
    assert!(saw_nose, "NoseTo 模式下切片应携带 nose_target");

    // 切回 PitchTo（tip 角语义旧指令）：nose_target 清空（无模式残留）。
    sim.control.apply_input(
        &mut sim.asm,
        InputCmd::SetAttitudeAxes {
            pitch: 0.0,
            yaw: 0.0,
            roll: 0.0,
        },
    );
    let mut saw_empty = false;
    for _ in 0..10 {
        if let TickOutcome::Stepped { slice, .. } =
            tick::tick(&mut clock, &mut sim, false, &mut queue)
        {
            assert!(
                slice.nose_target.is_empty(),
                "非 NoseTo 模式 nose_target 必须为空: {:?}",
                slice.nose_target
            );
            saw_empty = true;
        }
    }
    assert!(saw_empty, "切换后应有切片下发");
}

// ── v8 载荷舱分体端到端（真实 toml 键面 → config → spec → vessel → 命令域）──
// 用户裁决 2026-12-07：手动空格（Separate）不得控制整流罩释放——罩瓣分离专属
// Jettison 通道；载荷体释放专属 ReleasePayload 通道（罩门禁+焦点迁移）。

#[test]
fn v8_cache_rocket_three_command_domain_e2e() {
    use crate::session::ActiveControl;
    use orbitx_controller::capability::ControlCapability;
    use orbitx_controller::target::{TargetController, TargetMode};
    use orbitx_vessel::{stage_spec_from_config, Assembly};

    // 键面 = sc_cache 真实导出形态（bay_split checker 同构装配五级）
    let toml = r#"
schema = 2
name = "v8bay"
class = "v8bay"
[[stages]]
name = "S1"
dry_mass = 6000.0
length = 10.0
radius = 1.675
separation_impulse = 2.0
[[stages]]
name = "S2"
dry_mass = 120.0
length = 0.7
radius = 1.6
separation_impulse = 2.0
# 底口(0)+顶口(P1)+两径向口(F1/F2)——dock_links 引用越界口会被静默弃链
[[stages.docks]]
pos = [0.0, -0.35, 0.0]
dir = [0.0, -1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages.docks]]
pos = [0.0, 0.35, 0.0]
dir = [0.0, 1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages.docks]]
pos = [1.5, 0.0, 0.0]
dir = [1.0, 0.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages.docks]]
pos = [-1.5, 0.0, 0.0]
dir = [-1.0, 0.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages]]
name = "P1"
dry_mass = 2108.5664
length = 4.2
radius = 1.17
separation_impulse = 35.14
is_payload_unit = true
[[stages]]
name = "F1"
dry_mass = 1005.4
length = 10.35
radius = 2.1
separation_impulse = 5.43
is_fairing_shell = true
[[stages]]
name = "F2"
dry_mass = 1005.4
length = 10.35
radius = 2.1
separation_impulse = 5.43
is_fairing_shell = true
[[dock_links]]
stage = 0
port = 1
remote_stage = 1
remote_port = 0
[[dock_links]]
stage = 1
port = 1
remote_stage = 2
remote_port = 0
[[dock_links]]
stage = 1
port = 2
remote_stage = 3
remote_port = 0
[[dock_links]]
stage = 1
port = 3
remote_stage = 4
remote_port = 0
"#;
    let cfg = RocketConfig::from_toml_str(toml).expect("v8 键面解析");
    // 真链路：serde → StageConfig → StageSpec → Vessel（is_payload_unit 随链落位）
    let specs: Vec<_> = cfg.stages.iter().map(stage_spec_from_config).collect();
    let mut asm = Assembly::with_dock_links(&specs, StateVectors::default(), &{
        let links: Vec<(usize, usize, usize, usize)> = cfg
            .dock_links
            .as_ref()
            .expect("dock_links")
            .iter()
            .map(|l| (l.stage, l.port, l.remote_stage, l.remote_port))
            .collect();
        links
    });
    assert!(asm.vessels[2].is_payload_unit, "P1 身份随真链路落位");
    assert!(asm.vessels[3].is_fairing_shell && asm.vessels[4].is_fairing_shell);

    let mut control = ActiveControl::Manual {
        controller: TargetController::new(TargetMode::VerticalHold { throttle: 0.0 }),
        caps: ControlCapability::for_primary(&asm),
    };

    // ① Separate（空格）：罩瓣零 detached（目标域正交，用户裁决）
    control.apply_input(&mut asm, crate::input::InputCmd::Separate);
    let fs_detached = asm
        .vessels
        .iter()
        .filter(|v| v.is_fairing_shell && v.detached)
        .count();
    assert_eq!(fs_detached, 0, "空格不得拆罩瓣");

    // ② Jettison：罩瓣全抛
    control.apply_input(&mut asm, crate::input::InputCmd::Jettison);
    let fs_detached = asm
        .vessels
        .iter()
        .filter(|v| v.is_fairing_shell && v.detached)
        .count();
    assert_eq!(fs_detached, 2, "Jettison 全抛两瓣");
    let _ = asm.take_pending_separations();

    // ③ ReleasePayload：门禁放行 → 焦点切载荷体 + undock
    control.apply_input(&mut asm, crate::input::InputCmd::ReleasePayload);
    let p_idx = asm
        .vessels
        .iter()
        .position(|v| v.is_payload_unit)
        .expect("P1 存在");
    assert!(!asm.vessels[p_idx].detached, "载荷体保活");
    assert_eq!(asm.active, p_idx, "焦点自动切载荷");

    // ④ 幂等：再发 Ok 空操作（载荷体已无连接口）
    control.apply_input(&mut asm, crate::input::InputCmd::ReleasePayload);
    assert_eq!(asm.active, p_idx, "焦点保持载荷");
}

// ── payload_satbus（INS-OR）：StageConfig 两键 / RCS 注入 / 同件投影 ──

use orbitx_config::RocketConfig;
use orbitx_vessel::stage_spec_from_config;

/// WB-14a（旧档兼容，v1.4 口径）：旧 sim.toml 无 `rcs_thrusters` → serde
/// 缺省 None = 无 RCS；含**已退役键** `rcs_max_thrust_n` 的档按未知键忽略
/// （无 RCS，不报错）；新档 `rcs_thrusters[]` 四字段 + role 12 枚举（含
/// `lin_x+`/`lin_z-` 带 ± 后缀字面量）可解析（03 §2.7 兼容矩阵 + §2.1 表）。
#[test]
fn wb14_stage_config_keys_default_and_parse() {
    let old = RocketConfig::from_toml_str(
        r#"
name = "old"
class = "old"
[[stages]]
name = "S1"
dry_mass = 1000.0
length = 8.0
radius = 1.5
separation_impulse = 2.0
"#,
    )
    .unwrap();
    let s = &old.stages[0];
    assert!(s.rcs_thrusters.is_none(), "旧档缺省 None = 无 RCS");
    assert!(!s.is_fairing_shell, "旧档缺省 false = 普通级");

    // 已退役键 rcs_max_thrust_n：serde 未知键忽略（容忍旧工具链写出）。
    let retired = RocketConfig::from_toml_str(
        r#"
name = "retired"
class = "retired"
[[stages]]
name = "S1"
dry_mass = 1000.0
length = 8.0
radius = 1.5
separation_impulse = 2.0
rcs_max_thrust_n = 900.0
"#,
    )
    .unwrap();
    assert!(
        retired.stages[0].rcs_thrusters.is_none(),
        "退役键按未知键忽略（公式注入退役后无 RCS 语义）"
    );

    let new = RocketConfig::from_toml_str(
        r#"
name = "new"
class = "new"
[[stages]]
name = "F1"
dry_mass = 500.0
length = 10.0
radius = 1.9
separation_impulse = 2.0
is_fairing_shell = true
[[stages]]
name = "S2"
dry_mass = 3000.0
length = 8.0
radius = 1.9
separation_impulse = 2.0
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y+"
[[stages.rcs_thrusters]]
pos = [2.0, 0.0, 0.0]
dir = [1.0, 0.0, 0.0]
thrust_n = 60.0
role = "lin_x+"
[[stages.rcs_thrusters]]
pos = [0.0, 0.0, -1.9]
dir = [0.0, 0.0, -1.0]
thrust_n = 40.0
role = "lin_z-"
"#,
    )
    .unwrap();
    assert_eq!(new.stages[0].is_fairing_shell, true);
    assert!(!new.stages[1].is_fairing_shell);
    let nozzles = new.stages[1].rcs_thrusters.as_ref().unwrap();
    assert_eq!(nozzles.len(), 3);
    assert_eq!(nozzles[0].role, orbitx_config::RcsRole::PitchUp);
    assert_eq!(nozzles[1].role, orbitx_config::RcsRole::LinXPlus);
    assert_eq!(nozzles[2].role, orbitx_config::RcsRole::LinZMinus);
    assert_eq!(nozzles[2].thrust_n, 40.0);
}

/// WB-14b（声明一致性口径，v1.4）：`rcs_thrusters[]` 声明 → 构造逐条一致
/// （pos/dir/thrust_n/Isp 220）+ role ↔ 组归属（同组多喷口 = 组内多成员，
/// `max_thrust_sum` = 声明推力 Σ）；声明构造追加在主推之后（n_main 不变）。
#[test]
fn wb14_declared_rcs_construction_matches_declarations() {
    let cfg = RocketConfig::from_toml_str(
        r#"
name = "mod"
class = "mod"
[[stages]]
name = "S2"
dry_mass = 3000.0
length = 8.0
radius = 1.9
separation_impulse = 2.0
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y+"
[[stages.rcs_thrusters]]
pos = [0.0, -3.0, -1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y-"
[[stages.rcs_thrusters]]
pos = [0.5, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 80.0
role = "rot_y+"
[[stages.rcs_thrusters]]
pos = [2.0, 0.0, 0.0]
dir = [1.0, 0.0, 0.0]
thrust_n = 60.0
role = "lin_x+"
"#,
    )
    .unwrap();
    let mut asm = orbitx_vessel::Assembly::new(
        &cfg.stages.iter().map(stage_spec_from_config).collect::<Vec<_>>(),
        StateVectors::default(),
    );
    crate::session::build_declared_rcs(&mut asm, &cfg.stages);
    let v = &asm.vessels[0];
    let nozzles = cfg.stages[0].rcs_thrusters.as_ref().unwrap();
    assert_eq!(v.thrusters.len(), nozzles.len(), "构造台数 = 声明条数");
    assert_eq!(v.thruster_groups.len(), 3, "role 去重后 3 组（pitch_up 多成员并 1 组）");
    assert_eq!(v.n_main_thrusters, 0, "声明台追加在主推之后（同件时主推在前）");
    use orbitx_math::Vec3;
    // 逐条一致性：pos/dir/thrust_n/Isp 与声明一一对应（按追加序）。
    // 逐条一致性：pos/dir/thrust_n/Isp 与声明一一对应（按追加序）。
    // **2026-12-07 装载边界 z 翻转**（add_declared_rcs S·v·S）：构造 pos/dir 的
    // z 分量 = 声明值取反；Isp 220 单组元肼（2026-12-07 v1.5 神舟锚精化）。
    for (t, nz) in v.thrusters.iter().zip(nozzles.iter()) {
        let p = Vec3::new(nz.pos[0], nz.pos[1], -nz.pos[2]);
        let d = Vec3::new(nz.dir[0], nz.dir[1], -nz.dir[2]);
        assert!((t.pos - p).length() < 1e-12, "pos 应与声明一致（z 翻转后）");
        assert!((t.base_dir - d).length() < 1e-12, "dir 应与声明一致（z 翻转后）");
        assert!((t.max_thrust - nz.thrust_n).abs() < 1e-12, "thrust_n 逐条一致");
        assert!((t.isp - 220.0).abs() < 1e-9, "Isp 220 单组元肼（v1.5 神舟锚精化）");
    }
    // role ↔ 组归属：pitch_up 组 = 两个成员（多喷口合法），Σ 推力 200。
    let up = v
        .thruster_groups
        .iter()
        .find(|g| g.group_type == orbitx_vessel::ThrusterGroupType::AttPitchUp)
        .unwrap();
    assert_eq!(up.thruster_indices, vec![0, 2], "同组多喷口 = 组内多成员");
    assert!((up.max_thrust_sum - 200.0).abs() < 1e-12, "组推力 = 声明 Σ");
    let right = v
        .thruster_groups
        .iter()
        .find(|g| g.group_type == orbitx_vessel::ThrusterGroupType::AttRight)
        .unwrap();
    assert_eq!(right.thruster_indices, vec![3]);
    assert!((right.max_thrust_sum - 60.0).abs() < 1e-12);
    // role 映射一一对应（§2.1 表抽样）。
    assert_eq!(
        orbitx_vessel::rcs_role_to_group(orbitx_config::RcsRole::LinZMinus),
        orbitx_vessel::ThrusterGroupType::AttBack
    );
    assert_eq!(
        orbitx_vessel::rcs_role_to_group(orbitx_config::RcsRole::BankLeft),
        orbitx_vessel::ThrusterGroupType::AttBankLeft
    );
}

/// WB-14c（零回归，v1.4 口径）：旧档（无键 / 含退役键）装配零构造——
/// thrusters/groups 与既有链逐位一致；rcs_enabled 缺省关（WorkFlow 标志
/// false）时步进不耗燃料。
#[test]
fn wb14_no_key_means_no_construction_and_fuel_untouched_when_rcs_off() {
    // 旧档零构造。
    let old = RocketConfig::from_toml_str(
        r#"
name = "old"
class = "old"
[[stages]]
name = "S1"
dry_mass = 1000.0
length = 8.0
radius = 1.5
separation_impulse = 2.0
[[stages.tanks]]
id = 0
max_mass = 500.0
pos = [0.0, 0.0, 0.0]
inertia = [1.0, 1.0, 1.0]
"#,
    )
    .unwrap();
    let mut asm = orbitx_vessel::Assembly::new(
        &old.stages.iter().map(stage_spec_from_config).collect::<Vec<_>>(),
        StateVectors::default(),
    );
    crate::session::build_declared_rcs(&mut asm, &old.stages);
    assert!(
        asm.vessels[0].thrusters.is_empty() && asm.vessels[0].thruster_groups.is_empty(),
        "无键级零构造（caps.rcs_groups 投影零差异的源头）"
    );

    // rcs_enabled 关：声明构造级步进燃料读数不变（上升段不耗模块燃料）。
    let cfg = RocketConfig::from_toml_str(
        r#"
name = "mod"
class = "mod"
[[stages]]
name = "S2"
dry_mass = 3000.0
length = 8.0
radius = 1.9
separation_impulse = 2.0
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y+"
[[stages.tanks]]
id = 0
max_mass = 1000.0
pos = [0.0, 0.0, 0.0]
inertia = [1.0, 1.0, 1.0]
"#,
    )
    .unwrap();
    let mut asm = orbitx_vessel::Assembly::new(
        &cfg.stages.iter().map(stage_spec_from_config).collect::<Vec<_>>(),
        StateVectors::default(),
    );
    crate::session::build_declared_rcs(&mut asm, &cfg.stages);
    let f0 = asm.vessels[0].fuel_mass();
    for _ in 0..10 {
        asm.step(0.02, orbitx_vessel::StepEnv::primary0(&[]));
    }
    assert!(
        (asm.vessels[0].fuel_mass() - f0).abs() < 1e-9,
        "rcs_enabled 关（无任何组指令）时燃料读数不变"
    );
}

/// WB-18（R-7.4 同件投影专项，v1.4 声明口径）：复合件快照 → sim.toml
/// （同件 Mass+Tank+Engine+Rcs 声明）→ orbitx 装配 → thrusters = 1 主推 +
/// 声明 RCS 全数；RCS pos/dir/thrust_n/role 与 `rcs_thrusters[]` 逐条一致
/// （体系）+ role ↔ 组归属断言；主推 pos 在 −Y 端；RCS 与主推**同罐池**。
#[test]
fn wb18_body_engine_same_part_projection() {
    let cfg = RocketConfig::from_toml_str(
        r#"
name = "satbus"
class = "satbus"
[[stages]]
name = "S2"
dry_mass = 3000.0
length = 8.0
radius = 1.9
separation_impulse = 2.0
[stages.geometry]
bottom_offset_m = 4.0
top_offset_m = 4.0
max_radius_m = 1.9
[[stages.thrusters]]
pos = [0.0, -4.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust = 10000.0
isp = 290.0
[[stages.tanks]]
id = 0
max_mass = 1000.0
pos = [0.0, 0.0, 0.0]
inertia = [1.0, 1.0, 1.0]
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y+"
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, -1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y-"
[[stages.rcs_thrusters]]
pos = [1.9, 3.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_x-"
[[stages.rcs_thrusters]]
pos = [-1.9, 3.0, 0.0]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_x+"
"#,
    )
    .unwrap();
    let mut asm = orbitx_vessel::Assembly::new(
        &cfg.stages.iter().map(stage_spec_from_config).collect::<Vec<_>>(),
        StateVectors::default(),
    );
    crate::session::build_declared_rcs(&mut asm, &cfg.stages);
    let v = &asm.vessels[0];
    let nozzles = cfg.stages[0].rcs_thrusters.as_ref().unwrap();
    assert_eq!(
        v.thrusters.len(),
        1 + nozzles.len(),
        "1 主推 + 声明 RCS 全数（同件投影无先例固化）"
    );
    assert_eq!(v.n_main_thrusters, 1, "主推范围 = 复合件根引擎");
    assert!(
        v.thrusters[0].pos.y < 0.0 && (v.thrusters[0].pos.y - (-4.0)).abs() < 1e-12,
        "主推 pos 在零件 −Y 端（喷口向下），got {:?}",
        v.thrusters[0].pos
    );
    // 声明一致性：追加段逐条 = rcs_thrusters[] 声明；role ↔ 组归属。
    use orbitx_math::Vec3;
    // 2026-12-07 装载边界 z 翻转：构造 pos/dir z 分量 = 声明取反。
    for (k, nz) in nozzles.iter().enumerate() {
        let t = &v.thrusters[1 + k];
        let p = Vec3::new(nz.pos[0], nz.pos[1], -nz.pos[2]);
        let d = Vec3::new(nz.dir[0], nz.dir[1], -nz.dir[2]);
        assert!((t.pos - p).length() < 1e-12 && (t.base_dir - d).length() < 1e-12);
        assert!((t.max_thrust - nz.thrust_n).abs() < 1e-12);
        let gt = orbitx_vessel::rcs_role_to_group(nz.role);
        let grp = v
            .thruster_groups
            .iter()
            .find(|g| g.group_type == gt)
            .unwrap_or_else(|| panic!("role {nz:?} 应有对应组"));
        assert!(
            grp.thruster_indices.contains(&(1 + k)),
            "喷口 {k} 应归属其 role 组"
        );
    }
    // **独立气源（2026-12-07 v1.5「每级一罐」取代 R-8.3 罐池共享）**：RCS 组
    // 点火 → 只扣 rcs_gas，主燃料罐池分文不动；无气装载（缺省 0）时 RCS 零推
    // （门控 rcs_gas_thrust_scale）。主推燃料消耗仍走罐池（既有口径不变）。
    let f0 = v.fuel_mass();
    assert!(
        (v.rcs_gas_mass - 0.0).abs() < 1e-12 && v.rcs_gas_max == 0.0,
        "旧档无 rcs_gas_kg → 无气装载（缺省 0 兼容）"
    );
    orbitx_vessel::set_group_level(
        &mut asm.vessels[0],
        orbitx_vessel::ThrusterGroupType::AttPitchUp,
        1.0,
    );
    for _ in 0..5 {
        asm.step(0.02, orbitx_vessel::StepEnv::primary0(&[]));
    }
    assert_eq!(
        asm.vessels[0].fuel_mass(),
        f0,
        "RCS 点火不得消耗主燃料罐池（独立气源契约）"
    );

    // 有气装载：点火 → 气量下降（质量同入 mass/com 链）。
    let mut spec = stage_spec_from_config(&cfg.stages[0]);
    spec.rcs_gas_kg = 10.0;
    let mut asm2 = orbitx_vessel::Assembly::new(
        std::slice::from_ref(&spec),
        orbitx_math::StateVectors::default(),
    );
    crate::session::build_declared_rcs(&mut asm2, &cfg.stages);
    let v2 = &mut asm2.vessels[0];
    assert!((v2.rcs_gas_mass - 10.0).abs() < 1e-12, "装载 = rcs_gas_kg");
    let m0 = v2.mass();
    let f_before = v2.fuel_mass();
    orbitx_vessel::set_group_level(
        v2,
        orbitx_vessel::ThrusterGroupType::AttPitchUp,
        1.0,
    );
    for _ in 0..5 {
        asm2.step(0.02, orbitx_vessel::StepEnv::primary0(&[]));
    }
    assert!(
        asm2.vessels[0].rcs_gas_mass < 10.0 - 1e-9,
        "RCS 点火扣独立气源"
    );
    assert_eq!(
        asm2.vessels[0].fuel_mass(),
        f_before,
        "主燃料罐池不动（RCS 只扣气源）"
    );
    assert!(
        asm2.vessels[0].mass() < m0 - 1e-9,
        "气质量计入 mass 链（耗气即减重）"
    );
}

/// WB-16（INS-OR 侧组装）：激活事件 TTL 队列 → build_slice 组装
/// `stage_activated_events`（窗口内每片重发，消费端按 (born_t_ms, stage) 去重）。
#[test]
fn wb16_build_slice_carries_stage_activated_events() {
    let args = test_runtime_args("falcon9");
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");
    let mut clock = Clock::new(20);
    for _ in 0..10 {
        clock.advance_fixed_step();
    }
    // 图编排上报 (stage, born_step) → 入队（tick 1.5 步同路径）。
    sim.activated.enqueue(vec![("S2".into(), 5)]);
    sim.activated.prune(clock.step_index(), clock.warp());
    let slice = tick::build_slice(&clock, &mut sim, true, &SeparationQueue::new());
    assert_eq!(slice.stage_activated_events.len(), 1, "切片携带激活事件");
    assert_eq!(slice.stage_activated_events[0].stage, "S2");
    assert_eq!(slice.stage_activated_events[0].born_t_ms, 100, "born_step 5 × 20ms");
    // serde 缺省兼容（WB-8 OR 侧）：新 slice 剥新字段（模拟旧读方/旧数据）
    // 反序列化进新结构 → stage_activated_events 缺省空、StageTelem rcs 轴缺省 0。
    let mut val = serde_json::to_value(orbitx_protocol::mem::Slice::default()).unwrap();
    val.as_object_mut()
        .unwrap()
        .remove("stage_activated_events");
    let stripped: orbitx_protocol::mem::Slice = serde_json::from_value(val).unwrap();
    assert!(
        stripped.stage_activated_events.is_empty(),
        "旧 slice 无新字段 → serde default 命中空"
    );
    let old_stage = serde_json::json!({
        "name": "S1", "fuel_pct": 50.0, "active": true, "detached": false,
        "crashed": false, "firing": false, "empty_fuel": false,
        "strap_on": false, "fuel": 100.0, "throttle": 0.5, "vessel_index": 0
    });
    let st: orbitx_protocol::mem::StageTelem = serde_json::from_value(old_stage).unwrap();
    assert_eq!(st.rcs_rot_x, 0.0, "旧 stage 无 rcs 轴字段 → 缺省 0");
}

/// 临时诊断（RCS 无驱动定位）：声明构造 → caps 投影链验证。
#[test]
fn diag_declared_rcs_caps_projection() {
    use crate::session::build_declared_rcs;
    use orbitx_controller::capability::ControlCapability;
    use orbitx_vessel::{Assembly, DockPort};
    use orbitx_vessel::stage::StageSpec;

    let mk = |name: &'static str| {
        let sp = StageSpec::with_single_thruster(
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
        sp
    };
    let dock = || {
        DockPort::with_rot(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
    };
    // 用 orbitx-config 走真实解析（含 rcs_thrusters + 轴形 role）
    let toml = r#"
name = "rcsdiag"
class = "rcsdiag"
[[stages]]
name = "S1"
dry_mass = 1000.0
length = 8.0
radius = 1.5
separation_impulse = 2.0
[[stages.docks]]
pos = [0.0, 4.0, 0.0]
dir = [0.0, 1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages]]
name = "P1"
dry_mass = 2000.0
length = 6.0
radius = 1.9
separation_impulse = 5.0
is_payload_unit = true
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y+"
[[stages.rcs_thrusters]]
pos = [2.0, 0.0, 0.0]
dir = [1.0, 0.0, 0.0]
thrust_n = 60.0
role = "lin_x+"
[[stages.docks]]
pos = [0.0, -3.0, 0.0]
dir = [0.0, -1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages]]
name = "S2"
dry_mass = 500.0
length = 4.0
radius = 1.5
separation_impulse = 2.0
is_fairing_shell = true
[[stages.docks]]
pos = [0.0, -2.0, 0.0]
dir = [0.0, -1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[dock_links]]
stage = 0
port = 0
remote_stage = 1
remote_port = 0
"#;
    let cfg = orbitx_config::RocketConfig::from_toml_str(toml).expect("解析");
    let stages: Vec<StageSpec> = cfg
        .stages
        .iter()
        .map(orbitx_vessel::stage_spec_from_config)
        .collect();
    let links: Vec<(usize, usize, usize, usize)> = cfg
        .dock_links
        .as_ref()
        .map(|ls| {
            ls.iter()
                .map(|l| (l.stage, l.port, l.remote_stage, l.remote_port))
                .collect()
        })
        .unwrap_or_default();
    let links: Vec<(usize, usize, usize, usize)> = cfg
        .dock_links
        .as_ref()
        .map(|ls| {
            ls.iter()
                .map(|l| (l.stage, l.port, l.remote_stage, l.remote_port))
                .collect()
        })
        .unwrap_or_default();
    let mut asm = Assembly::with_dock_links(&stages, StateVectors::default(), &links);
    build_declared_rcs(&mut asm, &cfg.stages);
    for (i, v) in asm.vessels.iter().enumerate() {
        println!(
            "  vessel {} ({}): thrusters={} rcs_groups={}",
            i,
            v.name,
            v.thrusters.len(),
            v.thruster_groups.len()
        );
    }
    let caps = ControlCapability::for_primary(&asm);
    println!("  caps.rcs_groups = {}", caps.rcs_groups.len());
    for g in &caps.rcs_groups {
        println!("    {} vessel_index={}", g.id, g.vessel_index);
    }
    assert!(
        !caps.rcs_groups.is_empty(),
        "声明 RCS 构造后 caps 必须投影出 rcs_groups"
    );
}

/// 临时诊断（RCS 无驱动定位·端到端）：带 rcs_thrusters 声明的装配 →
/// Manual(Target) + SetRcsEnabled + 姿态偏目标 → tick 后断言
/// 切片 stages[].rcs_rot_y 非零（驱动链端到端写出电平）。
#[test]
fn diag_rcs_drive_end_to_end() {
    use crate::runtime::separation_queue::SeparationQueue;
    use crate::runtime::tick::{self, TickOutcome};
    use std::io::Write;

    let toml = r#"
name = "rcsdiag"
class = "rcsdiag"
[[stages]]
name = "S1"
dry_mass = 1000.0
length = 8.0
radius = 1.5
separation_impulse = 2.0
[[stages.docks]]
pos = [0.0, 4.0, 0.0]
dir = [0.0, 1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[stages]]
name = "P1"
dry_mass = 2000.0
length = 6.0
radius = 1.9
separation_impulse = 5.0
is_payload_unit = true
[[stages.rcs_thrusters]]
pos = [0.0, 3.0, 1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y+"
[[stages.rcs_thrusters]]
pos = [0.0, -3.0, -1.9]
dir = [0.0, 1.0, 0.0]
thrust_n = 120.0
role = "rot_y-"
[[stages.docks]]
pos = [0.0, -3.0, 0.0]
dir = [0.0, -1.0, 0.0]
rot = [0.0, 0.0, 1.0]
[[dock_links]]
stage = 0
port = 0
remote_stage = 1
remote_port = 0
"#;
    let path = std::env::temp_dir().join("rcs_drive_diag_sim.toml");
    let mut f = std::fs::File::create(&path).unwrap();
    f.write_all(toml.as_bytes()).unwrap();
    drop(f);

    let mut queue = SeparationQueue::new();
    let args = crate::cli::test_runtime_args(&path.to_string_lossy());
    let session = args.load_session().unwrap();
    let mut sim = build_sim_bundle(&session, &args.ephemeris_data).expect("bundle");

    sim.control
        .apply_input(&mut sim.asm, crate::input::InputCmd::SetRcsEnabled { enabled: true });
    sim.control.apply_input(
        &mut sim.asm,
        crate::input::InputCmd::SetAttitudeAxes {
            pitch: 8.0_f64.to_radians(),
            yaw: 0.0,
            roll: 0.0,
        },
    );

    let mut clock = crate::runtime::clock::Clock::new(20);
    let mut last_seen = 0.0_f64;
    for _ in 0..100 {
        let outcome = tick::tick(&mut clock, &mut sim, false, &mut queue);
        if let TickOutcome::Stepped { slice, .. } = outcome {
            for st in &slice.stages {
                let lvl = st.rcs_rot_y;
                // 追踪口径 = 带符号最大幅值（|lvl| 比较）；旧写法 `lvl.abs() >
                // last_seen` 混用绝对值与带符号值——回显为负时，其他级的 0 电平
                // 会把 last_seen 从负值重置回 0（潜伏 bug，2026-12-07 装载翻转
                // 后回显变负暴露）。
                if lvl.abs() > last_seen.abs() {
                    last_seen = lvl;
                }
            }
        }
    }
    assert!(
        last_seen.abs() > 0.0,
        "RCS 开启 + 姿态误差下，切片 rcs 电平应非零（实测 {last_seen}）——驱动链断层"
    );
    let _ = path;
}
