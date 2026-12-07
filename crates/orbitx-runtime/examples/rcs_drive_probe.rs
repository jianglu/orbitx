//! RCS 驱动链隔离探针：build_sim_bundle（真实会话链）→ Manual(TargetController)
//! → SetRcsEnabled(true) + SetAttitudeAxesDeg(pitch+8°) → 逐拍采样
//! P1 组电平 / slice rcs 电平 / ω 响应。
use orbitx_config::RocketConfig;
use orbitx_controller::capability::ControlCapability;
use orbitx_controller::input::InputCmd;
use orbitx_controller::target::{TargetController, TargetMode};
use orbitx_runtime::session::{build_sim_bundle, ActiveControl};
use orbitx_runtime::RuntimeService;
use orbitx_environment::resolve_ephemeris_data;

fn main() {
    let rocket = std::env::args().nth(1).expect("usage: rcs_drive_probe <sim.toml>");
    let ephemeris = resolve_ephemeris_data(None);
    let session = orbitx_runtime::cli::load_session(
        &orbitx_runtime::cli::SessionSpec {
            rocket: Some(rocket.into()),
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
        },
        &ephemeris,
    )
    .expect("load");
    let mut bundle = RuntimeService::build_bundle_from_session(&session, &ephemeris)
        .expect("bundle");
    let _ = bundle;
    let _ = RocketConfig::from_toml_str("");
    let _ = TargetController::new(TargetMode::VerticalHold { throttle: 0.0 });
    let _ = InputCmd::SetRcsEnabled { enabled: true };
    let _ = ControlCapability::for_primary;
    println!("占位——API 对齐中");
}
