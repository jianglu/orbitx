//! 航天器物理库导出。

pub mod aero;
pub mod assembly;
pub mod attitude;
pub mod diagnostics;
pub mod dock;
pub mod fuel;
pub mod ground;
pub mod pad;
pub mod rcs;
pub mod stage;
pub mod supervessel;
pub mod telemetry;
pub mod thruster;
pub mod touchdown;
pub mod vessel;

pub mod presets;

#[cfg(test)]
mod tests;

pub use aero::{
    atmosphere_from_config, compute_aero_forces, compute_rocket_aero, interpolate_cd_mach,
    moment_about_cg, slew_deploy, world_to_airvel_ship, AeroForces, Airfoil, AirfoilCoeffs,
    AirfoilOrientation, Atmosphere, ControlSurface, CtrlAxis, CtrlType, DragElement,
    ExponentialAtmosphere, FinKind, LiftingSurface, RocketAeroInput, RocketBodyAero, TriaxialAreas,
    UsStd1976Atmosphere,
};
pub use assembly::{Assembly, StepEnv};
pub use attitude::{attitude_errors, pitch_yaw_angles, roll_angle, tip_angle};
pub use diagnostics::FlightDiagnostics;
pub use dock::DockPort;
pub use fuel::PropellantTank;
pub use ground::{
    geocentric_lat_lon_deg, geocentric_lat_lon_deg_orient, geocentric_up, GroundContact,
    GroundSample, GroundSampler, SurfaceKind,
};
pub use orbitx_dynamics::{to_body, to_inertial, PlanetOrientation};
pub use pad::surface_inertial_velocity;
pub use rcs::{
    add_declared_rcs, add_default_rcs, get_group_level, rcs_role_to_group, set_attitude_lin,
    set_attitude_rot, set_group_level, LinAxis, RotAxis, ThrusterGroup, ThrusterGroupType,
};
pub use stage::{
    cylinder_inertia, default_chord_dir, default_rocket_cd_mach, LiftingSurfaceSpec, SkinThermalSpec,
    StageSpec, StructuralSpec, TankSpec, ThrusterSpec, PMI_UNDEF,
};
pub use supervessel::{rel_docking_pos, SubVesselData};
pub use telemetry::{
    AttitudeReadout, BodyReadout, KinematicsReadout, MassReadout, StageReadout, ThrustReadout,
};
pub use thruster::{
    pfac_from_isp_sl, pfac_from_sl_points, pfac_from_thrust_sl, Thruster, G0, P_REF_SL,
};
pub use touchdown::{
    compute_surface_forces, compute_surface_forces_at, default_bottom_touchdown, make_landing_gear,
    SurfaceContact, TouchdownVertex,
};
pub use vessel::{stage_spec_from_config, Vessel, VesselLiftingSurface};
