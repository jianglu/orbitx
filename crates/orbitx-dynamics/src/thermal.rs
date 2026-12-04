//! 气动加热与空间热平衡集总模型（PLAN_2 / `docs/STRUCTURAL_FAILURE.md`）。
//!
//! 纯函数：不做失效判定、不持有状态（状态 `Vessel.skin_temp_k` 由调用方积分）。
//! 术语遵循「热失效 thermal failure / 热流密度 W/m²」标准。
//!
//! 统一能量平衡（单位总表面积口径）：
//! `C_areal·dT/dt = q̇_aero·η + q̇_sun + q̇_albedo + q̇_ir − ε·σ·(T⁴ − T_space⁴)`
//!
//! - 气动对流加热（Sutton–Graves，NASA TR R-376）：`q̇_aero = k·√(ρ/Rₙ)·v_air³`，
//!   `k` 由主天体 `[bodies.thermal].sutton_graves_k` 传入（地球 `1.7415e-4`）。
//! - 太阳直射（NASA TSIS-1 / Orbiter `DeltaGlider/ThermalSubsys.cpp:229-257`）：
//!   `q̇_sun = 0.25·α_s·S(r)·sunlit·exp(-atten·p)`，圆柱地影判定，1 AU 辐照由恒星配置传入。
//! - 行星红外（Gilmore Ch.2 / MIT 16.851 / Arifin 2008）：
//!   `q̇_ir = ε·Q_IR·F_p`，球体视角因子 `F_p = 0.5·(1−√(1−(R_p/r)²))`。
//! - 行星反照（Gilmore Ch.2 / ECSS-E-ST-31C / Anderson 2001）：
//!   `q̇_alb = α_s·a·S(r)·F_p·max(cos θ_s, 0)`。
//! - 深空辐射散热：`ε·σ·(T⁴ − T_space⁴)`，`T_space = 2.725 K`（CMB）。
//! - 来流速度必须是**空速**（相对共转大气）；名义上升剖面机器积分峰值 ~361 K（<450 K）、
//!   轨道再入数十秒破 500 K。

use orbitx_math::{consts::AU, dot, Vec3};

/// Sutton–Graves 地球默认常数 [kg^0.5/m]（NASA TR R-376；兼容旧纯气动入口，
/// 产品路径由主天体 `[bodies.thermal].sutton_graves_k` 传入）。
pub const SUTTON_GRAVES_K_EARTH: f64 = 1.7415e-4;

/// 迎风因子（驻点热流密度 → 集总蒙皮平均的形状/迎风折算；保守上界 1.0）。
pub const SKIN_WINDWARD_FACTOR: f64 = 1.0;

/// 航天器默认太阳吸收率（无量纲 [0,1]；白漆/氧化铝典型值，未配涂层时回落）。
pub const SKIN_SOLAR_ABSORPTIVITY: f64 = 0.35;

/// 航天器默认红外发射率（铝氧化面典型值，未配涂层时回落）。
pub const SKIN_EMISSIVITY: f64 = 0.80;

/// 航天器默认集总面热容 [J/(m²·K)]（筒壁贴低温推进剂大热沉，未配涂层时回落）。
pub const SKIN_AREAL_HEAT_CAPACITY: f64 = 5.0e4;

/// 深空宇宙微波背景温度 [K]（普适自然常数）。
pub const DEEP_SPACE_TEMP_K: f64 = 2.725;

/// Stefan–Boltzmann 常数 [W/(m²·K⁴)]。
const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;

/// 航天器表面涂层光学与热容参数（单位总表面积口径）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkinThermalProps {
    /// 太阳吸收率（无量纲 [0,1]）。
    pub solar_absorptivity: f64,
    /// 红外发射率（无量纲 (0,1]）。
    pub emissivity: f64,
    /// 集总面热容 [J/(m²·K)]（>0）。
    pub areal_heat_capacity_j_m2k: f64,
}

impl Default for SkinThermalProps {
    fn default() -> Self {
        Self {
            solar_absorptivity: SKIN_SOLAR_ABSORPTIVITY,
            emissivity: SKIN_EMISSIVITY,
            areal_heat_capacity_j_m2k: SKIN_AREAL_HEAT_CAPACITY,
        }
    }
}

impl SkinThermalProps {
    /// 消费端物理守卫：α/ε 钳制 [0,1]；ε≤0 或 C_areal≤0 回落默认 const 防除零 NaN。
    pub fn sanitized(self) -> Self {
        Self {
            solar_absorptivity: self.solar_absorptivity.clamp(0.0, 1.0),
            emissivity: if self.emissivity > 0.0 {
                self.emissivity.clamp(0.0, 1.0)
            } else {
                SKIN_EMISSIVITY
            },
            areal_heat_capacity_j_m2k: if self.areal_heat_capacity_j_m2k > 0.0 {
                self.areal_heat_capacity_j_m2k
            } else {
                SKIN_AREAL_HEAT_CAPACITY
            },
        }
    }
}

/// 空间外环境热平衡输入（全环境参数经配置文件传入，纯函数内零天体硬编码）。
#[derive(Clone, Copy, Debug)]
pub struct SpaceThermalInput {
    /// 航天器相对主天体中心位置 [m]。
    pub vessel_pos_rel_planet: Vec3,
    /// 恒星相对主天体中心位置 [m]（`None` = 无恒星，太阳与反照项为 0）。
    pub sun_pos_rel_planet: Option<Vec3>,
    /// 恒星 1 AU 处辐照度 [W/m²]（来自恒星 `[bodies.thermal].irradiance_1au_w_m2`）。
    pub irradiance_1au_w_m2: f64,
    /// 主天体半径 [m]。
    pub planet_radius_m: f64,
    /// 航天器所在高度处大气压 [Pa]（逐船按自身高度采样；真空为 0）。
    pub pressure_pa: f64,
    /// 主天体 Bond 反照率（来自 `[bodies.thermal].albedo`）。
    pub albedo: f64,
    /// 主天体出射长波红外通量 [W/m²]（来自 `[bodies.thermal].ir_flux_w_m2`）。
    pub planetary_ir_w_m2: f64,
    /// 太阳辐射大气衰减系数 [1/Pa]（来自 `[bodies.thermal].solar_atm_atten_per_pa`）。
    pub solar_atm_atten_per_pa: f64,
}

/// Sutton–Graves 对流热流密度 [W/m²]（显式传天体 SG 常数 `k`）。
pub fn stagnation_heat_flux_with_k_w_m2(
    k_sg: f64,
    rho: f64,
    nose_radius_m: f64,
    airspeed_mps: f64,
) -> f64 {
    if k_sg <= 0.0 || rho <= 0.0 || nose_radius_m <= 0.0 || airspeed_mps <= 0.0 {
        return 0.0;
    }
    k_sg * (rho / nose_radius_m).sqrt() * airspeed_mps.powi(3)
}

/// Sutton–Graves 对流热流密度 [W/m²]（地球默认 `k`，兼容既有调用点）。
pub fn stagnation_heat_flux_w_m2(rho: f64, nose_radius_m: f64, airspeed_mps: f64) -> f64 {
    stagnation_heat_flux_with_k_w_m2(SUTTON_GRAVES_K_EARTH, rho, nose_radius_m, airspeed_mps)
}

/// 圆柱地影判定（与 Orbiter `DeltaGlider/ThermalSubsys.cpp:242-245` 同构）：
/// 航天器在主天体背阳侧且到日-地连线垂直距离 `< planet_radius_m` 返回 `true`。
pub fn is_in_cylinder_shadow(
    vessel_pos_rel_planet: Vec3,
    sun_dir: Vec3,
    planet_radius_m: f64,
) -> bool {
    if planet_radius_m <= 0.0 {
        return false;
    }
    let proj = dot(vessel_pos_rel_planet, sun_dir);
    if proj >= 0.0 {
        return false;
    }
    let perp_sq = (dot(vessel_pos_rel_planet, vessel_pos_rel_planet) - proj * proj).max(0.0);
    perp_sq < planet_radius_m * planet_radius_m
}

/// 球体对行星精确视角因子 `F_p = 0.5·(1 − √(1 − (R_p/r)²))`（MIT 16.851 / Arifin 2008）。
/// 边界守卫：`r <= R_p` 返回 `0.5`（地表半球，防低洼/台面 `sqrt` 负值 `NaN`）。
pub fn planet_view_factor(r_m: f64, planet_radius_m: f64) -> f64 {
    if planet_radius_m <= 0.0 {
        return 0.0;
    }
    if r_m <= planet_radius_m {
        return 0.5;
    }
    let ratio = planet_radius_m / r_m;
    0.5 * (1.0 - (1.0 - ratio * ratio).max(0.0).sqrt())
}

/// 空间外环境吸收热流密度 [W/m²]（单位总表面积口径：`q̇_sun + q̇_albedo + q̇_ir`）。
pub fn space_heat_flux_w_m2(input: &SpaceThermalInput, props: SkinThermalProps) -> f64 {
    let props = props.sanitized();
    let r_planet = input.vessel_pos_rel_planet.length();
    let fp = planet_view_factor(r_planet, input.planet_radius_m);

    // 行星红外辐射（全轨道均存在，不依赖日照）
    let q_ir = if input.planetary_ir_w_m2 > 0.0 {
        props.emissivity * input.planetary_ir_w_m2 * fp
    } else {
        0.0
    };

    // 太阳直射 + 行星反照
    let (q_sun, q_alb) = if let Some(sun_pos) = input.sun_pos_rel_planet {
        let to_sun = sun_pos - input.vessel_pos_rel_planet;
        let r_sun = to_sun.length();
        if r_sun <= 1.0 || input.irradiance_1au_w_m2 <= 0.0 {
            (0.0, 0.0)
        } else {
            let sun_dir = to_sun * (1.0 / r_sun);
            let s_local = input.irradiance_1au_w_m2 * (AU / r_sun).powi(2);
            let sunlit = !is_in_cylinder_shadow(
                input.vessel_pos_rel_planet,
                sun_dir,
                input.planet_radius_m,
            );
            if sunlit {
                let atm_atten = if input.solar_atm_atten_per_pa > 0.0 && input.pressure_pa > 0.0 {
                    (-input.solar_atm_atten_per_pa * input.pressure_pa).exp()
                } else {
                    1.0
                };
                let q_s = 0.25 * props.solar_absorptivity * s_local * atm_atten;
                let cos_s = if r_planet > 1e-6 {
                    dot(input.vessel_pos_rel_planet * (1.0 / r_planet), sun_dir).max(0.0)
                } else {
                    0.0
                };
                let q_a = if input.albedo > 0.0 {
                    props.solar_absorptivity * input.albedo * s_local * fp * cos_s
                } else {
                    0.0
                };
                (q_s, q_a)
            } else {
                (0.0, 0.0)
            }
        }
    } else {
        (0.0, 0.0)
    };

    q_sun + q_alb + q_ir
}

/// 集总蒙皮温度一步显式推进 [K]（含自定义涂层与总入射热流密度 `q̇_aero·η + q̇_space`）。
pub fn advance_skin_temp_with_props_k(
    skin_temp_k: f64,
    total_absorbed_w_m2: f64,
    props: SkinThermalProps,
    dt_s: f64,
) -> f64 {
    let props = props.sanitized();
    let net_w_m2 = total_absorbed_w_m2
        - props.emissivity
            * STEFAN_BOLTZMANN
            * (skin_temp_k.powi(4) - DEEP_SPACE_TEMP_K.powi(4));
    (skin_temp_k + net_w_m2 / props.areal_heat_capacity_j_m2k * dt_s).max(DEEP_SPACE_TEMP_K)
}

/// 集总蒙皮温度一步显式推进 [K]（默认涂层，兼容既有纯气动调用点）。
pub fn advance_skin_temp_k(skin_temp_k: f64, heat_flux_w_m2: f64, dt_s: f64) -> f64 {
    advance_skin_temp_with_props_k(
        skin_temp_k,
        heat_flux_w_m2 * SKIN_WINDWARD_FACTOR,
        SkinThermalProps::default(),
        dt_s,
    )
}

/// 辐射平衡温度 [K]（给定单位总表面积吸收热流下的稳态：`q_abs = εσ(T⁴−T_space⁴)`）。
pub fn radiative_equilibrium_temp_k(heat_flux_w_m2: f64) -> f64 {
    radiative_equilibrium_temp_with_eps_k(heat_flux_w_m2 * SKIN_WINDWARD_FACTOR, SKIN_EMISSIVITY)
}

/// 辐射平衡温度 [K]（显式发射率）。
pub fn radiative_equilibrium_temp_with_eps_k(absorbed_w_m2: f64, emissivity: f64) -> f64 {
    let eps = if emissivity > 0.0 {
        emissivity.clamp(0.0, 1.0)
    } else {
        SKIN_EMISSIVITY
    };
    let t4 = DEEP_SPACE_TEMP_K.powi(4) + absorbed_w_m2.max(0.0) / (eps * STEFAN_BOLTZMANN);
    t4.powf(0.25)
}

#[cfg(test)]
mod tests {
    use super::*;

    const R_EARTH: f64 = 6.37101e6;

    fn earth_space_input(pos: Vec3, pressure_pa: f64) -> SpaceThermalInput {
        SpaceThermalInput {
            vessel_pos_rel_planet: pos,
            sun_pos_rel_planet: Some(Vec3::new(AU, 0.0, 0.0)),
            irradiance_1au_w_m2: 1361.0,
            planet_radius_m: R_EARTH,
            pressure_pa,
            albedo: 0.30,
            planetary_ir_w_m2: 237.0,
            solar_atm_atten_per_pa: 3.63e-6,
        }
    }

    #[test]
    fn heat_flux_zero_when_no_atmosphere_or_speed() {
        assert_eq!(stagnation_heat_flux_w_m2(0.0, 1.78, 7900.0), 0.0);
        assert_eq!(stagnation_heat_flux_w_m2(1.225, 1.78, 0.0), 0.0);
        assert_eq!(stagnation_heat_flux_w_m2(-1.0, 1.78, 100.0), 0.0);
        assert_eq!(stagnation_heat_flux_with_k_w_m2(0.0, 1.225, 1.78, 3000.0), 0.0);
    }

    #[test]
    fn heat_flux_sutton_graves_reference_value() {
        let expect = 1.7415e-4 * 1.225f64.sqrt() * 7900f64.powi(3);
        let got = stagnation_heat_flux_w_m2(1.225, 1.0, 7900.0);
        assert!((got - expect).abs() < expect * 1e-12);
    }

    #[test]
    fn heat_flux_monotonic_in_density_and_speed() {
        let lo = stagnation_heat_flux_w_m2(0.4, 1.78, 450.0);
        let hi_rho = stagnation_heat_flux_w_m2(0.8, 1.78, 450.0);
        let hi_v = stagnation_heat_flux_w_m2(0.4, 1.78, 900.0);
        assert!(hi_rho > lo);
        assert!(hi_v > lo);
        assert!((hi_v - lo * 8.0).abs() < lo * 8.0 * 1e-12);
    }

    #[test]
    fn nose_radius_scaling_inverse_sqrt() {
        let a = stagnation_heat_flux_w_m2(0.02, 1.78, 3000.0);
        let b = stagnation_heat_flux_w_m2(0.02, 1.78 * 4.0, 3000.0);
        assert!((b - a * 0.5).abs() < a * 0.5 * 1e-12);
    }

    #[test]
    fn cylinder_shadow_boundaries() {
        let sun = Vec3::new(1.0, 0.0, 0.0);
        // 阳面不在阴影
        assert!(!is_in_cylinder_shadow(Vec3::new(R_EARTH + 400e3, 0.0, 0.0), sun, R_EARTH));
        // 背阳轴线上在阴影
        assert!(is_in_cylinder_shadow(Vec3::new(-(R_EARTH + 400e3), 0.0, 0.0), sun, R_EARTH));
        // 背阳但垂距 > R_EARTH 不在阴影
        assert!(!is_in_cylinder_shadow(
            Vec3::new(-(R_EARTH + 400e3), R_EARTH + 1000.0, 0.0),
            sun,
            R_EARTH
        ));
    }

    #[test]
    fn planet_view_factor_guard_and_monotonic() {
        assert_eq!(planet_view_factor(R_EARTH - 100.0, R_EARTH), 0.5);
        assert_eq!(planet_view_factor(R_EARTH, R_EARTH), 0.5);
        let leo = planet_view_factor(R_EARTH + 400e3, R_EARTH);
        let geo = planet_view_factor(R_EARTH + 35_786e3, R_EARTH);
        assert!(leo < 0.5 && leo > geo && geo > 0.0);
    }

    #[test]
    fn orbital_equilibrium_temperatures_match_machine_reference() {
        let props = SkinThermalProps::default();
        // Python 机器定值基准（α=0.35, ε=0.80, S0=1361, a=0.30, Q_IR=237）
        let cases = [
            ("LEO 日下点", Vec3::new(R_EARTH + 400e3, 0.0, 0.0), 0.0, 266.57),
            ("LEO 晨昏线", Vec3::new(0.0, R_EARTH + 400e3, 0.0), 0.0, 251.60),
            ("LEO 地影内", Vec3::new(-(R_EARTH + 400e3), 0.0, 0.0), 0.0, 192.81),
            ("GEO 日照", Vec3::new(R_EARTH + 35_786e3, 0.0, 0.0), 0.0, 227.26),
            ("GEO 地影", Vec3::new(-(R_EARTH + 35_786e3), 0.0, 0.0), 0.0, 69.99),
            ("海平面日照", Vec3::new(R_EARTH, 0.0, 0.0), 101_325.0, 272.11),
            ("海平面夜间", Vec3::new(-R_EARTH, 0.0, 0.0), 101_325.0, 213.81),
        ];
        for (label, pos, p, exp_k) in cases {
            let q = space_heat_flux_w_m2(&earth_space_input(pos, p), props);
            let teq = radiative_equilibrium_temp_with_eps_k(q, props.emissivity);
            assert!(
                (teq - exp_k).abs() < 0.2,
                "{label}: teq={teq:.2}K vs ref={exp_k:.2}K"
            );
        }
    }

    #[test]
    fn space_flux_guards_zero_sun_distance_and_clamps_props() {
        let mut inp = earth_space_input(Vec3::new(AU, 0.0, 0.0), 0.0);
        // 航天器与太阳重合（r_sun=0）不得除零出 Inf/NaN
        let q = space_heat_flux_w_m2(&inp, SkinThermalProps::default());
        assert!(q.is_finite());
        // 非法负/零涂层参数回落默认且不 NaN
        inp.vessel_pos_rel_planet = Vec3::new(R_EARTH + 400e3, 0.0, 0.0);
        let bad = SkinThermalProps {
            solar_absorptivity: -1.0,
            emissivity: 0.0,
            areal_heat_capacity_j_m2k: -10.0,
        };
        let t = advance_skin_temp_with_props_k(288.15, space_heat_flux_w_m2(&inp, bad), bad, 0.02);
        assert!(t.is_finite());
    }

    #[test]
    fn skin_temp_converges_to_radiative_equilibrium() {
        let q = 5.0e4;
        let eq = radiative_equilibrium_temp_k(q);
        let mut t = 288.15;
        let dt = 0.02;
        for _ in 0..2_000_000 {
            t = advance_skin_temp_k(t, q, dt);
        }
        assert!((t - eq).abs() < 1.0, "t={t:.1} eq={eq:.1}");
    }

    #[test]
    fn skin_temp_monotonic_rise_under_heating() {
        let mut t = 288.15;
        let mut prev = t;
        for _ in 0..3_000 {
            t = advance_skin_temp_k(t, 7.9e5, 0.02);
            assert!(t > prev);
            prev = t;
        }
        assert!(t > 500.0, "60s 再入加热后 t={t:.1} K 应超 500 K");
    }

    #[test]
    fn skin_temp_no_heating_relaxes_toward_deep_space() {
        let mut t = 288.15;
        for _ in 0..100_000 {
            t = advance_skin_temp_k(t, 0.0, 0.02);
        }
        assert!(t < 288.15 && t > DEEP_SPACE_TEMP_K);
    }

    #[test]
    fn nominal_ascent_profile_stays_below_450k() {
        let profile: &[(f64, f64, f64)] = &[
            (20.0, 1.0, 200.0),
            (40.0, 0.65, 350.0),
            (60.0, 0.364, 450.0),
            (80.0, 0.0889, 900.0),
            (100.0, 0.0134, 1500.0),
            (120.0, 1.2e-3, 2300.0),
            (135.0, 3.1e-4, 2800.0),
            (200.0, 1.0e-6, 3500.0),
            (500.0, 0.0, 5500.0),
        ];
        let mut t = 288.15;
        let mut t_prev_sim = 0.0;
        for &(sim_t, rho, v) in profile {
            let dt = sim_t - t_prev_sim;
            let q = stagnation_heat_flux_w_m2(rho, 1.78, v);
            let steps = (dt / 0.02).ceil() as usize;
            let step_dt = dt / steps as f64;
            for _ in 0..steps {
                t = advance_skin_temp_k(t, q, step_dt);
            }
            t_prev_sim = sim_t;
            assert!(t < 450.0, "t={sim_t}s 蒙皮 {t:.1} K 应 < 450 K");
        }
    }

    #[test]
    fn reentry_profile_crosses_failure_band() {
        let profile: &[(f64, f64, f64)] = &[
            (0.0, 0.0, 7800.0),
            (20.0, 1.0e-5, 7750.0),
            (40.0, 2.0e-4, 7650.0),
            (60.0, 1.63e-4, 7300.0),
            (80.0, 4.0e-4, 6400.0),
            (100.0, 1.1e-3, 5200.0),
        ];
        let mut t = 250.0;
        let mut t_prev_sim = 0.0;
        let mut crossed = false;
        for &(sim_t, rho, v) in profile {
            let dt = sim_t - t_prev_sim;
            let q = stagnation_heat_flux_w_m2(rho, 1.78, v);
            let steps = ((dt / 0.02).ceil() as usize).max(1);
            let step_dt = dt / steps as f64;
            for _ in 0..steps {
                t = advance_skin_temp_k(t, q, step_dt);
            }
            t_prev_sim = sim_t;
            if t > 500.0 {
                crossed = true;
            }
        }
        assert!(crossed, "轨道再入应越过 500 K 失效带（末温 {t:.1} K）");
    }
}
