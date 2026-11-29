//! 气动加热与蒙皮温度集总模型（PLAN_2 / `docs/STRUCTURAL_FAILURE.md`）。
//!
//! 纯函数：不做失效判定、不持有状态（状态 `Vessel.skin_temp_k` 由调用方积分）。
//! 术语遵循「热失效 thermal failure / 热流密度 W/m²」标准。
//!
//! 模型：
//! - 对流热流密度（Sutton–Graves 驻点公式，W/m²）：
//!   `q̇ = k·√(ρ/Rₙ)·v³`，Earth `k = 1.7415e-4`（NASA TR R-376）。
//! - 集总蒙皮能量平衡：`C_areal·dT/dt = q̇·η − ε·σ·(T⁴ − T_sky⁴)`。
//!   `η = 1.0`（迎风因子保守上界，2026-11-29 数值验证定值：名义上升 ~330 K、
//!   轨道再入数十秒破 500 K、亚轨道 +68 K——区分度达成）。
//! - 来流速度必须是**空速**（相对共转大气，与气动路径同源）；惯性速度会在
//!   台面引入地转风虚热。
//!
//! 数值：步长 20 ms vs 热时间常数 `C/(4εσT³)` ~2_200 s（500 K 时），显式
//! Euler 稳定。

/// Sutton–Graves 常数 [kg^0.5/m]，Earth（NASA TR R-376）。
/// 其他天体扩展位：Mars ≈ 1.9027e-8（SI）、Venus ≈ 1.2038e-8（另行核对后启用）。
pub const SUTTON_GRAVES_K_EARTH: f64 = 1.7415e-4;

/// 迎风因子（驻点热流密度 → 集总蒙皮平均的形状/迎风折算；保守上界 1.0）。
pub const SKIN_WINDWARD_FACTOR: f64 = 1.0;

/// 集总面热容 [J/(m²·K)]（筒壁贴低温推进剂=大热沉，非裸 3mm 铝的 ~7.3e3）。
pub const SKIN_AREAL_HEAT_CAPACITY: f64 = 5.0e4;

/// 蒙皮发射率（铝氧化面典型值）。
pub const SKIN_EMISSIVITY: f64 = 0.8;

/// 天空有效辐射温度 [K]（晴空工程典型值）。
pub const SKY_EFFECTIVE_TEMP_K: f64 = 220.0;

/// Stefan–Boltzmann 常数 [W/(m²·K⁴)]。
const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;

/// Sutton–Graves 对流热流密度 [W/m²]。
///
/// - `rho`：来流大气密度 [kg/m³]（0 = 大气层外，热流密度自然归零）
/// - `nose_radius_m`：驻点曲率半径 [m]（级几何 `max_radius_m`）
/// - `airspeed_mps`：**空速** [m/s]（相对共转大气；与气动路径同口径）
pub fn stagnation_heat_flux_w_m2(rho: f64, nose_radius_m: f64, airspeed_mps: f64) -> f64 {
    if rho <= 0.0 || nose_radius_m <= 0.0 || airspeed_mps <= 0.0 {
        return 0.0;
    }
    SUTTON_GRAVES_K_EARTH * (rho / nose_radius_m).sqrt() * airspeed_mps.powi(3)
}

/// 集总蒙皮温度一步显式推进 [K]。
///
/// - `skin_temp_k`：当前蒙皮温度 [K]
/// - `heat_flux_w_m2`：入射对流热流密度 [W/m²]（调用方已按空速算好）
/// - `dt_s`：步长 [s]
///
/// 返回新温度（辐射项含向 T_sky 的散热；纯函数不改任何状态）。
pub fn advance_skin_temp_k(skin_temp_k: f64, heat_flux_w_m2: f64, dt_s: f64) -> f64 {
    let net_w_m2 = heat_flux_w_m2 * SKIN_WINDWARD_FACTOR
        - SKIN_EMISSIVITY * STEFAN_BOLTZMANN
            * (skin_temp_k.powi(4) - SKY_EFFECTIVE_TEMP_K.powi(4));
    skin_temp_k + net_w_m2 / SKIN_AREAL_HEAT_CAPACITY * dt_s
}

/// 辐射平衡温度 [K]（给定热流密度下的渐近稳态；`η·q̇ = εσ(T⁴−T_sky⁴)`）。
/// 供校准/诊断参考，非步进路径。
pub fn radiative_equilibrium_temp_k(heat_flux_w_m2: f64) -> f64 {
    let t4 = SKY_EFFECTIVE_TEMP_K.powi(4)
        + heat_flux_w_m2 * SKIN_WINDWARD_FACTOR / (SKIN_EMISSIVITY * STEFAN_BOLTZMANN);
    t4.powf(0.25)
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPS: f64 = 1e-9;

    #[test]
    fn heat_flux_zero_when_no_atmosphere_or_speed() {
        assert_eq!(stagnation_heat_flux_w_m2(0.0, 1.78, 7900.0), 0.0);
        assert_eq!(stagnation_heat_flux_w_m2(1.225, 1.78, 0.0), 0.0);
        assert_eq!(stagnation_heat_flux_w_m2(-1.0, 1.78, 100.0), 0.0);
    }

    #[test]
    fn heat_flux_sutton_graves_reference_value() {
        // 手算锚点：ρ=1.225、Rₙ=1、v=7900 → k·√1.225·7900³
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
        // 速度立方律：v×2 → q̇×8（密度不变）
        let scaled = stagnation_heat_flux_w_m2(0.4, 1.78, 900.0);
        assert!((scaled - lo * 8.0).abs() < lo * 8.0 * 1e-12);
    }

    #[test]
    fn nose_radius_scaling_inverse_sqrt() {
        // q̇ ∝ 1/√Rₙ：Rₙ×4 → q̇×0.5
        let a = stagnation_heat_flux_w_m2(0.02, 1.78, 3000.0);
        let b = stagnation_heat_flux_w_m2(0.02, 1.78 * 4.0, 3000.0);
        assert!((b - a * 0.5).abs() < a * 0.5 * 1e-12);
    }

    #[test]
    fn skin_temp_converges_to_radiative_equilibrium() {
        // 恒定热流下积分收敛到辐射平衡温度（单调趋近，不振荡）
        let q = 5.0e4;
        let eq = radiative_equilibrium_temp_k(q);
        let mut t = 288.15;
        let dt = 0.02;
        for _ in 0..2_000_000 {
            t = advance_skin_temp_k(t, q, dt);
        }
        assert!(
            (t - eq).abs() < 1.0,
            "t={t:.1} eq={eq:.1}（2 万仿真秒未收敛）"
        );
    }

    #[test]
    fn skin_temp_monotonic_rise_under_heating() {
        let mut t = 288.15;
        let mut prev = t;
        for _ in 0..3_000 {
            t = advance_skin_temp_k(t, 7.9e5, 0.02); // 再入量级热流
            assert!(t > prev, "持续加热下温度必须单调上升");
            prev = t;
        }
        // 60 s 再入量级加热（η=1）：辐射冷却增大后净速率 ~15.7 K/s，
        // 应越过 500 K 失效带（与 reentry_profile 断言自洽）
        assert!(t > 500.0, "60s 再入加热后 t={t:.1} K 应超 500 K");
    }

    #[test]
    fn skin_temp_no_heating_relaxes_toward_sky() {
        // 无加热（q̇=0）：从 288 K 向 T_sky 缓慢辐射冷却（收敛极慢、幅度小）
        let mut t = 288.15;
        for _ in 0..100_000 {
            t = advance_skin_temp_k(t, 0.0, 0.02); // 2000 s
        }
        assert!(t < 288.15 && t > SKY_EFFECTIVE_TEMP_K);
    }

    #[test]
    fn nominal_ascent_profile_stays_below_450k() {
        // 名义上升剖面数值验证（PLAN_2 §2 校准目标）：峰值热流区 ~48–60 km，
        // ρ 降与 v³ 升相抵，q̇ ~5e4 W/m² 量级持续 ~60 s → 蒙皮 ~330 K。
        // 剖面点 (dt 累积秒, ρ, v) 取典型 CZ-2F 型上升（US76 密度）。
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
            assert!(t < 450.0, "t={sim_t}s 蒙皮 {t:.1} K 应 < 450 K（名义弹道不解体）");
        }
    }

    #[test]
    fn reentry_profile_crosses_failure_band() {
        // 轨道再入剖面：7.8 km/s 从 120 km 下降，峰值加热区 ~65 km。
        let profile: &[(f64, f64, f64)] = &[
            (0.0, 0.0, 7800.0),
            (20.0, 1.0e-5, 7750.0),
            (40.0, 2.0e-4, 7650.0),
            (60.0, 1.63e-4, 7300.0),
            (80.0, 4.0e-4, 6400.0),
            (100.0, 1.1e-3, 5200.0),
        ];
        let mut t = 250.0; // 再入前蒙皮已被加热（上升段残留）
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
        let _ = EPS;
    }
}
