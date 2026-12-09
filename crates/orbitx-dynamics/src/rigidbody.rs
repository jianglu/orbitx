//! Rigid-body angular dynamics: Euler's equation and gravity-gradient torque.
//!
//! Mirrors Orbiter's `Rigidbody.cpp`. The integrators in [`crate::integrator`]
//! operate on a `StateVectors` bundle that already carries the angular state
//! (`omega`, `q`, `r`). They expect the force closure to return angular
//! *acceleration*, so converting a torque into `dω/dt` — i.e. solving Euler's
//! equation — is the caller's responsibility (see the note in
//! `integrator.rs:14-17`). The free functions here perform that conversion,
//! exactly as Orbiter's `RigidBody::EulerInv_*` member methods do.
//!
//! ## Principal moments of inertia (PMI)
//!
//! Orbiter stores the inertia tensor as a diagonal `Vector pmi` in the vessel
//! body frame (`Rigidbody.h:224`). For a rocket the longitudinal axis is **Y**
//! (`+Y` toward the nose, `-Y` toward the engines), so `pmi.y` is the *axial*
//! moment (small) and `pmi.x = pmi.z` are the *transverse* moments (large).
//!
//! ## Mass-normalised torque convention
//!
//! Orbiter's `Vessel::GetIntermediateMoments` (`Vessel.cpp:910-922`) divides
//! the accumulated torque by mass before returning it:
//!
//! ```text
//! tau += M / mass;
//! ```
//!
//! i.e. the `tau` handed to `EulerInv_*` is a *specific torque* [N·m / kg]. The
//! expressions below are used verbatim; they do **not** divide by mass again.
//!
//! ## Left-handed system
//!
//! The cross-axis coupling signs follow Orbiter's left-handed ecliptic J2000
//! frame (see `orbitx-math/src/lib.rs:8-14`). The formulae are copied
//! symbol-for-symbol from `Rigidbody.cpp:458-511`; do not "correct" the signs.

use orbitx_math::consts::GGRAV;
use orbitx_math::{cross, Vec3};

/// Solve Euler's equation for angular acceleration — full coupled form
/// (`EulerInv_full`, Rigidbody.cpp:468-481).
///
/// Solves the left-handed Euler equation
///
/// ```text
/// I·dω/dt + (Iω) × ω = τ
/// ```
///
/// for `dω/dt`, given specific torque `tau`, angular velocity `omega`, and the
/// diagonal inertia tensor `pmi`.
pub fn euler_inv_full(tau: Vec3, omega: Vec3, pmi: Vec3) -> Vec3 {
    Vec3::new(
        (tau.x - (pmi.y - pmi.z) * omega.y * omega.z) / pmi.x,
        (tau.y - (pmi.z - pmi.x) * omega.z * omega.x) / pmi.y,
        (tau.z - (pmi.x - pmi.y) * omega.x * omega.y) / pmi.z,
    )
}

/// Solve Euler's equation — simplified decoupled form
/// (`EulerInv_simple`, Rigidbody.cpp:485-497).
///
/// Drops the `(Iω) × ω` cross-axis coupling and simply returns `τ / I`. Orbiter
/// uses this at high time-acceleration to avoid the coupling-driven
/// instabilities of the full equation.
pub fn euler_inv_simple(tau: Vec3, pmi: Vec3) -> Vec3 {
    Vec3::new(tau.x / pmi.x, tau.y / pmi.y, tau.z / pmi.z)
}

/// Trivial angular acceleration — returns zero
/// (`EulerInv_zero`, Rigidbody.cpp:501-511).
///
/// Suppresses both the coupling terms and the torque, solving `I·dω/dt = 0`.
/// Used by Orbiter to disable attitude dynamics entirely.
pub fn euler_inv_zero() -> Vec3 {
    Vec3::ZERO
}

/// Forward Euler equation — returns specific torque from angular acceleration
/// (`Euler_full`, Rigidbody.cpp:458-464).
///
/// The inverse of [`euler_inv_full`]: given `omegadot` and `omega`, returns the
/// specific torque `τ` that would produce that angular acceleration. Mainly
/// useful for tests.
pub fn euler_full(omegadot: Vec3, omega: Vec3, pmi: Vec3) -> Vec3 {
    Vec3::new(
        omegadot.x * pmi.x + (pmi.y - pmi.z) * omega.y * omega.z,
        omegadot.y * pmi.y + (pmi.z - pmi.x) * omega.z * omega.x,
        omegadot.z * pmi.z + (pmi.x - pmi.y) * omega.x * omega.y,
    )
}

/// Gravity-gradient torque (mass-normalised) with optional tidal damping
/// (`RigidBody::GetIntermediateMoments` angular part, Rigidbody.cpp:345-363;
/// also `RigidBody::GetTorque`, Rigidbody.cpp:424-447).
///
/// Computes the specific torque exerted on a rigid body by the gravity gradient
/// of a central body of mass `cbody_mass` whose position relative to the vessel
/// is `rel_pos` (in the **global** frame). `pmi` is the body-frame diagonal
/// inertia tensor; `rot` maps body→world (`mul(rot, v)`); `omega` is the
/// current angular velocity (body frame); `tidaldamp` is the dimensionless
/// damping factor (Orbiter's `GravityGradientDamping` config value); `dt` is
/// the current step size used to cap the damping.
///
/// Returns the specific torque [N·m / kg] in the **body** frame, ready to be
/// passed to [`euler_inv_full`]. Returns zero when the gravity-gradient effect
/// is to be suppressed (`b_ignore` set) or `rel_pos` is degenerate.
/// Gravity-gradient torque (mass-normalised) with optional tidal damping
/// (`RigidBody::GetIntermediateMoments` angular part, Rigidbody.cpp:345-363;
/// also `RigidBody::GetTorque`, Rigidbody.cpp:424-447).
///
/// Computes the specific torque exerted on a rigid body by the gravity gradient
/// of a central body of mass `cbody_mass` whose position relative to the vessel
/// is `rel_pos` (in the **global** frame). `pmi` is the body-frame diagonal
/// inertia tensor; `rot` maps body→world (`mul(rot, v)`); `omega` is the
/// current angular velocity (body frame); `tidaldamp` is the dimensionless
/// damping factor (Orbiter's `GravityGradientDamping` config value); `dt` is
/// the current step size used to cap the damping.
///
/// Returns the specific torque [N·m / kg] in the **body** frame, ready to be
/// passed to [`euler_inv_full`]. Returns zero when the gravity-gradient effect
/// is to be suppressed (`b_ignore` set) or `rel_pos` is degenerate.
#[allow(clippy::too_many_arguments)] // 忠实移植 Orbiter 力矩计算的完整输入集
pub fn gravity_gradient_torque(
    rel_pos: Vec3,
    cbody_mass: f64,
    pmi: Vec3,
    rot: orbitx_math::Matrix3,
    omega: Vec3,
    tidaldamp: f64,
    dt: f64,
    b_ignore: bool,
) -> Vec3 {
    if b_ignore {
        return Vec3::ZERO;
    }
    let r0 = rel_pos.length();
    if r0 < 1e-3 {
        return Vec3::ZERO;
    }
    // Map the central body direction into the vessel frame.
    // Rigidbody.cpp:349: R0 = tmul(state.Q, cbody_pos - state.pos)
    let r0_body = orbitx_math::tmul(rot, rel_pos);
    let re = r0_body * (1.0 / r0);
    let mag = 3.0 * GGRAV * cbody_mass / (r0 * r0 * r0);
    let mut tau = cross(pmi * re, re) * mag;

    // Damping of angular velocity (Rigidbody.cpp:356-362).
    if tidaldamp != 0.0 {
        let damp = tidaldamp * mag;
        let scale = damp.min(dt * 0.1);
        if omega.x != 0.0 {
            tau.x -= scale * pmi.x * omega.x;
        }
        if omega.y != 0.0 {
            tau.y -= scale * pmi.y * omega.y;
        }
        if omega.z != 0.0 {
            tau.z -= scale * pmi.z * omega.z;
        }
    }
    tau
}

// ── 组合体刚体合成（移自 vessel::supervessel，移植 Orbiter SuperVessel） ──────
//
// 组合体坐标系约定（对齐 `SuperVessel.h` 注释）：
// - 原点与姿态取 root 成员体坐标（root 的 `rpos = 0`、`rrot = I`）
// - 子船点：`ps = rrot_i * pv + rpos_i`
// - 世界点：`pg = R_sv * (ps - cg) + gpos`（`gpos` 为组合体 CG）

use orbitx_math::{Matrix3 as M3, Quat as Q4, StateVectors as SV};

/// 子船在组合体（root）坐标系中的相对位姿。
///
/// `vessel_index` 仅为调用方关联 `Assembly::vessels` 下标而保留的标签，
/// dynamics 不依赖其语义。
#[derive(Clone, Debug)]
pub struct SubVesselData {
    /// 在 `Assembly::vessels` 中的下标（标签）。
    pub vessel_index: usize,
    /// 子船原点相对 root 的位置 [m]。
    pub rpos: Vec3,
    /// 子船体坐标 → 组合体坐标的旋转。
    pub rrot: M3,
    /// 与 `rrot` 对应的四元数。
    pub rq: Q4,
}

/// 对接口几何（仅 pos/dir/rot，不含对接图状态）；供 `rel_docking_pos` 入参。
#[derive(Clone, Copy, Debug)]
pub struct DockGeometry {
    pub pos: Vec3,
    pub dir: Vec3,
    pub rot: Vec3,
}

/// 计算 `target` 相对 `mine` 的位姿，使双方指定端口对齐对接。
///
/// 移植 `Vessel::RelDockingPos`（`Vessel.cpp:2884-2928`）：
/// - 本口 `dir` ↔ 对方 `-dir`
/// - 本口 `rot` ↔ 对方 `rot`
/// - 返回的 `rpos` / `rrot` 把 **target 体坐标** 映到 **mine 体坐标**
pub fn rel_docking_pos(mine: &DockGeometry, target: &DockGeometry) -> (Vec3, M3) {
    let as_ = target.dir;
    let bs = target.rot;
    let cs = cross(as_, bs);
    let at = -mine.dir;
    let bt = mine.rot;
    let ct = cross(at, bt);

    let den = cs.x * (as_.y * bs.z - as_.z * bs.y)
        + cs.y * (as_.z * bs.x - as_.x * bs.z)
        + cs.z * (as_.x * bs.y - as_.y * bs.x);

    // 近退化守卫（2026-12-09 真机「抛罩一正一反/头冲下」根因）：den = |as×bs|²
    // 量级 = (|as||bs|sinθ)²。精确平行时为 0，旧守卫（1e-18）只挡精确零——
    // 导出端角度六位舍入尾巴（π−3.14159 = 2.65e-6 rad 混进 dock rot）把 den
    // 抬到 ~7e-12 绕过守卫，近奇异线性系统连同向约束的**反号噪声差**
    // （as−bs 与 at−bt 反号）一起放大成 Rz(180°) 翻转/任意垃圾架（用户档案
    // 实测 F1 = 箭体×diag(−1,−1,1) 头冲下、F2 = 恒等架）。退化即滚转自由度
    // 无解，恒等回退 = 罩瓣镜像网格按模块系（≡箭体系）烘焙的正确语义
    // （干净值夹具探针实证：回退恒等时体架/位置与场景逐米吻合）。
    // 阈值 sin²θ < 1e-8（θ < 0.0057°）：噪声 7e-12 深入兜住；真实非退化对
    // 接（as⊥bs，sin²θ ≈ 1）远离阈值两个数量级以上。
    let sin2 = den / (as_.length2() * bs.length2()).max(1e-18);
    let r = if sin2.abs() < 1e-8 {
        M3::IDENTITY
    } else {
        M3::new(
            (ct.x * (as_.y * bs.z - as_.z * bs.y)
                + bt.x * (as_.z * cs.y - as_.y * cs.z)
                + at.x * (bs.y * cs.z - bs.z * cs.y))
                / den,
            (ct.x * (as_.z * bs.x - as_.x * bs.z)
                + bt.x * (as_.x * cs.z - as_.z * cs.x)
                + at.x * (bs.z * cs.x - bs.x * cs.z))
                / den,
            (ct.x * (as_.x * bs.y - as_.y * bs.x)
                + bt.x * (as_.y * cs.x - as_.x * cs.y)
                + at.x * (bs.x * cs.y - bs.y * cs.x))
                / den,
            (ct.y * (as_.y * bs.z - as_.z * bs.y)
                + bt.y * (as_.z * cs.y - as_.y * cs.z)
                + at.y * (bs.y * cs.z - bs.z * cs.y))
                / den,
            (ct.y * (as_.z * bs.x - as_.x * bs.z)
                + bt.y * (as_.x * cs.z - as_.z * cs.x)
                + at.y * (bs.z * cs.x - bs.x * cs.z))
                / den,
            (ct.y * (as_.x * bs.y - as_.y * bs.x)
                + bt.y * (as_.y * cs.x - as_.x * cs.y)
                + at.y * (bs.x * cs.y - bs.y * cs.x))
                / den,
            (ct.z * (as_.y * bs.z - as_.z * bs.y)
                + bt.z * (as_.z * cs.y - as_.y * cs.z)
                + at.z * (bs.y * cs.z - bs.z * cs.y))
                / den,
            (ct.z * (as_.z * bs.x - as_.x * bs.z)
                + bt.z * (as_.x * cs.z - as_.z * cs.x)
                + at.z * (bs.z * cs.x - bs.x * cs.z))
                / den,
            (ct.z * (as_.x * bs.y - as_.y * bs.x)
                + bt.z * (as_.y * cs.x - as_.x * cs.y)
                + at.z * (bs.x * cs.y - bs.y * cs.x))
                / den,
        )
    };

    let p = mine.pos - orbitx_math::mul(r, target.pos);
    (p, r)
}

/// 组合体质心（组合体 / root 坐标系）。
pub fn center_of_mass(components: &[SubVesselData], masses: &[f64]) -> Vec3 {
    let mut m_sum = 0.0;
    let mut cg = Vec3::ZERO;
    for (c, &m) in components.iter().zip(masses.iter()) {
        m_sum += m;
        cg += c.rpos * m;
    }
    if m_sum < 1e-3 {
        Vec3::ZERO
    } else {
        cg * (1.0 / m_sum)
    }
}

/// 合成组合体归一化 PMI（m²），移植 `SuperVessel::CalcPMI`（含相对旋转）。
pub fn composite_pmi(
    components: &[SubVesselData],
    masses: &[f64],
    vessel_pmis: &[Vec3],
    cg: Vec3,
) -> Vec3 {
    let total_mass: f64 = masses.iter().sum();
    if total_mass < 1e-3 || components.is_empty() {
        return Vec3::new(1.0, 1.0, 1.0);
    }

    let mut pmi = Vec3::ZERO;
    for (i, c) in components.iter().enumerate() {
        let vpmi = vessel_pmis[i];
        let vmass = masses[i] / 6.0;
        let mut r0 = [Vec3::ZERO; 6];
        r0[0].x = (1.5 * (-vpmi.x + vpmi.y + vpmi.z).abs()).sqrt();
        r0[1].x = -r0[0].x;
        r0[2].y = (1.5 * (vpmi.x - vpmi.y + vpmi.z).abs()).sqrt();
        r0[3].y = -r0[2].y;
        r0[4].z = (1.5 * (vpmi.x + vpmi.y - vpmi.z).abs()).sqrt();
        r0[5].z = -r0[4].z;

        let mut vpmix = 0.0;
        let mut vpmiy = 0.0;
        let mut vpmiz = 0.0;
        for rj in &r0 {
            let rt = orbitx_math::mul(c.rrot, *rj) + c.rpos - cg;
            let rtx2 = rt.x * rt.x;
            let rty2 = rt.y * rt.y;
            let rtz2 = rt.z * rt.z;
            vpmix += rty2 + rtz2;
            vpmiy += rtx2 + rtz2;
            vpmiz += rtx2 + rty2;
        }
        pmi.x += vmass * vpmix;
        pmi.y += vmass * vpmiy;
        pmi.z += vmass * vpmiz;
    }

    Vec3::new(pmi.x / total_mass, pmi.y / total_mass, pmi.z / total_mass)
}

/// 将子船体坐标力/力矩累加到组合体坐标（`AddComponentForceAndMoment`）。
///
/// 力矩平移项 `τ += (r_apply − cg) × F`：`r_apply = comp.rpos`（子船原点在组合体
/// 体坐标），叉积顺序为 `r × F`。曾误写 `F × r`（反序）导致组合体上所有 gimbal
/// TVC 力矩反号（2026-10-27 侧挂分离后主火箭失控的根因，P4.0 引入）。
pub fn add_component_force_and_moment(
    f_sv: &mut Vec3,
    m_sv: &mut Vec3,
    f_comp: Vec3,
    m_comp: Vec3,
    comp: &SubVesselData,
    cg: Vec3,
) {
    let f_trans = orbitx_math::mul(comp.rrot, f_comp);
    *f_sv += f_trans;
    *m_sv += orbitx_math::mul(comp.rrot, m_comp) + cross(comp.rpos - cg, f_trans);
}

/// 由组合体状态写回子船状态（`ComponentStateVectors`）。
pub fn component_state_vectors(sv: &SV, comp: &SubVesselData, cg: Vec3) -> SV {
    let mut out = *sv;
    out.vel = sv.vel + orbitx_math::mul(sv.r, cross(comp.rpos - cg, sv.omega));
    out.pos = sv.pos + orbitx_math::mul(sv.r, comp.rpos - cg);
    out.omega = orbitx_math::tmul(comp.rrot, sv.omega);
    out.q = sv.q.hamilton(comp.rq);
    out.r = M3::from_quat(out.q);
    out
}

/// 由 root 子船状态与 CG 得到组合体状态（root 须 `rpos≈0`、`rrot≈I`）。
pub fn supervessel_state_from_root(root_state: &SV, cg: Vec3) -> SV {
    let mut s = *root_state;
    // CG 世界位置 = root 原点世界位置 + R * cg（root rpos = 0）。
    s.pos = root_state.pos + orbitx_math::mul(root_state.r, cg);
    // 根船速度含 ω × (原点 − cg)。组合体速度是质心速度，减掉这一项。
    s.vel = root_state.vel - orbitx_math::mul(root_state.r, cross(-cg, root_state.omega));
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use orbitx_math::{mul, Matrix3, Vec3};

    /// `EulerInv_full` must invert `Euler_full` exactly.
    #[test]
    fn euler_inv_inverts_full() {
        let pmi = Vec3::new(1e5, 3e4, 1e5);
        let omega = Vec3::new(0.02, -0.01, 0.05);
        let omegadot = Vec3::new(1e-3, 2e-3, -1e-3);
        let tau = euler_full(omegadot, omega, pmi);
        let recovered = euler_inv_full(tau, omega, pmi);
        for (a, b) in [
            (recovered.x, omegadot.x),
            (recovered.y, omegadot.y),
            (recovered.z, omegadot.z),
        ] {
            assert!((a - b).abs() < 1e-9, "{} vs {}", a, b);
        }
    }

    /// No coupling when two PMI components are equal (axisymmetric body): a pure
    /// spin about the symmetry axis must yield zero torque for zero external τ.
    #[test]
    fn axisymmetric_spin_no_coupling() {
        let pmi = Vec3::new(1e5, 3e4, 1e5); // x == z → axisymmetric about Y
        let omega = Vec3::new(0.0, 0.1, 0.0); // pure axial spin
        let tau = Vec3::ZERO;
        let arot = euler_inv_full(tau, omega, pmi);
        assert!(arot.length() < 1e-9, "non-zero α for free axial spin");
    }

    /// `EulerInv_simple` must equal `EulerInv_full` when ω = 0 (no coupling).
    #[test]
    fn simple_equals_full_at_rest() {
        let pmi = Vec3::new(1e5, 3e4, 1e5);
        let tau = Vec3::new(10.0, -5.0, 8.0);
        let full = euler_inv_full(tau, Vec3::ZERO, pmi);
        let simple = euler_inv_simple(tau, pmi);
        assert!((full - simple).length() < 1e-9);
    }

    /// `EulerInv_zero` always returns the zero vector.
    #[test]
    fn zero_is_zero() {
        assert_eq!(euler_inv_zero(), Vec3::ZERO);
    }

    /// Gravity-gradient torque vanishes for a spherically symmetric body
    /// (pmi.x == pmi.y == pmi.z): `cross(pmi*Re, Re) = cross(c*Re, Re) = 0`.
    #[test]
    fn grav_gradient_zero_for_isotropic() {
        let pmi = Vec3::new(1e5, 1e5, 1e5);
        let rel_pos = Vec3::new(6.4e6, 0.0, 0.0);
        let tau = gravity_gradient_torque(
            rel_pos,
            5.972e24,
            pmi,
            Matrix3::IDENTITY,
            Vec3::ZERO,
            0.0,
            1.0,
            false,
        );
        assert!(
            tau.length() < 1e-6,
            "isotropic body should have no ggd torque"
        );
    }

    /// A non-isotropic body whose long axis is *not* aligned with the radial
    /// direction experiences a gradient torque that tends to restore alignment
    /// (gravity-gradient stabilisation). With the body tipped 45° between X and
    /// Y, `cross(pmi*Re, Re)` has a non-zero Z component because `pmi.x != pmi.y`.
    #[test]
    fn grav_gradient_nonzero_for_slender_body() {
        let pmi = Vec3::new(1e5, 1e3, 1e5); // slender about Y
                                            // Central body lies in the XY plane at 45°; with identity rotation the
                                            // body frame coincides with the global frame, so Re is not along a
                                            // principal axis and the PMI-weighted vector is no longer parallel to Re.
        let rel_pos = Vec3::new(4.5e6, 4.5e6, 0.0);
        let tau = gravity_gradient_torque(
            rel_pos,
            5.972e24,
            pmi,
            Matrix3::IDENTITY,
            Vec3::ZERO,
            0.0,
            1.0,
            false,
        );
        // Torque should be small but distinctly non-zero, along the body Z axis.
        assert!(
            tau.length() > 1e-9,
            "expected non-zero gradient torque, got {:?}",
            tau
        );
        // The restoring torque points along ±Z (out of the XY plane).
        assert!(
            tau.x.abs() < 1e-12 && tau.y.abs() < 1e-12,
            "torque should be along Z, got {:?}",
            tau
        );
    }

    // ── 组合体刚体合成测试（移自 vessel::supervessel/tests.rs） ──

    fn dock(pos: Vec3, dir: Vec3, rot: Vec3) -> DockGeometry {
        DockGeometry { pos, dir, rot }
    }

    #[test]
    fn rel_docking_pos_coaxial_stack() {
        // 底级顶口 ↔ 上级底口（纵轴 +Y）。
        let lower_top = dock(
            Vec3::new(0.0, 5.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let upper_bottom = dock(
            Vec3::new(0.0, -3.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let (p, r) = rel_docking_pos(&lower_top, &upper_bottom);
        // 上级原点应在下级上方 (5+3)=8 m。
        assert!((p - Vec3::new(0.0, 8.0, 0.0)).length() < 1e-6, "rpos={p:?}");
        // 相对旋转应接近单位阵。
        let id = Matrix3::IDENTITY;
        for i in 0..3 {
            for j in 0..3 {
                assert!(
                    (r.get(i, j) - id.get(i, j)).abs() < 1e-6,
                    "rrot[{i},{j}]={}",
                    r.get(i, j)
                );
            }
        }
    }

    #[test]
    fn rel_docking_pos_lateral() {
        // 芯级右侧口 dir=+X，助推左侧口 dir=-X（仿 Atlantis ET/SRB）。
        let core_right = dock(
            Vec3::new(3.35, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let booster_left = dock(
            Vec3::new(-1.125, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let (p, r) = rel_docking_pos(&core_right, &booster_left);
        assert!(p.x > 3.0, "助推原点应在芯级 +X 侧: rpos={p:?}");
        assert!(
            p.y.abs() < 1e-6 && p.z.abs() < 1e-6,
            "侧挂应无 Y/Z 偏移: {p:?}"
        );
        // 助推与芯级纵轴平行 → rrot ≈ I
        assert!((r.get(0, 0) - 1.0).abs() < 1e-5);
        assert!((r.get(1, 1) - 1.0).abs() < 1e-5);
    }

    #[test]
    fn composite_pmi_lateral_increases_transverse() {
        let core = SubVesselData {
            vessel_index: 0,
            rpos: Vec3::ZERO,
            rrot: Matrix3::IDENTITY,
            rq: Q4::IDENTITY,
        };
        let booster = SubVesselData {
            vessel_index: 1,
            rpos: Vec3::new(5.0, 0.0, 0.0),
            rrot: Matrix3::IDENTITY,
            rq: Q4::IDENTITY,
        };
        let masses = [1000.0, 500.0];
        let pmis = [Vec3::new(10.0, 2.0, 10.0), Vec3::new(4.0, 1.0, 4.0)];
        let cg = center_of_mass(&[core.clone(), booster.clone()], &masses);
        let pmi = composite_pmi(&[core, booster], &masses, &pmis, cg);
        // 侧挂后绕 Y（纵轴）的惯量应因平行轴而增大。
        assert!(pmi.y > 2.0, "侧挂应增大轴向附近惯量分量: {pmi:?}");
    }

    #[test]
    fn component_state_vectors_round_trip_root() {
        // root rpos=0、rrot=I → component_state_vectors 应近似返回 sv（仅 pos/vel 偏移 cg）。
        let root = SubVesselData {
            vessel_index: 0,
            rpos: Vec3::ZERO,
            rrot: Matrix3::IDENTITY,
            rq: Q4::IDENTITY,
        };
        let sv = SV {
            pos: Vec3::new(6.4e6, 0.0, 0.0),
            vel: Vec3::new(0.0, 7800.0, 0.0),
            omega: Vec3::ZERO,
            r: Matrix3::IDENTITY,
            q: Q4::IDENTITY,
        };
        let out = component_state_vectors(&sv, &root, Vec3::ZERO);
        assert!((out.pos - sv.pos).length() < 1e-9);
        assert!((out.vel - sv.vel).length() < 1e-9);
    }

    #[test]
    fn supervessel_from_root_undoes_spin_offset() {
        let root = SubVesselData {
            vessel_index: 0,
            rpos: Vec3::ZERO,
            rrot: Matrix3::IDENTITY,
            rq: Q4::IDENTITY,
        };
        let cg = Vec3::new(0.4, 12.0, -0.2);
        let sv = SV {
            pos: Vec3::new(6.4e6, 10.0, 1.0),
            vel: Vec3::new(1.0, 50.0, -2.0),
            omega: Vec3::new(0.01, -0.02, 0.3),
            r: Matrix3::IDENTITY,
            q: Q4::IDENTITY,
        };
        let comp = component_state_vectors(&sv, &root, cg);
        let back = supervessel_state_from_root(&comp, cg);
        assert!(
            (back.pos - sv.pos).length() < 1e-8,
            "pos {:?} vs {:?}",
            back.pos,
            sv.pos
        );
        assert!(
            (back.vel - sv.vel).length() < 1e-8,
            "vel {:?} vs {:?}",
            back.vel,
            sv.vel
        );
        assert!((back.omega - sv.omega).length() < 1e-12);
    }

    /// 近退化 dock 对齐必须回退恒等（2026-12-09 真机「抛罩一正一反/头冲下」
    /// 回归锚）。用户档案实测值（载入 z 翻转后口径）：S1 径向 dock 与罩瓣
    /// dock 的 dir ≈ ±Z 而 rot 混入导出端 π 六位舍入尾巴（−2.65e-6 y 分量）
    /// ——den ≈ 7e-12 绕过旧精确零守卫，近奇异系统把反号噪声差放大成
    /// Rz(180°)（罩瓣体架 = 箭体×diag(−1,−1,1)，渲染头冲下）。守卫后必须
    /// 恒等回退。
    #[test]
    fn rel_docking_pos_near_parallel_dock_falls_back_identity() {
        // mine = S1 dock0（z 翻转后）；target = F1 dock（z 翻转后）——用户
        // sc_cache 档案实测数值（π 尾巴原样保留）。
        let mine = DockGeometry {
            pos: Vec3::new(5.55e-17, 15.784215543416945, -1.3449142864146087e-5),
            dir: Vec3::new(4.152e-17, -9.2e-19, -1.0),
            rot: Vec3::new(0.0, -2.653589793475195e-6, 0.9999999999964793),
        };
        let target = DockGeometry {
            pos: Vec3::new(0.0, 0.0, 1.336901521971921),
            dir: Vec3::new(-4.152e-17, -2.6535897925552954e-6, 0.9999999999964793),
            rot: Vec3::new(0.0, 0.0, 1.0),
        };
        let (p, r) = rel_docking_pos(&mine, &target);
        let a = r.as_array();
        let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        for (i, (x, w)) in a.iter().zip(ident).enumerate() {
            assert!(
                (x - w).abs() < 1e-6,
                "r[{}] = {} 偏离恒等 {}（近退化未回退）",
                i,
                x,
                w
            );
        }
        // 位置 = dock 对位（本口 pos − r·对方 pos，r 恒等）。
        let expect_p = mine.pos - target.pos;
        assert!((p - expect_p).length() < 1e-9, "p {:?} 偏离 dock 对位", p);
    }

    /// 守卫不得误伤真实非退化对接：as⊥bs 的轴向对（S1 dock2 ↔ P1 dock，用户
    /// 档案口径）仍走精确公式且结果 = 恒等（两 dir 本就反向、rot 同向）。
    #[test]
    fn rel_docking_pos_axial_pair_still_exact() {
        let mine = DockGeometry {
            pos: Vec3::new(5.55e-17, 17.869065543409608, 1.898147954507285e-5),
            dir: Vec3::new(0.0, 0.9999999999964793, 2.653589793475195e-6),
            rot: Vec3::new(0.0, -2.653589793475195e-6, 0.9999999999964793),
        };
        let target = DockGeometry {
            pos: Vec3::new(0.0, -2.084850000000003, 0.0),
            dir: Vec3::new(0.0, -1.0, 0.0),
            rot: Vec3::new(0.0, 0.0, 1.0),
        };
        let (p, r) = rel_docking_pos(&mine, &target);
        // 契约：r·as = at、r·bs = bt（对接口 dir 反向、rot 同向），且 r 为
        // 正交旋转（det=1）。非退化时公式给精确解（含 2.65e-6 微倾），非恒等。
        let as_ = target.dir;
        let bs = target.rot;
        let at = -mine.dir;
        let bt = mine.rot;
        let ras = mul(r, as_);
        let rbs = mul(r, bs);
        assert!((ras - at).length() < 1e-9, "r·as {:?} vs at {:?}", ras, at);
        assert!((rbs - bt).length() < 1e-9, "r·bs {:?} vs bt {:?}", rbs, bt);
        let a = r.as_array();
        // 正交性：各行单位长、两两垂直。
        for row in 0..3 {
            let (x, y, z) = (a[row * 3], a[row * 3 + 1], a[row * 3 + 2]);
            let n = (x * x + y * y + z * z).sqrt();
            assert!((n - 1.0).abs() < 1e-9, "row {} 范数 {}", row, n);
        }
        let dot01 = a[0] * a[3] + a[1] * a[4] + a[2] * a[5];
        let dot02 = a[0] * a[6] + a[1] * a[7] + a[2] * a[8];
        let dot12 = a[3] * a[6] + a[4] * a[7] + a[5] * a[8];
        assert!(dot01.abs() < 1e-9 && dot02.abs() < 1e-9 && dot12.abs() < 1e-9);
        let det = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6])
            + a[2] * (a[3] * a[7] - a[4] * a[6]);
        assert!((det - 1.0).abs() < 1e-9, "det = {}", det);
        // 位置 = dock 对位（本口 pos − r·对方 pos）。
        let expect_p = mine.pos - mul(r, target.pos);
        assert!((p - expect_p).length() < 1e-12, "p {:?} vs {:?}", p, expect_p);
    }
}
