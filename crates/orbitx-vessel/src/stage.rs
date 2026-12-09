//! 火箭级定义：干质量、多储箱、多推进器、干/燃惯量、TVC 等静态参数。

use crate::dock::DockPort;
use crate::fuel::PropellantTank;
use crate::thruster::{pfac_from_sl_points, Thruster};
use orbitx_dynamics::{FinKind, DEFAULT_ALPHA_STALL_FIN};
use orbitx_math::{dot, Vec3};

/// PMI"未定义"哨兵值。
pub const PMI_UNDEF: Vec3 = Vec3::new(-1.0, -1.0, -1.0);

/// 默认火箭轴向阻力 Cd(M) 表（教学用估算）。
pub fn default_rocket_cd_mach() -> Vec<(f64, f64)> {
    vec![
        (0.0, 0.30),
        (0.6, 0.32),
        (0.9, 0.55),
        (1.1, 0.95),
        (1.5, 0.70),
        (2.5, 0.45),
        (5.0, 0.35),
    ]
}

/// 均匀圆柱主惯量对角线 [kg·m²]（Y 纵轴）：`Iyy=½mr²`，`Ixx=Izz=m/12(3r²+h²)`。
pub fn cylinder_inertia(m_kg: f64, r_m: f64, h_m: f64) -> Vec3 {
    if m_kg <= 0.0 {
        return Vec3::ZERO;
    }
    let i_axial = 0.5 * m_kg * r_m * r_m;
    let i_trans = m_kg / 12.0 * (3.0 * r_m * r_m + h_m * h_m);
    Vec3::new(i_trans, i_axial, i_trans)
}

/// 单台推进器静态参数（真空额定 + 可选海平面双点）。
#[derive(Clone, Debug)]
pub struct ThrusterSpec {
    pub pos: Vec3,
    pub dir: Vec3,
    /// 真空最大推力 [N]。
    pub thrust: f64,
    /// 真空比冲 [s]。
    pub isp: f64,
    /// 海平面推力 [N]（可选，与 isp_sl 用于推导 pfac）。
    pub thrust_sl: Option<f64>,
    /// 海平面比冲 [s]。
    pub isp_sl: Option<f64>,
    pub max_gimbal: f64,
    pub max_gimbal_rate: f64,
    pub gimbal_axis: Vec3,
    /// 节流斜坡最大速率 [1/s]。0 = 瞬时。
    pub throttle_rate: f64,
}

impl Default for ThrusterSpec {
    fn default() -> Self {
        Self {
            pos: Vec3::ZERO,
            dir: Vec3::new(0.0, 1.0, 0.0),
            thrust: 0.0,
            isp: 0.0,
            thrust_sl: None,
            isp_sl: None,
            max_gimbal: 0.0,
            max_gimbal_rate: 0.0,
            gimbal_axis: Vec3::new(1.0, 0.0, 0.0),
            throttle_rate: 0.0,
        }
    }
}

impl ThrusterSpec {
    pub fn to_thruster(&self) -> Thruster {
        let pfac = pfac_from_sl_points(self.isp, self.isp_sl, self.thrust, self.thrust_sl);
        Thruster::new(self.pos, self.dir, self.thrust, self.isp)
            .with_tvc(self.max_gimbal, self.max_gimbal_rate, self.gimbal_axis)
            .with_throttle_rate(self.throttle_rate)
            .with_pfac(pfac)
    }
}

/// 储箱静态参数。
#[derive(Clone, Debug)]
pub struct TankSpec {
    pub id: u32,
    pub max_mass: f64,
    pub mass: f64,
    pub pos: Vec3,
    pub inertia: Vec3,
    pub efficiency: f64,
}

impl TankSpec {
    pub fn to_tank(&self) -> PropellantTank {
        PropellantTank::with_mass(
            self.id,
            self.max_mass,
            self.mass,
            self.pos,
            self.inertia,
            self.efficiency,
        )
    }
}

/// 默认 PMI（归一化，单位 m²）。
pub fn default_pmi(radius: f64, length: f64, mass: f64) -> Vec3 {
    if mass > 0.0 {
        let i_axial = 0.5 * radius * radius;
        let i_trans = (3.0 * radius * radius + length * length) / 12.0;
        Vec3::new(i_trans, i_axial, i_trans)
    } else {
        Vec3::new(2.0 * radius, radius, 2.0 * radius)
    }
}

/// 升力面静态参数（级体坐标）。
#[derive(Clone, Debug)]
pub struct LiftingSurfaceSpec {
    pub ref_pos: Vec3,
    pub normal: Vec3,
    pub chord_dir: Vec3,
    pub area: f64,
    pub aspect_ratio: f64,
    pub cl_alpha: f64,
    pub cd0: f64,
    pub edge_area: f64,
    pub alpha_stall0: f64,
    pub kind: FinKind,
    pub deploy: f64,
    pub deploy_target: f64,
    pub deploy_rate: f64,
}

impl Default for LiftingSurfaceSpec {
    fn default() -> Self {
        Self {
            ref_pos: Vec3::ZERO,
            normal: Vec3::new(1.0, 0.0, 0.0),
            chord_dir: Vec3::new(0.0, -1.0, 0.0),
            area: 0.0,
            aspect_ratio: 1.0,
            cl_alpha: 2.0 * std::f64::consts::PI,
            cd0: 0.0,
            edge_area: 0.0,
            alpha_stall0: DEFAULT_ALPHA_STALL_FIN,
            kind: FinKind::Fixed,
            deploy: 1.0,
            deploy_target: 1.0,
            deploy_rate: 0.0,
        }
    }
}

/// 由法向与体轴 −Y 推导弦向（前缘→后缘）。
pub fn default_chord_dir(normal: Vec3) -> Vec3 {
    let y = Vec3::new(0.0, -1.0, 0.0);
    let nlen = normal.length();
    if nlen < 1e-12 {
        return y;
    }
    let n = normal * (1.0 / nlen);
    let c = y - n * dot(y, n);
    if c.length() < 1e-9 {
        Vec3::new(-1.0, 0.0, 0.0)
    } else {
        c.unit()
    }
}

/// 级真实外观包络（级原点 = 满载质心；底/顶沿为沿级轴到原点的距离）。
#[derive(Clone, Debug, PartialEq)]
pub struct StageGeometry {
    /// 级原点 → 底沿距离（沿级轴 −Y），m，≥0。
    pub bottom_offset_m: f64,
    /// 级原点 → 顶沿距离（沿级轴 +Y），m，≥0。
    pub top_offset_m: f64,
    /// 最大截面包络半径（相对级轴），m，>0。
    pub max_radius_m: f64,
}

/// 火箭级的静态参数，用于初始化 Vessel。
/// 结构承载能力限值（投影端逐维聚合；判据见 `docs/STRUCTURAL_FAILURE.md`）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StructuralSpec {
    /// 动压失效阈值 [Pa]（瞬时判据）。
    pub max_dynamic_pressure_pa: f64,
    /// 蒙皮温度失效阈值 [K]（累积判据，热失效）。
    pub max_temp_k: f64,
    /// 过载失效阈值（承载极限加速度）[m/s²]（瞬时判据）。
    pub max_load_accel_mps2: f64,
    /// 触地 Δv 失效阈值 [m/s]（事件累积判据；目录撞击速度门限逐维 min）。
    pub max_touchdown_dv_mps: f64,
}

/// 级蒙皮热涂层（空间热平衡；投影端面积加权有效值，键名契约见
/// `docs/CONFIG_TOML.md`——与部件库 `StructuralComponent` / sim.toml
/// `SimSkinThermal` 逐字一致）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SkinThermalSpec {
    /// 太阳吸收率（无量纲 [0,1]）。
    pub solar_absorptivity: f64,
    /// 红外发射率（无量纲 (0,1]；基尔霍夫定律下同为行星红外吸收率）。
    pub emissivity: f64,
    /// 集总面热容 [J/(m²·K)]。
    pub areal_heat_capacity_j_m2k: f64,
}

#[derive(Clone, Debug, Default)]
pub struct StageSpec {
    pub name: &'static str,
    pub dry_mass: f64,
    /// 干质心 [m]（体坐标，原点 = 满载质心）。
    pub dry_center: Vec3,
    /// 干惯量对角线 [kg·m²]，绕 `dry_center`。
    pub dry_inertia: Vec3,
    pub tanks: Vec<TankSpec>,
    /// 推进器列表（有动力级非空；载荷为空）。
    pub thrusters: Vec<ThrusterSpec>,
    pub length: f64,
    pub radius: f64,
    /// 级真实外观包络（原点 → 底/顶沿距离 + 最大截面半径）。
    /// `None` = 回退筒体对称近似（±length/2）。消费一律走 [`StageSpec::geometry`]
    /// 方法（返回 `Geometry`，非 Option），底部/触地/海拔口径统一。
    pub geometry: Option<StageGeometry>,
    pub separation_impulse: f64,
    /// 分离姿态扰动角速度 [rad/s]：leave 体绕 `长轴 × 分离方向` 翻滚，
    /// 鼻端向外甩（径向侧挂外甩；轴向级间 sep∥长轴时自然为零）。
    pub separation_tumble_rad_s: Option<f64>,
    /// 重力梯度阻尼（Orbiter tidaldamp）。
    pub tidaldamp: f64,
    /// 轴向阻力 Cd(M) 表；空则用 [`default_rocket_cd_mach`]。
    pub cd_mach: Vec<(f64, f64)>,
    /// 筒体 CN/α [1/rad]；`None` 时火箭路径用教学默认 2.0。
    pub cn_alpha: Option<f64>,
    /// 升力面；非空时启用火箭气动路径。
    pub lifting_surfaces: Vec<LiftingSurfaceSpec>,
    pub docks: Option<Vec<DockPort>>,
    /// 结构承载能力；`None` = 不判定，行为与既有版本逐位一致。
    pub structural: Option<StructuralSpec>,
    /// 级蒙皮热涂层；`None` = 运行时模块默认值。
    pub thermal: Option<SkinThermalSpec>,
    /// 该级是罩瓣级（F1/F2；payload_satbus 键名契约，架构文档 §2.1）。
    /// 消费方：结构遮蔽判定 / 功能口投影 / `jettison_all` 目标解析。
    /// 缺省 false = 普通级（旧档兼容零回归）。
    pub is_fairing_shell: bool,
    /// v8 分体：该级是载荷体独立级（P{n}）。消费方：release_payload 目标解析 /
    /// 焦点迁移 / 工作流能力投影。缺省 false = 普通级。
    pub is_payload_unit: bool,
    /// RCS 独立气源装载 [kg]（单组元肼，Isp ≈220 s；2026-12-07 v1.5「每级一罐」）。
    /// 缺省 0 = 无气 → 声明 RCS 喷口零推（旧档兼容零回归）。
    pub rcs_gas_kg: f64,
}

impl StageSpec {
    /// 级外观包络：显式 geometry 优先，缺省回退筒体对称近似（±length/2）。
    /// 底部归零 / 触地 / 海拔 / 包络口径一律经此取值。
    pub fn geometry(&self) -> StageGeometry {
        self.geometry.clone().unwrap_or(StageGeometry {
            bottom_offset_m: self.length / 2.0,
            top_offset_m: self.length / 2.0,
            max_radius_m: self.radius,
        })
    }

    /// 是否走火箭筒体+翼面路径（相对 P1.1 `DragElement`/`Airfoil`）。
    ///
    /// 有 `lifting_surfaces`、显式 `cn_alpha`、或非空 `cd_mach` 时为真。
    pub fn uses_rocket_aero(&self) -> bool {
        !self.lifting_surfaces.is_empty() || self.cn_alpha.is_some() || !self.cd_mach.is_empty()
    }

    /// 由干重 + 燃料质量估算 `dry_center` / `dry_inertia` / 单罐（满载 COM≈原点）。
    pub fn estimated_mass_props(
        dry_mass: f64,
        fuel_mass: f64,
        length: f64,
        radius: f64,
    ) -> (Vec3, Vec3, Vec<TankSpec>) {
        let dry_inertia = cylinder_inertia(dry_mass, radius, length);
        if fuel_mass > 0.0 && dry_mass + fuel_mass > 0.0 {
            let y_dry = -2.0 * fuel_mass / (dry_mass + fuel_mass);
            let y_fuel = 2.0 * dry_mass / (dry_mass + fuel_mass);
            (
                Vec3::new(0.0, y_dry, 0.0),
                dry_inertia,
                vec![TankSpec {
                    id: 0,
                    max_mass: fuel_mass,
                    mass: fuel_mass,
                    pos: Vec3::new(0.0, y_fuel, 0.0),
                    inertia: cylinder_inertia(fuel_mass, radius, length * 0.7),
                    efficiency: 1.0,
                }],
            )
        } else {
            (Vec3::ZERO, dry_inertia, vec![])
        }
    }

    /// 填充干/燃几何（覆盖 `dry_center`/`dry_inertia`/`tanks`）。
    pub fn with_fuel(mut self, fuel_mass: f64) -> Self {
        let (dc, di, tanks) =
            Self::estimated_mass_props(self.dry_mass, fuel_mass, self.length, self.radius);
        self.dry_center = dc;
        self.dry_inertia = di;
        self.tanks = tanks;
        self
    }

    /// 便捷：单机推进级（测试/演示用）。
    pub fn with_single_thruster(
        name: &'static str,
        dry_mass: f64,
        fuel_mass: f64,
        thrust: f64,
        isp: f64,
        engine_pos: Vec3,
        engine_dir: Vec3,
        length: f64,
        radius: f64,
        separation_impulse: f64,
    ) -> Self {
        Self {
            name,
            dry_mass,
            thrusters: if thrust > 0.0 {
                vec![ThrusterSpec {
                    pos: engine_pos,
                    dir: engine_dir,
                    thrust,
                    isp,
                    ..Default::default()
                }]
            } else {
                vec![]
            },
            length,
            radius,
            separation_impulse,
            ..Default::default()
        }
        .with_fuel(fuel_mass)
    }

    /// 由推进器规格生成运行时推进器。
    pub fn make_thrusters(&self) -> Vec<Thruster> {
        self.thrusters.iter().map(|s| s.to_thruster()).collect()
    }

    pub fn make_tanks(&self) -> Vec<PropellantTank> {
        self.tanks.iter().map(|t| t.to_tank()).collect()
    }

    /// 真空总推力 [N]（配置汇总）。
    pub fn vacuum_thrust_sum(&self) -> f64 {
        self.thrusters.iter().map(|t| t.thrust).sum()
    }

    pub fn make_docks(&self) -> Vec<DockPort> {
        if let Some(ref docks) = self.docks {
            return docks
                .iter()
                .map(|d| DockPort::with_rot(d.pos, d.dir, d.rot))
                .collect();
        }
        // 缺省顶/底口：真实外观包络端点（geometry），非筒体对称 ±length/2。
        let g = self.geometry();
        let rot = Vec3::new(0.0, 0.0, 1.0);
        vec![
            DockPort::with_rot(Vec3::new(0.0, -g.bottom_offset_m, 0.0), Vec3::new(0.0, -1.0, 0.0), rot),
            DockPort::with_rot(Vec3::new(0.0, g.top_offset_m, 0.0), Vec3::new(0.0, 1.0, 0.0), rot),
        ]
    }

    pub fn fuel_mass(&self) -> f64 {
        self.tanks.iter().map(|t| t.mass).sum()
    }

    pub fn total_mass(&self) -> f64 {
        self.dry_mass + self.fuel_mass()
    }

    /// 用于气动的 Cd(M) 表。
    pub fn cd_mach_table(&self) -> Vec<(f64, f64)> {
        if self.cd_mach.is_empty() {
            default_rocket_cd_mach()
        } else {
            self.cd_mach.clone()
        }
    }
}
