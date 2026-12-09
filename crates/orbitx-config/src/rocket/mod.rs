//! 火箭配置（rocket.toml）。
//!
//! 对应 Orbiter 的 vessel .cfg + clbkSetClassCaps。
//! 定义火箭的级结构、质量、推力等静态参数。
//! 推进一律 `[[stages.thrusters]]`；燃料一律 `[[stages.tanks]]`（级内罐池）。

pub mod builtin;

use serde::{Deserialize, Serialize};
use std::path::Path;

pub use builtin::{builtin_aliases, builtin_rocket_toml, expand_rocket_spec, load_rocket_source};

/// 火箭配置。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RocketConfig {
    /// 火箭名称。
    pub name: String,
    /// 类名（对应 Orbiter 的 Module 名）。
    pub class: String,
    /// 级列表（从底到顶；侧挂助推可插在列表中由 `dock_links` 连接）。
    pub stages: Vec<StageConfig>,
    /// 显式对接边。缺省时运行时对相邻级做顶/底自动对接。
    #[serde(default)]
    pub dock_links: Option<Vec<DockLinkConfig>>,
}

/// 两级之间的硬对接边（`stages` 下标 + 端口下标）。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DockLinkConfig {
    /// 本侧级在 `stages` 中的下标。
    pub stage: usize,
    /// 本侧端口下标。
    pub port: usize,
    /// 对方级下标。
    pub remote_stage: usize,
    /// 对方端口下标。
    pub remote_port: usize,
}

/// 单级上的对接口配置（可选；缺省由运行时按 length 生成顶/底）。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DockConfig {
    /// 体坐标系位置 [m]。
    pub pos: [f64; 3],
    /// 接近方向（单位向量）。
    pub dir: [f64; 3],
    /// 滚转对齐参考（单位向量）。
    pub rot: [f64; 3],
}

/// `[stages.geometry]` — 级真实外观包络（schema 2 起必备）。
///
/// 级原点 = 该级满载质心（级坐标系契约不变）；底/顶沿为沿级轴到原点的**距离**。
/// 权威来源：`AssemblyExporter` 从设计场景 mesh AABB 投影；物理消费方为摆放底部
/// 归零 / 触地判定 / 显示海拔 / 坠毁。schema 1 旧文件无此段时按
/// `StageConfig::geometry_or_legacy` 回退筒体对称近似。
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct GeometryConfig {
    /// 级原点 → 底沿距离（沿级轴 −Y），m，≥0。
    pub bottom_offset_m: f64,
    /// 级原点 → 顶沿距离（沿级轴 +Y），m，≥0。
    pub top_offset_m: f64,
    /// 最大截面包络半径（相对级轴），m，>0。
    pub max_radius_m: f64,
}

/// 单台推进器配置（真空额定 + 可选海平面双点）。
/// 自动使用本级全部 `tanks`（级内罐池），无 `tank_id`。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ThrusterConfig {
    /// 体坐标系位置 [m]。
    pub pos: [f64; 3],
    /// 推力方向（体坐标系，单位向量）。
    pub dir: [f64; 3],
    /// 真空最大推力 [N]。
    pub thrust: f64,
    /// 真空比冲 [s]。
    pub isp: f64,
    /// 海平面推力 [N]（可选，与 isp_sl 用于推导 pfac）。
    #[serde(default)]
    pub thrust_sl: Option<f64>,
    /// 海平面比冲 [s]。
    #[serde(default)]
    pub isp_sl: Option<f64>,
    /// TVC 最大偏转角 [rad]。默认 0。
    #[serde(default)]
    pub max_gimbal: f64,
    /// TVC 最大偏转角速率 [rad/s]。默认 0。
    #[serde(default)]
    pub max_gimbal_rate: f64,
    /// TVC 偏转轴（体坐标系）。默认 [1,0,0]。
    #[serde(default = "default_gimbal_axis")]
    pub gimbal_axis: [f64; 3],
    /// 节流斜坡最大速率 [1/s]（开度分数每秒）。默认 0 = 瞬时。
    #[serde(default)]
    pub throttle_rate: f64,
}

/// 单级推进剂储箱（相对级原点 = 满载质心）。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TankConfig {
    /// 级内储箱 ID。
    pub id: u32,
    /// 最大推进剂质量 [kg]。
    pub max_mass: f64,
    /// 当前推进剂质量 [kg]；缺省 = `max_mass`。
    #[serde(default = "default_neg_one")]
    pub mass: f64,
    /// 满燃料质心 [m]（级体坐标）。
    pub pos: [f64; 3],
    /// 满罐主惯量对角线 [kg·m²]，绕 `pos`。
    pub inertia: [f64; 3],
    /// 燃烧效率；缺省 1.0。`ṁ_req` 按罐池质量加权 η 放大。
    #[serde(default = "default_one")]
    pub efficiency: f64,
}

fn default_neg_one() -> f64 {
    -1.0
}

fn default_one() -> f64 {
    1.0
}

impl TankConfig {
    /// 解析后的当前质量（`mass < 0` 视为满罐）。
    pub fn resolved_mass(&self) -> f64 {
        if self.mass < 0.0 {
            self.max_mass
        } else {
            self.mass.min(self.max_mass).max(0.0)
        }
    }
}

/// 升力面种类（TOML：`"fixed"` / `"grid"`）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FinKindConfig {
    #[default]
    Fixed,
    Grid,
}

/// 单级升力面（`[[stages.lifting_surfaces]]`）。算法见 `docs/AERO.md`。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LiftingSurfaceConfig {
    /// 压心 [m]（级体坐标）。
    #[serde(rename = "ref")]
    pub ref_pos: [f64; 3],
    /// 翼面法向（指向「上」表面）。
    pub normal: [f64; 3],
    /// 弦向（前缘→后缘）；缺省由法向与 −Y 推导。
    #[serde(default)]
    pub chord_dir: Option<[f64; 3]>,
    /// 参考面积 [m²]。
    pub area: f64,
    /// 展弦比。
    pub aspect_ratio: f64,
    /// CL/α [1/rad]。
    pub cl_alpha: f64,
    /// 零升阻力系数（剖面；零升力改由 `edge_area`）。
    #[serde(default)]
    pub cd0: f64,
    /// 零升迎风窄缝 [m²] = 厚度 × 展长。
    #[serde(default)]
    pub edge_area: f64,
    /// 亚音速失速角 [rad]；缺省按 `kind`（fixed≈18°，grid≈28°）。
    #[serde(default)]
    pub alpha_stall0: Option<f64>,
    /// `fixed` | `grid`。
    #[serde(default)]
    pub kind: FinKindConfig,
    /// 当前展收 0..1（栅格）；固定翼通常为 1。
    #[serde(default = "default_one")]
    pub deploy: f64,
    /// 展收目标 0..1。
    #[serde(default = "default_one")]
    pub deploy_target: f64,
    /// 展收限速 [1/s]；`0` = 瞬时。
    #[serde(default)]
    pub deploy_rate: f64,
}

/// 单级配置。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StageConfig {
    /// 级名称。
    pub name: String,
    /// 空重（不含燃料）[kg]。
    pub dry_mass: f64,
    /// 干结构质心 [m]（级体坐标，原点 = 满载质心）。
    #[serde(default)]
    pub dry_center: [f64; 3],
    /// 干结构主惯量对角线 [kg·m²]，绕 `dry_center`。
    #[serde(default)]
    pub dry_inertia: [f64; 3],
    /// 推进剂储箱（级内罐池；载荷可空）。
    #[serde(default)]
    pub tanks: Vec<TankConfig>,
    /// 推进器列表（有动力级非空；载荷为空）。
    #[serde(default)]
    pub thrusters: Vec<ThrusterConfig>,
    /// 级长度 [m]。
    pub length: f64,
    /// 级半径 [m]（筒体外半径，不含翼）。
    pub radius: f64,
    /// 级真实外观包络（schema 2 起必备；schema 1 旧文件为 None，读方走
    /// `geometry_or_legacy` 回退）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry: Option<GeometryConfig>,
    /// 分离时施加的脉冲速度 [m/s]。
    pub separation_impulse: f64,
    /// 分离姿态扰动角速度 [rad/s]（鼻端外甩翻滚）。None（旧包键缺席）= 0.25
    /// 兜底；Some(0) = 显式零翻滚（对称释放无力矩，2026-12-08 罩瓣口径）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub separation_tumble_rad_s: Option<f64>,
    /// 重力梯度阻尼（Orbiter tidaldamp）。默认 0。
    #[serde(default)]
    pub tidaldamp: f64,
    /// 轴向阻力 Cd(M) 表 `[[mach, cd], …]`；有动力级建议填写。
    #[serde(default)]
    pub cd_mach: Vec<[f64; 2]>,
    /// 筒体势流小迎角斜率 CN/α [1/rad]；力见 `docs/AERO.md`。缺省运行时用 2.0。
    #[serde(default)]
    pub cn_alpha: Option<f64>,
    /// 升力面列表；缺省空。算法见 `docs/AERO.md`。
    #[serde(default)]
    pub lifting_surfaces: Vec<LiftingSurfaceConfig>,
    /// 自定义对接口列表。缺省则运行时按 `length` 生成顶/底口。
    #[serde(default)]
    pub docks: Option<Vec<DockConfig>>,
    /// 结构承载能力（PLAN_2 / docs/STRUCTURAL_FAILURE.md）。缺省 = 不判定，
    /// 现有行为逐位不变。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structural: Option<StructuralLimits>,
    /// 级蒙皮热涂层（空间热平衡；面积加权有效值）。缺省 = 运行时模块默认值。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal: Option<SkinThermalConfig>,
    /// 声明数据驱动 RCS 喷口列表（payload_satbus 契约 v1.4，架构文档 §2.1；
    /// additive 可选，缺省省略 = None = 该级无 RCS，行为逐位不变）。
    /// **v1.4 用户裁决：物理 = 外观单一真相源**——`rcs_max_thrust_n` 标量
    /// 公式注入退役，每喷口显式声明 `{pos, dir, thrust_n, role}`（级体坐标，
    /// m / 单位向量 / N / role 组语义）。数据源 = RcsComponent v2 `nozzles[]`
    /// / `rcs_nozzles.json`（schema `simrocket.rcs_nozzles/3`，40 项 8pod×5）。
    /// orbitx 消费：装配构造后每项 `Thruster::new(pos, dir, thrust_n, Isp 220)`
    /// + 按 role 映射 `ThrusterGroupType` 分组（同组多喷口合法），§4.8。
    /// 旧档含已退役键 `rcs_max_thrust_n` 时按 serde 未知键忽略（无 RCS）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rcs_thrusters: Option<Vec<RcsThrusterConfig>>,
    /// RCS 独立高压气源装载 [kg]（2026-12-07 v1.5「每级一罐」用户裁定；冷气
    /// Isp ≈220 s 单组元肼，`add_declared_rcs` 硬编码口径）。**与主燃料罐池完全解耦**：
    /// 不共池、不吃 `fuel_thrust_scale`/罐池 η，质量按与干重同位计入
    /// mass/com/PMI，气尽 → 声明 RCS 喷口零推。缺省省略 = None = 无气
    /// （旧档兼容零回归）。导出端 = 本级全部 RCS 零件 `gas_kg` 求和。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rcs_gas_kg: Option<f64>,
    /// 该级是罩瓣级（F1/F2；payload_satbus 键名契约，架构文档 §2.1）。
    /// 消费方：① orbitx 结构遮蔽判定（§4.3 `fairing_shielded`）；
    /// ② 功能口投影；③ `jettison_all` 目标解析；④ check 工具。
    /// 缺省 false = 普通级（旧档兼容零回归）。导出端罩瓣合成级恒 true。
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub is_fairing_shell: bool,
    /// v8 分体：该级是载荷体独立级（P{n}；payload_satbus v8 键面）。消费方：
    /// ① `release_payload` 目标解析（is_payload_unit && !detached 全局首个）；
    /// ② 焦点迁移（释放后 active 切载荷）；③ 工作流能力投影。缺省 false。
    /// 导出端载荷体合成级恒 true。
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub is_payload_unit: bool,
}

/// RCS 喷口 role 组语义（payload_satbus 契约 v1.4 冻结 12 枚举，§2.1 表）。
///
/// 序列化字面量 = 契约左列（snake_case；平移 ± 方向以 `+`/`-` 后缀表达）。
/// orbitx 分组 = 按 role 一一映射 `orbitx_vessel::ThrusterGroupType`
/// （`rcs_role_to_group`，无新枚举）；轴语义（电平 +1 指向）与 §2.2 符号表
/// 一致（v1.2 力矩翻向由声明 role 语义承载）。
/// **role 字面量 = 轴形**（2026-12-05 裁定「轴形胜——声明文件唯一真相源，
/// role=slice 键+符号零映射」；2026-12-07 修复：f14aff6 折入后本枚举仍为
/// 语义形 `pitch_up`…，声明侧轴形 `rot_x-` 等解析即拒 = 载荷舱无法进飞行
/// 的根因）。12 变体全部显式轴形 rename。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RcsRole {
    /// 俯仰上（rot_y +；映射 `AttPitchUp`）。
    #[serde(rename = "rot_y+")]
    PitchUp,
    /// 俯仰下（rot_y −；映射 `AttPitchDown`）。
    #[serde(rename = "rot_y-")]
    PitchDown,
    /// 偏航左（rot_z −；映射 `AttYawLeft`）。
    #[serde(rename = "rot_z-")]
    YawLeft,
    /// 偏航右（rot_z +；映射 `AttYawRight`）。
    #[serde(rename = "rot_z+")]
    YawRight,
    /// 滚转左（rot_x −；映射 `AttBankLeft`）。
    #[serde(rename = "rot_x-")]
    BankLeft,
    /// 滚转右（rot_x +；映射 `AttBankRight`）。
    #[serde(rename = "rot_x+")]
    BankRight,
    /// 平移 +X（映射 `AttRight`）。
    #[serde(rename = "lin_x+")]
    LinXPlus,
    /// 平移 −X（映射 `AttLeft`）。
    #[serde(rename = "lin_x-")]
    LinXMinus,
    /// 平移 +Y（映射 `AttUp`）。
    #[serde(rename = "lin_y+")]
    LinYPlus,
    /// 平移 −Y（映射 `AttDown`）。
    #[serde(rename = "lin_y-")]
    LinYMinus,
    /// 平移 +Z（映射 `AttForward`）。
    #[serde(rename = "lin_z+")]
    LinZPlus,
    /// 平移 −Z（映射 `AttBack`）。
    #[serde(rename = "lin_z-")]
    LinZMinus,
}

/// 单喷口声明（`rcs_thrusters[]` 元素，v1.4）：位置/推力方向为**级体坐标**，
/// `thrust_n` 单喷口推力 [N]，`role` 组语义（12 枚举）。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RcsThrusterConfig {
    /// 喷口位置 [m]（级体坐标）。
    pub pos: [f64; 3],
    /// 推力方向（级体坐标单位向量）。
    pub dir: [f64; 3],
    /// 单喷口真空推力 [N]。
    pub thrust_n: f64,
    /// role 组语义（12 枚举，§2.1 表）。
    pub role: RcsRole,
}

/// 级蒙皮热涂层参数（投影端按级内零件面积加权聚合；空间热平衡用）。
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SkinThermalConfig {
    /// 太阳吸收率（无量纲 [0,1]；白漆/氧化铝典型 0.35）。
    pub solar_absorptivity: f64,
    /// 红外发射率（无量纲 (0,1]；基尔霍夫定律下同为行星红外吸收率）。
    pub emissivity: f64,
    /// 集总面热容 [J/(m²·K)]（≥1e3 保显式积分稳定；箱体典型 5e4）。
    pub areal_heat_capacity_j_m2k: f64,
}

/// 结构承载能力限值（投影端按级内零件逐维聚合；判据见
/// `docs/STRUCTURAL_FAILURE.md`）。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StructuralLimits {
    /// 动压失效阈值 [Pa]（瞬时判据）。
    pub max_dynamic_pressure_pa: f64,
    /// 蒙皮温度失效阈值 [K]（累积判据，热失效）。
    pub max_temp_k: f64,
    /// 过载失效阈值（承载极限加速度）[m/s²]（瞬时判据；
    /// = min_i(max_load_n_i / m_supported_i)，载荷路径语义）。
    pub max_load_accel_mps2: f64,
    /// 触地 Δv 失效阈值 [m/s]（事件累积判据；= 目录撞击速度门限
    /// v_design_i 逐维 min，冲量透传等价形式见文档）。
    pub max_touchdown_dv_mps: f64,
}

/// serde 默认：gimbal 轴 = X。
fn default_gimbal_axis() -> [f64; 3] {
    [1.0, 0.0, 0.0]
}

impl StageConfig {
    /// 真空总推力 [N]。
    pub fn vacuum_thrust_sum(&self) -> f64 {
        self.thrusters.iter().map(|t| t.thrust).sum()
    }

    /// 当前推进剂总质量 [kg]。
    pub fn fuel_mass(&self) -> f64 {
        self.tanks.iter().map(|t| t.resolved_mass()).sum()
    }

    /// 级外观包络：优先 `[stages.geometry]`；schema 1 旧文件回退筒体对称近似
    /// （`bottom = top = length/2`、`max_radius = radius`）。**统一消费入口**，
    /// 底部/触地/海拔口径一律经此取值，禁止直接读 `geometry.unwrap()`。
    pub fn geometry_or_legacy(&self) -> GeometryConfig {
        self.geometry.clone().unwrap_or(GeometryConfig {
            bottom_offset_m: self.length / 2.0,
            top_offset_m: self.length / 2.0,
            max_radius_m: self.radius,
        })
    }
}

impl RocketConfig {
    /// 从 TOML 字符串解析。
    pub fn from_toml_str(s: &str) -> Result<Self, toml::de::Error> {
        toml::from_str(s)
    }

    /// 序列化为 TOML 字符串。
    pub fn to_toml_string(&self) -> Result<String, toml::ser::Error> {
        toml::to_string_pretty(self)
    }

    /// 从文件读取。
    pub fn from_file(path: &Path) -> Result<Self, Box<dyn std::error::Error>> {
        let s = std::fs::read_to_string(path)?;
        Self::from_toml_str(&s).map_err(Into::into)
    }

    /// 写入文件。
    pub fn to_file(&self, path: &Path) -> Result<(), Box<dyn std::error::Error>> {
        let s = self.to_toml_string()?;
        std::fs::write(path, s)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
