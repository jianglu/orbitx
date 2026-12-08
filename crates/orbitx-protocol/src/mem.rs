//! 进程内步进切片。Comms 再编成 protobuf，不在这里做第二套遥测。

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Slice {
    pub sim_t: u64,
    pub step_index: u64,
    pub paused: bool,
    pub warp: f64,
    pub rocket_name: String,
    pub active_name: String,
    pub launched: bool,
    pub crash_msg: String,
    /// 着陆成功终局消息（非空即终局）。
    #[serde(default)]
    pub landed_msg: String,
    /// 发射失败终局消息（非空即终局）。
    #[serde(default)]
    pub launch_failed_msg: String,
    pub pitch_target: f64,
    pub yaw_target: f64,
    pub roll_target: f64,
    pub throttle_cmd: f64,
    pub gravity_turn: bool,
    /// 发射门禁：true = 已解禁正常步进；false = 预发射 hold（恒返首帧）。
    #[serde(default)]
    pub stepping: bool,
    /// RCS 开关状态（target 模式 R 键）与船是否有 RCS 组。
    #[serde(default)]
    pub rcs_enabled: bool,
    #[serde(default)]
    pub has_rcs: bool,
    /// 本拍是否有引导型姿态目标（TargetMode 驱动发令）。false = 纯直驱程序 /
    /// 手动 / 线性工作流——HUD 依此显示「无目标」，不把 (0,0,0) 当竖直目标。
    #[serde(default)]
    pub has_attitude_target: bool,
    pub focus: FocusTelem,
    pub detached: Vec<FocusTelem>,
    pub launchpad: LaunchpadTelem,
    pub orbit: OrbitTelem,
    pub stages: Vec<StageTelem>,
    pub attitude: AttitudeTelem,
    /// 已由 `build_slice` 写过。默认 false：控制侧遥测条件为假。
    #[serde(default)]
    pub ready: bool,

    /// 焦点→太阳单位向量（主天体相对系）。
    #[serde(default)]
    pub sun_direction: [f64; 3],
    /// 地心相对焦点 [m]。
    #[serde(default)]
    pub earth_position_rel_focus: [f64; 3],
    #[serde(default)]
    pub earth_obliquity_deg: f64,
    #[serde(default)]
    pub earth_lan_deg: f64,
    #[serde(default)]
    pub earth_rotation_deg: f64,
    /// 星空对齐：orbitx Quat `{vx,vy,vz,s}`。
    #[serde(default)]
    pub starfield_alignment: [f64; 4],
    /// 主天体体固→惯性，行主序 9。
    #[serde(default)]
    pub planet_rot: [f64; 9],
    /// 本步被分离拆走的 vessel 下标（`Assembly.vessels` 下标）。语义（P45
    /// 修订）：分离事件 TTL 队列全量 vessels 并集——窗口内每片重复携带，
    /// 出队后才清空（不再是「仅分离步非空」的瞬态字段）。
    #[serde(default)]
    pub separated_vessels: Vec<u32>,
    /// 分离事件 TTL 队列快照（P45 拆级视觉权威通道）：窗口内每片全量重发，
    /// 消费端按 vi 去重。
    #[serde(default)]
    pub separated_events: Vec<SeparationEventTelem>,
    /// NoseTo 目标机头方向（**惯性系**单位向量；空 = 无目标）。顶层字段
    /// （与 pitch_target 同级）：bridge slice_to_dict 顶层转发，Godot 经
    /// planet_rot 变体固系后合成 HUD 目标鼻向。
    #[serde(default)]
    pub nose_target: Vec<f64>,
    /// 爆炸事件队列（PLAN_2 结构解体；TTL 语义与 separated_events 一致：
    /// 窗口内每片重发、消费端去重）。
    #[serde(default)]
    pub explosion_events: Vec<ExplosionEventTelem>,
    /// 级段激活事件 TTL 队列快照（`payload_satbus` R-6；TTL 语义与
    /// separated_events 完全同构：窗口内每片重发，消费端按 `(born_t_ms, stage)`
    /// 去重）。additive 可选：旧 slice JSON 缺本键 → serde default 命中空 Vec。
    #[serde(default)]
    pub stage_activated_events: Vec<StageActivatedTelem>,
    /// v8 帆板事件（TTL 快照；serde default 空 = 旧 runtime 零回归）。
    #[serde(default)]
    pub solar_events: Vec<SolarEventTelem>,
}

/// 单次级段激活事件遥测（TTL 队列快照元素，`payload_satbus` R-6；镜像
/// [`SeparationEventTelem`] 形态）。
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct StageActivatedTelem {
    /// 事件产生物理步的时间戳 [ms]（runtime 由激活 step 权威派生，协议不带步号）。
    pub born_t_ms: u64,
    /// 激活的级名（主节点 `stage` 机制名，S 序号全链不变——sim.toml /
    /// check 工具同源；编辑器呈现层经 caps `display_name` 映射，不经本键）。
    pub stage: String,
}

/// 单次分离事件遥测（TTL 队列快照元素，P45 拆级视觉权威通道）。
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SeparationEventTelem {
    /// 事件产生物理步的时间戳 [ms]（runtime 由 born_step 权威派生，协议不带步号）。
    pub born_t_ms: u64,
    /// 被拆走的 vessel 下标（`Assembly.vessels` 下标口径）。
    pub vessels: Vec<u32>,
}

/// v8 帆板事件遥测（solar 驱动命中；TTL 快照元素，GD facade 渐进播放权威通道）。
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SolarEventTelem {
    /// 事件产生物理步的时间戳 [ms]（born_step 权威派生）。
    pub born_t_ms: u64,
    /// 目标级名（stage 机制名，S/P 序号全链不变；与 StageActivatedTelem.stage 同口径）。
    pub stage: String,
    /// true = 展开（正播）/ false = 收起（倒播）。
    pub deploy: bool,
}

/// 单次爆炸事件遥测（PLAN_2 结构解体）：一次爆炸 = 一级 destroyed + VFX 触发。
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ExplosionEventTelem {
    /// 事件产生物理步的时间戳 [ms]（sim_t 口径）。
    pub born_t_ms: u64,
    /// 爆炸 vessel 下标（`Assembly.vessels` 下标口径）。
    pub vessel: u32,
    /// 爆炸时刻 vessel 质心惯性位置 [m]（VFX 定位兜底：detached 节点可能已重建）。
    pub pos: [f64; 3],
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FocusTelem {
    pub is_primary: bool,
    pub display_name: String,
    pub vessel_index: u32,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub altitude: f64,
    pub speed: f64,
    /// 惯性地心速 |v|（评分口径，COMPETITION_RULES §6；speed = 地速）。
    #[serde(default)]
    pub speed_inertial: f64,
    pub v_vert: f64,
    pub v_horiz: f64,
    pub mass: f64,
    pub fuel: f64,
    pub fuel_pct: f64,
    pub thrust: f64,
    pub twr: f64,
    pub pitch: f64,
    pub yaw: f64,
    pub roll: f64,
    pub tip: f64,
    /// 对地速率增减率 d|speed|/dt [m/s²]（权威差分，runtime 逐切片计算，
    /// 与 speed 地速同源）。0.0 = 无有效差分（首片/焦点切换重锚/hold），
    /// 勿当真零消费；detached 恒 0.0。
    #[serde(default)]
    pub accel: f64,
    /// 迎角 [rad]，无符号；无大气或零速为 0。
    #[serde(default)]
    pub aoa: f64,
    pub env: EnvTelem,
    pub omega: [f64; 3],
    pub gimbal_pitch: f64,
    pub gimbal_yaw: f64,
    /// TVC 量程 [rad]：焦点级主推矢量引擎最大舵量（能力口径，与点火无关；
    /// Godot TVC 表盘满量程定标，分离切焦点随下一片自动重算）。
    /// 0 = 焦点级无矢量引擎（消费端保留默认量程）。
    #[serde(default)]
    pub gimbal_max: f64,
    pub throttle: f64,
    /// 推力方向（船体系单位向量，WP1）：跨全簇推进器推力加权合成（含固定与
    /// 万向喷管），语义同 `propulsion::current_dir`（+Y 推力基向）；零推力
    /// 回退 (0,1,0)。Godot 消费端取负为排气向。
    #[serde(default)]
    pub thrust_dir: [f64; 3],
    /// 体轴→惯性，行主序 9。
    #[serde(default)]
    pub rot: [f64; 9],
    /// 蒙皮温度 [K]（PLAN_2 集总热模型状态；谓词 `skin_temp` 数据源）。
    #[serde(default)]
    pub skin_temp_k: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EnvTelem {
    pub a_grav: f64,
    pub g_multiple: f64,
    pub mach: f64,
    pub density: f64,
    pub dynamic_pressure: f64,
    pub pressure: f64,
    pub thrust_atm_scale: f64,
    pub isp_eff: f64,
    pub drag_force: f64,
    pub cd_eff: f64,
    pub temperature: f64,
    pub sound_speed: f64,
    pub load_factor: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LaunchpadTelem {
    pub lat_deg: f64,
    pub lng_deg: f64,
    pub alt_m: f64,
    pub launched: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct OrbitTelem {
    pub escaping: bool,
    pub suborbital: bool,
    pub ap_alt: f64,
    pub pe_alt: f64,
    pub period_s: f64,
    pub energy_mj_kg: f64,
    /// 0=亚轨道提示；1=Kepler 要素；2=逃逸（旧 cli Orbit 面板分支）。
    pub hud_mode: u32,
    /// 纬度幅角 u = ω + ν [deg]，归一化 [0, 360)（C3b）：任务二圈判定消费
    /// ——逐帧最小角差累积；圆轨 ω=0 口径（u=ν 自升交点起算）；逃逸/亚
    /// 轨道仍填充，消费方自行取舍（orbitx-math `Elements::arg_latitude`）。
    #[serde(default)]
    pub arg_latitude_deg: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct StageTelem {
    pub name: String,
    pub fuel_pct: f64,
    pub active: bool,
    pub detached: bool,
    pub crashed: bool,
    pub firing: bool,
    pub empty_fuel: bool,
    pub strap_on: bool,
    /// 剩余燃料质量 [kg]。
    pub fuel: f64,
    /// 实际推力开度 0..1（thrusters level 逐拍采样，供尾焰等可视化）。
    pub throttle: f64,
    /// `Assembly.vessels` 下标。
    pub vessel_index: u32,
    /// v8 分体：该级是载荷体独立级（P{n}）。消费方：GD 释放识别（detached 翻沿
    /// ∧ is_payload_unit → 焦点/RCS 派生）/ 载荷舱面板态 / 任务侧。additive：
    /// serde default false = 普通级（旧 runtime 零回归）。
    #[serde(default)]
    pub is_payload_unit: bool,
    /// 逐 vessel RCS 轴电平（`payload_satbus` R-7，带符号连续比例电平
    /// [−1,+1]；v1.5 比例化，bang-bang ±1 为特例）：真值 = 该轴正负组
    /// `get_group_level` 之差。符号约定表
    /// 冻结于 03 §2.2（+1 点亮正组：rot_x→AttBankRight / rot_y→AttPitchUp /
    /// rot_z→AttYawRight；lin_x→AttRight / lin_y→AttUp / lin_z→AttForward），
    /// 与 Godot puff 镜像经 WB-15 对拍钉死。additive：serde default 0 = 无
    /// RCS / 旧 runtime 未填（无 puff，零回归）。
    #[serde(default)]
    pub rcs_rot_x: f64,
    #[serde(default)]
    pub rcs_rot_y: f64,
    #[serde(default)]
    pub rcs_rot_z: f64,
    #[serde(default)]
    pub rcs_lin_x: f64,
    #[serde(default)]
    pub rcs_lin_y: f64,
    #[serde(default)]
    pub rcs_lin_z: f64,
    /// RCS 独立高压气源余量百分比 [0,100]（2026-12-07 v1.5「每级一罐」，
    /// `Vessel::rcs_gas_percent`）。additive：serde default 0 = 无装载 / 旧
    /// runtime 未填（零回归）。
    #[serde(default)]
    pub rcs_gas_percent: f64,
    /// 本步实际应用的 RCS 推力门控系数 [0,1]（2026-12-07 有效电平口径：
    /// 气柱视觉真值 = 指令电平 `rcs_rot/lin_*` × 此值——指令回显不过推力
    /// 门控，气量 0 时指令非零但物理推力恒零，气柱必须跟随门控口径）。
    /// additive：serde default 0 = 旧 runtime 未填（puff 恒停 = 保守侧）。
    #[serde(default)]
    pub rcs_thrust_scale: f64,
    /// v8 载荷释放位（2026-12-08）：载荷体 = undock keep 侧，`detached` 恒
    /// false（leave 侧才翻）——释放态走**独立字段**，勿混入 detached（其 GD
    /// 语义 = 视觉已拆离主控根，翻沿被分离扫掠消费 → 载荷视觉冻结）。
    /// 消费方：GD 面板归属（is_payload_unit ∧ payload_released → 卫星载荷
    /// 面板）/ N9 释放门禁。additive：serde default false = 旧 runtime 零回归。
    #[serde(default)]
    pub payload_released: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct AttitudeTelem {
    pub pitch: f64,
    pub yaw: f64,
    pub roll: f64,
    pub pitch_target: f64,
    pub yaw_target: f64,
    pub roll_target: f64,
    pub omega: [f64; 3],
    pub throttle: f64,
    pub gimbal_pitch: f64,
    pub gimbal_yaw: f64,
}

fn explosion_to_proto(e: &ExplosionEventTelem) -> crate::ExplosionEvent {
    crate::ExplosionEvent {
        born_t_ms: e.born_t_ms,
        vessel: e.vessel,
        pos_x: e.pos[0],
        pos_y: e.pos[1],
        pos_z: e.pos[2],
    }
}

fn focus_to_proto(f: &FocusTelem) -> crate::FocusTelem {
    crate::FocusTelem {
        is_primary: f.is_primary,
        display_name: f.display_name.clone(),
        vessel_index: f.vessel_index,
        pos_x: f.pos[0],
        pos_y: f.pos[1],
        pos_z: f.pos[2],
        vel_x: f.vel[0],
        vel_y: f.vel[1],
        vel_z: f.vel[2],
        altitude: f.altitude,
        speed: f.speed,
        speed_inertial: f.speed_inertial,
        v_vert: f.v_vert,
        v_horiz: f.v_horiz,
        mass: f.mass,
        fuel: f.fuel,
        fuel_pct: f.fuel_pct,
        thrust: f.thrust,
        twr: f.twr,
        pitch: f.pitch,
        yaw: f.yaw,
        roll: f.roll,
        tip: f.tip,
        accel: f.accel,
        env: Some(crate::EnvTelem {
            a_grav: f.env.a_grav,
            g_multiple: f.env.g_multiple,
            mach: f.env.mach,
            density: f.env.density,
            dynamic_pressure: f.env.dynamic_pressure,
            pressure: f.env.pressure,
            thrust_atm_scale: f.env.thrust_atm_scale,
            isp_eff: f.env.isp_eff,
            drag_force: f.env.drag_force,
            cd_eff: f.env.cd_eff,
            temperature: f.env.temperature,
            sound_speed: f.env.sound_speed,
            load_factor: f.env.load_factor,
        }),
        omega_x: f.omega[0],
        omega_y: f.omega[1],
        omega_z: f.omega[2],
        gimbal_pitch: f.gimbal_pitch,
        gimbal_yaw: f.gimbal_yaw,
        gimbal_max: f.gimbal_max,
        throttle: f.throttle,
        thrust_dir: f.thrust_dir.to_vec(),
        rot: f.rot.to_vec(),
        skin_temp_k: f.skin_temp_k,
    }
}

/// 行主序打包 `Matrix3` 九元。
pub fn flatten_mat3(m: &[f64; 9]) -> Vec<f64> {
    m.to_vec()
}

pub fn mat3_from_orbitx(
    m11: f64,
    m12: f64,
    m13: f64,
    m21: f64,
    m22: f64,
    m23: f64,
    m31: f64,
    m32: f64,
    m33: f64,
) -> [f64; 9] {
    [m11, m12, m13, m21, m22, m23, m31, m32, m33]
}

impl Slice {
    pub fn to_proto(&self) -> crate::Slice {
        crate::Slice {
            sim_t: self.sim_t,
            step_index: self.step_index,
            paused: self.paused,
            warp: self.warp,
            rocket_name: self.rocket_name.clone(),
            active_name: self.active_name.clone(),
            launched: self.launched,
            crash_msg: self.crash_msg.clone(),
            landed_msg: self.landed_msg.clone(),
            launch_failed_msg: self.launch_failed_msg.clone(),
            pitch_target: self.pitch_target,
            yaw_target: self.yaw_target,
            roll_target: self.roll_target,
            throttle_cmd: self.throttle_cmd,
            gravity_turn: self.gravity_turn,
            stepping: self.stepping,
            rcs_enabled: self.rcs_enabled,
            has_rcs: self.has_rcs,
            has_attitude_target: self.has_attitude_target,
            focus: Some(focus_to_proto(&self.focus)),
            detached: self.detached.iter().map(focus_to_proto).collect(),
            launchpad: Some(crate::LaunchpadTelem {
                lat_deg: self.launchpad.lat_deg,
                lng_deg: self.launchpad.lng_deg,
                alt_m: self.launchpad.alt_m,
                launched: self.launchpad.launched,
            }),
            orbit: Some(crate::OrbitTelem {
                escaping: self.orbit.escaping,
                suborbital: self.orbit.suborbital,
                ap_alt: self.orbit.ap_alt,
                pe_alt: self.orbit.pe_alt,
                period_s: self.orbit.period_s,
                energy_mj_kg: self.orbit.energy_mj_kg,
                hud_mode: self.orbit.hud_mode,
                arg_latitude_deg: self.orbit.arg_latitude_deg,
            }),
            stages: self
                .stages
                .iter()
                .map(|s| crate::StageTelem {
                    name: s.name.clone(),
                    fuel_pct: s.fuel_pct,
                    active: s.active,
                    detached: s.detached,
                    crashed: s.crashed,
                    firing: s.firing,
                    empty_fuel: s.empty_fuel,
                    strap_on: s.strap_on,
                    fuel: s.fuel,
                    throttle: s.throttle,
                    vessel_index: s.vessel_index,
                    is_payload_unit: s.is_payload_unit,
                    rcs_rot_x: s.rcs_rot_x,
                    rcs_rot_y: s.rcs_rot_y,
                    rcs_rot_z: s.rcs_rot_z,
                    rcs_lin_x: s.rcs_lin_x,
                    rcs_lin_y: s.rcs_lin_y,
                    rcs_lin_z: s.rcs_lin_z,
                    rcs_gas_percent: s.rcs_gas_percent,
                    rcs_thrust_scale: s.rcs_thrust_scale,
                    payload_released: s.payload_released,
                })
                .collect(),
            attitude: Some(crate::AttitudeTelem {
                pitch: self.attitude.pitch,
                yaw: self.attitude.yaw,
                roll: self.attitude.roll,
                pitch_target: self.attitude.pitch_target,
                yaw_target: self.attitude.yaw_target,
                roll_target: self.attitude.roll_target,
                omega_x: self.attitude.omega[0],
                omega_y: self.attitude.omega[1],
                omega_z: self.attitude.omega[2],
                throttle: self.attitude.throttle,
                gimbal_pitch: self.attitude.gimbal_pitch,
                gimbal_yaw: self.attitude.gimbal_yaw,
            }),
            sun_direction_x: self.sun_direction[0],
            sun_direction_y: self.sun_direction[1],
            sun_direction_z: self.sun_direction[2],
            earth_position_rel_focus_x: self.earth_position_rel_focus[0],
            earth_position_rel_focus_y: self.earth_position_rel_focus[1],
            earth_position_rel_focus_z: self.earth_position_rel_focus[2],
            earth_obliquity_deg: self.earth_obliquity_deg,
            earth_lan_deg: self.earth_lan_deg,
            earth_rotation_deg: self.earth_rotation_deg,
            starfield_qx: self.starfield_alignment[0],
            starfield_qy: self.starfield_alignment[1],
            starfield_qz: self.starfield_alignment[2],
            starfield_qw: self.starfield_alignment[3],
            planet_rot: self.planet_rot.to_vec(),
            separated_vessels: self.separated_vessels.clone(),
            separated_events: self
                .separated_events
                .iter()
                .map(|e| crate::SeparationEvent {
                    born_t_ms: e.born_t_ms,
                    vessels: e.vessels.clone(),
                })
                .collect(),
            nose_target: self.nose_target.clone(),
            explosion_events: self.explosion_events.iter().map(explosion_to_proto).collect(),
            stage_activated_events: self
                .stage_activated_events
                .iter()
                .map(|e| crate::StageActivated {
                    born_t_ms: e.born_t_ms,
                    stage: e.stage.clone(),
                })
                .collect(),
            solar_events: self
                .solar_events
                .iter()
                .map(|e| crate::SolarEvent {
                    born_t_ms: e.born_t_ms,
                    stage: e.stage.clone(),
                    deploy: e.deploy,
                })
                .collect(),
        }
    }
}
