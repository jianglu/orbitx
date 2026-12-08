//! RCS（反应控制系统）推进器组。
//!
//! 对应 Orbiter 的 `THGROUP_TYPE`（`OrbiterAPI.h:1666`）和
//! `CreateDefaultAttitudeSet`（`Vessel.cpp:2133`）。
//!
//! 推进器组将多个推进器绑定到一个控制通道，使得 `set_group_level`
//! 可以同时控制组内所有推进器。15 个标准组覆盖主发动机、反推、
//! 悬停、6 轴姿态控制（3 旋转 + 3 平移）。

use crate::thruster::Thruster;
use crate::vessel::Vessel;
use orbitx_math::Vec3;

/// 推进器组类型（对应 Orbiter `THGROUP_TYPE`）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThrusterGroupType {
    /// 主发动机。
    Main,
    /// 反推发动机。
    Retro,
    /// 悬停发动机。
    Hover,
    /// 俯仰向上。
    AttPitchUp,
    /// 俯仰向下。
    AttPitchDown,
    /// 偏航左。
    AttYawLeft,
    /// 偏航右。
    AttYawRight,
    /// 滚转左。
    AttBankLeft,
    /// 滚转右。
    AttBankRight,
    /// 平移右。
    AttRight,
    /// 平移左。
    AttLeft,
    /// 平移上。
    AttUp,
    /// 平移下。
    AttDown,
    /// 平移前。
    AttForward,
    /// 平移后。
    AttBack,
}

/// 推进器组（对应 Orbiter `ThrustGroupSpec`，`Vessel.h:95`）。
#[derive(Clone, Debug)]
pub struct ThrusterGroup {
    /// 组类型。
    pub group_type: ThrusterGroupType,
    /// 组内推进器在 Vessel.thrusters 中的索引。
    pub thruster_indices: Vec<usize>,
    /// 组内所有推进器的最大推力之和 [N]。
    pub max_thrust_sum: f64,
}

impl ThrusterGroup {
    /// 创建新的推进器组。
    pub fn new(
        group_type: ThrusterGroupType,
        thruster_indices: Vec<usize>,
        max_thrust_sum: f64,
    ) -> Self {
        Self {
            group_type,
            thruster_indices,
            max_thrust_sum,
        }
    }
}

/// RCS 喷口 role → 推进器组映射（payload_satbus 契约 v1.4，架构文档 §2.1
/// role 枚举表一一对应，无新枚举）。
pub fn rcs_role_to_group(role: orbitx_config::RcsRole) -> ThrusterGroupType {
    match role {
        orbitx_config::RcsRole::PitchUp => ThrusterGroupType::AttPitchUp,
        orbitx_config::RcsRole::PitchDown => ThrusterGroupType::AttPitchDown,
        orbitx_config::RcsRole::YawLeft => ThrusterGroupType::AttYawLeft,
        orbitx_config::RcsRole::YawRight => ThrusterGroupType::AttYawRight,
        orbitx_config::RcsRole::BankLeft => ThrusterGroupType::AttBankLeft,
        orbitx_config::RcsRole::BankRight => ThrusterGroupType::AttBankRight,
        orbitx_config::RcsRole::LinXPlus => ThrusterGroupType::AttRight,
        orbitx_config::RcsRole::LinXMinus => ThrusterGroupType::AttLeft,
        orbitx_config::RcsRole::LinYPlus => ThrusterGroupType::AttUp,
        orbitx_config::RcsRole::LinYMinus => ThrusterGroupType::AttDown,
        orbitx_config::RcsRole::LinZPlus => ThrusterGroupType::AttForward,
        orbitx_config::RcsRole::LinZMinus => ThrusterGroupType::AttBack,
    }
}

/// 按声明构造 RCS（payload_satbus 契约 v1.4，架构文档 §4.8）：
/// 每项声明 → `Thruster::new(pos, dir, thrust_n, Isp 220 s)` 追加在主推之后，
/// 再按 `role` 映射 `ThrusterGroupType` 分组——**同组多喷口合法**
/// （`thruster_indices` 多成员，`max_thrust_sum` = 组内声明推力 Σ）。
/// `add_default_rcs` 公式注入与 runtime `inject_default_rcs` 派发随 v1.4
/// 「物理 = 外观单一真相源」用户裁决退役；v1.2 力矩方向修复的布局语义由
/// 声明 role 语义承载。 ThrusterGroups 建立后 `caps.rcs_groups` 自动投影
/// （R-7.2 零改动口径）；声明推进器天然吃 vessel 级内罐池（R-8.3 构造成立）。
pub fn add_declared_rcs(vessel: &mut Vessel, nozzles: &[orbitx_config::RcsThrusterConfig]) {
    let base_idx = vessel.thrusters.len();
    // 推进剂锚点（2026-12-07 神舟推进舱精化，用户裁定跟锚点）：神舟 RCS 实为
    // **单组元肼**（astronautica + 灰机wiki 双证：返回舱「无水肼浓度检测」），
    // Isp ≈220 s [推算口径]——恰回原硬编码值。独立供给结构类比成立（独立肼池
    // + 高压气瓶挤压，与主推双组元池物理隔离）；气量由每级 `rcs_gas_kg` 独立
    // 承载（标定 = runs/SZ_PROP_CALIB/，工程定值 50 kg）。
    let rcs_isp = 220.0;
    for nz in nozzles {
        // 坐标系装载边界（2026-12-07 RCS_FRAME_AUDIT 裁定，与 vessel.rs dock 边界
        // 同待遇同形式）：sim.toml 的 rcs_thrusters pos/dir 由导出器按 **Godot 右手
        // 系**（设计根系）写出，orbitx 体架为**左手系**——横向数字直读即镜像
        // （dock 抛罩视觉交叉同根因；此前「role 成对对称掩盖 + 另行审计」欠账在此
        // 收口）。pos/dir 的 z 分量在此翻转（S·v·S 向量形式）= 单一边界装载。
        // 对闭环层零影响：组主导力矩轴镜像不变，力矩符号由
        // `killrot::axis_pos_level_torque_sign` 运行端实测自校准；开环语义
        // （lin_z 平移方向、puff 喷口↔受力点对应、冻结符号表单一约定）由此对齐
        // 设计意图。机器定值：sim-rocket/docs/collab/payload_satbus/runs/
        // RCS_FRAME_AUDIT/audit_result.json（恒等式 cross(S·p,S·F)=−S·cross(p,F)）。
        vessel.thrusters.push(Thruster::new(
            Vec3::new(nz.pos[0], nz.pos[1], -nz.pos[2]),
            Vec3::new(nz.dir[0], nz.dir[1], -nz.dir[2]),
            nz.thrust_n,
            rcs_isp,
        ));
    }
    // 按 role 分组：12 role 各收集组内下标（空 role 跳过不建组）。
    let roles = [
        (
            orbitx_config::RcsRole::PitchUp,
            ThrusterGroupType::AttPitchUp,
        ),
        (
            orbitx_config::RcsRole::PitchDown,
            ThrusterGroupType::AttPitchDown,
        ),
        (orbitx_config::RcsRole::YawLeft, ThrusterGroupType::AttYawLeft),
        (
            orbitx_config::RcsRole::YawRight,
            ThrusterGroupType::AttYawRight,
        ),
        (orbitx_config::RcsRole::BankLeft, ThrusterGroupType::AttBankLeft),
        (
            orbitx_config::RcsRole::BankRight,
            ThrusterGroupType::AttBankRight,
        ),
        (orbitx_config::RcsRole::LinXPlus, ThrusterGroupType::AttRight),
        (orbitx_config::RcsRole::LinXMinus, ThrusterGroupType::AttLeft),
        (orbitx_config::RcsRole::LinYPlus, ThrusterGroupType::AttUp),
        (orbitx_config::RcsRole::LinYMinus, ThrusterGroupType::AttDown),
        (
            orbitx_config::RcsRole::LinZPlus,
            ThrusterGroupType::AttForward,
        ),
        (orbitx_config::RcsRole::LinZMinus, ThrusterGroupType::AttBack),
    ];
    for (role, group_type) in roles {
        let mut indices: Vec<usize> = Vec::new();
        let mut max_thrust_sum = 0.0;
        for (k, nz) in nozzles.iter().enumerate() {
            if nz.role == role {
                indices.push(base_idx + k);
                max_thrust_sum += nz.thrust_n;
            }
        }
        if !indices.is_empty() {
            vessel
                .thruster_groups
                .push(ThrusterGroup::new(group_type, indices, max_thrust_sum));
        }
    }
}

/// 为 Vessel 创建默认的 12 推进器 RCS 布局。
///
/// **已退役（payload_satbus 契约 v1.4，架构文档 §4.8）**：生产链路零调用——
/// 公式注入随「物理 = 外观单一真相源」用户裁决退役，RCS 改走
/// [`add_declared_rcs`] 声明构造。本函数仅存历史锚点与存量测试夹具价值
/// （保留以避免跨分支测试红窗；退役清理随集成期统一进行）。
///
/// 移植自 Orbiter `CreateDefaultAttitudeSet`（`Vessel.cpp:2133`）。
///
/// 在体坐标系中放置 12 个小型推进器，构成 6 旋转 + 6 平移组：
/// - **旋转**（力臂 = ±size，方向垂直于力臂）：
///   - 俯仰上下（2 推进器，在 Z=+/-size 处产生 +/-Y 力）
///   - 偏航左右（2 推进器，在 Z=+/-size 处产生 +/-X 力）
///   - 滚转左右（2 推进器，在 X=+/-size 处产生 +/-Y 力）
/// - **平移**（6 推进器，过质心，产生纯力无力矩）：
///   - 上下左右前后（各 1 推进器，每推力 = max_thrust/6）
///
/// # 参数
/// - `vessel`: 要添加 RCS 的航天器
/// - `size`: 航天器特征尺寸 [m]（力臂长度）
/// - `max_thrust`: RCS 总推力 [N]（旋转组每推进器 = max_thrust/2，平移 = max_thrust/6）
pub fn add_default_rcs(vessel: &mut Vessel, size: f64, max_thrust: f64) {
    let base_idx = vessel.thrusters.len();
    let rot_thrust = max_thrust / 2.0;
    let lin_thrust = max_thrust / 6.0;
    let rcs_isp = 220.0;

    // ── 旋转组（6 推进器；力偶成对反向——2026-12-04 力矩方向修复：
    // 原移植 #2/#4/#5 三台方向取反半边错，六组力矩同号 → 各轴单向执行器）──
    // 俯仰向上：在 z=+size 处产生 +Y 力 → 力矩 −X。
    vessel.thrusters.push(Thruster::new(
        Vec3::new(0.0, 0.0, size),
        Vec3::new(0.0, 1.0, 0.0),
        rot_thrust,
        rcs_isp,
    ));
    // 俯仰向下：在 z=-size 处产生 +Y 力 → 力矩 +X（与俯仰上反向成对）。
    vessel.thrusters.push(Thruster::new(
        Vec3::new(0.0, 0.0, -size),
        Vec3::new(0.0, 1.0, 0.0),
        rot_thrust,
        rcs_isp,
    ));
    // 偏航左：在 z=+size 处产生 -X 力 → 力矩 −Y。
    vessel.thrusters.push(Thruster::new(
        Vec3::new(0.0, 0.0, size),
        Vec3::new(-1.0, 0.0, 0.0),
        rot_thrust,
        rcs_isp,
    ));
    // 偏航右：在 z=-size 处产生 -X 力 → 力矩 +Y（与偏航左反向成对）。
    vessel.thrusters.push(Thruster::new(
        Vec3::new(0.0, 0.0, -size),
        Vec3::new(-1.0, 0.0, 0.0),
        rot_thrust,
        rcs_isp,
    ));
    // 滚转左：在 x=+size 处产生 +Y 力 → 力矩 +Z。
    vessel.thrusters.push(Thruster::new(
        Vec3::new(size, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        rot_thrust,
        rcs_isp,
    ));
    // 滚转右：在 x=-size 处产生 +Y 力 → 力矩 −Z（与滚转左反向成对）。
    vessel.thrusters.push(Thruster::new(
        Vec3::new(-size, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        rot_thrust,
        rcs_isp,
    ));

    // ── 平移组（6 推进器，过质心 → 无力矩）──
    vessel.thrusters.push(Thruster::new(
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        lin_thrust,
        rcs_isp,
    ));
    vessel.thrusters.push(Thruster::new(
        Vec3::ZERO,
        Vec3::new(-1.0, 0.0, 0.0),
        lin_thrust,
        rcs_isp,
    ));
    vessel.thrusters.push(Thruster::new(
        Vec3::ZERO,
        Vec3::new(0.0, 1.0, 0.0),
        lin_thrust,
        rcs_isp,
    ));
    vessel.thrusters.push(Thruster::new(
        Vec3::ZERO,
        Vec3::new(0.0, -1.0, 0.0),
        lin_thrust,
        rcs_isp,
    ));
    vessel.thrusters.push(Thruster::new(
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, 1.0),
        lin_thrust,
        rcs_isp,
    ));
    vessel.thrusters.push(Thruster::new(
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, -1.0),
        lin_thrust,
        rcs_isp,
    ));

    // ── 注册推进器组 ──
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttPitchUp,
        vec![base_idx + 0],
        rot_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttPitchDown,
        vec![base_idx + 1],
        rot_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttYawLeft,
        vec![base_idx + 2],
        rot_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttYawRight,
        vec![base_idx + 3],
        rot_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttBankLeft,
        vec![base_idx + 4],
        rot_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttBankRight,
        vec![base_idx + 5],
        rot_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttRight,
        vec![base_idx + 6],
        lin_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttLeft,
        vec![base_idx + 7],
        lin_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttUp,
        vec![base_idx + 8],
        lin_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttDown,
        vec![base_idx + 9],
        lin_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttForward,
        vec![base_idx + 10],
        lin_thrust,
    ));
    vessel.thruster_groups.push(ThrusterGroup::new(
        ThrusterGroupType::AttBack,
        vec![base_idx + 11],
        lin_thrust,
    ));
}

/// 设置指定推进器组内所有推进器的油门。
///
/// 对应 Orbiter `SetThrusterGroupLevel`（`Vessel.h:920`）。
/// 油门值被限幅到 [0, 1]。
pub fn set_group_level(vessel: &mut Vessel, group_type: ThrusterGroupType, level: f64) {
    let level = level.clamp(0.0, 1.0);
    if let Some(group) = vessel
        .thruster_groups
        .iter()
        .find(|g| g.group_type == group_type)
    {
        for &idx in &group.thruster_indices {
            if let Some(thruster) = vessel.thrusters.get_mut(idx) {
                thruster.level_cmd = level;
                thruster.level = level;
            }
        }
    }
}

/// 获取指定推进器组的当前油门。
///
/// 返回组内第一个推进器的油门值（组内应一致）。
pub fn get_group_level(vessel: &Vessel, group_type: ThrusterGroupType) -> f64 {
    if let Some(group) = vessel
        .thruster_groups
        .iter()
        .find(|g| g.group_type == group_type)
    {
        if let Some(&idx) = group.thruster_indices.first() {
            if let Some(thruster) = vessel.thrusters.get(idx) {
                return thruster.level;
            }
        }
    }
    0.0
}

/// 姿态旋转轴。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotAxis {
    Pitch,
    Yaw,
    Bank,
}

/// 平移轴。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinAxis {
    X,
    Y,
    Z,
}

/// 设置绕指定轴的姿态旋转率（对应 Orbiter `SetAttitudeRotX/Y/Z`）。
///
/// 正 `level` 激活正向组（如 PitchUp），负 `level` 激活反向组（如 PitchDown）。
/// 对立组被设为 0。
pub fn set_attitude_rot(vessel: &mut Vessel, axis: RotAxis, level: f64) {
    let (pos_group, neg_group) = match axis {
        RotAxis::Pitch => (
            ThrusterGroupType::AttPitchUp,
            ThrusterGroupType::AttPitchDown,
        ),
        RotAxis::Yaw => (
            ThrusterGroupType::AttYawRight,
            ThrusterGroupType::AttYawLeft,
        ),
        RotAxis::Bank => (
            ThrusterGroupType::AttBankRight,
            ThrusterGroupType::AttBankLeft,
        ),
    };
    if level >= 0.0 {
        set_group_level(vessel, pos_group, level);
        set_group_level(vessel, neg_group, 0.0);
    } else {
        set_group_level(vessel, pos_group, 0.0);
        set_group_level(vessel, neg_group, -level);
    }
}

/// 设置沿指定轴的平移推力（对应 Orbiter `SetAttitudeLinX/Y/Z`）。
pub fn set_attitude_lin(vessel: &mut Vessel, axis: LinAxis, level: f64) {
    let (pos_group, neg_group) = match axis {
        LinAxis::X => (ThrusterGroupType::AttRight, ThrusterGroupType::AttLeft),
        LinAxis::Y => (ThrusterGroupType::AttUp, ThrusterGroupType::AttDown),
        LinAxis::Z => (ThrusterGroupType::AttForward, ThrusterGroupType::AttBack),
    };
    if level >= 0.0 {
        set_group_level(vessel, pos_group, level);
        set_group_level(vessel, neg_group, 0.0);
    } else {
        set_group_level(vessel, pos_group, 0.0);
        set_group_level(vessel, neg_group, -level);
    }
}

#[cfg(test)]
mod tests;
