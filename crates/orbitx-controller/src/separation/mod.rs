//! 分离判据与执行。
//!
//! `should_auto_separate`：侧挂叶空燃料有推则触发。`perform_separate`：按 separation point id
//! 命令，侧挂叶优先 `Assembly::undock`，否则同轴 `separate_stage`；分离不改变引擎/姿态状态
//! ——分离前什么样分离后什么样（忠实性，2026-10-27 用户拍板：leave 体 level/gimbal 冻结于
//! 分离时刻，燃料按 `step_rigid_cluster` 继续消耗至燃空自然停车）；透传 `undock` 返回的
//! 分离出 vessel 下标（Runtime/WorkFlow 据此重建 caps + 派生子控制器）。

use crate::capability::{ControlCapability, SeparationKind};
use orbitx_math::{mul, Vec3};
use orbitx_vessel::{Assembly, ThrustReadout};

/// 是否应自动分离（上层判据）：侧挂叶空燃料有推，或 active 空燃料有推且多级。
pub fn should_auto_separate(asm: &Assembly) -> bool {
    if asm.stage_count() <= 1 {
        return false;
    }
    // 侧挂叶空燃料有推。
    for (vi, _port) in asm.strap_on_leaf_indices() {
        let v = &asm.vessels[vi];
        let has_thrust = v.thrusters.iter().any(|t| t.max_thrust > 0.0);
        if v.fuel_mass() < 1.0 && has_thrust {
            return true;
        }
    }
    // active 空燃料有推。
    let active = &asm.vessels[asm.active];
    let has_thrust = active.thrusters.iter().any(|t| t.max_thrust > 0.0);
    active.fuel_mass() < 1.0 && has_thrust
}

/// 按 separation point id 执行分离，返回分离出 vessel 下标。
///
/// `point_id` 命中 `caps.separation_points`：`StrapOnLeaf` → `undock`；`CoaxialStage` →
/// `separate_stage`（返回 `[active]`）。未命中返回空。
pub fn perform_separate(
    asm: &mut Assembly,
    caps: &ControlCapability,
    point_id: &str,
) -> Vec<usize> {
    let Some(point) = caps.separation_points.iter().find(|s| s.id == point_id) else {
        return Vec::new();
    };
    match point.kind {
        SeparationKind::StrapOnLeaf { vessel, port } => {
            let id = asm.vessels[vessel].id;
            let sep = asm.vessels[vessel].separation_impulse;
            // 忠实分离：引擎/姿态状态不动（level/gimbal 冻结于分离时刻，
            // 燃料继续消耗；见模块注释）。
            asm.undock(id, port, sep)
        }
        SeparationKind::CoaxialStage => {
            let active = asm.separate_stage();
            vec![active]
        }
    }
}

/// 抛罩：装配内全部罩瓣级一次全抛（`payload_satbus` R-3，OC↔OR 冻结接口 #3）。
///
/// **目标解析（冻结）**：按 `is_fairing_shell && !detached` **全局**标记解析（非按
/// 挂载级局部解析）——挂任意级段触发皆全抛。逐瓣经其唯一 dock 口
/// `Assembly::undock`（罩瓣 dock_degree == 1 由投影构造保证，R-4.2），分离速度读
/// 该瓣 `separation_impulse`；分离物理（质量比 + ω×r 牵连 + 翻滚扰动 +
/// `pending_separations` 事件）全部复用现成 `undock` 链。
///
/// 无罩瓣 → 返回空 Vec（零操作零错误）；重复触发 → 已 detached 不再命中
/// （天然幂等）；图驱动层另有 `once_spent` 锁存（graph/runtime）。拆走下标
/// 逐瓣累积返回（空 = 空操作）。
pub fn jettison_all(asm: &mut Assembly) -> Vec<usize> {
    // 先收集目标（不可变扫描），再逐瓣 undock（可变）——避免借用冲突。
    // 口 = 该瓣唯一已连接 dock（度=1 构造保证；防御性跳过多口/零口异常瓣）。
    let targets: Vec<(u64, usize, f64)> = asm
        .vessels
        .iter()
        .filter(|v| v.is_fairing_shell && !v.detached)
        .filter_map(|v| {
            let connected: Vec<usize> = v
                .docks
                .iter()
                .enumerate()
                .filter(|(_, d)| d.connected_to.is_some())
                .map(|(pi, _)| pi)
                .collect();
            // 冻结语义：经「唯一 dock 口」undock；异常形态（多连接口）取首个
            // 已连接口并 WARN——罩瓣投影构造下不发生。
            if connected.len() > 1 {
                tracing::warn!(
                    "罩瓣 vessel `{}`（id={}）存在 {} 个已连接 dock，非度=1 构造；取首口抛离",
                    v.name,
                    v.id,
                    connected.len()
                );
            }
            connected
                .first()
                .map(|&port| (v.id, port, v.separation_impulse))
        })
        .collect();

    let mut jettisoned = Vec::new();
    // 第一遍：全部 undock（vsep = 0 仅拆拓扑、不赋速度）——速度由第二遍对称
    // 指派统一给：两瓣镜像外向动量互消、箭体零反冲，动量守恒精确（顺序
    // undock 的反冲不对称问题根治）。
    for (id, port, _) in &targets {
        jettisoned.extend(asm.undock(*id, *port, 0.0));
    }
    // 第二遍：对称速度指派（2026-12-08 用户裁定「爆炸释放 = 对称的力」）。
    // outward = 该瓣 dock dir 反向（世界系， dock dir 指向对接方 = 向内）；
    // 每瓣 +outward·v_des（纯径向、零旋转、姿态保持）；两瓣镜像动量互消 →
    // 箭体零反冲；不等质量时按净动量给箭体反冲（物理守恒）。
    let mut shell_momentum = Vec3::ZERO;
    for (id, port, v_des) in &targets {
        let Some(vi) = asm.vessels.iter().position(|v| v.id == *id) else {
            continue;
        };
        let d = asm.vessels[vi].docks[*port].dir;
        let outward = mul(asm.vessels[vi].state.r, Vec3::new(-d.x, -d.y, -d.z));
        let m = asm.vessels[vi].mass();
        asm.vessels[vi].state.vel = asm.vessels[vi].state.vel + outward * (*v_des);
        shell_momentum = shell_momentum + outward * (m * (*v_des));
    }
    // 箭体反冲 = −罩瓣净动量/箭体总质量（对称对 → 0；不等质量 → 物理守恒）。
    let m_stack = {
        let m_all: f64 = asm.vessels.iter().filter(|v| !v.detached).map(|v| v.mass()).sum();
        (m_all - {
            let mut mm = 0.0;
            for (id, _, _) in &targets {
                if let Some(v) = asm.vessels.iter().find(|v| v.id == *id) {
                    mm += v.mass();
                }
            }
            mm
        })
        .max(1e-3)
    };
    let recoil = shell_momentum * (-1.0 / m_stack.max(1e-3));
    for v in &mut asm.vessels {
        if !v.detached {
            v.state.vel = v.state.vel + recoil;
        }
    }
    jettisoned
}

/// v8 星箭分离（用户设计 2026-12-06「释放载荷」能力执行原语）：
/// 载荷体（is_payload_unit && !detached 全局首个，M3 单载荷语义）与宿主舱段级
/// undock 拆分，**焦点自动迁移载荷**——undock 前切 `asm.active`（separate_stage
/// 同款技巧：keep 侧 = 含 active 分量），释放后 Slice focus 跟载荷、旧栈
/// detached 漂离。分离速度读载荷级 `separation_impulse`（质量比分配在 undock
/// 内，载荷得到 ≈v_design 1.5 m/s）。
///
/// **罩门禁**：装配内存在未抛罩瓣（is_fairing_shell && !detached）→ 拒绝
/// （Err("FAIRING_STILL_ON")）——用户设计「没有释放整流罩时无法操作释放载荷」
/// 的执行端把门（UI 置灰为第一道）。无已挂载荷 → Ok(空)（幂等，N9）。
///
/// 返回 = 拆走侧（旧箭体栈）vessel 下标列表（undock 语义；空 = 空操作）。
pub fn release_payload(asm: &mut Assembly) -> Result<Vec<usize>, &'static str> {
    // 门禁：罩未抛禁释放载荷
    if asm
        .vessels
        .iter()
        .any(|v| v.is_fairing_shell && !v.detached)
    {
        return Err("FAIRING_STILL_ON");
    }
    // M3：单载荷语义——装配序首个未释放且仍在挂接状态的载荷体
    //（已释放载荷体不再有连接口，双重幂等：N9）
    let Some(idx) = asm.vessels.iter().position(|v| {
        v.is_payload_unit
            && !v.detached
            && v.docks.iter().any(|d| d.connected_to.is_some())
    }) else {
        return Ok(Vec::new()); // 幂等：无已挂载荷 = 空操作
    };
    let (port, host_dock) = {
        let v = &asm.vessels[idx];
        let port = v
            .docks
            .iter()
            .position(|d| d.connected_to.is_some())
            .ok_or("PAYLOAD_NOT_DOCKED")?;
        let host_dock = v.docks[port].connected_to.ok_or("PAYLOAD_NOT_DOCKED")?;
        (port, host_dock)
    };
    // **从宿主侧 undock**（2026-12-08 真机实证修复「S1 上飞穿载荷」）：
    // undock 分离方向恒取 `−idx.docks[port].dir`，隐含约定「leave = idx 侧」
    // ——以载荷为 idx 时 active=载荷使 keep=载荷侧、leave=宿主栈违约，宿主栈
    // 拿 +dir（朝载荷）上飞穿载荷、载荷反被推向旧栈（相对合拢 vsep）。宿主
    // 口 dir 指向载荷（外侧），leave=宿主栈沿 −dir 下离、载荷反冲远离，方向
    // 归正。keep/leave 两侧集合与质量分配角色不变（leave=宿主栈），返回值仍
    // = 拆走侧旧栈下标列表。
    let (host_id, host_port) = host_dock;
    // **动态反解 vsep（2026-12-08）**：声明值语义 = **载荷体目标离开速度
    // v_des**（校准口径 1.5 m/s，惯例带 1–2）。宿主侧 undock 后载荷在 keep
    // 侧：载荷实际离开速度 = keep 反冲 v_struct = vsep×m_leave/m_tot
    // （m_leave = 宿主栈，随构型变化）——旧静态 vsep 的反解假设 keep=BayBase
    // alone（verify :823-828 旧口径），宿主栈连体时把载荷全值打飞（真机
    // 「释放推力太强」，27.86 m/s ≈ 惯例带 14 倍）。按拆分时实际质量比反算
    // `vsep = v_des×m_tot/m_leave`，载荷离开速度恒 = v_des，与构型无关。
    // 声明值已由 verify_part_calibration 改写为目标速度直等（:826-828 新口径）。
    let v_des = asm.vessels[idx].separation_impulse;
    let payload_id = asm.vessels[idx].id;
    let m_leave = asm.component_mass_excluding(host_id, payload_id);
    let m_tot = asm.total_mass();
    let sep = if m_leave > 1e-6 {
        v_des * m_tot / m_leave
    } else {
        v_des
    };
    // 焦点迁移（undock 前切 active；undock keep 侧 = 含 active 分量 → 载荷）
    asm.active = idx;
    Ok(asm.undock(host_id, host_port, sep))
}

#[cfg(test)]
mod tests;
