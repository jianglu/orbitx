//! 分离判据与执行。
//!
//! `should_auto_separate`：侧挂叶空燃料有推则触发。`perform_separate`：按 separation point id
//! 命令，侧挂叶优先 `Assembly::undock`，否则同轴 `separate_stage`；分离不改变引擎/姿态状态
//! ——分离前什么样分离后什么样（忠实性，2026-10-27 用户拍板：leave 体 level/gimbal 冻结于
//! 分离时刻，燃料按 `step_rigid_cluster` 继续消耗至燃空自然停车）；透传 `undock` 返回的
//! 分离出 vessel 下标（Runtime/WorkFlow 据此重建 caps + 派生子控制器）。

use crate::capability::{ControlCapability, SeparationKind};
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

/// 抛罩全抛（payload_satbus R-3，OC↔OR 冻结接口 #3）：按
/// `is_fairing_shell && !detached` 全局解析目标（非按挂载级局部解析），
/// 逐瓣经其唯一 dock 口 `undock`（读该瓣 `separation_impulse`），返回本轮
/// 拆走下标。无罩瓣 = 空操作零错误；重复触发天然幂等（已 detached 无目标）。
pub fn jettison_all(asm: &mut Assembly) -> Vec<usize> {
    let targets: Vec<(u64, usize)> = asm
        .vessels
        .iter()
        .enumerate()
        .filter(|(_, v)| v.is_fairing_shell && !v.detached)
        .map(|(vi, v)| (v.id, vi))
        .collect();
    if targets.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<usize> = Vec::new();
    for (id, vi) in targets {
        // 前序 undock 可能已连带拆走本瓣（连通分量语义），逐瓣复核 detached。
        if vi >= asm.vessels.len() || asm.vessels[vi].detached {
            continue;
        }
        let Some(port) = asm.vessels[vi]
            .docks
            .iter()
            .position(|d| d.connected_to.is_some())
        else {
            continue;
        };
        let sep = asm.vessels[vi].separation_impulse;
        let split = asm.undock(id, port, sep);
        for s in split {
            if !out.contains(&s) {
                out.push(s);
            }
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

#[cfg(test)]
mod tests;
