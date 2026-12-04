//! RCS 喷口 dump（WB-15 对拍权威源，`payload_satbus` R-7.5）。
//!
//! 需求 §4.6：orbitx 侧在 [`orbitx_vessel::rcs::add_default_rcs`] 后导出 12 条
//! `{index, group, pos[3], dir[3], thrust}` JSON（体体系）；Godot 侧（INS-GF）
//! 按镜像公式导出同构 JSON，两端逐条比对（位置/方向 ±1e-9、推力比例一致）。
//!
//! **唯一源头 = `add_default_rcs` 布局本身**：本模块不重复布局公式，直接读
//! vessel 的 `thruster_groups`（组注册序 = §4.6 表 1–12 序）与 `thrusters`，
//! 杜绝第二份公式漂移（风险 R5 的结构化缓解）。
//!
//! 组 id 与 caps 命名一致（`capability::group_type_name`：`pitch_up` /
//! `pitch_down` / `yaw_left` / `yaw_right` / `bank_left` / `bank_right` /
//! `right` / `left` / `up` / `down` / `forward` / `back`）。

use orbitx_math::Vec3;
use orbitx_vessel::rcs::ThrusterGroupType;
use orbitx_vessel::Vessel;

/// 单喷口 dump 条目（§4.6 冻结形态）。
#[derive(Debug, Clone, PartialEq)]
pub struct RcsThrusterDumpEntry {
    /// §4.6 表序号（1–12；组注册序）。
    pub index: u32,
    /// 组 id（caps 命名，snake_case）。
    pub group: &'static str,
    /// 体体系位置 [m]。
    pub pos: [f64; 3],
    /// 体体系推力方向（单位向量）。
    pub dir: [f64; 3],
    /// 单喷口最大推力 [N]（vacuum，pfac = 0）。
    pub thrust: f64,
}

/// 导出 vessel 的 12 喷口 dump 条目（按 `thruster_groups` 注册序；非 RCS 组
/// 跳过——默认布局恰 12 组全为姿态/平移组）。
pub fn dump_entries(v: &Vessel) -> Vec<RcsThrusterDumpEntry> {
    let mut out = Vec::new();
    for g in &v.thruster_groups {
        let Some(name) = group_name(g.group_type) else {
            continue;
        };
        for &ti in &g.thruster_indices {
            let Some(t) = v.thrusters.get(ti) else {
                continue;
            };
            out.push(RcsThrusterDumpEntry {
                index: out.len() as u32 + 1,
                group: name,
                pos: [t.pos.x, t.pos.y, t.pos.z],
                dir: [t.base_dir.x, t.base_dir.y, t.base_dir.z],
                thrust: t.max_thrust,
            });
        }
    }
    out
}

/// 序列化为 JSON 数组文本（确定性：固定键序 + Rust f64 shortest-roundtrip
/// 格化，解析回读无损，满足 ±1e-9 比对）。
pub fn dump_json(v: &Vessel) -> String {
    let entries = dump_entries(v);
    let items: Vec<String> = entries
        .iter()
        .map(|e| {
            format!(
                "{{\"index\":{},\"group\":\"{}\",\"pos\":[{},{},{}],\"dir\":[{},{},{}],\"thrust\":{}}}",
                e.index,
                e.group,
                JsonNum(e.pos[0]),
                JsonNum(e.pos[1]),
                JsonNum(e.pos[2]),
                JsonNum(e.dir[0]),
                JsonNum(e.dir[1]),
                JsonNum(e.dir[2]),
                JsonNum(e.thrust),
            )
        })
        .collect();
    format!("[{}]", items.join(","))
}

/// JSON 数值字面量包装（shortest roundtrip；`{:?}` 对 f64 输出可无损解析的
/// 十进制表示，含 `.0` 尾巴，合法 JSON number）。
struct JsonNum(f64);

impl std::fmt::Display for JsonNum {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.0.is_finite() {
            write!(f, "{:?}", self.0)
        } else {
            // JSON 不支持 inf/nan；dump 语义下不应出现，防御性输出 0。
            write!(f, "0")
        }
    }
}

fn group_name(g: ThrusterGroupType) -> Option<&'static str> {
    use ThrusterGroupType::*;
    Some(match g {
        Main | Retro | Hover => return None,
        AttPitchUp => "pitch_up",
        AttPitchDown => "pitch_down",
        AttYawLeft => "yaw_left",
        AttYawRight => "yaw_right",
        AttBankLeft => "bank_left",
        AttBankRight => "bank_right",
        AttRight => "right",
        AttLeft => "left",
        AttUp => "up",
        AttDown => "down",
        AttForward => "forward",
        AttBack => "back",
    })
}

/// §4.6 表期望布局（镜像公式断言源：组 id/位置/方向/推力逐条对照）。
/// `s` = 特征尺寸（力臂），`rot` = 旋转组单喷口推力（max/2），`lin` = 平移
/// 组单喷口推力（max/6）。组 id 与 [`group_name`] 一致。
///
/// **力方向与 orbitx `add_default_rcs` 修正版一致**（payload-satbus 7a8755d：
/// #2 俯仰下 / #4 偏航右 / #5 滚转左方向翻转，成对反向力偶；喷口位置不变）。
pub fn expected_default_layout(s: f64, rot: f64, lin: f64) -> Vec<(&'static str, Vec3, Vec3, f64)> {
    vec![
        ("pitch_up", Vec3::new(0.0, 0.0, s), Vec3::new(0.0, 1.0, 0.0), rot),
        ("pitch_down", Vec3::new(0.0, 0.0, -s), Vec3::new(0.0, 1.0, 0.0), rot),
        ("yaw_left", Vec3::new(0.0, 0.0, s), Vec3::new(-1.0, 0.0, 0.0), rot),
        ("yaw_right", Vec3::new(0.0, 0.0, -s), Vec3::new(-1.0, 0.0, 0.0), rot),
        ("bank_left", Vec3::new(s, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), rot),
        ("bank_right", Vec3::new(-s, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), rot),
        ("right", Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), lin),
        ("left", Vec3::ZERO, Vec3::new(-1.0, 0.0, 0.0), lin),
        ("up", Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), lin),
        ("down", Vec3::ZERO, Vec3::new(0.0, -1.0, 0.0), lin),
        ("forward", Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), lin),
        ("back", Vec3::ZERO, Vec3::new(0.0, 0.0, -1.0), lin),
    ]
}

#[cfg(test)]
mod tests;
