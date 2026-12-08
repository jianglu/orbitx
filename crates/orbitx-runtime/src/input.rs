//! 飞行输入与会话命令（进程内契约；线上 protobuf 见 orbitx-protocol）。

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum InputCmd {
    SetThrottle {
        level: f64,
    },
    SetAttitudeAxes {
        pitch: f64,
        yaw: f64,
        roll: f64,
    },
    Separate,
    /// 抛罩（`payload_satbus` R-3，03 §2.5 冻结）：装配内全部罩瓣级一次全抛
    /// （按 `is_fairing_shell && !detached` 全局解析；无罩瓣空操作）。Godot
    /// 激活序列补抛 / 手动兜底命令链。**枚举落点归 INS-OC**（03 §3.2 R-3 划界：
    /// OC 只加枚举/proto；session `apply_input` 接线臂归 INS-OR）。
    Jettison,
    /// v8 星箭分离（用户设计「释放载荷」；oneof 9 占号 2026-12-06 永不复用）：
    /// 载荷体（is_payload_unit 全局首个，M3 单载荷语义）undock + 焦点切载荷 +
    /// RCS 随激活。罩门禁：装配内存在未抛罩瓣 → 拒绝（Err FAIRING_STILL_ON，
    /// 执行端把门；GD UI 置灰为第一道）。
    ReleasePayload,
    SetGravityTurn {
        enabled: bool,
    },
    /// 图工作流点火（一次命令）。线性 phases/steps 工作流忽略。
    WorkflowIgnite,
    /// RCS 姿态参与开关（target 模式 R 键）：开时 TargetController tick 内按姿态
    /// 误差驱动 RCS 三轴（roll 仅 RCS 可执行）；关时只 TVC。
    SetRcsEnabled {
        enabled: bool,
    },
    /// 罗盘机头指向（场景手动控制新指令）：方位角 [rad] 0=北顺时针（随星球
    /// 自转每 tick 重投影当地罗盘架）、仰角 [rad]（±90° 极点塌缩就近极竖直）。
    /// roll 仅为目标记录（TVC 无滚转执行机构）。旧 SetAttitudeAxes（tip 角
    /// 语义）保留给 CLI WASDQE / 黑匣子回放 / 旧 workflow 节点。
    SetAttitudeNose {
        azimuth: f64,
        elevation: f64,
        roll: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SessionCmd {
    Pause,
    Resume,
    SetWarp {
        scale: f64,
    },
    Step {
        n: u32,
    },
    Shutdown,
    Reset,
    /// 按参数请求停机收尾（C3b）：DLC 完成判定器判成 / 超时监测触发——
    /// 复用停机收尾分派（固定三开），`reason` 随 `Halted.reason` 回传；
    /// **幂等**：会话已终态（Halted 已发）忽略，防竞态双结算。
    HaltRequest {
        reason: HaltReason,
    },
    /// Godot 视觉档权威：热更新地表工作深度（钳在包 max_level）。
    SetSurfaceWorkingMaxLevel {
        level: u32,
    },
    /// 发射门禁解禁（预发射 hold：首帧输出后不步进，Launch 才开始步进）。
    Launch,
    /// 延迟会话配置（空载启动后客户端下发；仅空载期有效——host 层
    /// pre-configure 循环消费，运行期 RuntimeService 收到即忽略）。
    Configure {
        spec: crate::cli::SessionSpec,
    },
}

/// 停机原因（C3b）：通用枚举零竞赛语义（业务含义由客户端赋予），与线协议
/// `orbitx.v1.HaltReason` 口径一一对应（`UNSPECIFIED` 恒对应 `Unspecified`，
/// 透传零解释）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HaltReason {
    /// 旧 runtime / 未填（客户端兜底解释）。
    Unspecified,
    /// 判定器判成（任务目标达成）。
    Completion,
    /// 仿真时长超限（任务结束回总览）。
    SimTimeExceeded,
    /// 现实钟总时限超限（立即锁定）。
    WallTimeExceeded,
    /// 图内 halt 节点路径（引擎固定回传）。
    WorkflowHalt,
}

impl HaltReason {
    /// 线协议 → 运行时（zenoh 入站映射；未知值 / UNSPECIFIED 恒归
    /// `Unspecified`，透传零解释）。
    pub fn from_proto(r: i32) -> Self {
        use orbitx_protocol::HaltReason as P;
        match P::try_from(r) {
            Ok(P::Completion) => Self::Completion,
            Ok(P::SimTimeExceeded) => Self::SimTimeExceeded,
            Ok(P::WallTimeExceeded) => Self::WallTimeExceeded,
            Ok(P::WorkflowHalt) => Self::WorkflowHalt,
            _ => Self::Unspecified,
        }
    }

    /// 运行时 → 线协议（`Halted.reason` 回传构造）。
    pub fn to_proto(self) -> i32 {
        use orbitx_protocol::HaltReason as P;
        (match self {
            Self::Unspecified => P::Unspecified,
            Self::Completion => P::Completion,
            Self::SimTimeExceeded => P::SimTimeExceeded,
            Self::WallTimeExceeded => P::WallTimeExceeded,
            Self::WorkflowHalt => P::WorkflowHalt,
        }) as i32
    }
}
