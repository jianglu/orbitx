//! 图调度：点火、ACTIVE 子树、条件、延时、驱动。

use std::collections::{HashMap, HashSet};

use orbitx_protocol::mem::Slice;
use orbitx_vessel::{Assembly, RotAxis};

use crate::base::{BaseController, Controller};
use crate::capability::ControlCapability;
use crate::target::{TargetController, TargetMode};
use crate::workflow::graph::{
    stage_ports_from_assembly, ActionDrive, Combine, DriveSpec, GraphIr, MainState, NodeBody,
    PortDomain, WriteMode,
};
use crate::workflow::pred::{eval_term, PredTerm};
use crate::workflow::{HaltAction, SchemaError, TargetModeDesc, WorkFlow};

pub struct GraphWorkFlow {
    ir: GraphIr,
    caps: ControlCapability,
    /// 工厂仍传入。条件改读切片。
    #[allow(dead_code)]
    mu: f64,
    main_state: HashMap<String, MainState>,
    ignite_spent: bool,
    ignite_id: String,
    delay_acc: HashMap<String, f64>,
    delay_fired: HashMap<String, u32>,
    once_spent: HashSet<String>,
    cond_time: HashMap<String, f64>,
    fires: HashMap<String, u32>,
    target: TargetController,
    outs: HashMap<(String, String), Vec<String>>,
    #[allow(dead_code)]
    domain: HashMap<String, PortDomain>,
    index: HashMap<String, usize>,
    /// Halt 首次激活锁存的停机动作（`None` = 未锁存）。
    halt_latch: Option<HaltAction>,
    /// 本拍引导（TargetMode）发令计数——同拍 ≥2 时打 WARN（每拍至多一条，
    /// 2026-11-15 去规则化：多引导不拦校验，仅提示「仅最后一个生效」）。
    target_mode_sets: usize,
    /// 最近一次下发的油门指令（HUD 回显口径）：引导与直驱**共用同一锁存位**，
    /// 按执行序最后写入者胜出（= 真实执行器的写入序）。停机/分离/reset 归零。
    /// 命名避开 trait 方法 `throttle_cmd()`，防读代码时混淆。
    last_throttle: f64,
    /// 本拍 RCS 直驱写轴注册表（`payload_satbus` R-8，KillRot 优先级 3）：
    /// `exec_drive` RCS 分支写入时登记 `(vessel_index, axis)`；tick 起点清空
    /// （=「本拍」语义），宿主每拍经 [`GraphWorkFlow::take_rcs_written`] 取走
    /// 传 KillRot（OC↔OR 冻结接口 #3；冻结顺序：控制 tick → take → killrot）。
    rcs_written: Vec<(usize, RotAxis)>,
    /// 级段激活事件队列（`payload_satbus` R-6，03 §4.5）：`set_active` 首次
    /// 迁移 Active 时记录 `(级名, 激活 step_index)`；宿主每拍经
    /// [`GraphWorkFlow::take_activated_events`] 取走 → TTL 队列 → slice
    /// `stage_activated_events`（镜像 separation_queue 模式，OC↔OR 冻结接口 #3）。
    /// once_spent（Activate 节点）+ set_active 早退双保险保证同一激活不重复发射。
    activated_events: Vec<(String, u64)>,
    /// v8 帆板事件（solar 驱动命中）：(vessel_name, deploy, born_step)
    /// —— hold 型驱动每拍重入，runtime 侧去重消费（Slice 单字段口径）。
    solar_events: Vec<(String, bool, u64)>,
    /// 最近一片切片的 step_index（激活事件时间戳随行；无切片前为 0）。
    last_step_index: u64,
}

impl GraphWorkFlow {
    pub fn try_new(ir: GraphIr, asm: &Assembly, mu: f64) -> Result<Self, SchemaError> {
        let ports = stage_ports_from_assembly(asm);
        crate::workflow::graph::validate(&ir, Some(&ports))?;
        Ok(Self::from_validated(ir, asm, mu))
    }

    fn from_validated(ir: GraphIr, asm: &Assembly, mu: f64) -> Self {
        let caps = ControlCapability::for_primary(asm);
        let mut main_state = HashMap::new();
        let mut ignite_id = String::new();
        let mut index = HashMap::new();
        for (i, n) in ir.nodes.iter().enumerate() {
            index.insert(n.id.clone(), i);
            match &n.body {
                NodeBody::Main { .. } => {
                    main_state.insert(n.id.clone(), MainState::Idle);
                }
                NodeBody::Ignite => ignite_id = n.id.clone(),
                _ => {}
            }
        }
        let mut outs: HashMap<(String, String), Vec<String>> = HashMap::new();
        let mut domain = HashMap::new();
        for e in &ir.edges {
            let port = if e.from_port.is_empty() {
                "out".to_string()
            } else {
                e.from_port.clone()
            };
            outs.entry((e.from.clone(), port.clone()))
                .or_default()
                .push(e.to.clone());
        }
        // 域：从主节点口 DFS（与校验一致，此处已通过校验）。
        let main_ids: Vec<String> = main_state.keys().cloned().collect();
        for mid in main_ids {
            for (pname, dom) in [
                ("flight", PortDomain::Flight),
                ("sep", PortDomain::Sep),
                ("function", PortDomain::Function),
            ] {
                if let Some(children) = outs.get(&(mid.clone(), pname.to_string())) {
                    for c in children.clone() {
                        stamp_domain(&ir, &outs, &mut domain, &c, dom);
                    }
                }
            }
        }
        Self {
            ir,
            caps,
            mu,
            main_state,
            ignite_spent: false,
            ignite_id,
            delay_acc: HashMap::new(),
            delay_fired: HashMap::new(),
            once_spent: HashSet::new(),
            cond_time: HashMap::new(),
            fires: HashMap::new(),
            target: TargetController::new(crate::target::TargetMode::VerticalHold {
                throttle: 0.0,
            }),
            outs,
            domain,
            index,
            halt_latch: None,
            target_mode_sets: 0,
            last_throttle: 0.0,
            rcs_written: Vec::new(),
            activated_events: Vec::new(),
            solar_events: Vec::new(),
            last_step_index: 0,
        }
    }

    pub fn main_state(&self, id: &str) -> Option<MainState> {
        self.main_state.get(id).copied()
    }

    pub fn fires(&self, id: &str) -> u32 {
        self.fires.get(id).copied().unwrap_or(0)
    }

    /// 测试用：本拍引导（TargetMode）发令计数——同拍 ≥2 表示多引导并发，
    /// exec_drive 已在第 2 次时打 WARN（每拍至多一条）。
    pub fn target_mode_sets_last_tick(&self) -> usize {
        self.target_mode_sets
    }

    pub fn ignite_spent(&self) -> bool {
        self.ignite_spent
    }

    /// 测试/遥测用：当前 caps 只读引用（执行中由 Jettison/Separate 命中重建）。
    pub fn caps_ref(&self) -> &ControlCapability {
        &self.caps
    }

    /// 测试用：直接改主节点状态。进入 ACTIVE 时重置子树。
    pub fn force_state(&mut self, id: &str, state: MainState) {
        if state == MainState::Active {
            self.set_active(id);
        } else {
            self.main_state.insert(id.to_string(), state);
        }
    }

    fn node(&self, id: &str) -> &crate::workflow::graph::GraphNode {
        &self.ir.nodes[self.index[id]]
    }

    /// 条件所属主节点的级名。对不上主节点时为空，级燃料条件为假。
    fn owner_stage(&self, owner: &str) -> String {
        let Some(&idx) = self.index.get(owner) else {
            return String::new();
        };
        match &self.ir.nodes[idx].body {
            NodeBody::Main { stage } => stage.clone(),
            _ => String::new(),
        }
    }

    fn set_active(&mut self, id: &str) {
        let prev = self.main_state.get(id).copied();
        if prev == Some(MainState::Active) {
            return;
        }
        self.main_state.insert(id.to_string(), MainState::Active);
        // 级段激活事件（payload_satbus R-6，03 §4.5）：主节点**首次**迁移到
        // Active 的分支记录 `(级名, step_index)`；早退（已 Active）+ Activate
        // 节点 once_spent 双保险保证同一激活不重复发射。空级名不发射（防御，
        // 校验器拒绝空 stage，此臂常规不可达）。born_t_ms 由宿主
        // （orbitx-runtime）在 take 时按其时钟权威派生。
        if let Some(crate::workflow::graph::NodeBody::Main { stage }) =
            self.ir.nodes.get(self.index.get(id).copied().unwrap_or(usize::MAX))
                .map(|n| n.body.clone())
        {
            if !stage.is_empty() {
                self.activated_events.push((stage, self.last_step_index));
            }
        }
        self.reset_subtree(id);
    }

    fn reset_subtree(&mut self, main_id: &str) {
        let mut stack = Vec::new();
        for port in ["flight", "sep", "function"] {
            if let Some(ch) = self.outs.get(&(main_id.to_string(), port.to_string())) {
                stack.extend(ch.clone());
            }
        }
        let mut seen = HashSet::new();
        while let Some(id) = stack.pop() {
            if !seen.insert(id.clone()) {
                continue;
            }
            self.delay_acc.remove(&id);
            self.delay_fired.remove(&id);
            self.once_spent.remove(&id);
            self.cond_time.remove(&id);
            let body = self.node(&id).body.clone();
            match body {
                NodeBody::Condition { .. } => {
                    for p in ["true", "false"] {
                        if let Some(ch) = self.outs.get(&(id.clone(), p.to_string())) {
                            stack.extend(ch.clone());
                        }
                    }
                }
                NodeBody::Delay { .. } => {
                    if let Some(ch) = self.outs.get(&(id.clone(), "out".to_string())) {
                        stack.extend(ch.clone());
                    }
                }
                _ => {}
            }
        }
    }

    fn children(&self, id: &str, port: &str) -> Vec<String> {
        self.outs
            .get(&(id.to_string(), port.to_string()))
            .cloned()
            .unwrap_or_default()
    }

    /// Halt `shutdown_controls` 清零断言（幂等）：循环节流 / RCS / TVC 各组置零 +
    /// 内部 TargetController 重置。`BaseController` 命令写入 vessel 后持续生效、
    /// 无自动衰减，故锁存后每拍重复断言（WORKFLOW.md §5.5）。
    fn apply_shutdown_controls(&mut self, asm: &mut Assembly, dt: f64) {
        let throttle_ids: Vec<String> = self
            .caps
            .throttle_groups
            .iter()
            .map(|g| g.id.clone())
            .collect();
        let rcs_ids: Vec<String> = self.caps.rcs_groups.iter().map(|g| g.id.clone()).collect();
        let tvc_ids: Vec<String> = self.caps.tvc_groups.iter().map(|g| g.id.clone()).collect();
        for id in &throttle_ids {
            let mut base = BaseController::new(asm, &self.caps);
            base.set_group_throttle(id, 0.0);
        }
        for id in &rcs_ids {
            for axis in [RotAxis::Pitch, RotAxis::Yaw, RotAxis::Bank] {
                let mut base = BaseController::new(asm, &self.caps);
                base.set_rcs(id, axis, 0.0);
            }
        }
        for id in &tvc_ids {
            let mut base = BaseController::new(asm, &self.caps);
            base.apply_tvc(id, 0.0, 0.0, dt);
        }
        // 内部 TargetController 重置：不再产生新指令（HUD 面归零）。
        self.target =
            TargetController::new(crate::target::TargetMode::VerticalHold { throttle: 0.0 });
        self.last_throttle = 0.0;
    }

    /// Reset 接线：复位 halt 锁存与全部图调度状态（回到未点火初始态，
    /// 新会话可正常步进；见 RUNTIME.md 停机收尾）。
    pub fn reset_state(&mut self) {
        for st in self.main_state.values_mut() {
            *st = MainState::Idle;
        }
        self.ignite_spent = false;
        self.delay_acc.clear();
        self.delay_fired.clear();
        self.once_spent.clear();
        self.cond_time.clear();
        self.fires.clear();
        self.halt_latch = None;
        self.rcs_written.clear();
        self.activated_events.clear();
        self.target =
            TargetController::new(crate::target::TargetMode::VerticalHold { throttle: 0.0 });
        self.last_throttle = 0.0;
        self.rcs_written.clear();
        self.activated_events.clear();
    }
}

fn stamp_domain(
    ir: &GraphIr,
    outs: &HashMap<(String, String), Vec<String>>,
    domain: &mut HashMap<String, PortDomain>,
    id: &str,
    dom: PortDomain,
) {
    domain.insert(id.to_string(), dom);
    let body = ir.nodes.iter().find(|n| n.id == id).map(|n| n.body.clone());
    match body {
        Some(NodeBody::Condition { .. }) => {
            for p in ["true", "false"] {
                if let Some(ch) = outs.get(&(id.to_string(), p.to_string())) {
                    for c in ch {
                        stamp_domain(ir, outs, domain, c, dom);
                    }
                }
            }
        }
        Some(NodeBody::Delay { .. }) => {
            if let Some(ch) = outs.get(&(id.to_string(), "out".to_string())) {
                for c in ch {
                    stamp_domain(ir, outs, domain, c, dom);
                }
            }
        }
        _ => {}
    }
}

impl WorkFlow for GraphWorkFlow {
    fn ignite(&mut self) {
        if self.ignite_spent {
            return;
        }
        let Some(to) = self.children(&self.ignite_id, "out").into_iter().next() else {
            return;
        };
        self.ignite_spent = true;
        self.set_active(&to);
    }

    fn tick(&mut self, asm: &mut Assembly, slice: &Slice, dt: f64) {
        self.target_mode_sets = 0;
        // 本拍注册表（RCS 直驱写轴）重建；激活事件时间戳随行当前切片步号。
        self.rcs_written.clear();
        self.last_step_index = slice.step_index;
        let active: Vec<String> = self
            .main_state
            .iter()
            .filter(|(_, s)| **s == MainState::Active)
            .map(|(id, _)| id.clone())
            .collect();
        for mid in active {
            for port in ["flight", "sep", "function"] {
                let children = self.children(&mid, port);
                for c in children {
                    self.visit(asm, slice, &c, true, dt, &mid);
                }
            }
        }
        // halt 锁存后每拍持续断言清零（幂等）——统一置于 visit 之后，覆盖
        // 同拍先行的 drive 写入；不依赖 halt 节点是否仍被 visit 到
        // （如挂在一次性 delay 之后）。
        if self.halt_latch.is_some_and(|h| h.shutdown_controls) {
            self.apply_shutdown_controls(asm, dt);
        }
    }

    fn is_done(&self) -> bool {
        false
    }

    fn halt_action(&self) -> Option<HaltAction> {
        self.halt_latch
    }

    fn reset_halt_state(&mut self) {
        self.reset_state();
    }

    fn throttle_cmd(&self) -> f64 {
        self.last_throttle
    }

    /// 图编排：仅当本拍有引导（TargetMode 驱动激活过）才返回目标。纯直驱程序
    /// 从不 set_mode，内部 TargetController 保持启动缺省（VerticalHold 0），
    /// 若直接上报会把 HUD 目标指针钉死在竖直——故以「本拍是否发过引导令」
    /// 判定，无引导 = None（HUD 显「无目标」）。
    fn attitude_targets_opt(&self) -> Option<(f64, f64, f64)> {
        if self.target_mode_sets == 0 {
            return None;
        }
        Some(crate::workflow::attitude_from_target(&self.target))
    }

    fn nose_target(&self) -> Option<[f64; 3]> {
        self.target.nose_cmd()
    }

    /// 本拍 RCS 直驱写轴注册表（OC↔OR **冻结接口 #3**，`payload_satbus` R-8）：
    /// 返回本拍 `exec_drive` RCS 分支登记的全部 `(vessel_index, axis)`，取走即
    /// 清空。宿主在控制 tick 之后、killrot tick 之前调用（冻结顺序 03 §8.2-R7）；
    /// tick 起点亦清空（=「本拍」语义双保险）。
    fn take_rcs_written(&mut self) -> Vec<(usize, RotAxis)> {
        std::mem::take(&mut self.rcs_written)
    }

    /// 级段激活事件队列（OC↔OR **冻结接口 #3**，`payload_satbus` R-6）：返回
    /// `(级名, 激活 step_index)` 全量并取走即清空；宿主每拍调用 → TTL 队列 →
    /// slice `stage_activated_events`（`born_t_ms` 由宿主权威派生，消费端按
    /// `(born_t_ms, stage)` 去重——镜像 separation_queue 语义）。
    fn take_activated_events(&mut self) -> Vec<(String, u64)> {
        std::mem::take(&mut self.activated_events)
    }

    fn take_solar_events(&mut self) -> Vec<(String, bool, u64)> {
        std::mem::take(&mut self.solar_events)
    }

    /// 分离类输入通道（Separate/Jettison，03 §4.2 apply_input 扩通道）后的
    /// caps 重建通知：与图内 Separate/Jettison 驱动分支同语义——caps 重建 +
    /// 回显锁存归零（旧锁存属于已抛掉舱段）。图内驱动分支各自重建，不经此。
    fn after_separation(&mut self, asm: &Assembly) {
        self.caps = ControlCapability::for_primary(asm);
        self.last_throttle = 0.0;
    }
}

impl GraphWorkFlow {
    fn visit(
        &mut self,
        asm: &mut Assembly,
        slice: &Slice,
        id: &str,
        enabled: bool,
        dt: f64,
        owner: &str,
    ) {
        if !enabled {
            return;
        }
        let body = self.node(id).body.clone();
        match body {
            NodeBody::Condition { combine, terms } => {
                let t = self.cond_time.entry(id.to_string()).or_insert(0.0);
                let time_before = *t;
                let stage = self.owner_stage(owner);
                let met = eval_terms(slice, &combine, &terms, time_before, &stage);
                *self.cond_time.get_mut(id).unwrap() += dt;
                let port = if met { "true" } else { "false" };
                let children = self.children(id, port);
                for c in children {
                    self.visit(asm, slice, &c, true, dt, owner);
                }
            }
            NodeBody::Delay { count, interval_s } => {
                let acc = self.delay_acc.entry(id.to_string()).or_insert(0.0);
                *acc += dt;
                let fired = self.delay_fired.get(id).copied().unwrap_or(0);
                let unlimited = count == 0;
                let quota = unlimited || fired < count;
                let due = if interval_s <= 0.0 {
                    true
                } else {
                    *self.delay_acc.get(id).unwrap() >= interval_s
                };
                if quota && due {
                    if !unlimited {
                        *self.delay_fired.entry(id.to_string()).or_insert(0) += 1;
                    }
                    if interval_s > 0.0 {
                        *self.delay_acc.get_mut(id).unwrap() = 0.0;
                    }
                    *self.fires.entry(id.to_string()).or_insert(0) += 1;
                    let children = self.children(id, "out");
                    for c in children {
                        self.visit(asm, slice, &c, true, dt, owner);
                    }
                }
            }
            NodeBody::Drive { spec } => {
                let sep = matches!(spec, DriveSpec::Action(ActionDrive::Separate { .. }));
                let jett = matches!(spec, DriveSpec::Action(ActionDrive::Jettison));
                let rel = matches!(spec, DriveSpec::Action(ActionDrive::ReleasePayload));
                // once 型驱动锁存（Separate 恒锁存；Jettison/ReleasePayload 命中
                // 才锁存——见下方插入点）。锁存后本叶不再执行（幂等）。
                if (sep || jett || rel) && self.once_spent.contains(id) {
                    return;
                }
                let hit = self.exec_drive(asm, id, &spec, dt, owner);
                *self.fires.entry(id.to_string()).or_insert(0) += 1;
                if sep {
                    self.once_spent.insert(id.to_string());
                    self.caps = ControlCapability::for_primary(asm);
                    // 分离后焦点船换了，旧锁存值属于已抛掉的舱段——归零。
                    self.last_throttle = 0.0;
                } else if (jett || rel) && !hit.is_empty() {
                    // 抛罩/释放载荷（payload_satbus R-3 / v8 分体）：照抄 Separate
                    // 的 once_spent 锁存 + caps 重建——但**命中才锁存**（拆走至少
                    // 一级）；未命中（无罩瓣 / 已全抛 / 已释放）每拍零操作重入
                    //（空操作语义冻结，不做无谓锁存）。焦点船不换（keep 侧恒含
                    // active），last_throttle 不归零。
                    self.once_spent.insert(id.to_string());
                    self.caps = ControlCapability::for_primary(asm);
                    if rel {
                        // v8 激活出口（用户设计「释放载荷有激活出口节点」）：
                        // 释放成功后沿出边激活载荷级 main 卡（载荷体的
                        // 太阳能板等驱动器自此生效）。
                        for c in self.children(id, "out") {
                            self.set_active(&c);
                        }
                    }
                }
            }
            NodeBody::Activate { invalidate_current } => {
                if self.once_spent.contains(id) {
                    return;
                }
                let next = self.children(id, "next").into_iter().next();
                self.once_spent.insert(id.to_string());
                *self.fires.entry(id.to_string()).or_insert(0) += 1;
                if let Some(next) = next {
                    self.set_active(&next);
                }
                if invalidate_current {
                    self.main_state
                        .insert(owner.to_string(), MainState::Invalid);
                }
            }
            NodeBody::Halt { .. } => {
                // 角色由合成图出边数判定（WORKFLOW.md §5.5，C5 裁定）：
                // - 出边 = 0（末端）：激活即锁存/刷新三参数为本次停机动作（runtime
                //   经 halt_action() 分派收尾，见 RUNTIME.md）；控制清零由 tick 尾部
                //   每拍断言。C3b：每次激活**刷新**（多 halt 分时锁存）；fires 计该
                //   节点首次激活（幂等：每拍重复到达不重复计数）。
                // - 出边 ≥ 1（仅前缀边界 Halt 合法，校验器保证恰 1）：**边界锚点**，
                //   零停机动作——三开关不锁存即不消费（前缀参数行禁编辑恒缺省 true，
                //   消费即切换即真停机）、不清零、不停步进、不存黑匣子、不发 Halted；
                //   纯图调度：先失效**除出边目标外**全部现役 ACTIVE 主节点（防目标
                //   误杀），再激活出边目标主节点（增量段入口）。一拍口径：tick 以
                //   active 快照遍历，本拍前缀剩余叶执行完，滑行态下一拍起生效。
                let outs = self.children(id, "out");
                if self.once_spent.insert(id.to_string()) {
                    *self.fires.entry(id.to_string()).or_insert(0) += 1;
                }
                if outs.is_empty() {
                    let NodeBody::Halt {
                        shutdown_controls,
                        stop_stepping,
                        save_recorder,
                        ..
                    } = self.node(id).body.clone()
                    else {
                        unreachable!()
                    };
                    self.halt_latch = Some(HaltAction {
                        shutdown_controls,
                        stop_stepping,
                        save_recorder,
                    });
                } else {
                    let targets: HashSet<String> = outs.into_iter().collect();
                    let to_invalidate: Vec<String> = self
                        .main_state
                        .iter()
                        .filter(|(mid, st)| {
                            **st == MainState::Active && !targets.contains(*mid)
                        })
                        .map(|(mid, _)| mid.clone())
                        .collect();
                    for mid in to_invalidate {
                        self.main_state.insert(mid, MainState::Invalid);
                    }
                    for t in targets {
                        self.set_active(&t);
                    }
                }
            }
            NodeBody::Ignite | NodeBody::Main { .. } => {}
        }
    }

    /// 直驱执行。返回值 = 本拍抛罩拆走的 vessel 下标（仅 [`ActionDrive::Jettison`]
    /// 分支非空；其余驱动恒空 `Vec`）——visit 层据「命中」决定 Jettison 的
    /// `once_spent` 锁存与 caps 重建（03 §4.2：命中才锁存，未命中零操作重入）。
    fn exec_drive(
        &mut self,
        asm: &mut Assembly,
        id: &str,
        spec: &DriveSpec,
        dt: f64,
        owner: &str,
    ) -> Vec<usize> {
        match spec {
            DriveSpec::Target(mode) => {
                // 同拍多引导（去规则化后的运行时可观察性）：set_mode 互覆、
                // 遍历序最后者生效，先 visit 叶为死代码——每拍第 2 次发令时
                // 打一条 WARN（后续同拍不再重复），排障线索指向并挂结构。
                self.target_mode_sets += 1;
                if self.target_mode_sets == 2 {
                    tracing::warn!(
                        "飞控口同拍激活了多个引导模式（主节点 {owner}，叶 {id} 起）：仅最后一个生效（图遍历序），请检查是否误并挂引导叶"
                    );
                }
                let m = resolve_target_write(self.target.mode(), mode);
                // HUD 回显口径：引导油门同样计入锁存位（TargetController.tick 内会真写执行器）。
                self.last_throttle = m.throttle();
                self.target.set_mode(m);
                let caps = &self.caps;
                let target = &mut self.target;
                let mut base = BaseController::new(asm, caps);
                target.tick(&mut base, dt);
                Vec::new()
            }
            DriveSpec::Action(ActionDrive::Throttle { group, level, write }) => {
                // write=delta（WORKFLOW.md §5.7）：level 为增量量（validate 放行负值
                // / 越 [0,1]）——基准 = TargetController 当前目标油门（`mode()`
                // 上次激活写入值），± Δ 后钳 [0,1]。写入结果回写 TargetController
                // 模式标量（口径闭环：本次激活写入值 = 下次激活基准，延时循环
                // delay(count=N) 逐次累加）；不经 target.tick（无引导姿态输出，
                // HUD 目标判定 target_mode_sets 不变），回显仍走本分支锁存。
                let lvl = if matches!(write, Some(WriteMode::Delta)) {
                    let v = (self.target.mode().throttle() + level).clamp(0.0, 1.0);
                    self.target.set_mode(self.target.mode().with_throttle(v));
                    v
                } else {
                    // 直驱只写执行器、不碰 target——回显必须在此单独锁存（本 bug 根因）。
                    *level
                };
                let mut base = BaseController::new(asm, &self.caps);
                base.set_group_throttle(group, lvl);
                // 直驱回显（delta / target 两口径同锁存）。
                self.last_throttle = lvl;
                Vec::new()
            }
            DriveSpec::Action(ActionDrive::Tvc { group, pitch, yaw }) => {
                let mut base = BaseController::new(asm, &self.caps);
                base.apply_tvc(group, *pitch, *yaw, dt);
                Vec::new()
            }
            DriveSpec::Action(ActionDrive::Rcs { group, axis, level }) => {
                let ax = match axis.as_str() {
                    "pitch" => RotAxis::Pitch,
                    "yaw" => RotAxis::Yaw,
                    "bank" => RotAxis::Bank,
                    _ => return Vec::new(),
                };
                // 直驱写轴登记（payload_satbus R-8，KillRot 优先级 3）：本拍
                // 注册表（vessel 下标 = caps 组解析），KillRot 同拍跳过该轴。
                if let Some(vi) = self
                    .caps
                    .rcs_groups
                    .iter()
                    .find(|g| g.id == *group)
                    .map(|g| g.vessel_index)
                {
                    self.rcs_written.push((vi, ax));
                }
                let mut base = BaseController::new(asm, &self.caps);
                base.set_rcs(group, ax, *level);
                Vec::new()
            }
            DriveSpec::Action(ActionDrive::Separate { point }) => {
                let mut base = BaseController::new(asm, &self.caps);
                let _ = base.separate(point);
                Vec::new()
            }
            DriveSpec::Action(ActionDrive::Jettison) => {
                // 抛罩（payload_satbus R-3）：目标按 `is_fairing_shell && !detached`
                // 全局解析（separation::jettison_all，OC↔OR 冻结接口）；无罩瓣
                // 空操作（返回空 = visit 层不锁存）。
                crate::separation::jettison_all(asm)
            }
            DriveSpec::Action(ActionDrive::ReleasePayload) => {
                // v8 星箭分离：目标按 `is_payload_unit && !detached && 有连接口`
                // 全局首个解析（M3 单载荷语义，separation::release_payload）；
                // 罩门禁拒绝 = Err（visit 层不锁存重入，WARN 可观察）；undock
                // 前切 active = 焦点自动迁移载荷。返回拆走侧（旧箭体栈）。
                match crate::separation::release_payload(asm) {
                    Ok(released) => released,
                    Err(reason) => {
                        tracing::warn!("release_payload rejected: {reason}");
                        Vec::new()
                    }
                }
            }
            DriveSpec::Action(ActionDrive::SolarDeploy) => {
                // v8 帆板展开：目标 = 全局首个载荷体（is_payload_unit，帆板随载
                // 荷体）；hold 型——事件入队，GD facade 渐进正播。已释放载荷体
                // （detached）也命中（释放后面板仍可操作帆板）。
                self.solar_events
                    .push((payload_vessel_name(asm).to_string(), true, self.last_step_index));
                Vec::new()
            }
            DriveSpec::Action(ActionDrive::SolarRetract) => {
                self.solar_events
                    .push((payload_vessel_name(asm).to_string(), false, self.last_step_index));
                Vec::new()
            }
        }
    }
}

/// v8：全局首个载荷体名（is_payload_unit；帆板随载荷体，M3 同源；缺省 "P1"）。
fn payload_vessel_name(asm: &Assembly) -> &'static str {
    "P1"
}

fn eval_terms(
    slice: &Slice,
    combine: &Combine,
    terms: &[PredTerm],
    time: f64,
    stage: &str,
) -> bool {
    if terms.is_empty() {
        return false;
    }
    let eval = |t: &PredTerm| eval_term(t, slice, time, stage);
    match combine {
        Combine::And => terms.iter().all(eval),
        Combine::Or => terms.iter().any(eval),
    }
}

/// 驱动写入解析（WORKFLOW.md §5.7 增量模式；设计文档 §10）：`write = "delta"`
/// 时以激活时刻 [`TargetController::mode()`]（上次激活写入的目标值）为基准
/// ± Δ——主标量集：nose_to = azimuth + elevation（仰角钳 ±90°；方位角为罗盘
/// 量不钳，增量填 0 表达纯俯仰）、pitch_to = pitch（钳 ±90°）；throttle 字段
/// 与 yaw 恒绝对（不在增量集）。当前模式无对应标量（异型模式）时基准取 0
/// （PitchTo 竖直 = 0 / NoseTo 北向水平 = 0），不跨模式借值。
///
/// `write` 缺省（None）或 `target` = 原样绝对目标值（零回归）。仅 NoseTo /
/// PitchTo 两变体携带 write 字段（serde 层），其余变体恒走绝对路径。
fn resolve_target_write(cur: TargetMode, desc: &TargetModeDesc) -> TargetMode {
    const HALF_PI: f64 = std::f64::consts::FRAC_PI_2;
    match desc {
        TargetModeDesc::NoseTo {
            azimuth,
            elevation,
            throttle,
            write: Some(WriteMode::Delta),
        } => {
            let (az0, el0) = match cur {
                TargetMode::NoseTo {
                    azimuth, elevation, ..
                } => (azimuth, elevation),
                _ => (0.0, 0.0),
            };
            TargetMode::NoseTo {
                azimuth: az0 + azimuth,
                elevation: (el0 + elevation).clamp(-HALF_PI, HALF_PI),
                roll: 0.0,
                throttle: *throttle,
            }
        }
        TargetModeDesc::PitchTo {
            pitch,
            yaw,
            throttle,
            write: Some(WriteMode::Delta),
        } => {
            let pitch0 = match cur {
                TargetMode::PitchTo { pitch, .. } => pitch,
                _ => 0.0,
            };
            TargetMode::PitchTo {
                pitch: (pitch0 + pitch).clamp(-HALF_PI, HALF_PI),
                yaw: *yaw,
                roll: 0.0,
                throttle: *throttle,
            }
        }
        _ => desc.clone().into(),
    }
}
