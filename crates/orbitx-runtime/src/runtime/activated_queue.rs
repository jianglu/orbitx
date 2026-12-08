//! 级段激活事件 TTL 队列（payload_satbus R-6）：图编排主节点首次迁移
//! `Active` 产生的 `StageActivated` 事件不再「取走即随当步切片一次性下发」，
//! 而是入队后每片切片携带全量快照，直至出队窗口超时——**镜像
//! [`super::separation_queue`] 的 born_step/TTL/prune 模式**（P45 同款根因：
//! P3.14 倍速 burst × 三层 keep-latest 单槽可覆盖丢片；TTL 重发 + 消费端按
//! `(born_t_ms, stage)` 去重，无握手无 ack）。
//!
//! 判据锚**物理步进时间戳**（步号差）：暂停期步不走表窗口不推进，事件不
//! 蒸发；warp 只影响窗口折算的墙钟时长。

use orbitx_protocol::mem::StageActivatedTelem;

use super::clock::Clock;
use super::separation_queue::born_t_ms_of;

/// 单次激活事件：激活级名 + 产生物理步。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActivatedEvent {
    /// 事件产生物理步步号（`Clock::step_index` 口径；图编排上报值）。
    pub born_step: u64,
    /// 激活的级名（Main 节点 stage 机制名，S 序号全链不变）。
    pub stage: String,
}

/// 队列容量上限：激活事件产生率极低（主节点数个量级、once 幂等），cap 满
/// 说明消费端长期失联——丢最旧（与 separations 的并集合并不同：激活事件
/// 无「合并」语义，保最旧会撑爆窗口且消费端按 (born_t_ms, stage) 去重无
/// 合并收益；64 = 数倍于现实图主节点数，防御性界）。
const QUEUE_CAP: usize = 64;

#[derive(Debug, Default)]
pub struct ActivatedQueue {
    events: Vec<ActivatedEvent>,
}

impl ActivatedQueue {
    pub fn new() -> Self {
        Self { events: Vec::new() }
    }

    /// 新产生事件入队：`(stage, born_step)` 批量（图编排 `take_activated_events`
    /// 的返回形态）。同 `(born_step, stage)` 去重（重复激活事件不重复入队，
    /// 消费端去重语义的源头减量）；cap 满丢最旧。
    pub fn enqueue(&mut self, events: Vec<(String, u64)>) {
        for (stage, born_step) in events {
            if stage.is_empty() {
                continue;
            }
            let ev = ActivatedEvent { born_step, stage };
            if self.events.contains(&ev) {
                continue;
            }
            if self.events.len() >= QUEUE_CAP {
                self.events.remove(0);
            }
            self.events.push(ev);
        }
    }

    /// 出队：`current_step - born_step` 达窗口（`dequeue_window_steps`，与
    /// separations 同参）即移除。步进时间戳差判据——暂停期窗口不推进。
    pub fn prune(&mut self, current_step: u64, warp: f64) {
        let window = super::separation_queue::dequeue_window_steps(warp);
        self.events
            .retain(|e| current_step.saturating_sub(e.born_step) < window);
    }

    /// 切片快照（协议遥测）：born_step → born_t_ms 由 [`Clock`] 权威派生
    /// （与 separations 同一 `born_t_ms_of`，单一实现）。
    pub fn telem(&self, clock: &Clock) -> Vec<StageActivatedTelem> {
        self.events
            .iter()
            .map(|e| StageActivatedTelem {
                born_t_ms: born_t_ms_of(e.born_step, clock),
                stage: e.stage.clone(),
            })
            .collect()
    }

    /// 队列快照（诊断 / 单测用）。
    pub fn snapshot(&self) -> &[ActivatedEvent] {
        &self.events
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::clock::Clock;

    #[test]
    fn enqueue_dedups_same_step_stage() {
        let mut q = ActivatedQueue::new();
        q.enqueue(vec![("S2".into(), 5), ("S2".into(), 5)]);
        assert_eq!(q.snapshot().len(), 1, "同 (born_step, stage) 去重");
        q.enqueue(vec![("S2".into(), 6)]);
        assert_eq!(q.snapshot().len(), 2, "不同步号保留");
    }

    #[test]
    fn telem_born_t_ms_derived_from_born_step() {
        let mut clock = Clock::new(20);
        for _ in 0..10 {
            clock.advance_fixed_step();
        }
        let mut q = ActivatedQueue::new();
        q.enqueue(vec![("S2".into(), 8)]);
        let tel = q.telem(&clock);
        assert_eq!(tel.len(), 1);
        assert_eq!(tel[0].stage, "S2");
        assert_eq!(tel[0].born_t_ms, 8 * 20, "born_t_ms = born_step × sim_dt");
    }

    #[test]
    fn prune_window_evicts_old_events() {
        let mut q = ActivatedQueue::new();
        q.enqueue(vec![("S1".into(), 0)]);
        q.prune(2, 1.0);
        assert!(!q.is_empty(), "窗口内保留");
        q.prune(100, 1.0);
        assert!(q.is_empty(), "窗口外移除");
    }

    #[test]
    fn cap_drops_oldest() {
        let mut q = ActivatedQueue::new();
        for k in 0..70u64 {
            q.enqueue(vec![(format!("S{k}"), k)]);
        }
        assert!(q.snapshot().len() <= 64, "防御性容量界");
        assert_eq!(q.snapshot()[0].stage, "S6", "最旧被丢");
    }

    #[test]
    fn empty_stage_ignored() {
        let mut q = ActivatedQueue::new();
        q.enqueue(vec![("".into(), 1)]);
        assert!(q.is_empty(), "空级名不入队");
    }
}
