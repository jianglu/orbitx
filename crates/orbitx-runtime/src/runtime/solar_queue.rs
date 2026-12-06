//! v8 帆板事件 TTL 队列（payload_satbus v8；镜像 activated_queue 的
//! born_step/TTL/prune 模式）：solar 驱动 hold 型每拍重入 → runtime 按步骤
//! 窗口排水快照下发，消费端（GD facade）按最新一条执行（重复展开/收起幂等）。

use orbitx_protocol::mem::SolarEventTelem;

use super::clock::Clock;
use super::separation_queue::{born_t_ms_of, dequeue_window_steps};

/// 单条帆板事件：目标级名 + 动作 + 产生物理步。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolarEvent {
    /// 目标级名（stage 机制名，S/P 序号全链不变——与 StageActivatedTelem.stage 同口径）。
    pub stage: String,
    /// true = 展开（正播）/ false = 收起（倒播）。
    pub deploy: bool,
    /// 事件产生物理步步号。
    pub born_step: u64,
}

/// 队列容量：帆板事件产率低（驱动器级别），64 = 防御性界（与 activated 同）。
const QUEUE_CAP: usize = 64;

#[derive(Debug, Default)]
pub struct SolarQueue {
    events: Vec<SolarEvent>,
}

impl SolarQueue {
    /// 事件入队：**同级后写胜出**——同 stage 只留最新一条（展开/收起互斥，
    /// 同拍并发表决 = IR 子节点序最后写；hold 型每拍重入的源头减量）；
    /// cap 满丢最旧。
    pub fn enqueue(&mut self, events: Vec<(String, bool, u64)>) {
        for (stage, deploy, born_step) in events {
            self.events.retain(|e| e.stage != stage);
            if self.events.len() >= QUEUE_CAP {
                self.events.remove(0);
            }
            self.events.push(SolarEvent {
                stage,
                deploy,
                born_step,
            });
        }
    }

    /// 出队：窗口超时移除（同 activated / separation）。
    pub fn prune(&mut self, current_step: u64, warp: f64) {
        let window = dequeue_window_steps(warp);
        self.events
            .retain(|e| current_step.saturating_sub(e.born_step) < window);
    }

    /// 切片快照：born_step → born_t_ms 由 Clock 权威派生（单一实现）。
    pub fn telem(&self, clock: &Clock) -> Vec<SolarEventTelem> {
        self.events
            .iter()
            .map(|e| SolarEventTelem {
                born_t_ms: born_t_ms_of(e.born_step, clock),
                stage: e.stage.clone(),
                deploy: e.deploy,
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enqueue_same_stage_last_wins_and_prune() {
        let mut q = SolarQueue::default();
        // 同拍并发 deploy+retract：后写（retract）胜出。
        q.enqueue(vec![("P1".into(), true, 10), ("P1".into(), false, 10)]);
        assert_eq!(q.events.len(), 1);
        assert!(!q.events[0].deploy, "同级后写胜出（retract）");

        // 新拍覆盖旧拍（hold 型重入）。
        q.enqueue(vec![("P1".into(), true, 11)]);
        assert_eq!(q.events.len(), 1);
        assert!(q.events[0].deploy);
        assert_eq!(q.events[0].born_step, 11);

        // prune 窗口超时移除（warp 1x 窗口内不出队）。
        q.prune(12, 1.0);
        assert_eq!(q.events.len(), 1, "窗口内保留");
    }

    #[test]
    fn telem_maps_fields() {
        let mut q = SolarQueue::default();
        q.enqueue(vec![("P1".into(), true, 3)]);
        let clock = Clock::new(20);
        let t = q.telem(&clock);
        assert_eq!(t.len(), 1);
        assert_eq!(t[0].stage, "P1");
        assert!(t[0].deploy);
    }
}
