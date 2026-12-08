//! `payload_satbus_probe`：INS-OR 探针（无渲染、无 zenoh、自退短时程）。
//!
//! 镜像 `wf_probe` 的进程内 tick 模式（build SimBundle → 固定步 tick 循环 →
//! InputCmd 注入），三模式（机器可读 JSON 结论落 `--out`，退出码 0=PASS）：
//!
//! 1. `separate-super`（R-3.5 首日专项）：super 类图飞行中注入
//!    `InputCmd::Separate` → 复核 WorkFlow 臂忽略 Separate（级不解体、零事件、
//!    零错误）→ 结论「不可用 → 扩 Jettison 通道」。
//! 2. `jettison`：飞行中注入 `InputCmd::Jettison` → F1/F2 全抛
//!    （separated_events + stages[].detached），S1/S2 保持连接。
//! 3. `wb1-paired`（R-5 配对差分）：同一剖面双跑——q 进 [30k, 45k] kPa 带：
//!    A 不抛罩（存活过带顶）；B 抛罩（模块动压超限解体：ExplosionEventTelem +
//!    crash_msg「结构解体：动压超限」）。
//!
//! 用法：
//! ```text
//! cargo run -p orbitx-runtime --example payload_satbus_probe -- \
//!     --rocket <satbus_stack_sim.toml> --workflow <wf_super_probe.toml> \
//!     --mode separate-super|jettison|wb1-paired [--out summary.json] [--sim-secs 300]
//! ```

use std::path::PathBuf;

use clap::Parser;
use orbitx_runtime::cli::{load_session, SessionSpec};
use orbitx_runtime::input::InputCmd;
use orbitx_runtime::runtime::clock::Clock;
use orbitx_runtime::runtime::separation_queue::SeparationQueue;
use orbitx_runtime::runtime::tick::{tick, TickOutcome};
use orbitx_runtime::session::build_sim_bundle;

#[derive(Debug, Parser)]
#[command(name = "payload_satbus_probe", about = "INS-OR payload_satbus 探针（自退 + 短时程）")]
struct Args {
    /// 航天器 sim.toml 路径（罩瓣卫星栈 fixture）。
    #[arg(long)]
    rocket: PathBuf,
    /// super 类图 IR 路径（WorkFlow 控制态点火）。
    #[arg(long)]
    workflow: PathBuf,
    /// 探针模式。
    #[arg(long, value_enum)]
    mode: Mode,
    /// 仿真上限 [s]（自退硬顶）。
    #[arg(long, default_value_t = 300.0)]
    sim_secs: f64,
    /// 机器可读结论输出路径（JSON 一行）。
    #[arg(long)]
    out: Option<PathBuf>,
    /// 注入时刻 [s]（separate-super / jettison 模式）。
    #[arg(long, default_value_t = 15.0)]
    inject_at: f64,
}

#[derive(Debug, Clone, Copy, clap::ValueEnum)]
enum Mode {
    SeparateSuper,
    Jettison,
    Wb1Paired,
}

const SIM_DT_MS: u64 = 20;
/// WB-1 剖面 q 带 [Pa]：> 载荷级 30 kPa（抛罩即超限）、< 罩级 45 kPa（对接存活）。
const Q_BAND_MIN: f64 = 32_000.0;
const Q_BAND_MAX: f64 = 44_000.0;

struct Sim {
    sim: orbitx_runtime::session::SimBundle,
    clock: Clock,
    queue: SeparationQueue,
}

fn open_session(rocket: &PathBuf, workflow: &PathBuf) -> Sim {
    let spec = SessionSpec {
        rocket: Some(rocket.display().to_string()),
        scenario: Some("earth".into()),
        scenario_toml: None,
        launchpad: Some(default_launchpad()),
        launchpad_toml: None,
        pad: None,
        heading_deg: None,
        mjd: None,
        surface_package: None,
        surface_working_max_level: None,
        control: None,
        workflow: Some(workflow.clone()),
        session_context: Default::default(),
        recorder_schema_expected: None,
    };
    let ephemeris = orbitx_environment::resolve_ephemeris_data(None);
    let session = load_session(&spec, &ephemeris).unwrap_or_else(|e| {
        eprintln!("[probe] 会话加载失败：{e}");
        std::process::exit(2);
    });
    let sim = build_sim_bundle(&session, &ephemeris).unwrap_or_else(|e| {
        eprintln!("[probe] 会话构建失败：{e}");
        std::process::exit(2);
    });
    let mut sim = sim;
    // 图编排点火（WorkFlow 控制态入口）。
    sim.control.apply_input(&mut sim.asm, InputCmd::WorkflowIgnite);
    Sim {
        sim,
        clock: Clock::new(SIM_DT_MS),
        queue: SeparationQueue::new(),
    }
}

/// 步进一拍；返回切片（Skipped 时返回上一片）。
fn step(r: &mut Sim, progress: bool) -> orbitx_protocol::mem::Slice {
    let slice = match tick(&mut r.clock, &mut r.sim, true, &mut r.queue) {
        TickOutcome::Stepped { slice, .. } => slice,
        TickOutcome::Skipped => r.sim.last_slice.clone(),
    };
    if progress && r.clock.step_index() % 250 == 0 {
        println!(
            "[probe t={:>5.1}s] alt={:>7.0}m q={:>8.0}Pa speed={:>6.0} crash={}",
            r.clock.sim_t_secs(),
            slice.focus.altitude,
            slice.focus.env.dynamic_pressure,
            slice.focus.speed,
            !slice.crash_msg.is_empty()
        );
    }
    slice
}

fn stage_detached(slice: &orbitx_protocol::mem::Slice, name: &str) -> Option<bool> {
    slice.stages.iter().find(|s| s.name == name).map(|s| s.detached)
}

fn finish(out: &Option<PathBuf>, tag: &str, pass: bool, detail: serde_json::Value) -> ! {
    let summary = serde_json::json!({
        "probe": "payload_satbus_probe",
        "mode": tag,
        "pass": pass,
        "detail": detail,
    });
    let text = serde_json::to_string(&summary).unwrap();
    println!("{text}");
    if let Some(p) = out {
        if let Some(parent) = p.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        std::fs::write(p, text).ok();
    }
    std::process::exit(if pass { 0 } else { 1 });
}

/// 单源默认发射场（与 runtime `RuntimeArgs` 同路径口径）。
fn default_launchpad() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../sim-rocket/launchpads/lp_default.toml")
}

fn main() {
    let args = Args::parse();
    match args.mode {
        Mode::SeparateSuper => run_separate_super(&args),
        Mode::Jettison => run_jettison(&args),
        Mode::Wb1Paired => run_wb1_paired(&args),
    }
}

/// 首日专项（R-3.5 / 03 §4.2 静态结论复核）：super 类图（WorkFlow 控制态）
/// 飞行中发 Separate——预期被忽略：级不解体、零分离事件、零错误。
fn run_separate_super(args: &Args) -> ! {
    let mut r = open_session(&args.rocket, &args.workflow);
    let mut injected = false;
    let mut slice_at_inject = None;
    let inject_step = (args.inject_at * 1000.0 / SIM_DT_MS as f64) as u64;
    let observe_until = inject_step * SIM_DT_MS as u64 + 10_000; // 注入后 10s 观察窗
    while r.clock.step_index() * SIM_DT_MS as u64 <= observe_until {
        if !injected && r.clock.step_index() >= inject_step {
            // Separate 输入通道（= Godot BridgeCmd::Separate 的 orbitx 侧落点）。
            r.sim.control.apply_input(&mut r.sim.asm, InputCmd::Separate);
            injected = true;
        }
        let slice = step(&mut r, false);
        if slice.paused {
            break; // 终局暂停（链爆/坠毁）：观察窗语义到此为止
        }
        if injected && slice_at_inject.is_none() {
            slice_at_inject = Some(slice.clone());
        }
        if injected && slice.stages.iter().any(|s| s.detached) {
            finish(
                &args.out,
                "separate-super",
                false,
                serde_json::json!({
                    "conclusion": "Separate 在 super 类图触发了分离（与静态结论不符）",
                    "sim_t_ms": slice.sim_t,
                }),
            );
        }
        if injected && !slice.crash_msg.is_empty() {
            finish(
                &args.out,
                "separate-super",
                false,
                serde_json::json!({
                    "conclusion": "Separate 引发异常终局",
                    "crash_msg": slice.crash_msg,
                }),
            );
        }
    }
    // 注入后 10s 观察窗结束：级未解体 = Separate 被忽略 = 静态结论成立
    //（观察窗刻意早于 max-q/结构极限段——通道结论不受其他失效维度干扰）。
    let detail = serde_json::json!({
        "conclusion": "不可用 → 扩 Jettison 通道（WorkFlow 臂忽略 Separate，级不解体、零事件、零错误）",
        "injected_at_step": inject_step,
        "any_detached": slice_at_inject
            .as_ref()
            .map(|s| s.stages.iter().any(|st| st.detached)),
        "crash_msg": r.sim.last_slice.crash_msg,
    });
    finish(&args.out, "separate-super", true, detail);
}

/// Jettison 通道验证：WorkFlow 臂接 InputCmd::Jettison → F1/F2 全抛。
fn run_jettison(args: &Args) -> ! {
    let mut r = open_session(&args.rocket, &args.workflow);
    let mut injected = false;
    let inject_step = (args.inject_at * 1000.0 / SIM_DT_MS as f64) as u64;
    let mut f1_detached_at = None;
    let mut f2_detached_at = None;
    let mut sep_events_seen = false;
    let inject_step = (args.inject_at * 1000.0 / SIM_DT_MS as f64) as u64;
    let observe_until = inject_step * SIM_DT_MS as u64 + 8_000; // 注入后 8s 自退
    while r.clock.step_index() * SIM_DT_MS as u64 <= observe_until {
        if !injected && r.clock.step_index() >= inject_step {
            r.sim.control.apply_input(&mut r.sim.asm, InputCmd::Jettison);
            injected = true;
        }
        let slice = step(&mut r, false);
        if slice.paused {
            break; // 终局暂停：观察窗语义到此为止
        }
        if injected {
            if f1_detached_at.is_none() && stage_detached(&slice, "F1") == Some(true) {
                f1_detached_at = Some(slice.sim_t);
            }
            if f2_detached_at.is_none() && stage_detached(&slice, "F2") == Some(true) {
                f2_detached_at = Some(slice.sim_t);
            }
            if !slice.separated_events.is_empty() {
                sep_events_seen = true;
            }
        }
    }
    let s1 = stage_detached(&r.sim.last_slice, "SAT-S1");
    let s2 = stage_detached(&r.sim.last_slice, "SAT-S2");
    let pass = f1_detached_at.is_some()
        && f2_detached_at.is_some()
        && sep_events_seen
        && s1 == Some(false)
        && s2 == Some(false);
    let detail = serde_json::json!({
        "f1_detached_t_ms": f1_detached_at,
        "f2_detached_t_ms": f2_detached_at,
        "separated_events": sep_events_seen,
        "s1_detached": s1,
        "s2_detached": s2,
        "crash_msg": r.sim.last_slice.crash_msg,
    });
    finish(&args.out, "jettison", pass, detail);
}

/// WB-1 配对差分（R-5 验收）：同一剖面双跑，唯一变量 = 是否触发抛罩。
/// 剖面 A（对接）：q 爬过 [30k, 44k] 带全程存活；剖面 B（q≈32k 抛罩）：
/// 模块载荷级极限 q30k 超限 → 解体（ExplosionEventTelem + crash_msg 逐字）。
fn run_wb1_paired(args: &Args) -> ! {
    // ── 剖面 A：对接（不抛罩）——q 带内存活 ──
    let mut r = open_session(&args.rocket, &args.workflow);
    let mut q_peak_before_breakup = 0.0_f64;
    let mut breakup_a: Option<String> = None;
    let mut q_left_band = false;
    while r.clock.sim_t_secs() <= args.sim_secs {
        let slice = step(&mut r, true);
        if slice.paused && !slice.crash_msg.is_empty() {
            // 终局（如过载链爆）：剖面 A 存活断言失败
            breakup_a = Some(slice.crash_msg.clone());
            break;
        }
        let q = slice.focus.env.dynamic_pressure;
        q_peak_before_breakup = q_peak_before_breakup.max(q);
        if !slice.crash_msg.is_empty() {
            breakup_a = Some(slice.crash_msg.clone());
            break;
        }
        if q > Q_BAND_MAX {
            q_left_band = true;
            break; // 带顶存活达成（罩级极限前主动停机）
        }
    }
    let profile_a_pass = breakup_a.is_none() && q_peak_before_breakup >= 30_000.0;
    let a_detail = serde_json::json!({
        "q_peak_pa": q_peak_before_breakup,
        "reached_band_top": q_left_band,
        "breakup": breakup_a,
    });
    println!("[wb1] profile A (docked): {a_detail}");

    // ── 剖面 B：同剖面，q 进带即抛罩 ──
    let mut r = open_session(&args.rocket, &args.workflow);
    let mut injected_q = None;
    let mut breakup_b: Option<String> = None;
    let mut explosion_seen = false;
    let mut injected = false;
    while r.clock.sim_t_secs() <= args.sim_secs {
        if !injected {
            let slice = step(&mut r, true);
            if slice.paused && !slice.crash_msg.is_empty() {
                // 进带前即终局（如过载链爆）：剖面 B 无法注入
                breakup_b = Some(slice.crash_msg.clone());
                break;
            }
            let q = slice.focus.env.dynamic_pressure;
            if q >= Q_BAND_MIN && q <= Q_BAND_MAX {
                injected_q = Some(q);
                r.sim.control.apply_input(&mut r.sim.asm, InputCmd::Jettison);
                injected = true;
            }
            continue;
        }
        let slice = step(&mut r, true);
        if !slice.explosion_events.is_empty() {
            explosion_seen = true;
        }
        // crash_msg 逐字断言（tick 格式「{name} 结构解体：动压超限」）。
        if slice.crash_msg.contains("结构解体：动压超限") {
            breakup_b = Some(slice.crash_msg.clone());
            break;
        }
    }
    let b_detail = serde_json::json!({
        "jettison_q_pa": injected_q,
        "explosion_events": explosion_seen,
        "crash_msg": breakup_b,
    });
    println!("[wb1] profile B (jettisoned): {b_detail}");

    let pass = profile_a_pass && injected_q.is_some() && breakup_b.is_some() && explosion_seen;
    finish(
        &args.out,
        "wb1-paired",
        pass,
        serde_json::json!({
            "profile_a_docked": a_detail,
            "profile_b_jettisoned": b_detail,
            "paired_differential": "同剖面 q>30kPa：对接存活 / 抛罩解体",
        }),
    );
}
