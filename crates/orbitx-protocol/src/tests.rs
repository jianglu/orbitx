//! 线协议往返测试（crate 根，覆盖对外编码契约）。

use super::*;
use std::collections::BTreeMap;

#[test]
fn inbound_round_trip_throttle() {
    let msg = Inbound {
        payload: Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::SetThrottle(SetThrottle { level: 0.7 })),
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_inbound(&bytes).unwrap();
    match back.payload {
        Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::SetThrottle(SetThrottle { level })),
        })) => assert!((level - 0.7).abs() < 1e-12),
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn inbound_round_trip_set_attitude_nose() {
    // NoseTo 场景手动指令：罗盘方位/俯仰 + 目标记录 roll，逐字段往返。
    let msg = Inbound {
        payload: Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::SetAttitudeNose(SetAttitudeNose {
                azimuth: 2.345,
                elevation: -0.617,
                roll: 0.25,
            })),
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_inbound(&bytes).unwrap();
    match back.payload {
        Some(inbound::Payload::Input(InputCmd {
            kind:
                Some(input_cmd::Kind::SetAttitudeNose(SetAttitudeNose {
                    azimuth,
                    elevation,
                    roll,
                })),
        })) => {
            assert!((azimuth - 2.345).abs() < 1e-12, "azimuth={azimuth}");
            assert!((elevation + 0.617).abs() < 1e-12, "elevation={elevation}");
            assert!((roll - 0.25).abs() < 1e-12, "roll={roll}");
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn slice_round_trip() {
    let msg = Slice {
        sim_t: 1000,
        step_index: 50,
        paused: false,
        warp: 2.0,
        rocket_name: "falcon9".into(),
        launched: true,
        nose_target: vec![0.1, -0.2, 0.975],
        ..Default::default()
    };
    let bytes = encode_message(&msg);
    let back = decode_slice(&bytes).unwrap();
    assert_eq!(back.sim_t, 1000);
    assert_eq!(back.rocket_name, "falcon9");
    assert!(back.launched);
    assert!((back.warp - 2.0).abs() < 1e-12);
    // nose_target：有目标 = 3 元素惯性系单位向量原样透传。
    assert_eq!(back.nose_target.len(), 3);
    assert!((back.nose_target[2] - 0.975).abs() < 1e-12);
}

#[test]
fn slice_round_trip_no_nose_target_is_empty() {
    // 无目标（VerticalHold 等）：字段缺省 = 空数组（消费端「空 = 无目标」）。
    let msg = Slice {
        sim_t: 1,
        ..Default::default()
    };
    let bytes = encode_message(&msg);
    let back = decode_slice(&bytes).unwrap();
    assert!(back.nose_target.is_empty());
}

#[test]
fn configure_session_context_and_schema_expected_round_trip() {
    // C3：通用会话上下文标签（BTreeMap）+ 黑匣子 schema 版本协商字段逐字段往返。
    let msg = Inbound {
        payload: Some(inbound::Payload::Session(SessionCmd {
            kind: Some(session_cmd::Kind::Configure(Configure {
                rocket: "falcon9".into(),
                control: "target".into(),
                session_context: BTreeMap::from([(
                    "recorder_subtree".to_string(),
                    "competition/orbital_insertion/senior/orbit".to_string(),
                )]),
                recorder_schema_expected: 1,
                has_recorder_schema_expected: true,
                ..Default::default()
            })),
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_inbound(&bytes).unwrap();
    let inbound::Payload::Session(SessionCmd {
        kind: Some(session_cmd::Kind::Configure(back)),
    }) = back.payload.expect("payload")
    else {
        panic!("expected Configure");
    };
    assert_eq!(
        back.session_context
            .get("recorder_subtree")
            .map(String::as_str),
        Some("competition/orbital_insertion/senior/orbit")
    );
    assert!(back.has_recorder_schema_expected);
    assert_eq!(back.recorder_schema_expected, 1);
}

#[test]
fn configure_defaults_are_empty() {
    // 未填上下文/协商字段 = 缺省（旧客户端语义零变化）。
    let msg = Inbound {
        payload: Some(inbound::Payload::Session(SessionCmd {
            kind: Some(session_cmd::Kind::Configure(Configure {
                rocket: "falcon9".into(),
                control: "base".into(),
                ..Default::default()
            })),
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_inbound(&bytes).unwrap();
    let inbound::Payload::Session(SessionCmd {
        kind: Some(session_cmd::Kind::Configure(back)),
    }) = back.payload.expect("payload")
    else {
        panic!("expected Configure");
    };
    assert!(back.session_context.is_empty());
    assert!(!back.has_recorder_schema_expected);
    assert_eq!(back.recorder_schema_expected, 0);
}

#[test]
fn outbound_round_trip_ack() {
    // ack 变体：ok + 实际 schema 版本回带。
    let msg = Outbound {
        payload: Some(outbound::Payload::Ack(ConfigureAck {
            ok: true,
            error: String::new(),
            recorder_schema_version: 1,
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_outbound(&bytes).unwrap();
    match back.payload {
        Some(outbound::Payload::Ack(ack)) => {
            assert!(ack.ok);
            assert!(ack.error.is_empty());
            assert_eq!(ack.recorder_schema_version, 1);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn outbound_round_trip_halted() {
    // halted 变体：会话标识 + 黑匣子引用 + schema 版本 + 停机原因（C3b）。
    let msg = Outbound {
        payload: Some(outbound::Payload::Halted(Halted {
            session_id: "falcon9_a1b2_20261114_101500".into(),
            recorder_session_dir: "C:/records/competition/pack/g/task/falcon9_a1b2_20261114_101500"
                .into(),
            recorder_schema_version: 1,
            reason: HaltReason::WorkflowHalt as i32,
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_outbound(&bytes).unwrap();
    match back.payload {
        Some(outbound::Payload::Halted(h)) => {
            assert_eq!(h.session_id, "falcon9_a1b2_20261114_101500");
            assert!(h.recorder_session_dir.contains("competition"));
            assert_eq!(h.recorder_schema_version, 1);
            assert_eq!(h.reason, HaltReason::WorkflowHalt as i32);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn outbound_halted_without_recorder_has_empty_dir() {
    // 未启用录制：仅发事件、目录为空（RUNTIME.md 停机收尾第 3 步）。
    let msg = Outbound {
        payload: Some(outbound::Payload::Halted(Halted {
            session_id: "s".into(),
            recorder_session_dir: String::new(),
            recorder_schema_version: 1,
            reason: HaltReason::Unspecified as i32,
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_outbound(&bytes).unwrap();
    match back.payload {
        Some(outbound::Payload::Halted(h)) => {
            assert!(h.recorder_session_dir.is_empty());
        }
        other => panic!("unexpected {other:?}"),
    }
}

// ───────────── payload_satbus WB-8/WB-16：serde 兼容双向 + 事件形态 ─────────────

/// WB-8a：旧 slice JSON（无 payload_satbus 新键）反序列化进新结构——serde
/// default 命中（stage_activated_events 空、rcs_* = 0），零迁移零回归。
/// 旧 JSON 形态 = 全量序列化后剥离新键（= 旧 runtime 产出口径）。
#[test]
fn wb8_old_slice_json_without_new_fields_loads() {
    // 造一份含原键与新键的全量 slice，剥离新键 → 旧口径 JSON。
    let mut s = mem::Slice::default();
    s.sim_t = 1000;
    s.step_index = 7;
    s.rocket_name = "cz2f".into();
    s.active_name = "S1".into();
    s.stages = vec![
        mem::StageTelem {
            name: "S1".into(),
            fuel_pct: 0.8,
            active: true,
            firing: true,
            fuel: 640.0,
            throttle: 0.5,
            vessel_index: 0,
            ..Default::default()
        },
        mem::StageTelem {
            name: "F1".into(),
            detached: true,
            empty_fuel: true,
            strap_on: true,
            vessel_index: 1,
            ..Default::default()
        },
    ];
    let mut v = serde_json::to_value(&s).expect("序列化");
    let obj = v.as_object_mut().unwrap();
    obj.remove("stage_activated_events");
    assert!(obj.contains_key("stages"), "原键保留");
    let old_text = serde_json::to_string(&v).unwrap();

    // 旧口径 JSON → 新结构：default 命中，原键原样。
    let back: mem::Slice = serde_json::from_str(&old_text).expect("旧 slice JSON 须可被新结构加载");
    assert_eq!(back.step_index, 7);
    assert_eq!(back.stages.len(), 2);
    assert!(back.stage_activated_events.is_empty(), "缺省 = 空事件队列");
    let st = &back.stages[0];
    assert_eq!(st.throttle, 0.5);
    for (val, name) in [
        (st.rcs_rot_x, "rcs_rot_x"),
        (st.rcs_rot_y, "rcs_rot_y"),
        (st.rcs_rot_z, "rcs_rot_z"),
        (st.rcs_lin_x, "rcs_lin_x"),
        (st.rcs_lin_y, "rcs_lin_y"),
        (st.rcs_lin_z, "rcs_lin_z"),
    ] {
        assert_eq!(val, 0.0, "旧档缺 {name} → serde default 0");
    }
    assert!(back.stages[1].detached, "旧键值原样保留（F1 detached）");
}

/// WB-8b：新 slice JSON 全量解析（含新键）+ **剥离新键后仍可解析**（模拟旧
/// 读方口径——proto3/serde 双向兼容的 JSON 侧镜像）；再序列化含新键往返无损。
#[test]
fn wb8_new_slice_json_round_trip_and_stripped_compat() {
    let mut s = mem::Slice::default();
    s.step_index = 9;
    s.stage_activated_events = vec![
        mem::StageActivatedTelem {
            born_t_ms: 1234,
            stage: "S2".into(),
        },
        mem::StageActivatedTelem {
            born_t_ms: 1234,
            stage: "S2".into(),
        },
        mem::StageActivatedTelem {
            born_t_ms: 1300,
            stage: "F1".into(),
        },
    ];
    let st = mem::StageTelem {
        name: "S2".into(),
        vessel_index: 1,
        throttle: 0.25,
        rcs_rot_x: -1.0,
        rcs_rot_y: 1.0,
        rcs_rot_z: 0.0,
        rcs_lin_x: 0.0,
        rcs_lin_y: -1.0,
        rcs_lin_z: 1.0,
        ..Default::default()
    };
    s.stages = vec![st];

    // 含新键序列化 → 反序列化往返无损。
    let json = serde_json::to_string(&s).expect("序列化");
    let back: mem::Slice = serde_json::from_str(&json).expect("往返解析");
    assert_eq!(back.stage_activated_events.len(), 3);
    assert_eq!(back.stage_activated_events[0].stage, "S2");
    assert_eq!(back.stage_activated_events[0].born_t_ms, 1234);
    assert_eq!(back.stages[0].rcs_rot_x, -1.0);
    assert_eq!(back.stages[0].rcs_lin_z, 1.0);

    // 剥离新键（模拟旧读方收到的旧口径 JSON）→ 仍可解析（default 命中）。
    let mut v: serde_json::Value = serde_json::from_str(&json).unwrap();
    v.as_object_mut().unwrap().remove("stage_activated_events");
    for st in v["stages"].as_array_mut().unwrap() {
        for k in [
            "rcs_rot_x",
            "rcs_rot_y",
            "rcs_rot_z",
            "rcs_lin_x",
            "rcs_lin_y",
            "rcs_lin_z",
        ] {
            st.as_object_mut().unwrap().remove(k);
        }
    }
    let stripped: mem::Slice = serde_json::from_value(v).expect("剥离新键后旧口径可解析");
    assert!(stripped.stage_activated_events.is_empty());
    assert_eq!(stripped.stages[0].rcs_rot_x, 0.0);
    assert_eq!(stripped.step_index, 9);
}

/// WB-16（协议侧）：`(born_t_ms, stage)` 形态冻结——同帧重复事件在队列快照
/// 中**原样保留**（去重责任在消费端，TTL 窗口内每片重发）；to_proto 映射
/// 字段一一对应。
#[test]
fn wb16_stage_activated_event_proto_mapping() {
    let mut s = mem::Slice::default();
    s.stage_activated_events = vec![
        mem::StageActivatedTelem {
            born_t_ms: 42,
            stage: "S2".into(),
        },
        mem::StageActivatedTelem {
            born_t_ms: 42,
            stage: "S2".into(),
        },
    ];
    let p = s.to_proto();
    assert_eq!(p.stage_activated_events.len(), 2, "快照原样保留（消费端去重）");
    assert_eq!(p.stage_activated_events[0].born_t_ms, 42);
    assert_eq!(p.stage_activated_events[0].stage, "S2");
    // 轴电平三层对偶：mem → proto 字段一一对应。
    let mut s = mem::Slice::default();
    s.stages.push(mem::StageTelem {
        rcs_rot_x: 1.0,
        rcs_rot_y: -1.0,
        rcs_rot_z: 0.5,
        rcs_lin_x: -0.5,
        rcs_lin_y: 0.0,
        rcs_lin_z: 1.0,
        ..Default::default()
    });
    let p = s.to_proto();
    let st = &p.stages[0];
    assert_eq!(st.rcs_rot_x, 1.0);
    assert_eq!(st.rcs_rot_y, -1.0);
    assert_eq!(st.rcs_rot_z, 0.5);
    assert_eq!(st.rcs_lin_x, -0.5);
    assert_eq!(st.rcs_lin_y, 0.0);
    assert_eq!(st.rcs_lin_z, 1.0);
}

/// v8 solar：`(born_t_ms, stage, deploy)` 形态冻结——to_proto 映射字段一一对
/// 应 + serde 往返无损 + 剥键 default 兼容（与 stage_activated 同纪律）。
#[test]
fn solar_event_proto_mapping_and_serde_compat() {
    let mut s = mem::Slice::default();
    s.solar_events = vec![
        mem::SolarEventTelem {
            born_t_ms: 42,
            stage: "P1".into(),
            deploy: true,
        },
        mem::SolarEventTelem {
            born_t_ms: 99,
            stage: "P1".into(),
            deploy: false,
        },
    ];
    // mem → proto 字段一一对应（快照原样保留；runtime 队列已按 (stage, deploy)
    // 去重，协议层不再合并）。
    let p = s.to_proto();
    assert_eq!(p.solar_events.len(), 2);
    assert_eq!(p.solar_events[0].born_t_ms, 42);
    assert_eq!(p.solar_events[0].stage, "P1");
    assert!(p.solar_events[0].deploy);
    assert!(!p.solar_events[1].deploy);

    // serde 往返无损。
    let json = serde_json::to_string(&s).expect("序列化");
    let back: mem::Slice = serde_json::from_str(&json).expect("往返解析");
    assert_eq!(back.solar_events.len(), 2);
    assert_eq!(back.solar_events[1].stage, "P1");
    assert!(!back.solar_events[1].deploy);

    // 剥键（旧读方口径）→ default 空，零迁移零回归。
    let mut v: serde_json::Value = serde_json::from_str(&json).unwrap();
    v.as_object_mut().unwrap().remove("solar_events");
    let stripped: mem::Slice = serde_json::from_value(v).expect("剥键可解析");
    assert!(stripped.solar_events.is_empty(), "缺省 = 空事件队列");
}

/// Inbound ReleasePayload 命令往返（inbound oneof kind = 9 占号；无参数消息）。
#[test]
fn inbound_round_trip_release_payload() {
    let msg = Inbound {
        payload: Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::ReleasePayload(ReleasePayload {})),
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_inbound(&bytes).unwrap();
    match back.payload {
        Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::ReleasePayload(_)),
        })) => {}
        other => panic!("unexpected {other:?}"),
    }
}

/// Inbound Jettison 命令往返（inbound oneof kind = 8 占号；无参数消息）。
#[test]
fn inbound_round_trip_jettison() {
    let msg = Inbound {
        payload: Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::Jettison(Jettison {})),
        })),
    };
    let bytes = encode_message(&msg);
    let back = decode_inbound(&bytes).unwrap();
    match back.payload {
        Some(inbound::Payload::Input(InputCmd {
            kind: Some(input_cmd::Kind::Jettison(_)),
        })) => {}
        other => panic!("unexpected {other:?}"),
    }
}
