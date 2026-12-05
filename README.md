# orbitx

A cross-platform space-flight simulation engine, derived from the [Orbiter Space Flight
Simulator](https://github.com/orbitersim/orbiter) and rewritten in Rust.

This project does not use Orbiter source code directly. Instead, it re-implements the
physics, mathematics, and ephemeris subsystems from the published technical reference,
validating correctness against the original C++ implementation via FFI property tests.

**Product target** (SimRocket): Godot is a front-end; orbitx runs as an independent process
with a **Runtime** (clock + stepping) and **Controller**. See
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md). Workspace IPC boundaries:
[`../AGENTS.md`](../AGENTS.md).

## Coordinate system

orbitx preserves Orbiter's **left-handed** ecliptic J2000 frame (`ẑ = ŷ × x̂`) so that
legacy scenario data, mesh assets, and ephemeris series can be consumed without
conversion. The handedness is hard-coded (no runtime switch) and isolated to the math
layer; the graphics layer applies the left-handed projection at its boundary.

## Project layout

```
crates/
├── orbitx-math/           Vec3/Matrix3/Quaternion/Astro ✅
├── orbitx-math-ffi/       C++ oracle for property tests
├── orbitx-dynamics/       Gravity, Pines, RK/SY, rigid body, planetary ✅
├── orbitx-dynamics-ffi/   C++ oracle for property tests (incl. rocket aero)
├── orbitx-ephemeris/      VSOP87, ELP82, TASS17, GALSAT ✅
├── orbitx-ephemeris-ffi/  C++ oracle for property tests
├── orbitx-vessel/         Multi-stage, aero, RCS, touchdown primitives, fuel 🟡
├── orbitx-config/         TOML body/system/rocket/scenario 🟡
├── orbitx-cli/            Zenoh TUI client（spawn orbitx-runtime；P4.3 ✅）
├── orbitx-app/            Local wgpu GUI viewer (not product host; name kept)
├── orbitx-controller/     Control strategies (Base / Target / WorkFlow) ✅ P4.1
├── orbitx-runtime/        Product host: Runtime + Zenoh Comms/IO（P4.2+P4.3 ✅）
├── orbitx-protocol/       Protobuf 线协议（P4.3；P4.5 复用）
├── orbitx-demo-aero/      Atmospheric reentry demo
├── orbitx-demo-landing/   Touchdown demo (forces applied outside Assembly step)
├── orbitx-demo-orrery/    Solar system body config viewer
├── orbitx-flight/         Legacy kiss3d viewer (parked; outside P4.1–P4.3)
├── orbitx-launch/         Legacy launch app (parked; outside P4.1–P4.3)
├── orbitx-scene/          3-D scene graph
└── orbitx-orrery/         Solar-system orrery

P4.1–P4.4 ✅。下一站：Godot bridge（P4.5）。
```

## Verification strategy

Every core numerical algorithm is verified against the original Orbiter C++ implementation
via **FFI property tests** (proptest). The C++ oracle re-implements each algorithm as a
free function (verbatim copy from Orbiter source), compiled into the test binary. Rust and
C++ results are compared to ~1e-10 relative tolerance.

| Module | Tests | Coverage |
|--------|------:|----------|
| `orbitx-math` | 18 | Vec3, Matrix3, Quat, Astro constants |
| `orbitx-dynamics` | 34 | Gravity (point-mass, J2, Pines), Euler equations, RK2/4/5/8, SY2/4/6/8, rotation, planetary |
| `orbitx-ephemeris` | 7 | VSOP87 (Earth), ELP82 (Moon), TASS17 (Saturn moons), GALSAT (Jupiter moons) |
| `orbitx-vessel` | 64 | Multi-stage assembly, TVC, aerodynamics, RCS, touchdown, fuel, determinism |
| `orbitx-config` | 17 | BodyConfig defaults, TOML roundtrip, SystemConfig |

## Current status

### ✅ Complete — Math, Dynamics, Ephemeris, Celestial Bodies

- **Math library**: Full Vec3/Matrix3/Quaternion + astro constants, symbol-by-symbol verified
- **Dynamics**: Point-mass & J2/J3/J4 gravity (with body rotation), Pines spherical harmonics,
  rigid-body Euler equations, all 10 integrators (RK2–RK8, SY2–SY8), TVC closed-loop control
- **Ephemeris**: VSOP87 (Earth), ELP82 (Moon), TASS17 (8 Saturn moons), GALSAT/Lieske
  (4 Galilean moons) — including the Jupiter–Saturn great-inequality correction (`revizg_`)
- **Celestial bodies**: PlanetarySystem multi-body container, rotation + precession model
  (Celbody.cpp port), J-coeff with body-frame rotation, Pines perturbation branch,
  BodyConfig with Orbiter-quality defaults (14 bodies)

### 🟡 Partial — Vessel, Config, Product host

- **Vessel** (~39% of Orbiter's `Vessel.cpp`):
  - ✅ Multi-stage rocket rigid body, Assembly, TVC gimbal control
  - ✅ Aerodynamics integrated into `Assembly::step`
  - ✅ RCS: default layout + thruster groups + attitude API
  - 🟡 Touchdown: spring-damper-friction **primitives** exist; **not** yet in `Assembly::step`;
    shared elevation + in-loop contact is ROADMAP **P5**
  - ✅ Fuel: multi-tank + thruster↔tank association
  - ✅ Lateral / hard dock SuperVessel subset (CZ-2F; see ROADMAP P1.4)
  - ❌ Full dock-tree split, SoftDock, Attachment, Isp pressure correction (P1.4b–e)
- **Config**: TOML body/system/rocket/scenario — see [`docs/CONFIG_TOML.md`](docs/CONFIG_TOML.md)
- **Runtime / Controller / CLI**：`orbitx-controller` P4.1 ✅；`orbitx-runtime` P4.2+P4.3 ✅（本机 Zenoh+SHM + protobuf）；`orbitx-cli` spawn runtime 经 Zenoh TUI。见 [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)、[`docs/RUNTIME.md`](docs/RUNTIME.md)
- **payload_satbus（INS-OR 侧，2026-12-04 交付 / 2026-12-05 v1.4 改版对齐）**：`rcs_thrusters[]` 声明数据驱动构造（每喷口 Thruster + role 映射分组、同组多喷口合法；`rcs_max_thrust_n` 标量公式注入退役——「物理 = 外观单一真相源」；`add_default_rcs` 仅存历史锚点，生产零调用）；`is_fairing_shell` 透传链 + 结构遮蔽（§2.5 配对差分 WB-1 单测 + 全链探针 `payload_satbus_probe`）；`InputCmd::Jettison` 两臂通道（super 类图 Separate 可用性复核结论「不可用→扩通道」已落档）；`stage_activated_events` TTL 队列入 slice（WB-16）；KillRot 臂控真值 + τ_max 声明推力×力臂（v1.3 失能挂起语义已对齐）。OC 供方接口（jettison_all / take_rcs_written / take_activated_events / proto 键）按冻结签名消费，联调在 ins-oc 合入后
- **Local GUI**: `orbitx-app` wgpu viewer works; **`UserVessel`** is a **non-authoritative** bypass (removal **outside P4.1–P4.3**)
- **已知偏差（2026-10-28 实测钉注，当晚二次修订）**：~~首 tick 组合体底跳 11.1 是 dock 约束收敛真值~~ **实为 `pad.rs::after_step` 钉死 bug**——旧实现把所有未分离船位姿直接改写为 pad 位姿，把非 root 船压扁进 root 船（B 底 = root海拔 − B.bottom_offset = 30.055 − 18.919 = 11.136 假值）。已修：新增 `Assembly::lock_primary_rigid_on`（root 锚定 + 按 `components[].rpos/rq` rest 布局重构），`after_step` 改为一行调用；`tick.rs` 的 `earth_position_rel_focus` 同步改为 `−focus.pos` 口径（旧实现靠全叠才碰巧恒等）；回归测试 `after_step_preserves_dock_rest_layout` 锁定行为。修复后未点火时 UI 海报称高度 = 组合体底海拔 = base+axis = 6.62。**遗留**：`session/place.rs` 的台位摆放仍用 stage 堆叠近似（half_h）不读 `scene.toml` origin/basis 真值，P5 接触判定前须改为真值摆放（或归零后先做约束 relaxation 再落支持面）。`session/tests.rs` 三处断言已按 axis=5.22 口径更新（first_slice_altitude / launchpad_places_at_pad_a / launchpad_with_override）。

## Demos

| Demo | Run | Description |
|------|-----|-------------|
| **Runtime** | `cargo run -p orbitx-runtime -- --help` | Product host（P4.3 Zenoh Comms） |
| **Main app (GUI)** | `cargo run -p orbitx-app` | Local wgpu viewer (**not** `orbitx-runtime`) |
| **CLI launch** | `cargo build -p orbitx-runtime && cargo run -p orbitx-cli -- --rocket falcon9` | Zenoh TUI；自动 spawn runtime |
| **Aero reentry** | `cargo run -p orbitx-demo-aero` | Atmospheric reentry with aero vs no-aero comparison |
| **Landing** | `cargo run -p orbitx-demo-landing` | Soft/hard landing (forces outside Assembly; P5 will in-loop) |
| **Orrery** | `cargo run -p orbitx-demo-orrery` | Solar system body config viewer (14 bodies) |
| **3-D flight** | `cargo run -p orbitx-flight` | kiss3d orbital flight viewer (legacy) |

## Running the local GUI (`orbitx-app`)

```bash
cargo run -p orbitx-app        # local wgpu viewer (product host will be orbitx-runtime)
```

主 app 提供：太阳系 14 天体（历表驱动 + 纹理球 + 大气层 + 土星环 + 地球云层）
+ LEO 用户飞船（**简化** `UserVessel` 传播，非 Assembly 权威）
+ HUD/MFD + 相机模式。详见 [`docs/RENDERING.md`](docs/RENDERING.md)、[`docs/KEYBINDINGS.md`](docs/KEYBINDINGS.md)。

**TOML 配置** — [`docs/CONFIG_TOML.md`](docs/CONFIG_TOML.md)。

**火箭气动** — 算法 [`docs/AERO.md`](docs/AERO.md)；排期 [`docs/ROADMAP_AERO.md`](docs/ROADMAP_AERO.md)（筒体体轴 + 簇包络 + `lifting_surfaces`；与 P1.1 装配路径互斥）。

## Roadmap

See [`docs/ROADMAP.md`](docs/ROADMAP.md) and [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md):

```
P0 闭合测试缺口              ✅ Done
P1 航天器物理                🟡 主能力 Done；触点入环 / P1.4b–e 后续
   产品火箭气动              ✅ 见 ROADMAP_AERO / AERO.md
P2 天体/场景完整性            ✅ Done
P3 本地渲染 `orbitx-app`     🟡 可用；产品主进程为 `orbitx-runtime`（P4）
P4 Controller→Runtime→Zenoh→environment→Godot  🟡 P4.1–P4.5 ✅
P6.1 FlightRecorder（recorder 格式库 + runtime 落盘 + flightplayer 查询服务）  ✅
P6.2 Recorder MCP / 回放 UI  🔲
P5 共用高程地表 + 近距级间碰撞  🔲（羽流撞击本期不做）
P5.4 结构失效与解体（PLAN_2）  ✅（[`docs/STRUCTURAL_FAILURE.md`](docs/STRUCTURAL_FAILURE.md)）
payload_satbus 整流罩卫星模块（OR 侧）  🟡 INS-OR 交付（v1.4 声明口径）：StageConfig 两键（rcs_thrusters[] 声明喷口 / is_fairing_shell）+ 声明构造（每喷口 Thruster+role 分组，公式注入退役）+ Jettison 输入通道（两臂）+ WorkFlow RCS 真值 + StageActivated TTL 队列入 slice + KillRot tick 挂接（τ_max=声明推力×力臂，组内逐喷口 Σ|r×d|）+ 结构遮蔽（fairing_shielded，[`docs/STRUCTURAL_FAILURE.md`](docs/STRUCTURAL_FAILURE.md) §2.5）；OC 侧（Jettison 三通道/KillRot 权威实现/proto）随 payload-satbus/ins-oc 合入闭环
```

## Building

```bash
cargo build
cargo test -p orbitx-math -p orbitx-dynamics -p orbitx-ephemeris -p orbitx-vessel
```

Windows：`orbitx-dynamics-ffi` 的 C++ oracle 需要 **VS 2022 C++ 桌面工作负载**（链接 / `INCLUDE`）。`shim.cpp` 含 C99 复合字面量，**MSVC `cl` 会 C4576**，**仅 Windows** 下 `build.rs` 优先用 **LLVM `clang-cl`**（PATH 或 `CLANG_CL`，其次 `D:\llvm\bin\clang-cl.exe`），不改 oracle 源码。Linux / macOS 仍用 `cc` 默认编译器。PowerShell 若没有 `INCLUDE`/`LIB`：

```powershell
. .\tools\enter-msvc.ps1
cargo test -p orbitx-dynamics --test ffi_oracle
```

Runtime and `orbitx-app` load ephemeris from bundled `assets/orbitx-data` (override with
`ORBITX_EPHEMERIS_DATA` or `--ephemeris-data`). They do **not** fall back to `../orbiter`.

FFI oracle tests still require Orbiter sources at the sibling path `../orbiter/Src/Celbody/`
(or `ORBITER_SRC`) — that path is for validation only, not the product runtime.

## License

MIT.

Bundled ephemeris series under `assets/orbitx-data` are derived from the
[Orbiter Space Flight Simulator](https://github.com/orbitersim/orbiter) data tree
(`Src/Celbody/...`) and remain under Orbiter's MIT license terms.
