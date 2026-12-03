# MH-6 Little Bird — Godot 4 helicopter flight model

中文简介见最下方

A physics-first flight model of the **MH-6 "Little Bird"** for Godot 4.7, extracted from a larger
vehicle testbed so that the helicopter part can be read, run and verified on its own.

The airframe is a single `RigidBody3D`. Lift and torque come from an explicit main-rotor /
tail-rotor model, pilot input runs through a cascaded flight-control system, a control-allocation
layer and an actuator frame before it reaches the rotors, and the whole chain is covered by
headless regression suites with golden traces.

> Scope note: this repository contains **only the MH-6 flight chain**. Ground vehicles, the Ka-58
> coaxial experiment and the modular "simple" force-model prototype from the original project are
> deliberately not included.
<img width="1334" height="730" alt=" 2026-12-01 133637" src="https://github.com/user-attachments/assets/2bcc6ab7-2799-4d93-95e8-a916bbc23675" />
<img width="1918" height="1020" alt="image" src="https://github.com/user-attachments/assets/647e223f-962a-4ab1-b2bb-53b29b4615ec" />
<img width="539" height="710" alt="屏幕截图 2026-12-01 134034" src="https://github.com/user-attachments/assets/32ac67a1-76d7-4eb3-8041-4eb62d4ab23e" />
<img width="499" height="352" alt="屏幕截图 2026-12-01 134047" src="https://github.com/user-attachments/assets/787bd91a-a4fd-494a-9f81-8ee118397301" />
<img width="694" height="340" alt="屏幕截图 2026-12-01 134056" src="https://github.com/user-attachments/assets/39209d09-1e96-46ee-ba0a-b4c8b8dc2aa4" />


## Highlights

- **Rigid-body airframe** — one `RigidBody3D`, 1200 kg, 17 convex collision shapes (convex
  decomposition because Godot 4.7 / Jolt does not simulate the concave trimesh directly), custom
  centre of mass driven by a `Marker3D`.
- **Rotor force model** — main and tail rotor with collective / cyclic, RPM-dependent thrust,
  translational lift, fuselage drag, main-rotor torque reaction and tail-rotor anti-torque.
- **Cascaded FCS** — rate loop, attitude loop, altitude hold, heading hold, tail-rotor control,
  velocity damping and axis demand; assist policies cycle through AUTO / SAS / HOVER_ASSIST /
  CRUISE / MANUAL.
- **Two control paths** — `LEGACY` (the FCS writes rotor properties directly) and `ALLOCATOR`
  (the FCS publishes a `VehicleControlDemand`, an allocator maps it onto an `ActuatorCommandFrame`,
  and each rotor consumes its own channels). `ALLOCATOR` is the default.
- **Two force-ownership modes** — `LEGACY_REFERENCE` (each component applies its own force) and
  `ACCUMULATOR` (all contributions are summed and applied once per frame by the body).
  `LEGACY_REFERENCE` is the default because it is the bit-identical golden reference.
- **Mouse flight** — besides direct keyboard sticks, a GTA-style scheme where the mouse commands a
  target pitch/heading, A/D hold a bank target and the FCS cascade does the flying.
- **Read-only telemetry** — an MH-6 adapter samples motion state and force shadows without ever
  writing to the simulation; a CSV exporter turns the shadows into regression data.
- **Debug HUD** — rotor/FCS/allocator state drawn in 3D with the bundled
  [Debug Draw 3D](https://github.com/DmitriySalnikov/godot_debug_draw_3d) addon.
- **Headless regression suite** — 50+ suites including five golden traces captured at 60 Hz.

## Requirements

- **Godot 4.7.x** (tested with 4.7.2). A standard build is enough — the project contains no C# code
  and does not declare the .NET feature.
- 3D physics engine: **Jolt** (already the project default; Godot 4.4+ ships it).
- Optional: PowerShell 7 to run the regression runner.

## Run the demo

1. Import `project.godot` with Godot 4.7.
2. Open `levels/mh6_little_bird_demo.tscn` and press **F6** (run the current scene).
3. The helicopter sits on the helipad with the engine off — hold **R** for three seconds to
   start the turbine, then keep holding to add collective and lift off.

### Controls

The scheme switch is **M**; the FCS assist policy cycles with **T**.

| Control | Keyboard scheme (default) | Mouse scheme |
| --- | --- | --- |
| Cyclic pitch (nose down / up) | `W` / `S` | mouse Y |
| Cyclic roll (bank) | `A` / `D` | `A` / `D` (bank target) |
| Yaw pedals | `Q` / `E` | mouse X (heading target) |
| Collective (up / down) | `R` / `F` | `W` / `S` |
| Precision mode | — | hold `Shift` (mouse wheel tunes 0.20–0.80) |
| Switch input scheme | `M` | `M` |
| Cycle assist policy | `T` | `T` |
| Free look / release the mouse | hold right mouse | hold right mouse |
| Camera zoom | mouse wheel | mouse wheel |

Mouse-flight sensitivity, pitch limits, bank limits and the precision scale are exported on
`MMTHeliPlayerController` and can be tuned per scene instance.

## Web build (itch.io / HTML5)

The demo can be exported to the browser. Web export only supports the **Compatibility**
renderer, and this level is authored for Forward+ with physical light units, so a few values
have to be swapped at export time — a real sun energy instead of lux, a procedural sky instead
of the physical one, no baked emission on the MH-6 materials, and alpha blending instead of the
glass depth pre-pass. `tools/export_web.ps1` does all of that, exports, and restores the
checked-in files afterwards, so the repository is never left modified.

Requirements:

- Godot **4.7.x standard** (non-.NET) — .NET builds cannot export to the web;
- the matching **export templates** for that version;
- the Debug Draw 3D web libraries, already committed under `addons/debug_draw_3d/libs/`
  (MIT, see `THIRD_PARTY_NOTICES.txt`).

```powershell
# from the repository root
pwsh -File tools/export_web.ps1

# or point at the binary explicitly
pwsh -File tools/export_web.ps1 -Godot "C:\path\to\Godot_v4.7.2-stable_win64_console.exe"
```

The script writes `build/web/index.html`, copies `LICENSE.txt`, `CREDITS.md` and
`THIRD_PARTY_NOTICES.txt` next to it, and packs everything into
`build/mh6-little-bird-html5.zip`. That zip is what itch.io expects: upload it as an **HTML5**
project with a 1280×720 viewport and “played in the browser” enabled; no SharedArrayBuffer is
needed because the build is single-threaded.

Two browser-specific notes:

- the pointer cannot be locked until the page has seen a user gesture, so switching to the mouse
  scheme with **M** (or clicking the canvas) is what captures the cursor on the web;
- the `Helipad` decal and the physical-sky look are Forward+ features and do not render the same
  way in Compatibility — the flight model and the HUD are unaffected.

## How the flight model is put together

```
keyboard / mouse
      │
      ▼
MMTHeliPlayerController            input scheme: Keyboard | Mouse
      │  MMTHeliInputState
      ▼
MMTHeliBody._physics_process       start/stop hold, drivetrain, control frame
      │
      ▼
MMTHeliInputFilterComponent        cascaded FCS:
      │                            rate → attitude → altitude / heading / tail / velocity
      │  VehicleControlDemand
      ▼
MH6ControlAllocation → VehicleControlAllocator     demand → actuator authority
      │
      │  ActuatorCommandFrame
      ▼
MMTRotorComponent.consume_actuator_frame()          collective / cyclic / tail collective
      │
      ▼
force contributions ──► RigidBody3D (Jolt)
      (LEGACY_REFERENCE: applied directly; ACCUMULATOR: summed, applied once)
```

The airframe is the **only** `RigidBody3D` in the tree; rotors, drivetrain components and the FCS
are `Marker3D` / `Node` / `RefCounted` helpers. Two node properties select the wiring at runtime:

| Property | Values | Default | Why |
| --- | --- | --- | --- |
| `force_application_mode` | `LEGACY_REFERENCE`, `ACCUMULATOR` | `LEGACY_REFERENCE` | the accumulator changes float32 summation order, which breaks bit-identical golden replay (worst divergence `1.71e-6` on `cyc_p_cmd` vs the `1e-6` tolerance) |
| `control_path_mode` | `LEGACY`, `ALLOCATOR` | `ALLOCATOR` | the allocator path is the production path; `LEGACY` is kept as the A/B reference and rollback |

Reference numbers used by the golden traces (mass 1200 kg):

| Quantity | Value |
| --- | --- |
| Main rotor thrust (hover) | 18 000 N @ 470 rpm, hub at `(0, 2.219, 0)` |
| Tail rotor thrust | 6 000 N @ 2000 rpm at `(0, 0, 4.689)` |
| Yaw response | peak `0.9019 rad/s` (51.7 °/s), `t63 = 2.167 s` |

## Repository layout

```
vehicle/
  mmt_heli_body.gd                  airframe: RigidBody3D, COM, force/control-path modes
  mmt_rotor_component.gd            rotor lift, collective/cyclic, actuator channel consumption
  mmt_turboshaft_component.gd       engine spool-up and torque
  mmt_heli_transmission_component.gd  torque split between main and tail rotor
  mmt_heli_input_filter.gd          cascaded FCS → VehicleControlDemand
  mmt_heli_player_controller.gd     keyboard and mouse flight schemes
  mmt_heli_input_state.gd           the one input packet both schemes produce
  mmt_heli_debug_display.gd         in-world debug HUD (Debug Draw 3D)
  mmt_com_component.gd              centre-of-mass marker helper
  fcs/                              FCS stages: frame, modes, axis demand, rate, attitude,
                                    altitude, heading, tail, velocity, mouse input, allocator
  dyn/                              rotor response, translational lift, wind field + visualiser
  framework/                        assembly, module contracts, control allocation, validation,
                                    data types and vehicle resources
  adapters/mh6/                     read-only motion-state adapter, command mapping,
                                    control extension and force-shadow recorder/exporter
  visuals/mh6/                      GLB meshes and baked ArrayMesh resources for the airframe
levels/mh6_little_bird_demo.tscn    playable demo scene
materials/ environments/ shaders/ textures/ misc/    demo-scene assets and the camera rig
tests/                              headless suites (dyn, fcs, vehicle_framework) + golden CSVs
docs/vehicle_framework/             design notes, contracts, adapter source map, data schemas
addons/debug_draw_3d/               MIT-licensed debug-line renderer used by the HUD
```

## Tests

Every suite is a standalone Godot process; the runner starts each one headless with
`--fixed-fps 60` and requires both a zero exit code and an expected summary marker.

```powershell
# from the repository root
pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 `
     -Godot "C:\path\to\Godot_v4.7.2-stable_win64_console.exe"

# or point at the binary once
$env:GODOT_BIN = "C:\path\to\Godot_v4.7.2-stable_win64_console.exe"
pwsh -File tests/vehicle_framework/run_mh6_tests.ps1

# a subset, or only the fast suites
pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 -Filter golden
pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 -SkipRegressions
```

Logs land in `tests/vehicle_framework/output/logs/`, the summary in
`tests/vehicle_framework/output/test_summary.txt`. The runner regenerates the force-shadow CSVs
before the CSV-format suite, so a fresh clone needs no committed test artifacts.

Coverage groups:

| Group | What it checks |
| --- | --- |
| `import`, `script_integrity` | the project imports and every MH-6 script compiles |
| assembly / contracts | module composition, capability validation, scene binding, rollback |
| force ownership | one force application per frame, A/B legacy vs accumulator, 10-minute soak |
| control | demand → allocation → actuator frame, FCS state boundary, modes, closed loop, startup |
| adapter | motion-state mapping, command mapping, read-only guarantee, sampling timing |
| force shadow | per-contribution capture, torque split, fuselage drag, CSV schema |
| golden | `hover`, `attitude_step`, `yaw_response`, `pitch_dive_recovery`, `hover_direct` |
| camera / FCS | camera input, pitch limits, serialized FCS configuration |

The five golden traces are 60 Hz CSVs under `tests/vehicle_framework/golden/`. They were captured
from the reference implementation and are compared cell-by-cell within a `1e-6` tolerance; keep them
read-only unless you intend to re-baseline the model.

## Design notes

- **Why two force paths?** The accumulator is the cleaner architecture (one application point, an
  explicit contribution list, a stable ordering point for A/B tests), but it changes the order in
  which float32 forces are summed. The reference traces were captured on the legacy path, so the
  default stays there until a tolerance re-baseline is accepted. The A/B suite quantifies the gap.
- **Concave collision.** The fuselage uses convex decomposition. A concave trimesh collider is not
  supported by Jolt through Godot 4.7 and silently produces no contacts.
- **Centre of mass.** The scene stores a COM marker, and `_ready()` overwrites
  `RigidBody3D.center_of_mass` with `to_local(com_node.global_position)`; `center_of_mass_mode`
  must stay `CUSTOM`, otherwise the body recentres itself.
- **Mouse flight is a target generator, not a stick.** It produces a target pitch/heading and a
  bank target; the same FCS cascade flies them. The read-only adapter therefore reports a
  documented semantic gap for absolute mouse targets instead of pretending they are cyclic input.
- **Determinism.** The suites run with `--fixed-fps 60` and compare CSV columns exactly; avoid
  per-frame `global_position` writes on the body (they zero the velocity) and keep physics
  interpolation and the physics tick at their project defaults when re-baselining.

More detail lives in `docs/vehicle_framework/`:

| Document | Contents |
| --- | --- |
| `MH6_ADAPTER_SOURCE_MAP.md` | line-level map of the input → FCS → rotor → physics call chain |
| `PHASE2D_ARCHITECTURE.md` | assembly / module integration pipeline |
| `VEHICLE_MODULE_CONTRACTS_V1.md` | module capability and compatibility contracts |
| `MODULAR_VEHICLE_FRAMEWORK_DESIGN_V1.md` | framework design and staged plan |
| `GOLDEN_AND_FRAMERATE_ACCEPTANCE_V1.md` | golden-trace and frame-budget acceptance rules |
| `MH6_FORCE_SHADOW_DATA_SCHEMA.md` | force-shadow CSV schema and capture timing |

## License

- **Code and documentation** — MIT, see [LICENSE.txt](LICENSE.txt).
- **MH-6 3D model** (`vehicle/visuals/mh6/`) — [CC BY 4.0](http://creativecommons.org/licenses/by/4.0/):
  *"MH-6 Little Bird [Low Poly]"* by **Muhamad Mirza Arrafi**, modified (split into fuselage and
  rotors, re-exported as glTF, baked into Godot meshes).
- **Base project** — started from Kextex's *Vehicle Modeling Toolkit Demo* (MIT code, CC0 demo assets).
- **Textures** — `helipad.png` is CC0 from that demo; `checker_mask_01.png` is MIT, from the
  *Blueprint Prototype Texture* pack by bane.
- **Debug Draw 3D addon** — MIT, by Dmitriy Salnikov.

Full attribution and asset provenance: [CREDITS.md](CREDITS.md).

## 中文简介

本仓库是从一个更大的 Godot 载具测试项目中抽出的 **MH-6“小鸟”直升机飞行模型**，只保留 MH-6
飞行链路：单一 `RigidBody3D` 机体、主/尾旋翼力模型、级联飞控（速率/姿态/高度/航向/尾桨/速度）、
控制分配与作动器帧、只读遥测适配器，以及带黄金曲线的无头回归测试。

- 引擎要求：Godot 4.7.x（标准版即可，无 C#），Jolt 物理。
- 运行：导入 `project.godot`，打开 `levels/mh6_little_bird_demo.tscn` 按 **F6**。
- 操作：`W/S` 俯仰、`A/D` 滚转、`Q/E` 偏航、`R/F` 总距、`T` 切换增稳模式、`M` 切换键鼠方案；
  鼠标方案下鼠标给目标姿态，`Shift` 精调，右键自由视角。
- 测试：`pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 -Godot <Godot 控制台程序路径>`。
- 许可：代码 MIT；MH-6 模型 CC BY 4.0（作者 Muhamad Mirza Arrafi，已做拆分重导出）；第三方资产与插件来源见 `CREDITS.md`。

## Acknowledgements

- [Godot Engine](https://godotengine.org/) and [Jolt Physics](https://github.com/jrouwe/JoltPhysics).
- [Debug Draw 3D](https://github.com/DmitriySalnikov/godot_debug_draw_3d) by Dmitriy Salnikov (MIT).
- [Kextex — Vehicle Modeling Toolkit Demo](https://kextex.itch.io/modular-vehicle-simulation-in-godot-4)
  (MIT code, CC0 demo assets): the project this one started from.
- *"MH-6 Little Bird [Low Poly]"* by
  [Muhamad Mirza Arrafi](https://sketchfab.com/MirzaArrafiERV_45), licensed CC BY 4.0.
- *Blueprint Prototype Texture* by [bane](https://store.godotengine.org/asset/bane/blueprint-prototype-textures/),
  licensed MIT.
