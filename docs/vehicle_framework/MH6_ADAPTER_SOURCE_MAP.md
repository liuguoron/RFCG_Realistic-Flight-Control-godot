# MH-6 Adapter Source Map (Phase 2A / 2A-01)

Status: **verified against the working tree at commit `a18873d` (working tree dirty, see §9 of the delivery report)**.
Method: every statement below was read out of the current source in this repo — no historic report, no
filename-based guess. Line numbers refer to the files as they exist in this working tree.

Legend for field status, used by the adapters and by this document:

| Status | Meaning |
|---|---|
| `AVAILABLE` | exists as a real value in the source system and is read directly |
| `DERIVED` | computed by the adapter from `AVAILABLE` values (formula stated) |
| `UNAVAILABLE` | the source system has no such value; the adapter reports it invalid instead of inventing one |
| `SEMANTIC_GAP` | a value exists but its meaning does not match the generic contract (e.g. an absolute internal target, not a pilot intent) |

---

## 1. Call chain (one physical frame)

```
Input (OS)                         project.godot [input] actions
  │  keyboard: Input.get_axis / get_action_strength
  │  mouse:    InputEventMouseMotion.screen_relative, only while MOUSE_MODE_CAPTURED
  ▼
MMTHeliPlayerController (vehicle/mmt_heli_player_controller.gd, extends MMTBaseController)
  │  _input()            :175-212  Shift+wheel precision, M scheme toggle, camera_free_look, mouse accumulate
  │  _compute_mouse_input:125-172  MMTCFSMouseFlightInput.apply(...) -> absolute targets, rates, bank
  │  _compute_input()    :103-124  writes MMTHeliInputState fields
  ▼
MMTHeliInputState (vehicle/mmt_heli_input_state.gd, RefCounted)
  │  collective_intent, cyclic_pitch_intent, cyclic_roll_intent, yaw_pedal_intent,
  │  control_scheme, target_pitch_rad, target_heading_rad, target_bank_rad,
  │  yaw_rate_intent, pitch_rate_intent, mouse_precision
  │  (one shared instance: controller writes, body reads — vehicle/mmt_heli_body.gd:99-101)
  ▼
MMTHeliBody._physics_process (vehicle/mmt_heli_body.gd:132-189)
  │  start/stop hold, turboshaft.process_drivetrain, brake gating (":172 brake_allowed")
  │  input_mixer.process_inputs(...)  :181-188   (13 args)
  │  input_mixer.apply_to_rotors(main_rotor, tail_rotor) :189
  ▼
MMTHeliInputFilterComponent (vehicle/mmt_heli_input_filter.gd, extends Node)
  │  _frame (MMTCFSFrame) filled :442-462
  │  modes.update -> SAS / HOVER_ASSIST / CRUISE / MANUAL
  │  altitude.compute  | vertical_mode == 0 -> direct collective lever
  │  tail.compute, velocity.compute, attitude.compute, rate.compute
  │  axis_demand -> MMMH6ControlAllocator.apply -> _final_pitch/_final_roll
  ▼
MMTRotorComponent (vehicle/mmt_rotor_component.gd) — the actuators
  │  current_collective / _current_cyclic_pitch / _current_cyclic_roll  (written only at :758-765)
  │  _integrate_forces -> rotor_rpm integration + lift force
  ▼
PhysicsDirectBodyState3D
     state.apply_force(lift_force_world, force_offset)      rotor :336   (per rotor, at the hub)
     state.apply_central_force(_dbg_drag_force)             body  :212
     state.apply_torque(...)  x4                            body  :224-242 (damping, fin, gyro)
     + the rotor reaction torque, applied inside the rotor  :230-232
```

`MMTHeliBody` is the only `RigidBody3D` in the chain; the adapter never creates a second one.

## 2. The three data classes the task book asks to separate

| Class | Concrete storage | Example | Adapter treatment |
|---|---|---|---|
| **Pilot intent** | `MMTHeliInputState.collective_intent / cyclic_pitch_intent / cyclic_roll_intent / yaw_pedal_intent` (`[-1,1]` axes, filled at `vehicle/mmt_heli_player_controller.gd:116-122`) | keyboard `pitch_fwd` → `cyclic_pitch_intent = +1` | mapped to `VehicleCommand.translation`/`rotation` |
| **Controller-internal target** | `MMTHeliInputState.target_pitch_rad / target_heading_rad / target_bank_rad`, plus `mouse_input.target_*` (`vehicle/fcs/mmt_mouse_flight_input.gd`) | mouse mode holds an absolute pitch target in radians | **not mapped** — reported as `SEMANTIC_GAP` |
| **Actuator output** | `MMTRotorComponent.current_collective / _current_cyclic_pitch / _current_cyclic_roll`, `final_tail_collective` | `col_cmd = 0.615` at hover | **not mapped** — actuator state is not pilot intent |

The adapter reads classes 2 and 3 only to *prove* it is looking at the right thing (the shadow log
records `main_rpm`, `tail_rpm`, `eng_rpm`), never to build a command.

## 3. Physics subject

| Item | Value | Evidence |
|---|---|---|
| Type | `MMTHeliBody extends RigidBody3D` | `vehicle/mmt_heli_body.gd:1` |
| Mass | `1200.0` (scene) | `vehicle/mh6_little_bird.tscn` |
| COM mode | `CENTER_OF_MASS_MODE_CUSTOM` (scene `1`) | scene `:67` |
| COM value | scene serialises `(0, 1.5, -0.5)` **but `_ready()` overwrites it**: `center_of_mass = to_local(com_node.global_position)` (`:118`), fallbacks at `:122`/`:124`; measured runtime value `(0.0, 0.422, -0.734)` | scene `:68`, `vehicle/mmt_heli_body.gd:118-124`, measured `RO_COM_UNCHANGED` |
| Position / rotation source | engine (`RigidBody3D`), written by physics integration only | — |
| Linear / angular velocity source | engine; the rotor adds force at `:336`, the body adds drag/torque at `:212-242` | — |
| Physics entry | `_integrate_forces(state)` at `vehicle/mmt_heli_body.gd:191` | — |
| Gravity | engine default, `gravity_scale` untouched by the chain (tests set it explicitly) | — |
| Sleep | disabled: `can_sleep = false; sleeping = false` in `_ready()` (`:104-105`) | — |
| Ground contact state | **does not exist for the helicopter** | `is_grounded` exists only in `vehicle/mmt_wheel_component.gd:42` (ground vehicles) and is read from a ground-vehicle state dict in `vehicle/mmt_debug_display_2d.gd:245` |
| Airspeed | **does not exist**: the body computes `air_vel = linear_velocity - _wind` (`:203-204`) and uses it for drag, but never stores a magnitude | `vehicle/mmt_heli_body.gd:203-211` |
| Altitude (AGL) | available as `MMTCFSFrame.radar_alt` + `radar_hit`, filled by `MMTCFSAltitudeController.sense_ground()` | `vehicle/fcs/mmt_fcs_altitude.gd:36-54` |

### 3.1 What `radar_alt` really is

`vehicle/fcs/mmt_fcs_altitude.gd:46-54`:

```
hit  -> radar_alt = maxf(start.y - hit.y - cfg.radar_offset, 0.0),  radar_hit = true
miss -> radar_alt = maxf(f.current_alt - cfg.radar_offset, 0.0),      radar_hit = false
```

On a miss the value **degenerates to world Y**, which is not a height above ground. The adapter
therefore exposes `altitude_agl_valid = radar_hit`; `shadow_hover.csv` shows `alt_agl=0.00000,
alt_agl_valid=0` (nothing under the aircraft at 400 m) while `shadow_idle.csv` shows
`alt_agl=0.04836, alt_agl_valid=1` (the radar sees the terrain 5 cm below the resting airframe).

## 4. Input system facts that decide the mapping

| Fact | Value / behaviour | Evidence |
|---|---|---|
| Scheme toggle | `M` → `KEYBOARD` ↔ `MOUSE` | `vehicle/mmt_heli_player_controller.gd:186-196` |
| Precision | `Shift` + wheel, 10 %–100 %, scale ×`mouse_precision_scale` | `:47-52` (defaults), `:175-186` (wheel) |
| Keyboard pitch axis | `Input.get_axis(pitch_back, pitch_fwd)` → **+1 = nose down / forward** | `:116` |
| Keyboard roll axis | `+1 = right roll` | `:117` |
| Keyboard yaw axis | `+1 = nose right` | `:118` |
| Keyboard collective axis | `Input.get_axis(col_down, col_up)` → `[-1,1]` | `:122` |
| Where the sign is consumed | `target_pitch = -pilot_input.pitch * max_pitch_deg`, `target_roll = -pilot_input.roll * ...` — so **+intent = nose down** | `vehicle/mmt_heli_input_filter.gd:654-655` |
| Body pitch measure | `pitch_rad = asin(-basis.z.y)` → **positive = nose up** | `vehicle/mmt_heli_input_filter.gd:449` |
| Mouse mode rotation | absolute targets in radians (`target_pitch_rad`, `target_heading_rad`, `target_bank_rad`) plus rates (`yaw_rate_intent`, `pitch_rate_intent`) | `vehicle/mmt_heli_player_controller.gd:125-172` |
| Vertical mode | `vertical_mode == 0` → direct collective lever; mouse scheme can toggle `mouse_uses_direct_collective` with `V` | `vehicle/mmt_heli_input_filter.gd:235-237`, `:494-501` |
| Assist policy | `assist_policy` cycled by `toggle_assist` → `Policy.{AUTO, SAS, HOVER_ASSIST, CRUISE, MANUAL}` | `vehicle/mmt_heli_input_filter.gd:36`, `:402` (cycle), `:437` (call) |
| Mode (SAS/CRUISE/…) | automatic, speed- and stick-driven — **not** a pilot request | `vehicle/fcs/mmt_fcs_modes.gd:60-120` |
| Free look | `_free_look_active`; held via `camera_free_look` **only while `Input.mouse_mode == CAPTURED`** | `vehicle/mmt_heli_player_controller.gd:87`, `:212-214` |

Consequence for the generic contract (the task book's axis convention is
`rotation.x + = nose up`, `y + = nose right`, `z + = right wing down`):

* `rotation.x = -cyclic_pitch_intent` (source intent is nose-down-positive),
* `rotation.y = +yaw_pedal_intent` (same sign),
* `rotation.z = +cyclic_roll_intent` (same sign),
* verified in `verify_command_mapping.gd` both analytically and on a live aircraft.

## 5. Mode / assist mapping (what can honestly become `mode_request`)

`mode_request` names the **target the pilot selected**, not the category of the
selector. Phase 2A emitted `assist.policy` / `scheme.mouse` / `vertical.mode`,
which said "something in this group moved" without saying what was chosen; the
review (Phase 2A.1, P1-2) rejected that, so the values are now explicit:

| Source | `mode_request` value | Why |
|---|---|---|
| `assist_policy` → `AUTO` | `policy.auto` | driver selection, edges only |
| `assist_policy` → `SAS` | `policy.sas` | |
| `assist_policy` → `HOVER_ASSIST` | `hover_assist` | |
| `assist_policy` → `CRUISE` | `cruise` | |
| `assist_policy` → `MANUAL` | `manual` | |
| `vertical_mode` → direct (0) | `direct_collective` | driver selection |
| `vertical_mode` → managed (1) | `managed_collective` | |
| `mouse_uses_direct_collective` (mouse `V`) | `direct_collective` / `managed_collective` | separate selector, same meaning; it was **not tracked at all** before 2A.1 |
| `control_scheme` change (`M`) | `mouse_flight` / `keyboard_flight` | |
| `_free_look_active` change | `free_look` / `free_look_end` | held button, edges only |
| `modes.mode` (SAS / CRUISE / …) | **no** | automatic consequence of speed and stick, not a request; it is reported in `state.flight_mode` instead |
| actuator values | **no** | they are results, not requests |

**Same-frame rules (2A.1).** `VehicleCommand` has one `mode_request` slot, so:

- if several selectors move on one physics frame, the **highest priority** one
  takes the slot, in the order policy → collective → scheme → view;
- the remaining targets are kept in `CommandMapping.extra_requests`
  (`Array[StringName]`) and appended to `reason` as `; also: a, b`;
- nothing is dropped silently, and a frame with no selector movement emits `""`
  (the log writes `-`).

**Ordering caveat.** The adapter samples the controller's *published* state, and
the controller refreshes that state in its own `_physics_process`. Depending on
node order a key press can surface one frame later, which is why the tests
collect the request over a short window rather than demanding it on the exact
key frame.

## 6. Field status tables

### 6.1 `VehicleMotionState`

| Field | Status | Source / formula |
|---|---|---|
| `position` | AVAILABLE | `MMTHeliBody.global_position` |
| `orientation` | AVAILABLE | `global_transform.basis.get_rotation_quaternion()` |
| `linear_velocity` | AVAILABLE | `linear_velocity` |
| `angular_velocity` | AVAILABLE | `angular_velocity`, copied 1:1: the property is **world space** (probe: body rotated 90° about +Z given `(0,2,0)` rotates about world +Y), so no `basis` transform is applied |
| `speed` | DERIVED | `linear_velocity.length()` |
| `altitude` | AVAILABLE | **world Y** (`global_position.y`) — explicitly not AGL |
| `altitude_valid` | AVAILABLE | always true: world Y always exists |
| `vertical_velocity` | AVAILABLE | `linear_velocity.y` |
| `airspeed` | UNAVAILABLE | no stored airspeed in the chain; adapter reports `0.0` with `airspeed_valid=false` |
| `airspeed_valid` | UNAVAILABLE | false |
| `ground_contact` | UNAVAILABLE | no contact sensor on the helicopter; adapter reports `false` |
| `ground_contact_valid` | AVAILABLE (always false) | the flag itself is knowable: `false` means **unknown**, not "airborne". Consumers must gate on it (Phase 2A patch, review item B) |
| `tick` | DERIVED | adapter increments once per sampled physics frame; `command.sequence` carries the same value |
| `flight_mode` | **not a field of `VehicleMotionState`** (moved to `ControlRuntimeState` in Phase 1.1) | the shadow log's `source_flight_mode` column reads `MMTHeliInputFilterComponent.modes.mode_name()` directly — live mode, not a request |

### 6.1.1 Sampling instant (Phase 2A patch, review item A)

A frame of `_physics_process()` runs **before** the physics step:

```
MMTHeliBody._physics_process   (intent -> FCS -> rotor commands)
MH6VehicleAdapter._physics_process (priority 100)   <-- sample here
physics step -> _integrate_forces (forces, pose, velocity)
```

The sample is therefore a **pre-step snapshot**: `pos/vel/ang` come from the previous step, while
`cmd_*` is the intent the body is about to use in *this* step. Bit-exact proof: write an exact pose and
sample in the same frame (`verify_sampling_timing.gd::TIMING_PRE_STEP_EXACT = (12.000000, 321.000000,
-7.000000)`); a post-integration read would already contain that frame's 0.5·g·dt² fall.
`TIMING_TICK_PAIRS_COMMAND` proves `state.tick == command.sequence`.

Adapter-only extras (not part of the generic contract, prefixed in the log):
`altitude_agl` / `altitude_agl_valid` / `radar_hit` — see §3.1.

### 6.2 `VehicleCommand`

| Field | Keyboard | Mouse flight | Free look |
|---|---|---|---|
| `translation` | `SEMANTIC_GAP` — the collective axis is actuation-ordered (`collective_up`), not "climb"; exposing it as `+Y` would smuggle an actuator into the intent | `SEMANTIC_GAP` | `SEMANTIC_GAP` |
| `rotation` | `AVAILABLE` (mirrored signs, §4) | `SEMANTIC_GAP` — only absolute internal targets exist | `SEMANTIC_GAP` |
| `mode_request` | `AVAILABLE` (edges, §5) | `AVAILABLE` | `AVAILABLE` |
| `assists` | `AVAILABLE` (standing selection, copied, not per-frame intent) | `AVAILABLE` | `AVAILABLE` |
| `precision` | `UNAVAILABLE` (keyboard has no precision dial) | `AVAILABLE` (`mouse_precision`) | `AVAILABLE` |
| `is_valid` | true only when a stick is deflected or a request edge occurred | same | same |

`Outcome` distinguishes the four cases the task book demands:
`MAPPED` (something was mapped), `IDLE` (nothing to map, input is genuinely neutral),
`UNSUPPORTED` (this mode has values but they are a `SEMANTIC_GAP`), `INVALID` (source values out of range).

## 7. Why the mouse targets are not mapped

`MMTCFSMouseFlightInput` keeps `target_pitch_rad`, `target_heading_rad`, `target_bank_rad`
(`vehicle/fcs/mmt_mouse_flight_input.gd`). These are **absolute command targets** inside the
controller, produced by integrating pixels and clamped by `mouse_pitch_gate_rad()`. Mapping
`target_pitch_rad → rotation.x` would tell the framework "the pilot wants −14° pitch" when the pilot
is actually holding a mouse deflection, and it would break the moment the FCS gate changes. The
adapter therefore maps nothing for rotation in mouse flight and reports `SEMANTIC_GAP` with an explicit
reason string.

## 8. What the adapter does not do

* no `apply_force` / `apply_central_force` / `apply_torque` / `apply_impulse`
* no write to `transform`, `linear_velocity`, `angular_velocity`, `center_of_mass`, mass or damping
* no write to `MMTHeliInputState`, no `Input.action_press/release`, no `Input.set_mouse_mode`
* no write to rotor rpm / collective / cyclic, engine rpm, transmission, or any FCS module
* no creation of a second `RigidBody3D`, no reparenting of the MH-6 body

These are enforced by `verify_read_only.gd` (source scan + structural check + 120-frame frozen-body
invariance), not only by convention.
