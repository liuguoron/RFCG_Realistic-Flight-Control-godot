# Phase 2D — Vehicle Assembly & Module Integration: Architecture

Scope: how a `VehicleDefinition` becomes a runnable vehicle, what each stage
guarantees, and where the boundary between "framework" and "vehicle" sits.

---

## 1. The pipeline

```
VehicleDefinition (resource)
        │  validate_structure()
        ▼
  ┌───────────────┐   7 steps, each may fail and roll back
  │ VehicleAssembly│
  └───────────────┘
        │ configure(definition, body_owner, visual_root, module_root)
        │ set_module_context(motion_state, command, force_accumulator)
        │ register_external_node(id, node)        (host-authoring vehicles)
        │ build()
        ▼
  UNINITIALIZED
    → DEFINITION_VALIDATED   definition.validate_structure() plus slot checks
    → BODY_RESOLVED          exactly one RigidBody3D owner, inside the tree
    → MODULES_CREATED        scene instances created, external nodes adopted
    → MODULES_BOUND          anchors resolved, module_bind() called
    → PROFILES_APPLIED       physical profile written, colliders authored
    → DEPENDENCIES_VALIDATED capability/conflict/channel/cycle checks
    → READY
  any failure → FAILED → rollback → (a second build() may start over)
```

`READY` means the vehicle is fully wired: every enabled module has a node, has
been initialized exactly once, and its capability dependencies are satisfied.
It does not mean the vehicle is in the tree with working physics — that is the
body owner's own `_ready()`.

## 2. What the assembly owns, and what it refuses to own

Owns:

* reading and validating the definition;
* picking the single physics body;
* creating or adopting module nodes and placing them;
* resolving rig anchors;
* writing the physical profile (when the profile actually says something);
* authoring collision shapes when the profile declares them;
* validating capabilities, conflicts, channels and cycles;
* lifecycle bookkeeping and rollback.

Does **not** own: physics integration, control laws, actuator response, per-frame
updates, input handling, or force application. A module that needs to push a
force pushes a `ForceContribution` into the accumulator; the body owner applies
it. The assembly never calls `apply_to()`.

## 3. Definition shape

`VehicleDefinition` gained three fields in 2D:

| field | why |
|---|---|
| `vehicle_class: StringName` | free-form tag (`"rotorcraft"`, `"ground"`). Deliberately **not** an enum: adding a vehicle class must not require editing the framework. |
| `precision_tier: int` | `-1` follows `simulation_tier`; lets one definition request a different tier without duplicating the enum. |
| `module_instances: Array[VehicleModuleInstanceSpec]` | instance-level slots: per-slot `enabled`, `module_config`, `attachment_target`, `init_order`, id override. |

`VehicleModuleSpec` gained:

| field | why |
|---|---|
| `assembly_mode: {SCENE_INSTANCE, EXTERNAL_NODE}` | a spec can describe a module the assembly instantiates from `module_scene`, **or** a component the host scene already authored (the MH-6 case). |
| `requires_attachment: bool` | makes "no anchor" an error instead of a silent default at the origin. |

`resolved_instances()` is the single path the assembly reads. When
`module_instances` is empty the five legacy arrays are expanded into slots with
default settings, so both authoring styles converge before any downstream code
sees them. `module_ids()`, `control_module_ids()`, `all_modules()` and
`modules_of_category()` all read through it — otherwise an instance-only
definition would report zero modules.

Duplicate-id rule: in the **array** form, two modules sharing a `module_id` is an
error (`DEF_DUPLICATE_MODULE_ID`). In the **slot** form the same spec mounted
twice is legal as long as each slot resolves a distinct id, so the spec-level
check is skipped and the slot-level check (`DEF_DUPLICATE_INSTANCE_ID`) decides.

## 4. Binding and the coordinate contract

`VisualRigMap` expresses three anchor kinds:

| kind | data | resolution |
|---|---|---|
| `node` | `bindings[semantic] = NodePath` | `body.global_transform.affine_inverse() * node.global_transform` |
| `bone` | `bone_bindings[semantic] = {skeleton, bone}` | `skeleton.global_transform * skeleton.get_bone_global_pose(index)`, then body-local |
| `transform` | `transform_bindings[semantic] = {parent, offset}` | `parent.global_transform * offset`, then body-local |

Every resolved anchor is **body-local metres** with the project convention
`+X right, +Y up, -Z forward`. A camera anchor is a `node`/`transform` binding to
`VisualSemantics.ANCHOR_CAMERA_TARGET` — no separate camera type is needed,
because a camera mount *is* a point in space.

Two rules keep logic and visuals apart:

1. **Anchors are read, never written.** Resolving an anchor never moves a host
   node. Only modules the assembly *created* are placed at their anchor; an
   adopted node stays where the scene author put it. Moving a visual hub must not
   move the force application point (Phase 2B-01 revision B).
2. **Rig bindings are optional unless declared required.** `required_bindings`
   is validated before READY; a missing required anchor fails the build with
   `ASSEMBLY_BIND_FAILED`.

## 5. Capability model

Capabilities come from `VehicleCapabilities` (unchanged vocabulary). The
assembly adds no new capability names; it only checks them:

| code | severity | meaning |
|---|---|---|
| `ASSEMBLY_DEPENDENCY_MISSING` | ERROR | an enabled module requires a capability nobody provides |
| `ASSEMBLY_DEPENDENCY_DISABLED` | ERROR | the provider exists but is disabled and an enabled module needs it |
| `ASSEMBLY_DEPENDENCY_ANY_MISSING` | ERROR | `requires_any` not satisfied by any provider or ambient |
| `ASSEMBLY_CONFLICT` | ERROR | a module conflicts with a provided capability |
| `ASSEMBLY_CHANNEL_UNPROVIDED` | ERROR | reads a channel no enabled module writes |
| `ASSEMBLY_DEPENDENCY_CYCLE` | ERROR | the requirement graph has a cycle |
| `ASSEMBLY_CAPABILITY_MULTI_PROVIDER` | WARNING | several providers of one capability — legitimate for multi-rotor, ambiguous elsewhere |
| `ASSEMBLY_CAP_UNKNOWN` | WARNING | capability name not in the vocabulary |

Errors carry the module id, the capability and the reason, e.g.

```
ASSEMBLY_ERROR: module 'consumer' requires capability 'test.cap.power' but no enabled provider was found
```

## 6. Module lifecycle

```
CREATED → BOUND → INITIALIZED → ACTIVE → (DISABLED) → SHUTDOWN → DESTROYED
```

* `module_initialize(spec, definition, motion_state, command, accumulator)` once.
* `module_bind(definition, config)` after anchors resolve.
* `module_bind_providers(providers)` hands a module the nodes that provide the
  capabilities it requires (no service locator, no globals).
* `step_module(dt)` only for vehicles whose body owner has no loop of its own;
  the MH-6 never calls it, because its physics lives in `_integrate_forces`.
* `shutdown_module()` exactly once on teardown.

Rollback order is fixed and tested: free created nodes first (the instance list
still holds them), then shut the survivors down, then clear the list. Clearing
first would orphan every created node in the scene — this was an actual defect
found by `AL_TEARDOWN_FREES_NODES`.

## 7. The MH-6 is assembled, not rewritten

`MH6AssemblyDefinition` describes the shipping airframe with four
`EXTERNAL_NODE` slots:

| module id | host node | provides | requires |
|---|---|---|---|
| `mh6.turboshaft` | `MMT_Physics_Nodes/Drivetrain/Turboshaft` | `power.shaft`, `energy.fuel` | — |
| `mh6.main_rotor` | `MMT_Physics_Nodes/Rotors/MainRotor` | `lift.collective_rotor` | `power.shaft`, `control.collective/pitch/roll` |
| `mh6.tail_rotor` | `MMT_Physics_Nodes/Rotors/TailRotor` | `thrust.directional` | `power.shaft`, `control.yaw` |
| `mh6.input_filter` | `MMT_Physics_Nodes/Drivetrain/InputFilter` | `control.*` + four channels | ambient motion state |

Deliberately **not** modules: the transmission (a support node — it has no
lifecycle and no capability of its own), the player controller (input ownership,
not a vehicle subsystem), the FCS (a control law, not an actuator), and the
visual rig (mapped through `VisualRigMap`, never instantiated as a module).

The assembly is built inside `MMTHeliBody._ready()` **after** the airframe has
finished its own setup, and a failed assembly is reported but never blocks the
flight path: Phase 2D must be able to fail without grounding a working aircraft.
Nothing in the physics, control or force path consults the assembly.

## 8. Second configuration

`GroundVehicleRuntime` is a 900 kg `RigidBody3D` that owns its own
`VehicleAssembly` and three scene-instance modules
(`ground.engine` → `power.shaft`, `ground.drive` → force along -Z,
`ground.steering` → yaw torque). It reads a `.tres` definition
(`resources/vehicle_definitions/ground_buggy.tres`) saved by
`tools/build_2d_resources.gd` and loaded at runtime, so serialization is
exercised for real.

The proof that matters: `vehicle_assembly.gd` contains no vehicle-specific
branch. The same class assembles a 1200 kg helicopter with four adopted nodes
and a 900 kg buggy with three created nodes, different profiles, different rig
maps, and no shared module ids.
