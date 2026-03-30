# DexArm USD Digital Twin - Implementation Plan

## Goal
Create a physics-enabled USD digital twin of the DexArm robot with collision
geometry, Newton physics solver, and physics materials for NVIDIA Isaac Sim.

**Approach:** Agents write Python scripts using the `pxr` OpenUSD API to
programmatically build the USD scene — not hand-authored USDA.

---

## Architecture Overview

```
USD/
├── build_scene.py               # Orchestrator: runs all builders, saves final .usda
├── build_physics_scene.py       # Agent A output: PhysicsScene + solver config
├── build_materials.py           # Agent B output: physics materials
├── build_robot.py               # Agent C output: links, joints, collision, articulation
├── build_ground.py              # Agent D output: ground plane + stage metadata
├── isaac_sim_loader.py          # Agent E output: Isaac Sim runtime loader
├── DexArm.usda                  # Generated output (from build_scene.py)
└── urdf-to-usd/                 # Agent F output: reusable AgentSkill
    ├── SKILL.md
    ├── scripts/
    │   └── convert.py
    └── references/
        └── REFERENCE.md
```

---

## Agent Token Budget Estimates

Each agent writes a Python script. Budgets estimated from code complexity.

| Agent | Script | Est. Lines | Est. Output Tokens | Est. Total Tokens (w/ prompt) | Parallel Group |
|-------|--------|------------|-------------------|-------------------------------|----------------|
| **A** | `build_physics_scene.py` | ~60 | ~1,200 | ~4,000 | Group 1 |
| **B** | `build_materials.py` | ~80 | ~1,600 | ~5,000 | Group 1 |
| **C** | `build_robot.py` | ~350 | ~7,000 | ~14,000 | Group 1 |
| **D** | `build_ground.py` + `build_scene.py` | ~80 | ~1,600 | ~5,000 | Group 2 (after A-C) |
| **E** | `isaac_sim_loader.py` | ~120 | ~2,400 | ~6,000 | Group 1 |
| **F** | `urdf-to-usd/` skill | ~200 | ~4,000 | ~8,000 | Group 1 |
| | | **~890** | **~17,800** | **~42,000** | |

### Budget Breakdown Rationale

**Agent A — Physics Scene (~4K tokens)**
Simple script: create stage, add PhysicsScene prim, set ~10 solver attributes.
Uses: `UsdPhysics.Scene`, `PhysxSchema.PhysxSceneAPI`

**Agent B — Materials (~5K tokens)**
3 material definitions (plastic, rubber, metal) with friction/restitution.
Uses: `UsdShade.Material`, `UsdPhysics.MaterialAPI`

**Agent C — Robot Articulation (~14K tokens) — CRITICAL PATH**
Largest script. Must map all 20 links and 18 joints from the URDF:
- Parse URDF XML for transforms, mesh paths, joint limits
- Create Xform hierarchy with RigidBodyAPI per link
- Add collision meshes with PhysicsCollisionAPI
- Create RevoluteJoint/FixedJoint prims with limits and drives
- Set ArticulationRootAPI on base link
- Handle mimic joints via joint drives
Uses: `UsdGeom`, `UsdPhysics`, `PhysxSchema`, `xml.etree`

**Agent D — Ground + Orchestrator (~5K tokens)**
Ground plane collider + `build_scene.py` that imports and runs A-C.
Uses: `UsdGeom.Mesh`, `UsdPhysics.CollisionAPI`

**Agent E — Isaac Sim Loader (~6K tokens)**
Runtime script for Isaac Sim: load USD, configure ArticulationController,
set joint targets, add contact sensor on gripper.
Uses: `omni.isaac.core`, `omni.isaac.core.articulations`

**Agent F — AgentSkill (~8K tokens)**
SKILL.md + generic `convert.py` that reads any URDF and builds USD.
More token-heavy due to documentation + generalized code.

---

## Steps (Execution Order)

### Group 1 — Parallel (Agents A, B, C, E, F)

#### Agent A: `build_physics_scene.py`
```
Writes a function: def build_physics_scene(stage) -> None
- UsdPhysics.Scene.Define() at /World/PhysicsScene
- PhysxSceneAPI: solver=TGS, posIter=16, velIter=1
- GPU dynamics, GPU broadphase
- Gravity (0, 0, -9.81)
- Timestep 1/60
- Contact/rest offsets
```

#### Agent B: `build_materials.py`
```
Writes a function: def build_materials(stage) -> dict[str, Sdf.Path]
- Returns map of material name -> prim path
- "plastic": staticFriction=0.5, dynamicFriction=0.4, restitution=0.1
- "rubber":  staticFriction=1.0, dynamicFriction=0.8, restitution=0.01
- "metal":   staticFriction=0.3, dynamicFriction=0.2, restitution=0.05
```

#### Agent C: `build_robot.py`
```
Writes a function: def build_robot(stage, materials: dict) -> None
- Parses ../URDF/DexArm.urdf via xml.etree.ElementTree
- For each <link>:
  - UsdGeom.Xform at /World/DexArm/{link_name}
  - UsdPhysics.RigidBodyAPI applied
  - UsdPhysics.MassAPI with estimated mass/inertia
  - Visual mesh: UsdGeom.Mesh referencing STL path
  - Collision mesh: UsdGeom.Mesh + PhysicsCollisionAPI + PhysxCollisionAPI
  - Bind appropriate physics material
- For each <joint>:
  - UsdPhysics.RevoluteJoint or FixedJoint
  - body0/body1 relationships
  - Joint limits from URDF <limit>
  - UsdPhysics.DriveAPI for position control
  - Damping=1e3, stiffness=1e4 (tunable)
- ArticulationRootAPI on /World/DexArm
- Mimic joints handled via matching drive targets in loader
```

#### Agent E: `isaac_sim_loader.py`
```
Standalone Isaac Sim script:
- SimulationApp setup
- Open/reference DexArm.usda
- Get ArticulationView for DexArm
- Set joint positions to home config
- Step simulation loop
- Contact sensor on gripper fingers
```

#### Agent F: `urdf-to-usd/` AgentSkill
```
SKILL.md (agentskills.io spec):
  name: urdf-to-usd
  description: Convert URDF robot descriptions to physics-enabled USD...
scripts/convert.py:
  - Generic version of Agent C's logic
  - CLI: python convert.py --urdf <path> --output <path.usda>
references/REFERENCE.md:
  - USD physics schema reference
  - Isaac Sim import guide
```

### Group 2 — Sequential (Agent D, after Group 1)

#### Agent D: `build_ground.py` + `build_scene.py`
```
build_ground.py:
  def build_ground(stage) -> None
  - Ground plane at z=0 with collision
  - 10x10m grid, PhysicsCollisionAPI

build_scene.py (orchestrator):
  - Usd.Stage.CreateNew("DexArm.usda")
  - Set upAxis=Z, metersPerUnit=1.0
  - Call build_physics_scene(stage)
  - materials = build_materials(stage)
  - build_robot(stage, materials)
  - build_ground(stage)
  - stage.SetDefaultPrim(world)
  - stage.GetRootLayer().Save()
```

---

## Key Technical Details

### URDF-to-USD Joint Mapping
| URDF Joint         | USD Joint Type          | Drive Type |
|--------------------|------------------------|------------|
| `revolute`         | `PhysicsRevoluteJoint` | Position   |
| `continuous`       | `PhysicsRevoluteJoint` | Velocity   |
| `fixed`            | `PhysicsFixedJoint`    | N/A        |
| `mimic` (revolute) | Revolute + Drive sync  | Position   |

### Estimated Mass Properties (from typical DexArm)
| Link          | Mass (kg) | Notes                  |
|---------------|-----------|------------------------|
| B_Fix         | 0.50      | Fixed base anchor      |
| B_Rot         | 0.35      | Rotating base          |
| In_1          | 0.15      | Inner arm segment 1    |
| Join          | 0.20      | Central joint block    |
| In_2          | 0.10      | Inner arm segment 2    |
| EE            | 0.12      | End effector mount     |
| Out_1         | 0.08      | Outer arm segment 1    |
| Out_2         | 0.05      | Outer arm segment 2    |
| GripperMount  | 0.08      | Gripper base plate     |
| GripperAxis   | 0.06      | Gripper rotation hub   |
| GripperFinger | 0.01 each | 15 finger segments     |

### Newton/PhysX Solver Settings for Isaac Sim
- Solver type: TGS (Temporal Gauss-Seidel)
- Position iterations: 16
- Velocity iterations: 1
- GPU dynamics: enabled
- Broadphase type: GPU
- Contact offset: 0.002 m
- Rest offset: 0.001 m
- Max depenetration velocity: 100.0
- Bounce threshold: 0.2

---

## Execution Strategy
- **Group 1:** Agents A, B, C, E, F launch in parallel (~14K max tokens)
- **Group 2:** Agent D runs after A-C complete (~5K tokens)
- **Total estimated:** ~42K tokens across all agents
- **Wall-clock bottleneck:** Agent C at ~14K tokens
