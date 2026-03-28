# DexArm USD Digital Twin - Implementation Plan

## Goal
Create a physics-enabled USD (Universal Scene Description) digital twin of the DexArm
robot with collision geometry, Newton physics solver, and physics materials for
NVIDIA Isaac Sim simulation.

---

## Architecture Overview

```
USD/
├── DexArm.usda                  # Main composed stage (references all below)
├── DexArm_physics_scene.usda    # PhysicsScene + solver config (Newton/PhysX)
├── DexArm_materials.usda        # Physics materials (friction, restitution)
├── DexArm_robot.usda            # Articulation: links, joints, collision meshes
├── DexArm_isaac_sim.py          # Python loader script for Isaac Sim
└── urdf-to-usd/                 # AgentSkill for reusable URDF->USD conversion
    ├── SKILL.md
    ├── scripts/
    │   └── convert.py
    └── references/
        └── REFERENCE.md
```

---

## Steps (Parallelizable via Agents)

### Step 1: Physics Scene & Solver (Agent A)
**File:** `DexArm_physics_scene.usda`
- Define `PhysicsScene` prim with Newton (PhysX GPU) solver
- Configure solver iterations (position: 16, velocity: 1)
- Set gravity vector (0, 0, -9.81)
- Set simulation time step (1/60s for Isaac Sim default)
- Enable GPU dynamics and broadphase
- Configure contact/rest offsets for collision detection

### Step 2: Physics Materials (Agent B)
**File:** `DexArm_materials.usda`
- Define `PhysicsMaterial` for robot body (PLA/ABS plastic)
  - Static friction: 0.5, Dynamic friction: 0.4, Restitution: 0.1
- Define `PhysicsMaterial` for gripper fingers (rubber-like)
  - Static friction: 1.0, Dynamic friction: 0.8, Restitution: 0.01
- Define `PhysicsMaterial` for metal joints
  - Static friction: 0.3, Dynamic friction: 0.2, Restitution: 0.05
- Bind materials to appropriate collision meshes

### Step 3: Robot Articulation & Collision Bodies (Agent C - largest task)
**File:** `DexArm_robot.usda`
- Map all 20 URDF links to USD Xform prims with:
  - `PhysicsRigidBodyAPI` (mass, inertia, center of mass)
  - `PhysicsCollisionAPI` on mesh geometry
  - `PhysxCollisionAPI` (contact/rest offsets)
  - Visual mesh references to `../URDF/STL/*.stl`
  - Collision mesh references (same STLs, or simplified)
- Map all 18 URDF joints to USD physics joints:
  - Revolute joints with limits, damping, stiffness
  - Fixed joints for gripper base attachments
  - Continuous joint for gripper axis rotation
  - Joint drives (position/velocity targets for Isaac Sim control)
- Set `PhysicsArticulationRootAPI` on root link (B_Fix)
- Configure mass properties per link (estimated from mesh volume)

### Step 4: Main Composed Stage (Agent D)
**File:** `DexArm.usda`
- Set up USD stage metadata (upAxis: Z, metersPerUnit: 1.0)
- Reference/sublayer the physics scene, materials, and robot files
- Add a ground plane with collision for testing
- Set default prim for Isaac Sim import

### Step 5: Isaac Sim Loader Script (Agent E)
**File:** `DexArm_isaac_sim.py`
- Python script using `omni.isaac.core` and `omni.isaac.urdf`
- Load the composed USD stage
- Configure articulation controller
- Set up joint position/velocity targets
- Add contact reporter for gripper fingers
- Optional: camera sensor attachment

### Step 6: AgentSkill Definition (Agent F)
**Directory:** `urdf-to-usd/`
- Create `SKILL.md` following agentskills.io spec
- Reusable skill for converting any URDF to physics-enabled USD
- Include convert.py script using `pxr` (OpenUSD) Python bindings
- Reference docs for customization

---

## Key Technical Details

### URDF-to-USD Joint Mapping
| URDF Joint         | USD Joint Type          | Drive Type |
|--------------------|------------------------|------------|
| `revolute`         | `PhysicsRevoluteJoint` | Position   |
| `continuous`       | `PhysicsRevoluteJoint` | Velocity   |
| `fixed`            | `PhysicsFixedJoint`    | N/A        |
| `mimic` (revolute) | Revolute + Tendon/API  | Mimic      |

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
- **Steps 1, 2, 5, 6** can run in parallel (independent files)
- **Step 3** is the critical path (largest, most complex)
- **Step 4** depends on Steps 1-3 completing (composition layer)
- Total: 6 agents, 4 parallel + 1 sequential + 1 independent
