# MoonPhys Architecture

`vectie/moonphys@0.2.0` is a portable MoonBit physics module structured around three packages with a single external module dependency, `vectie/moonnum@0.1.0`.

## Dependency Boundaries

Module dependencies flow in one direction:

```text
MoonMoon / downstream consumers
              |
              v
       vectie/moonphys
    (root, articulation, review)
              |
              v
    vectie/moonnum/geometry
```

Shared geometric primitives (`Vec3`, `Basis3`, `Transform3`) live in `vectie/moonnum/geometry` and are re-exported by the root package so callers share one canonical type identity. MoonPhys stays free of MoonMoon, MoonRobo, UI frameworks, robot hardware SDKs, MuJoCo, Python, and training backends. See [Product Contract](PRODUCT_CONTRACT.md) for the full responsibility boundary.

## Package Layout

### Root Package (`vectie/moonphys`)

Root files implement explicit rigid-body simulation, world stepping, and typed physical assessments. Most domain files pair core logic (`*.mbt`) with method wrappers (`*_methods.mbt`).

- **Geometry bridge**: `geometry.mbt` re-exports `Vec3`, `Basis3`, and `Transform3` from `vectie/moonnum/geometry`.
- **Body state and dynamics**: `environment.mbt`, `kinematics.mbt`, `rigid_body.mbt`, `rigid_body_wrench.mbt`, `angular_dynamics.mbt`, and `articulated_kinematics.mbt` handle linear and angular integration, wrenches, and articulated kinematics.
- **Collision and terrain**: `collision_shape.mbt`, `collision_contact.mbt`, `contact.mbt`, and `heightfield.mbt` model spheres, capsules, boxes, contact manifolds, and heightfield surfaces.
- **Constraints and joint control**: `rigid_body_constraint.mbt`, `rigid_body_hinge.mbt`, `rigid_body_joint_frame.mbt`, and `joint_control.mbt` solve distance constraints, hinge joints, joint frames, and actuator targets.
- **World stepping and evaluation**: `rigid_body_world.mbt` and its companion `rigid_body_world_*.mbt` files combine terrain, contacts, hinges, targets, envelopes, support polygons (`support.mbt`), dynamic stability (`dynamic_stability.mbt`), motion-frame reviews (`motion_frame_review.mbt`), and replay traces (`trace.mbt`, `rigid_body_trace.mbt`).

### Articulation Package (`vectie/moonphys/articulation`)

The `articulation` subpackage solves coupled dynamics for one floating-base or fixed-base articulated tree with up to 512 links and 128 scalar hinges above an optional horizontal plane. Details appear in [articulation/README.md](../articulation/README.md).

- **Model definition (`model.mbt`)**: Defines `Tree`, `Link`, `Hinge`, `State`, `Pad`, `Hull`, `Pair`, and `PairShape` in SI units with parent-first link ordering.
- **Forward kinematics (`kinematics.mbt`)**: `Tree::forward` computes link `Frame` poses, point Jacobians (`Motion::jacobian`), rotational and gravity bias (`Motion::bias`), and active `Contact` records.
- **Coupled dynamics (`dynamics.mbt`)**: `Tree::step` and `Tree::forces` assemble the generalized mass matrix from link Jacobians, factor it with Cholesky decomposition, and apply reflected armature, damping, friction loss, bounded position servos, and joint stops. Setting `fixed_root=true` eliminates the six base accelerations before factorization.
- **Contact geometry and solver (`hull.mbt`, `intersection.mbt`, `pairs.mbt`, `constraints.mbt`)**: Supports zero-radius or spherical pads, convex hulls backed by a local bounding hierarchy with GJK/EPA queries, and explicit solid or capsule pairs. Each step runs 12 Coulomb friction impulse sweeps followed by 8 position-only penetration correction sweeps.

### Review Package (`vectie/moonphys/review`)

The `review` subpackage (`model_metadata.mbt`, `derived_methods.mbt`) depends only on `moonbitlang/core/debug` and `moonbitlang/core/json`. It exposes `ModelMetadataInventory`, `PhysicalModelReadiness`, `model_metadata_inventory`, and `physical_model_readiness` to check whether links carry complete collision and inertial metadata before simulation.

## Data and Control Flow

1. **Pre-simulation readiness**: Callers can pass link names and metadata inventories into `vectie/moonphys/review` to obtain JSON-serializable readiness records and blocker lists.
2. **Rigid-body world stepping**: Callers assemble bodies, collision shapes, heightfields, constraints, and joint controls using root-package types. Stepping functions return updated states, contact manifolds, stability metrics, and trace records.
3. **Articulated tree stepping**: Callers pass a finite SI `State` (`q` with base position, wxyz quaternion, and joint angles, plus `v` with world linear, base-local angular, and joint rates) and hinge position targets into `Tree::step`. Stepping uses no hidden solver cache, so persisting model version, state, controls, time step, and friction reproduces a step deterministically.

## Public Interfaces and Compatibility

Generated interface files (`pkg.generated.mbti`, `articulation/pkg.generated.mbti`, `review/pkg.generated.mbti`) are the authoritative public API snapshots. Public record field names, enum constructors, JSON encodings, labeled arguments, and default values form the compatibility contract with `vectie/moonmoon` forwarding facades documented in [MIGRATION.md](../MIGRATION.md).
