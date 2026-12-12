# MoonPhys Product Contract

## Component Class and Maturity

- **Module**: `vectie/moonphys@0.2.0`
- **Repository**: [vectie/moonphys](https://github.com/vectie/moonphys)
- **License**: Apache-2.0
- **Component Class**: Standalone portable physics library and typed physical review module in MoonBit.
- **Maturity**: Extracted from `vectie/moonmoon` with preserved algorithms, JSON schemas, and regression tests, plus the `articulation` subpackage for floating-base and fixed-base articulated tree dynamics. Published as a source repository and consumed locally via `moon.work` alongside `vectie/moonnum@0.1.0`. Not yet released on the Mooncakes registry.

## Owned Responsibilities

MoonPhys owns portable numerical physics primitives, articulated tree stepping, and typed physical readiness records:

- **Root package (`vectie/moonphys`)**:
  - Rigid-body kinematics, linear and angular dynamics, and wrench integration.
  - Collision shapes (`SphereShape`, `CapsuleShape`, `BoxShape`), contact manifolds, and heightfield worlds.
  - Distance constraints, hinge constraints, joint frames, and joint control.
  - Articulated kinematics, dynamic stability, support polygons, target tracking, replay traces, and motion-frame reviews.
  - Re-export of shared geometric primitives (`Vec3`, `Basis3`, `Transform3`) from `vectie/moonnum/geometry`.
- **Articulation package (`vectie/moonphys/articulation`)**:
  - Single floating-base or fixed-base articulated tree (`Tree`) with up to 128 scalar hinges and 512 links above an optional horizontal plane.
  - Forward kinematics, point Jacobians, velocity and gravity bias, and coupled generalized mass matrix Cholesky stepping (`Tree::forward`, `Tree::step`, `Tree::forces`).
  - Hinge servos with bounded force, armature, damping, friction loss, and joint stops.
  - Deterministic CPU contact stepping with Coulomb friction sweeps, penetration correction, sphere pads, convex hulls (GJK/EPA), and explicit solid or capsule contact pairs.
- **Review package (`vectie/moonphys/review`)**:
  - Typed, JSON-serializable `ModelMetadataInventory` and `PhysicalModelReadiness` records (`model_metadata_inventory`, `physical_model_readiness`) for checking link inertial and collision metadata completeness.
- **Provenance archive (`docs/provenance/`)**:
  - Immutable byte-for-byte extraction snapshots and SHA-256 manifest from MoonMoon (`MIGRATION.md`).

## Excluded Responsibilities

MoonPhys intentionally excludes the following layers and dependencies:

- No dependency on MoonMoon, MoonRobo, UI frameworks, terrain or mission catalogs, or robot hardware SDKs.
- No integration with MuJoCo, Python, LibTorch, GPU tensor kernels, reinforcement learning, or automatic differentiation.
- No general multi-body scene graph beyond a single articulated tree in `articulation`, and no soft bodies, tendons, concave triangle mesh contacts, continuous collision detection, or arbitrary equality constraints.
- No hardware qualification or numerical parity guarantee against external physics engines.

## Current Capability Matrix

| Package | Key Public Types and Functions | Scope |
| --- | --- | --- |
| `vectie/moonphys` | Rigid-body state, wrenches, heightfields, collision shapes, contacts, hinges, constraints, support and stability assessments, motion-frame review, traces | Portable explicit rigid-body simulation, world stepping, and typed review records |
| `vectie/moonphys/articulation` | `Tree`, `Link`, `Hinge`, `State`, `Motion`, `Frame`, `Pad`, `Hull`, `Pair`, `PairShape`, `Contact`, `orientation` | Coupled floating-base or fixed-base articulated dynamics with convex hull and capsule contacts |
| `vectie/moonphys/review` | `ModelMetadataInventory`, `PhysicalModelReadiness`, `model_metadata_inventory`, `physical_model_readiness` | Link collision and inertial metadata inventory and readiness checks with JSON serialization |

## Quick Start and Verification Commands

MoonPhys depends only on `vectie/moonnum@0.1.0`, resolved locally via `moon.work` (`["." , "../moonnum"]`).

Import the packages in `moon.pkg`:

```moonbit
import {
  "vectie/moonphys" @physics,
  "vectie/moonphys/articulation" @articulation,
  "vectie/moonphys/review" @review,
}
```

Run verification commands from the repository root with `../moonnum` checked out as a sibling directory:

```sh
moon check --target all
moon test
moon test --target all articulation
moon info && moon fmt
```

## Boundaries and Limitations

- **Dependency direction**: Strictly `MoonMoon -> MoonPhys -> MoonNum`. Shared vector and transform types are owned by `vectie/moonnum/geometry` and re-exported by MoonPhys so consumers share one canonical type identity.
- **Discrete contact stepping**: High-speed contacts in `articulation` can tunnel because continuous collision detection is absent. Meshes are treated as convex hulls.
- **Model bounds**: `articulation` supports one tree per `Tree` instance with at most 128 scalar hinges and 512 links. All state inputs must be finite SI values.
- **Calibration**: Solver behavior and state integration rules belong to MoonPhys and require calibration for each downstream use case.
- **Legacy facade note**: Consumers migrating through MoonMoon's forwarding facades must qualify `CollisionShapeKind` constructors with the enum type name (see [MIGRATION.md](../MIGRATION.md)).
