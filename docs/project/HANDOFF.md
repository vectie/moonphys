# MoonPhys Engineering Handoff

Use this guide when picking up development, interface maintenance, or verification work in `vectie/moonphys@0.2.0`.

## Entry Points

- **Module manifest**: [moon.mod](../../moon.mod) declares `vectie/moonphys@0.2.0` and its single module dependency `vectie/moonnum@0.1.0`.
- **Workspace config**: [moon.work](../../moon.work) mounts `.` and `../moonnum`. Keep `moonnum` checked out as a sibling directory before running Moon commands.
- **Root package**: [moon.pkg](../../moon.pkg), `*.mbt`, `*_methods.mbt`, and [pkg.generated.mbti](../../pkg.generated.mbti).
- **Articulation subpackage**: [articulation/README.md](../../articulation/README.md), [articulation/moon.pkg](../../articulation/moon.pkg), and [articulation/pkg.generated.mbti](../../articulation/pkg.generated.mbti).
- **Review subpackage**: [review/moon.pkg](../../review/moon.pkg), [review/model_metadata.mbt](../../review/model_metadata.mbt), and [review/pkg.generated.mbti](../../review/pkg.generated.mbti).
- **Contracts and history**: [PRODUCT_CONTRACT.md](../PRODUCT_CONTRACT.md), [ARCHITECTURE.md](../ARCHITECTURE.md), [MIGRATION.md](../../MIGRATION.md), and [AGENTS.md](../../AGENTS.md).

## Verification Commands

Run these commands from the repository root with `../moonnum` present:

```sh
moon check --target all
moon test
moon test --target all articulation
moon info && moon fmt
```

Inspect `git diff` on all three `pkg.generated.mbti` files after running `moon info && moon fmt` to verify whether public signatures changed.

## Operational and Development Notes

- **Dependency direction**: Preserve `MoonMoon -> MoonPhys -> MoonNum`. Never import MoonMoon, MoonRobo, UI packages, hardware SDKs, MuJoCo, Python, or training libraries into MoonPhys.
- **Immutable provenance archive**: `docs/provenance/` contains non-compiled byte-for-byte `.source` snapshots and `manifest.json` from the MoonMoon extraction. Treat those files as read-only historical records.
- **Compatibility facades**: Public struct field names, enum cases, JSON schemas, labeled arguments, and default values are compatibility contracts for MoonMoon's generated forwarding facades. Downstream callers accessing `CollisionShapeKind` through those facades must write the type-qualified constructor name (`CollisionShapeKind::SphereShape`, `CapsuleShape`, `BoxShape`).
- **Articulation input constraints**: Pass finite SI values to `Tree::new`, `Tree::forward`, and `Tree::step`, with parent-first link ordering and at most 512 links and 128 scalar hinges. Avoid passing the same geometry as both automatic `pads`/`hulls` and explicit `pairs`.
- **Discrete contact limits**: `articulation` treats meshes as convex hulls and has no continuous collision detection, so high-speed contacts can tunnel if time steps are too large.
- **Test layout**: Root tests live in `moonphys_test.mbt`, `angular_and_collision_test.mbt`, `joint_support_test.mbt`, `motion_review_test.mbt`, `world_contacts_test.mbt`, and `world_hinge_replay_test.mbt`. Subpackage tests live in `articulation/*_test.mbt` and `review/model_metadata_test.mbt`.
