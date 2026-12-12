# Floating-base simulation

Import `vectie/moonphys/articulation` and `vectie/moonnum/geometry`.
Construct a `Tree` with a massive root at index zero, then append links in
parent-first order. A hinge index of −1 indicates a fixed child. Links
contain local poses, inertial centres, principal orientations and diagonal
inertias in SI units. A new state carries position, quaternion in wxyz
order, then joint angles. Velocities are world linear, base-local angular,
then joint rates. Inputs must be finite.

Use `Tree::forward` for the frame poses, point Jacobians, velocity and
gravity bias, and current contacts. `Tree::step` returns a fresh state.
Order the position targets by hinge, after any actuator remapping and
control clipping. For a replay, persist the model and solver version,
state, controls, time step, friction and enabled flags. No solver cache is
needed to reproduce a step.

Each step constructs a coupled generalized mass matrix from link Jacobians
and solves for velocity with a Cholesky factorization. The solver includes
rotational and convective bias, reflected armature, viscous damping,
bounded position servos and joint stops. It projects normal and tangent
impulses onto a Coulomb friction disk over 12 sweeps. Eight separate
position sweeps correct penetration without adding separation velocity.
Contact points may
be supplied as zero-radius pads. Sphere pads and convex meshes also support
nonadjacent pair contacts. Convex support queries use a local bounding
hierarchy. GJK tests intersection and EPA estimates penetration. Mesh-plane
contact uses the deepest support point.

Use the optional `pairs` argument to request selected contacts. A pair
can join two convex solids, two capsules or one of each. Set the first
shape to `None` for the ground. A horizontal capsule can contact the plane
at both ends. Set `sliding` to false for a normal-only constraint. When
using selected pairs, avoid also passing the same shapes as automatic
pads or hulls.

For a fixed mount set `fixed_root=true` in `Tree::new` and pass zero
base velocities. The integrator eliminates the six base accelerations
before factorization and restricts contact impulses to hinge coordinates.
The caller binds the initial pose and validates any attempted state changes.

The supported model is one floating or fixed-base tree with up to 128 scalar hinges and
512 links above an optional horizontal plane. A mesh represents its convex
hull. There is no concave triangle contact, continuous collision detection,
soft-body, tendon or arbitrary equality-constraint model. Discrete contacts
can tunnel at high speed. The versioned state and integration rules belong
to MoonPhys and require their own calibration for each use.

Run `moon test --target all articulation` from the module root.
