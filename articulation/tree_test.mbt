///|
fn root() -> @articulation.Link {
  let z = @geometry.vec3(0, 0, 0)
  let identity = @geometry.identity_basis3()
  {
    parent: -1,
    hinge: -1,
    offset: @geometry.transform3(identity, z),
    center: z,
    mass: 2,
    principal: identity,
    inertia: @geometry.vec3(1, 1, 1),
  }
}

///|
fn body(z : Double) -> @articulation.State {
  { q: [0, 0, z, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0], }
}

///|
test "free fall has exact semi-implicit velocities, inertial impulse and unit quaternion" {
  let t = @articulation.Tree::new([root()], [], [])
  let s = body(1)
  s.v[5] = 1
  let mut x = s
  for _ in 0..<100 {
    x = t.step(x, [], 0.005, root_force=@geometry.vec3(4, 0, 0))
  }
  assert_true((x.v[0] - 1).abs() < 1.0e-12)
  assert_true((x.v[2] + 4.905).abs() < 1.0e-12)
  assert_true((x.q[3] - @math.cos(0.25)).abs() < 1.0e-12)
  assert_eq(s.q[2], 1)
  assert_eq(s.v[0], 0)
}

///|
test "coupled hinge reacts against base and Jacobian tracks world point" {
  let arm = @geometry.vec3(0.75, 0, 0)
  let h : @articulation.Hinge = {
    axis: @geometry.vec3(0, 0, 1),
    anchor: @geometry.vec3(0, 0, 0),
    reference: 0,
    lower: -0.5,
    upper: 0.5,
    armature: 0.03,
    damping: 0,
    friction_loss: 0,
    kp: 100,
    kd: 1,
    min_force: -5,
    max_force: 5,
  }
  let t = @articulation.Tree::new(
    [root(), { ..root(), parent: 0, hinge: 0, center: arm, }],
    [h],
    [],
  )
  let s = body(1)
  s.q.push(0)
  s.v.push(0)
  assert_eq(t.forces(s, [1]), [5.0])
  let j = t.forward(s).jacobian(1, @geometry.vec3(0.75, 0, 1))
  assert_eq(j[6].y, 0.75)
  let mut x = t.step(s, [1], 0.005)
  assert_true(x.v[5] < 0 && x.v[6] > 0)
  assert_true((4.0 * x.v[1] + 2.0 * 0.75 * (x.v[5] + x.v[6])).abs() < 1.0e-12)
  for _ in 0..<500 {
    x = t.step(x, [1], 0.005)
  }
  assert_true((x.q[7] - 0.5).abs() < 1.0e-10)
}

///|
test "floor contact responds to friction and gravity" {
  let t = @articulation.Tree::new([root()], [], [
    { link: 0, center: @geometry.vec3(0, 0, 0), radius: 0.1, },
  ])
  let start = body(0.1)
  start.v[0] = 1
  let slide = t.step(start, [], 0.005, friction=0)
  let stick = t.step(start, [], 0.005, friction=1)
  assert_eq(slide.v[0], 1)
  assert_true(stick.v[0] < 1 && stick.q[2] == 0.1)
  assert_true(stick.v[4] > 0)
  assert_eq(t.forward(stick).contacts().length(), 1)
}

///|
test "reject malformed links and invalid state" {
  let t = @articulation.Tree::new([root()], [], [])
  let s = body(1)
  s.q[3] = 0
  try t.forward(s) catch {
    _ => ()
  } noraise {
    _ => fail("zero quaternion")
  }
  try @articulation.Tree::new([{ ..root(), parent: 0, }], [], []) catch {
    _ => ()
  } noraise {
    _ => fail("cycle")
  }
}
