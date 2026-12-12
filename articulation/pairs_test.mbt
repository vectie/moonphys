///|
test "prescribed capsule contacts use both sole endpoints and preserve rest energy" {
  let sole : @articulation.PairShape = Capsule(
    0,
    @geometry.vec3(-0.1, 0, -0.1),
    @geometry.vec3(0.1, 0, -0.1),
    0.02,
  )
  let tree = @articulation.Tree::new([root()], [], [], pairs=[
    { a: None, b: sole, sliding: true, },
  ])
  let start = body(0.1)
  let contacts = tree.forward(start).contacts()
  assert_eq(contacts.length(), 2)
  assert_true((contacts[0].distance + 0.02).abs() < 1.0e-12)
  let mut x = start
  for _ in 0..<80 {
    x = tree.step(x, [], 0.005)
  }
  assert_true((x.q[2] - 0.12).abs() < 5.0e-6)
  assert_true(x.v[2].abs() < 1.0e-5)
}

///|
test "prescribed box and capsule contacts respect the self-collision selector" {
  let cap : @articulation.PairShape = Capsule(
    1,
    @geometry.vec3(0.55, 0, 0),
    @geometry.vec3(0.55, 0.1, 0),
    0.1,
  )
  let tree = @articulation.Tree::new(
    [root(), { ..root(), parent: 0, }],
    [],
    [],
    pairs=[{ a: Some(Solid(cube(0))), b: cap, sliding: false, }],
  )
  let pose = tree.forward(body(1))
  let hits = pose.contacts()
  assert_eq(hits.length(), 1)
  assert_true((hits[0].distance + 0.05).abs() < 1.0e-5)
  assert_true(hits[0].normal.x > 0.99)
  assert_eq(pose.contacts(self_collision=false).length(), 0)
}
