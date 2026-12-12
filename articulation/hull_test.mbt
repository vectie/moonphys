///|
fn cube(i : Int32) -> @articulation.Hull raise {
  @articulation.Hull::new(
    i,
    Array::makei(32, j => {
      @geometry.vec3(
        if j % 2 == 0 {
          -0.5
        } else {
          0.5
        },
        if j / 2 % 2 == 0 {
          -0.5
        } else {
          0.5
        },
        if j / 4 % 2 == 0 {
          -0.5
        } else {
          0.5
        },
      )
    }),
  )
}

///|
test "convex support follows rotation and solves ground and nonadjacent contacts" {
  let h = cube(0)
  let pose = @geometry.transform3(
    @geometry.yaw_basis3(@math.PI / 4),
    @geometry.vec3(1, 0, 0),
  )
  assert_true(
    (h.support(pose, @geometry.vec3(1, 0, 0)).x - 1 - 0.5.sqrt()).abs() <
    1.0e-12,
  )
  let t = @articulation.Tree::new([root()], [], [], hulls=[h])
  let x = body(0.49)
  let ground = t.forward(x).contacts()
  assert_eq(ground.length(), 1)
  assert_true((ground[0].distance + 0.01).abs() < 1.0e-10)
  let corrected = t.step(x, [], 0.005)
  assert_true(corrected.q[2] > x.q[2])
  assert_true(corrected.v[2] <= 0.0)
  for separation in [0.8, 1.1] {
    let other = {
      ..root(),
      parent: 1,
      offset: @geometry.transform3(
        @geometry.identity_basis3(),
        @geometry.vec3(separation, 0, 0),
      ),
    }
    let pair = @articulation.Tree::new(
      [root(), { ..root(), parent: 0, }, other],
      [],
      [],
      hulls=[h, cube(2)],
    )
    let motion = pair.forward(body(2))
    let contacts = motion.contacts()
    if separation > 1 {
      assert_eq(contacts.length(), 0)
    } else {
      assert_eq(contacts.length(), 1)
      assert_true((contacts[0].distance + 0.2).abs() < 1.0e-9)
      assert_true(contacts[0].normal.x > 0.999)
      assert_eq(motion.contacts(self_collision=false).length(), 0)
    }
  }
}
