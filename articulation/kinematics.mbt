///|
fn vector(x : Array[Double], start : Int32) -> @geometry.Vec3 {
  @geometry.vec3(x[start], x[start + 1], x[start + 2])
}

///|
/// Convert a nonzero scalar-first quaternion to an active rotation.
pub fn orientation(
  w : Double,
  x : Double,
  y : Double,
  z : Double,
) -> @geometry.Basis3 raise {
  let n = w * w + x * x + y * y + z * z
  guard finite(n) && n >= 1.0e-24 else {
    fail("invalid orientation quaternion")
  }
  let s = 2.0 / n
  {
    xx: 1 - s * (y * y + z * z),
    xy: s * (x * y - w * z),
    xz: s * (x * z + w * y),
    yx: s * (x * y + w * z),
    yy: 1 - s * (x * x + z * z),
    yz: s * (y * z - w * x),
    zx: s * (x * z - w * y),
    zy: s * (y * z + w * x),
    zz: 1 - s * (x * x + y * y),
  }
}

///|
fn spin(q : Array[Double], v : Array[Double], dt : Double) -> Unit raise {
  let r = vector(v, 3)
  let speed = r.length()
  let half = speed * dt * 0.5
  let d = r.scale(
    if speed < 1.0e-10 {
      dt * 0.5
    } else {
      @math.sin(half) / speed
    },
  )
  let s = @math.cos(half)
  let u = vector(q, 4)
  let w = q[3] * s - u.dot(d)
  let p = u.scale(s).add(d.scale(q[3])).add(u.cross(d))
  let norm = (w * w + p.length_squared()).sqrt()
  guard finite(norm) && norm > 1.0e-12 else { fail("orientation overflow") }
  q[3] = w / norm
  q[4] = p.x / norm
  q[5] = p.y / norm
  q[6] = p.z / norm
}

///|
fn Frame::point_bias(self : Frame, r : @geometry.Vec3) -> @geometry.Vec3 {
  self.acceleration_bias
  .add(self.angular_bias.cross(r))
  .add(self.angular.cross(self.angular.cross(r)))
}

///|
/// Compute world frames and convective acceleration in one outward pass.
/// Input arrays are never mutated.
pub fn Tree::forward(self : Tree, state : State) -> Motion raise {
  let q = state.q
  let v = state.v
  let n = 6 + self.hinges.length()
  guard q.length() == n + 1 && v.length() == n && q.all(finite) && v.all(finite) else {
    fail("invalid articulated state")
  }
  let root = orientation(q[3], q[4], q[5], q[6])
  let position = vector(q, 0)
  let frames : Array[Frame] = [
    {
      pose: @geometry.transform3(root, position),
      velocity: vector(v, 0),
      angular: root.mul_vec3(vector(v, 3)),
      acceleration_bias: zero,
      angular_bias: zero,
    },
  ]
  let axes = Array::make(n, zero)
  let pivots = Array::make(n, position)
  axes[3] = root.mul_vec3(ex)
  axes[4] = root.mul_vec3(ey)
  axes[5] = root.mul_vec3(ez)
  for i in 1..<self.links.length() {
    let link = self.links[i]
    let parent = frames[link.parent]
    let rest = parent.pose.compose(link.offset)
    let id = link.hinge
    let (basis, pivot, tail, relative) = if id >= 0 {
      let h = self.hinges[id]
      let axis = rest.basis.mul_vec3(h.axis)
      let anchor = rest.transform_point(h.anchor)
      let rot = rest.basis.mul_basis3(
        @geometry.axis_angle_basis3(h.axis, q[7 + id] - h.reference),
      )
      axes[6 + id] = axis
      pivots[6 + id] = anchor
      (rot, anchor, rot.mul_vec3(h.anchor).scale(-1), axis.scale(v[6 + id]))
    } else {
      (rest.basis, rest.translation, zero, zero)
    }
    let lever = pivot.sub(parent.pose.translation)
    let angular = parent.angular.add(relative)
    let angular_bias = parent.angular_bias.add(parent.angular.cross(relative))
    frames.push({
      pose: @geometry.transform3(basis, pivot.add(tail)),
      velocity: parent.velocity
      .add(parent.angular.cross(lever))
      .add(angular.cross(tail)),
      angular,
      acceleration_bias: parent
      .point_bias(lever)
      .add(angular_bias.cross(tail))
      .add(angular.cross(angular.cross(tail))),
      angular_bias,
    })
  }
  { frames, axes, pivots, tree: self, }
}

///|
fn Motion::column(
  self : Motion,
  point : @geometry.Vec3,
  j : Int32,
) -> @geometry.Vec3 {
  match j {
    0 => ex
    1 => ey
    2 => ez
    _ => self.axes[j].cross(point.sub(self.pivots[j]))
  }
}

///|
/// Columns of the world-space translational Jacobian, in velocity order.
pub fn Motion::jacobian(
  self : Motion,
  link : Int32,
  point : @geometry.Vec3,
) -> Array[@geometry.Vec3] raise {
  guard link >= 0 && link < self.frames.length() && valid_vector(point) else {
    fail("invalid point or link")
  }
  let row = Array::make(self.axes.length(), zero)
  for j in self.tree.paths[link] {
    row[j] = self.column(point, j)
  }
  row
}
