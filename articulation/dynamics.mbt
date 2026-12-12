///|
fn tensor(
  principal : @geometry.Basis3,
  diagonal : @geometry.Vec3,
  v : @geometry.Vec3,
) -> @geometry.Vec3 {
  let r = principal
  let x = diagonal.x * (r.xx * v.x + r.yx * v.y + r.zx * v.z)
  let y = diagonal.y * (r.xy * v.x + r.yy * v.y + r.zy * v.z)
  let z = diagonal.z * (r.xz * v.x + r.yz * v.y + r.zz * v.z)
  r.mul_vec3(@geometry.vec3(x, y, z))
}

///|
/// Project COM gravity and velocity bias into generalized coordinates and
/// accumulate the lower triangle of Jᵀ I J. Only ancestors contribute.
fn Motion::assemble(self : Motion, matrix : Array[Double]?) -> Array[Double] {
  let n = self.axes.length()
  let bias = Array::make(n, 0.0)
  let linear = Array::make(n, zero)
  for b, link in self.tree.links {
    if link.mass == 0 {
      continue
    }
    let frame = self.frames[b]
    let lever = frame.pose.basis.mul_vec3(link.center)
    let com = frame.pose.translation.add(lever)
    let principal = frame.pose.basis.mul_basis3(link.principal)
    let force = frame.point_bias(lever).sub(self.tree.gravity).scale(link.mass)
    let momentum = tensor(principal, link.inertia, frame.angular)
    let torque = tensor(principal, link.inertia, frame.angular_bias).add(
      frame.angular.cross(momentum),
    )
    let path = self.tree.paths[b]
    for i in path {
      linear[i] = self.column(com, i)
      bias[i] += linear[i].dot(force) + self.axes[i].dot(torque)
    }
    if matrix is Some(m) {
      for i in path {
        let angular = tensor(principal, link.inertia, self.axes[i])
        for j in path {
          if j <= i {
            m[i * n + j] += link.mass * linear[i].dot(linear[j]) +
              angular.dot(self.axes[j])
          }
        }
      }
    }
  }
  bias
}

///|
/// Gravity, gyroscopic and centrifugal generalized forces on the left hand
/// side of the equations of motion.
pub fn Motion::bias(self : Motion) -> Array[Double] {
  self.assemble(None)
}

///|
/// Generalized diagonal inertia at the current pose, including reflected
/// armature, for converting physical damping ratios to velocity gains.
pub fn Motion::hinge_inertia(self : Motion) -> Array[Double] {
  let n = self.axes.length()
  let m = Array::make(n * n, 0.0)
  ignore(self.assemble(Some(m)))
  Array::makei(self.tree.hinges.length(), i => {
    m[(i + 6) * (n + 1)] + self.tree.hinges[i].armature
  })
}

///|
fn cholesky(a : Array[Double], n : Int32) -> Unit raise {
  for i in 0..<n {
    for j in 0..<=i {
      let mut x = a[i * n + j]
      for k in 0..<j {
        x -= a[i * n + k] * a[j * n + k]
      }
      if i == j {
        guard x > 1.0e-14 && finite(x) else { fail("singular inertia") }
        a[i * n + i] = x.sqrt()
      } else {
        a[i * n + j] = x / a[j * n + j]
      }
    }
  }
}

///|
fn solve(a : Array[Double], r : Array[Double]) -> Array[Double] {
  let n = r.length()
  let y = r.copy()
  for i in 0..<n {
    let mut x = y[i]
    for k in 0..<i {
      x -= a[i * n + k] * y[k]
    }
    y[i] = x / a[i * n + i]
  }
  for d in 0..<n {
    let i = n - 1 - d
    let mut x = y[i]
    for k in (i + 1)..<n {
      x -= a[k * n + i] * y[k]
    }
    y[i] = x / a[i * n + i]
  }
  y
}

///|
fn clamp(v : Double, lo : Double, hi : Double) -> Double {
  if v < lo {
    lo
  } else if v > hi {
    hi
  } else {
    v
  }
}

///|
/// Saturated position servo forces, one per hinge.
pub fn Tree::forces(
  self : Tree,
  state : State,
  control : Array[Double],
) -> Array[Double] raise {
  let n = self.hinges.length()
  guard control.length() == n &&
    control.all(finite) &&
    state.q.length() == n + 7 &&
    state.v.length() == n + 6 &&
    state.q.all(finite) &&
    state.v.all(finite) else {
    fail("invalid servo state")
  }
  self.hinges.mapi((i, h) => {
    clamp(
      h.kp * (control[i] - state.q[7 + i]) - h.kd * state.v[6 + i],
      h.min_force,
      h.max_force,
    )
  })
}

///|
/// Advance a coupled floating tree. The external force acts at the root COM
/// in world coordinates. Velocities use implicit joint damping. Projected
/// contact impulses and joint stops act through the full inverse inertia.
pub fn Tree::step(
  self : Tree,
  state : State,
  control : Array[Double],
  dt : Double,
  friction~ : Double = 1.0,
  ground_friction? : Double,
  root_force~ : @geometry.Vec3 = @geometry.vec3(0, 0, 0),
  powered~ : Bool = true,
  self_collision~ : Bool = true,
) -> State raise {
  guard finite(dt) &&
    dt > 0 &&
    finite(friction) &&
    friction >= 0 &&
    ground_friction.map(x => finite(x) && x >= 0).unwrap_or(true) &&
    valid_vector(root_force) else {
    fail("invalid integration parameters")
  }
  let motion = self.forward(state)
  let n = state.v.length()
  let m = Array::make(n * n, 0.0)
  let rhs = motion.assemble(Some(m)).map(x => -dt * x)
  let torques = self.forces(state, control)
  for i, h in self.hinges {
    let j = i + 6
    let speed = state.v[j]
    let force = if powered { torques[i] } else { 0.0 }
    let damping = if powered && force > h.min_force && force < h.max_force {
      h.kd
    } else {
      0.0
    }
    m[j * n + j] += h.armature + dt * (h.damping + damping)
    rhs[j] += dt * (force - h.damping * speed)
  }
  let root = motion.frames[0].pose.transform_point(self.links[0].center)
  for i in 0..<6 {
    rhs[i] += dt * root_force.dot(motion.column(root, i))
  }
  if self.fixed_root {
    guard state.v[:6].iter().all(v => v == 0.0) else {
      fail("fixed root requires zero base velocity")
    }
    // Eliminate all base accelerations before the factorization. Constraint
    // impulses use the same restricted matrix and zero base columns.
    for i in 0..<6 {
      for j in 0..<n {
        m[i * n + j] = 0.0
        m[j * n + i] = 0.0
      }
      m[i * n + i] = 1.0
      rhs[i] = 0.0
    }
  }
  cholesky(m, n)
  let v = solve(m, rhs)
  for i in 0..<n {
    v[i] += state.v[i]
  }
  let drift = motion.constraints(
    state.q,
    v,
    m,
    dt,
    friction,
    ground_friction.unwrap_or(friction),
    self_collision,
  )
  let q = state.q.copy()
  for i in 0..<3 {
    q[i] += drift[i] * dt
  }
  if !self.fixed_root {
    spin(q, drift, dt)
  }
  for i in 0..<self.hinges.length() {
    q[7 + i] += drift[6 + i] * dt
  }
  guard q.all(finite) && v.all(finite) else {
    fail("nonfinite articulated dynamics")
  }
  { q, v, }
}
