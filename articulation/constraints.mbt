///|
/// Positions are midpoints of touching surfaces. Body -1 denotes the world.
/// Positive separations are included only within the supplied margin.
pub fn Motion::contacts(
  self : Motion,
  margin~ : Double = 0.0,
  self_collision~ : Bool = true,
) -> Array[Contact] {
  let contacts = self.standard_contacts(margin, self_collision)
  self.paired_contacts(contacts, margin, self_collision, true)
  self.paired_contacts(contacts, margin, self_collision, false)
  contacts
}

///|
fn Motion::standard_contacts(
  self : Motion,
  margin : Double,
  self_collision : Bool,
) -> Array[Contact] {
  let pads = self.tree.pads
  let contacts : Array[Contact] = []
  let positions = pads.map(p => {
    self.frames[p.link].pose.transform_point(p.center)
  })
  for i, p in pads {
    let x = positions[i]
    if self.tree.floor is Some(floor) {
      let gap = x.z - p.radius - floor
      if gap <= margin {
        contacts.push({
          a: -1,
          b: p.link,
          point: @geometry.vec3(x.x, x.y, floor + gap * 0.5),
          normal: ez,
          distance: gap,
        })
      }
    }
    if !self_collision || p.radius == 0 {
      continue
    }
    for j in 0..<i {
      let other = pads[j]
      if other.radius == 0 ||
        other.link == p.link ||
        self.tree.links[p.link].parent == other.link ||
        self.tree.links[other.link].parent == p.link {
        continue
      }
      let d = x.sub(positions[j])
      let r = p.radius + other.radius
      if d.length_squared() > (r + margin) * (r + margin) {
        continue
      }
      let len = d.length()
      let normal = if len > 1.0e-12 { d.scale(1 / len) } else { ex }
      contacts.push({
        a: other.link,
        b: p.link,
        point: x.sub(normal.scale(p.radius + (len - r) * 0.5)),
        normal,
        distance: len - r,
      })
    }
  }
  self.mesh_contacts(contacts, margin, self_collision)
  contacts
}

///|
fn dot(x : Array[Double], y : Array[Double]) -> Double {
  let mut d = 0.0
  for i in 0..<x.length() {
    d += x[i] * y[i]
  }
  d
}

///|
priv struct Constraint {
  axis : Array[Double]
  response : Array[Double]
  mass : Double
  mut impulse : Double
}

///|
fn constraint(m : Array[Double], axis : Array[Double]) -> Constraint {
  let response = solve(m, axis)
  let inverse = dot(axis, response)
  {
    axis,
    response,
    mass: if inverse > 1.0e-14 {
      1 / inverse
    } else {
      0.0
    },
    impulse: 0.0,
  }
}

///|
fn Constraint::trial(
  self : Constraint,
  v : Array[Double],
  target : Double,
) -> Double {
  self.impulse + (target - dot(self.axis, v)) * self.mass
}

///|
fn Constraint::apply(
  self : Constraint,
  v : Array[Double],
  impulse : Double,
) -> Unit {
  let delta = impulse - self.impulse
  if delta == 0 {
    return
  }
  for i in 0..<v.length() {
    v[i] += delta * self.response[i]
  }
  self.impulse = impulse
}

///|
fn Motion::contact_axis(
  self : Motion,
  m : Array[Double],
  c : Contact,
  dir : @geometry.Vec3,
) -> Constraint {
  let row = Array::make(self.axes.length(), 0.0)
  for i in self.tree.paths[c.b] {
    row[i] = dir.dot(self.column(c.point, i))
  }
  if c.a >= 0 {
    for i in self.tree.paths[c.a] {
      row[i] -= dir.dot(self.column(c.point, i))
    }
  }
  // Restrict the impulse Jacobian to the unconstrained hinge coordinates.
  if self.tree.fixed_root {
    for i in 0..<6 {
      row[i] = 0.0
    }
  }
  constraint(m, row)
}

///|
fn Motion::constraints(
  self : Motion,
  q : Array[Double],
  v : Array[Double],
  m : Array[Double],
  dt : Double,
  mu : Double,
  ground_mu : Double,
  self_collision : Bool,
) -> Array[Double] {
  let rows : Array[(Constraint, Constraint, Constraint, Double, Double)] = []
  let contacts = self.standard_contacts(0.003, self_collision)
  self.paired_contacts(contacts, 0.003, self_collision, true)
  let friction_end = contacts.length()
  self.paired_contacts(contacts, 0.003, self_collision, false)
  for index, c in contacts {
    let z = c.normal
    let x = if z.x.abs() < 0.8 {
      @geometry.normalized_axis(z.cross(ex))
    } else {
      @geometry.normalized_axis(z.cross(ey))
    }
    let y = z.cross(x)
    let target = if c.distance >= 0 {
      -c.distance / dt
    } else {
      -0.25 * c.distance / dt
    }
    rows.push(
      (
        self.contact_axis(m, c, z),
        self.contact_axis(m, c, x),
        self.contact_axis(m, c, y),
        target,
        if index >= friction_end {
          0.0
        } else if c.a < 0 {
          ground_mu
        } else {
          mu
        },
      ),
    )
  }
  let stops : Array[(Constraint, Double, Double, Double)] = []
  let loss : Array[(Constraint, Double)] = []
  for i, h in self.tree.hinges {
    let j = 6 + i
    let q0 = q[7 + i]
    let lo = (h.lower - q0) / dt
    let hi = (h.upper - q0) / dt
    if h.friction_loss > 0 || lo > v[j] - 1 || hi < v[j] + 1 || !rows.is_empty() {
      let axis = Array::make(v.length(), 0.0)
      axis[j] = 1
      let row = constraint(m, axis)
      if h.friction_loss > 0 {
        loss.push(({ ..row, impulse: 0.0, }, h.friction_loss * dt))
      }
      stops.push(
        (
          row,
          if lo > 0 {
            lo * 0.25
          } else {
            lo
          },
          if hi < 0 {
            hi * 0.25
          } else {
            hi
          },
          row.mass,
        ),
      )
    }
  }
  for _ in 0..<12 {
    for (row, limit) in loss {
      row.apply(v, clamp(row.trial(v, 0), -limit, limit))
    }
    for (normal, x, y, target, coefficient) in rows {
      let candidate = normal.trial(v, target.min(0.0))
      normal.apply(v, if candidate < 0 { 0.0 } else { candidate })
      let fx = x.trial(v, 0)
      let fy = y.trial(v, 0)
      let len = (fx * fx + fy * fy).sqrt()
      let limit = coefficient * normal.impulse
      let scale = if len > limit { limit / len } else { 1.0 }
      x.apply(v, fx * scale)
      y.apply(v, fy * scale)
    }
    for (row, lo, hi, mass) in stops {
      if mass <= 0 {
        continue
      }
      let free = dot(row.axis, v) - row.impulse / mass
      row.apply(v, (clamp(free, lo, hi) - free) * mass)
    }
  }
  // Remove overlap in the position update only. A model initialized with
  // penetrating feet must not gain kinetic energy from depenetration.
  if !rows.any(row => row.3 > 0) {
    return v
  }
  let drift = v.copy()
  for (normal, _, _, _, _) in rows {
    normal.impulse = 0
  }
  for (row, _, _, _) in stops {
    row.impulse = 0
  }
  for _ in 0..<8 {
    for (normal, _, _, target, _) in rows {
      let candidate = normal.trial(drift, target)
      normal.apply(drift, candidate.max(0.0))
    }
    for (row, lo, hi, mass) in stops {
      if mass <= 0 {
        continue
      }
      let free = dot(row.axis, drift) - row.impulse / mass
      row.apply(drift, (clamp(free, lo, hi) - free) * mass)
    }
  }
  drift
}
