///|
/// Convex support map over local mesh vertices. An immutable hierarchy
/// accelerates exact directional extrema without triangulating the hull.
pub struct Hull {
  link : Int32
  priv bound : Bounds
}

///|
priv struct Bounds {
  center : @geometry.Vec3
  half : @geometry.Vec3
  parts : Parts
}

///|
priv enum Parts {
  Leaf(Array[@geometry.Vec3])
  Split(Bounds, Bounds)
}

///|
fn bounds(vertices : Array[@geometry.Vec3], depth : Int32) -> Bounds {
  let v = vertices[0]
  let mut x = v.x
  let mut y = v.y
  let mut z = v.z
  let mut xx = x
  let mut yy = y
  let mut zz = z
  for p in vertices {
    if p.x < x {
      x = p.x
    }
    if p.x > xx {
      xx = p.x
    }
    if p.y < y {
      y = p.y
    }
    if p.y > yy {
      yy = p.y
    }
    if p.z < z {
      z = p.z
    }
    if p.z > zz {
      zz = p.z
    }
  }
  let center = @geometry.vec3((x + xx) * 0.5, (y + yy) * 0.5, (z + zz) * 0.5)
  let half = @geometry.vec3(xx - center.x, yy - center.y, zz - center.z)
  if vertices.length() <= 24 || depth >= 24 {
    return { center, half, parts: Leaf(vertices), }
  }
  let axis = if half.x >= half.y && half.x >= half.z {
    ex
  } else if half.y >= half.z {
    ey
  } else {
    ez
  }
  let threshold = axis.dot(center)
  let a = []
  let b = []
  for p in vertices {
    if axis.dot(p) < threshold {
      a.push(p)
    } else {
      b.push(p)
    }
  }
  if a.is_empty() || b.is_empty() {
    return { center, half, parts: Leaf(vertices), }
  }
  { center, half, parts: Split(bounds(a, depth + 1), bounds(b, depth + 1)), }
}

///|
/// Supply points in the coordinates of the owning link.
pub fn Hull::new(link : Int32, vertices : Array[@geometry.Vec3]) -> Hull raise {
  guard link >= 0 &&
    vertices.length() >= 3 &&
    vertices.length() <= 1500000 &&
    vertices.all(p => valid_vector(p) && p.length_squared() < 1.0e12) else {
    fail("invalid convex hull")
  }
  { link, bound: bounds(vertices.copy(), 0), }
}

///|
fn Bounds::upper(b : Bounds, d : @geometry.Vec3) -> Double {
  d.dot(b.center) +
  d.x.abs() * b.half.x +
  d.y.abs() * b.half.y +
  d.z.abs() * b.half.z
}

///|
fn Bounds::extreme(
  b : Bounds,
  d : @geometry.Vec3,
  seed : @geometry.Vec3,
) -> @geometry.Vec3 {
  match b.parts {
    Leaf(vs) => {
      let mut p = seed
      let mut max = d.dot(p)
      for v in vs {
        let projection = v.dot(d)
        if projection > max {
          max = projection
          p = v
        }
      }
      p
    }
    Split(l, r) => {
      let (a, b) = if l.upper(d) > r.upper(d) { (l, r) } else { (r, l) }
      let best = if a.upper(d) > seed.dot(d) {
        a.extreme(d, seed)
      } else {
        seed
      }
      if b.upper(d) > best.dot(d) {
        b.extreme(d, best)
      } else {
        best
      }
    }
  }
}

///|
fn rotate_back(r : @geometry.Basis3, d : @geometry.Vec3) -> @geometry.Vec3 {
  @geometry.vec3(
    r.xx * d.x + r.yx * d.y + r.zx * d.z,
    r.xy * d.x + r.yy * d.y + r.zy * d.z,
    r.xz * d.x + r.yz * d.y + r.zz * d.z,
  )
}

///|
/// Return a world-space vertex furthest along the requested direction.
pub fn Hull::support(
  self : Hull,
  pose : @geometry.Transform3,
  d : @geometry.Vec3,
) -> @geometry.Vec3 {
  let mut b = self.bound
  while b.parts is Split(left, _) {
    b = left
  }
  guard b.parts is Leaf(vs) else { abort("invalid bounds") }
  pose.transform_point(self.bound.extreme(rotate_back(pose.basis, d), vs[0]))
}

///|
priv struct Collider {
  link : Int32
  center : @geometry.Vec3
  half : @geometry.Vec3
  pose : @geometry.Transform3
  hull : Hull?
  segment : @geometry.Vec3
  radius : Double
}

///|
fn Collider::support(c : Collider, d : @geometry.Vec3) -> @geometry.Vec3 {
  match c.hull {
    Some(h) => h.support(c.pose, d)
    None => {
      let p = if c.segment.dot(d) > 0 {
        c.center.add(c.segment)
      } else {
        c.center.sub(c.segment)
      }
      p.add(@geometry.normalized_axis(d).scale(c.radius))
    }
  }
}

///|
fn Motion::mesh_contacts(
  m : Motion,
  out : Array[Contact],
  margin : Double,
  self_collision : Bool,
) -> Unit {
  if m.tree.hulls.is_empty() {
    return
  }
  let colliders : Array[Collider] = []
  if self_collision {
    for p in m.tree.pads {
      if p.radius <= 0 {
        continue
      }
      let pose = m.frames[p.link].pose
      colliders.push({
        link: p.link,
        pose,
        center: pose.transform_point(p.center),
        half: @geometry.vec3(p.radius, p.radius, p.radius),
        radius: p.radius,
        segment: zero,
        hull: None,
      })
    }
  }
  for h in m.tree.hulls {
    let pose = m.frames[h.link].pose
    let r = pose.basis
    let p = h.bound.half
    let half = @geometry.vec3(
      r.xx.abs() * p.x + r.xy.abs() * p.y + r.xz.abs() * p.z,
      r.yx.abs() * p.x + r.yy.abs() * p.y + r.yz.abs() * p.z,
      r.zx.abs() * p.x + r.zy.abs() * p.y + r.zz.abs() * p.z,
    )
    let center = pose.transform_point(h.bound.center)
    if m.tree.floor is Some(floor) && center.z - half.z <= floor + margin {
      let x = h.support(pose, ez.scale(-1))
      let gap = x.z - floor
      if gap <= margin {
        out.push({
          a: -1,
          b: h.link,
          point: @geometry.vec3(x.x, x.y, floor + gap * 0.5),
          normal: ez,
          distance: gap,
        })
      }
    }
    if !self_collision {
      continue
    }
    let this : Collider = {
      link: h.link,
      center,
      half,
      pose,
      hull: Some(h),
      segment: zero,
      radius: 0,
    }
    for other in colliders {
      if h.link == other.link ||
        m.tree.links[h.link].parent == other.link ||
        m.tree.links[other.link].parent == h.link {
        continue
      }
      let d = center.sub(other.center)
      if d.x.abs() >= half.x + other.half.x ||
        d.y.abs() >= half.y + other.half.y ||
        d.z.abs() >= half.z + other.half.z {
        continue
      }
      if intersect(other, this) is Some(contact) {
        out.push(contact)
      }
    }
    colliders.push(this)
  }
}
