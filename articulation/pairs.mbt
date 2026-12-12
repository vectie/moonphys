///|
/// A sphere is the degenerate case of a capsule with coincident endpoints.
/// Coordinates are relative to the owning link.
pub(all) enum PairShape {
  Capsule(Int32, @geometry.Vec3, @geometry.Vec3, Double)
  Solid(Hull)
}

///|
/// Explicit contacts bypass the automatic adjacency filter. None selects
/// the ground plane. Set sliding to false for a normal-only constraint.
pub(all) struct Pair {
  a : PairShape?
  b : PairShape
  sliding : Bool
}

///|
pub fn PairShape::owner(shape : PairShape) -> Int32 {
  match shape {
    Capsule(i, _, _, _) => i
    Solid(h) => h.link
  }
}

///|
fn PairShape::valid(shape : PairShape, n : Int32) -> Bool {
  guard shape.owner() >= 0 && shape.owner() < n else { return false }
  match shape {
    Capsule(_, p, q, r) =>
      valid_vector(p) && valid_vector(q) && finite(r) && r > 0
    Solid(_) => true
  }
}

///|
fn Pair::valid(pair : Pair, n : Int32, floor : Double?) -> Bool {
  if !pair.b.valid(n) {
    return false
  }
  match pair.a {
    None => floor is Some(_)
    Some(a) => a.valid(n) && a.owner() != pair.b.owner()
  }
}

///|
fn Motion::collider(m : Motion, shape : PairShape) -> Collider {
  let link = shape.owner()
  let pose = m.frames[link].pose
  let r = pose.basis
  match shape {
    Capsule(_, p, q, radius) => {
      let center = pose.transform_point(p.add(q).scale(0.5))
      let segment = r.mul_vec3(q.sub(p).scale(0.5))
      let half = @geometry.vec3(
        segment.x.abs() + radius,
        segment.y.abs() + radius,
        segment.z.abs() + radius,
      )
      { link, pose, center, segment, half, radius, hull: None, }
    }
    Solid(h) => {
      let p = h.bound.half
      let half = @geometry.vec3(
        r.xx.abs() * p.x + r.xy.abs() * p.y + r.xz.abs() * p.z,
        r.yx.abs() * p.x + r.yy.abs() * p.y + r.yz.abs() * p.z,
        r.zx.abs() * p.x + r.zy.abs() * p.y + r.zz.abs() * p.z,
      )
      {
        link,
        pose,
        center: pose.transform_point(h.bound.center),
        half,
        radius: 0,
        hull: Some(h),
        segment: zero,
      }
    }
  }
}

///|
pub fn PairShape::lowest(
  self : PairShape,
  pose : @geometry.Transform3,
) -> Double {
  match self {
    Capsule(_, a, b, r) =>
      pose.transform_point(a).z.min(pose.transform_point(b).z) - r
    Solid(h) => h.support(pose, ez.scale(-1)).z
  }
}

///|
fn Motion::paired_contacts(
  m : Motion,
  out : Array[Contact],
  margin : Double,
  self_collision : Bool,
  sliding : Bool,
) -> Unit {
  for p in m.tree.pairs {
    if p.sliding != sliding {
      continue
    }
    match p.a {
      None => {
        let floor = m.tree.floor.unwrap()
        let link = p.b.owner()
        let pose = m.frames[link].pose
        fn add(v : @geometry.Vec3, r : Double) -> Unit {
          let gap = v.z - r - floor
          if gap <= margin {
            out.push({
              a: -1,
              b: link,
              distance: gap,
              point: @geometry.vec3(v.x, v.y, floor + gap / 2),
              normal: ez,
            })
          }
        }
        match p.b {
          Capsule(_, a, b, r) => {
            add(pose.transform_point(a), r)
            if b != a {
              add(pose.transform_point(b), r)
            }
          }
          Solid(h) => add(h.support(pose, ez.scale(-1)), 0)
        }
      }
      Some(a) => {
        if !self_collision {
          continue
        }
        let x = m.collider(a)
        let y = m.collider(p.b)
        let d = x.center.sub(y.center)
        if d.x.abs() >= x.half.x + y.half.x ||
          d.y.abs() >= x.half.y + y.half.y ||
          d.z.abs() >= x.half.z + y.half.z {
          continue
        }
        if intersect(x, y) is Some(c) {
          out.push(c)
        }
      }
    }
  }
}
