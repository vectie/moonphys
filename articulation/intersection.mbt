///|
priv struct Witness {
  delta : @geometry.Vec3
  midpoint : @geometry.Vec3
}

///|
fn sample(a : Collider, b : Collider, d : @geometry.Vec3) -> Witness {
  let x = a.support(d)
  let y = b.support(d.scale(-1))
  { delta: x.sub(y), midpoint: x.add(y).scale(0.5), }
}

///|
/// GJK simplex reduction. Newest support is always first. Only faces
/// incident to that support can separate the new simplex from the origin.
fn intersect(a : Collider, b : Collider) -> Contact? {
  let initial = b.center.sub(a.center)
  let mut d = if initial.length_squared() > 1.0e-24 { initial } else { ex }
  let mut simplex : Array[Witness] = []
  for _ in 0..<32 {
    let x = sample(a, b, d)
    if x.delta.dot(d) <= 0 {
      return None
    }
    let xo = x.delta.scale(-1)
    match simplex {
      [] => {
        simplex = [x]
        d = xo
      }
      [y] => {
        let xy = y.delta.sub(x.delta)
        d = xy.cross(xo).cross(xy)
        if d.length_squared() < 1.0e-28 {
          d = if xy.x.abs() < xy.y.abs() { xy.cross(ex) } else { xy.cross(ey) }
          if d.length_squared() < 1.0e-28 {
            return None
          }
        }
        simplex = [x, y]
      }
      [y, z] => {
        let xy = y.delta.sub(x.delta)
        let xz = z.delta.sub(x.delta)
        let n = xy.cross(xz)
        if n.cross(xz).dot(xo) > 0 {
          simplex = [x, z]
          d = xz.cross(xo).cross(xz)
        } else if xy.cross(n).dot(xo) > 0 {
          simplex = [x, y]
          d = xy.cross(xo).cross(xy)
        } else if n.dot(xo) > 0 {
          simplex = [x, y, z]
          d = n
        } else {
          simplex = [x, z, y]
          d = n.scale(-1)
        }
      }
      [y, z, w] => {
        let mut inside = true
        for (j, k, l) in [(y, z, w), (z, w, y), (w, y, z)] {
          let axis = j.delta.sub(x.delta).cross(k.delta.sub(x.delta))
          let flipped = axis.dot(l.delta.sub(x.delta)) > 0
          let n = if flipped { axis.scale(-1) } else { axis }
          if n.dot(xo) > 1.0e-15 {
            simplex = if flipped { [x, k, j] } else { [x, j, k] }
            d = n
            inside = false
            break
          }
        }
        if inside {
          return penetration(a, b, [x, y, z, w])
        }
      }
      _ => return None
    }
    let length = d.length()
    if length < 1.0e-20 {
      return None
    }
    d = d.scale(1 / length)
  }
  None
}

///|
priv struct Face {
  i : Int32
  j : Int32
  k : Int32
  normal : @geometry.Vec3
  distance : Double
}

///|
fn face(
  points : Array[Witness],
  faces : Array[Face],
  i : Int32,
  j : Int32,
  k : Int32,
  opposite : Int32,
) -> Unit {
  let p = points[i].delta
  let n = points[j].delta.sub(p).cross(points[k].delta.sub(p))
  let len = n.length()
  if len < 1.0e-15 {
    return
  }
  let flip = if opposite >= 0 {
    n.dot(points[opposite].delta.sub(p)) > 0
  } else {
    p.dot(n) < 0
  }
  let normal = n.scale(if flip { -1 / len } else { 1 / len })
  faces.push({
    i,
    j: if flip {
      k
    } else {
      j
    },
    k: if flip {
      j
    } else {
      k
    },
    normal,
    distance: normal.dot(p),
  })
}

///|
/// Expand the closest face until its plane reaches the convex boundary.
/// Interpolate the two witness points using the same barycentric weights
/// as the projection in Minkowski space.
fn penetration(a : Collider, b : Collider, points : Array[Witness]) -> Contact? {
  let mut faces = []
  face(points, faces, 0, 1, 2, 3)
  face(points, faces, 1, 2, 3, 0)
  face(points, faces, 2, 3, 0, 1)
  face(points, faces, 3, 0, 1, 2)
  for iter in 0..<48 {
    if faces.is_empty() || faces.length() > 256 {
      return None
    }
    let mut best = faces[0]
    for f in faces {
      if f.distance < best.distance {
        best = f
      }
    }
    let v = sample(a, b, best.normal)
    if iter == 47 || best.normal.dot(v.delta) - best.distance < 1.0e-7 {
      if best.distance <= 0 {
        return None
      }
      let x = points[best.i]
      let y = points[best.j]
      let z = points[best.k]
      let xy = y.delta.sub(x.delta)
      let xz = z.delta.sub(x.delta)
      let xp = best.normal.scale(best.distance).sub(x.delta)
      let area = best.normal.dot(xy.cross(xz))
      let s = best.normal.dot(xp.cross(xz)) / area
      let t = best.normal.dot(xy.cross(xp)) / area
      let point = x.midpoint
        .scale(1 - s - t)
        .add(y.midpoint.scale(s))
        .add(z.midpoint.scale(t))
      return Some({
        a: a.link,
        b: b.link,
        point,
        normal: best.normal,
        distance: -best.distance,
      })
    }
    let edges : Array[(Int32, Int32)] = []
    let kept = []
    for f in faces {
      if f.normal.dot(v.delta) <= f.distance + 1.0e-12 {
        kept.push(f)
        continue
      }
      for (i, j) in [(f.i, f.j), (f.j, f.k), (f.k, f.i)] {
        if edges.search((j, i)) is Some(k) {
          ignore(edges.remove(k))
        } else {
          edges.push((i, j))
        }
      }
    }
    let next = points.length()
    points.push(v)
    for (i, j) in edges {
      face(points, kept, i, j, next, -1)
    }
    faces = kept
  }
  None
}
