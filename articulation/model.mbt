///|
/// Floating base followed by fixed and scalar revolute links in parent-first
/// order. Distances are metres, rotation is active, inertias are about the COM.
pub(all) struct Link {
  parent : Int32
  hinge : Int32
  offset : @geometry.Transform3
  center : @geometry.Vec3
  mass : Double
  principal : @geometry.Basis3
  inertia : @geometry.Vec3
}

///|
/// The axis and anchor are in link coordinates. Limits are in radians.
pub(all) struct Hinge {
  axis : @geometry.Vec3
  anchor : @geometry.Vec3
  reference : Double
  lower : Double
  upper : Double
  armature : Double
  damping : Double
  friction_loss : Double
  kp : Double
  kd : Double
  min_force : Double
  max_force : Double
}

///|
/// Sphere attached to a link. A zero radius specifies a contact point.
pub(all) struct Pad {
  link : Int32
  center : @geometry.Vec3
  radius : Double
}

///|
/// Generalized coordinates [xyz, wxyz, hinge angles] and velocities
/// [world linear, base-local angular, hinge rates].
pub(all) struct State {
  q : Array[Double]
  v : Array[Double]
}

///|
/// Parent-first mass properties and collision supports. Ground is a +Z plane.
/// All input arrays are copied at construction.
pub struct Tree {
  links : Array[Link]
  hinges : Array[Hinge]
  pads : Array[Pad]
  hulls : Array[Hull]
  pairs : Array[Pair]
  gravity : @geometry.Vec3
  floor : Double?
  fixed_root : Bool
  priv paths : Array[Array[Int32]]
}

///|
pub(all) struct Frame {
  pose : @geometry.Transform3
  velocity : @geometry.Vec3
  angular : @geometry.Vec3
  acceleration_bias : @geometry.Vec3
  angular_bias : @geometry.Vec3
}

///|
pub struct Motion {
  frames : Array[Frame]
  priv axes : Array[@geometry.Vec3]
  priv pivots : Array[@geometry.Vec3]
  priv tree : Tree
}

///|
pub(all) struct Contact {
  a : Int32
  b : Int32
  point : @geometry.Vec3
  normal : @geometry.Vec3
  distance : Double
}

///|
let zero : @geometry.Vec3 = @geometry.vec3(0, 0, 0)

///|
let ex : @geometry.Vec3 = @geometry.vec3(1, 0, 0)

///|
let ey : @geometry.Vec3 = @geometry.vec3(0, 1, 0)

///|
let ez : @geometry.Vec3 = @geometry.vec3(0, 0, 1)

///|
fn finite(x : Double) -> Bool {
  !x.is_inf() && !x.is_nan()
}

///|
fn valid_vector(v : @geometry.Vec3) -> Bool {
  finite(v.x) && finite(v.y) && finite(v.z)
}

///|
fn rotation(r : @geometry.Basis3) -> Bool {
  let x = r.mul_vec3(ex)
  let y = r.mul_vec3(ey)
  let z = r.mul_vec3(ez)
  (x.length_squared() - 1).abs() < 1.0e-7 &&
  (y.length_squared() - 1).abs() < 1.0e-7 &&
  x.dot(y).abs() < 1.0e-7 &&
  x.cross(y).sub(z).length_squared() < 1.0e-14
}

///|
/// Construct a validated floating body tree. Parent and hinge indices start
/// at zero. The base has parent -1 and fixed links have hinge -1.
pub fn Tree::new(
  links : Array[Link],
  hinges : Array[Hinge],
  pads : Array[Pad],
  hulls~ : Array[Hull] = [],
  pairs~ : Array[Pair] = [],
  gravity~ : @geometry.Vec3 = @geometry.vec3(0, 0, -9.81),
  fixed_root~ : Bool = false,
  floor~ : Double? = Some(0.0),
) -> Tree raise {
  guard links.length() > 0 &&
    links.length() <= 512 &&
    hinges.length() <= 128 &&
    valid_vector(gravity) &&
    pads.length() <= 2048 &&
    hulls.length() <= 512 &&
    pairs.length() <= 4096 &&
    pairs.all(p => p.valid(links.length(), floor)) &&
    hulls.all(h => h.link >= 0 && h.link < links.length()) &&
    floor.map(finite).unwrap_or(true) else {
    fail("invalid tree dimensions or environment")
  }
  let used = Array::make(hinges.length(), false)
  let paths : Array[Array[Int32]] = []
  for i, link in links {
    guard (if i == 0 {
        link.parent == -1 && link.hinge == -1 && link.mass > 0
      } else {
        link.parent >= 0 && link.parent < i
      }) &&
      link.hinge >= -1 &&
      link.hinge < hinges.length() &&
      finite(link.mass) &&
      link.mass >= 0 &&
      valid_vector(link.center) &&
      valid_vector(link.offset.translation) &&
      rotation(link.offset.basis) &&
      rotation(link.principal) &&
      valid_vector(link.inertia) &&
      [link.inertia.x, link.inertia.y, link.inertia.z].all(d => {
        if link.mass == 0 {
          d == 0
        } else {
          d > 0
        }
      }) else {
      fail("invalid link or inertia at index \{i}")
    }
    let path = if i == 0 {
      [0, 1, 2, 3, 4, 5]
    } else {
      paths[link.parent].copy()
    }
    if link.hinge >= 0 {
      guard !used[link.hinge] else { fail("duplicate hinge") }
      used[link.hinge] = true
      path.push(6 + link.hinge)
    }
    paths.push(path)
  }
  for i, h in hinges {
    guard used[i] &&
      valid_vector(h.anchor) &&
      (h.axis.length_squared() - 1).abs() < 1.0e-7 &&
      [
        h.reference,
        h.lower,
        h.upper,
        h.armature,
        h.damping,
        h.friction_loss,
        h.kp,
        h.kd,
        h.min_force,
        h.max_force,
      ].all(finite) &&
      h.lower < h.upper &&
      h.min_force <= 0 &&
      h.max_force >= 0 &&
      [h.armature, h.damping, h.friction_loss, h.kp, h.kd].all(v => v >= 0) else {
      fail("invalid or unused hinge at index \{i}")
    }
  }
  for pad in pads {
    guard pad.link >= 0 &&
      pad.link < links.length() &&
      valid_vector(pad.center) &&
      finite(pad.radius) &&
      pad.radius >= 0 else {
      fail("invalid contact support")
    }
  }
  {
    links: links.copy(),
    hinges: hinges.copy(),
    pads: pads.copy(),
    hulls: hulls.copy(),
    pairs: pairs.copy(),
    gravity,
    floor,
    fixed_root,
    paths,
  }
}
