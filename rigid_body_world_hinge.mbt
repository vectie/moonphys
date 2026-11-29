///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldHingeJointResolution {
  joint_id : String
  before_a : RigidBodyMotionState
  before_b : RigidBodyMotionState
  assessment : RigidBodyHingeJointAssessment
  after_a : RigidBodyMotionState
  after_b : RigidBodyMotionState
  correction_a_rad : Vec3
  correction_b_rad : Vec3
  velocity_delta_a_rad_s : Vec3
  velocity_delta_b_rad_s : Vec3
  status : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldHingeConstraintFrame {
  world_id : String
  hinge_constraint_count : Int32
  resolved_hinge_constraint_count : Int32
  review_count : Int32
  max_position_error_m : Double
  max_angular_error_rad : Double
  linear_impulse_ns : Double
  angular_impulse_nms : Double
  resolutions : Array[RigidBodyWorldHingeJointResolution]
  before : RigidBodyHeightfieldWorld
  after : RigidBodyHeightfieldWorld
  status : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldHingeMotorStep {
  joint_id : String
  motor_step : JointMotorFrameStep
  axis : Vec3
  angle_delta_rad : Double
  velocity_delta_rad_s : Double
  before_a : RigidBodyMotionState
  before_b : RigidBodyMotionState
  after_a : RigidBodyMotionState
  after_b : RigidBodyMotionState
  status : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldHingeMotorFrame {
  world_id : String
  motor_frame : JointMotorFrame
  driven_joint_count : Int32
  review_count : Int32
  max_abs_angle_delta_rad : Double
  max_abs_velocity_delta_rad_s : Double
  steps : Array[RigidBodyWorldHingeMotorStep]
  before : RigidBodyHeightfieldWorld
  driven : RigidBodyHeightfieldWorld
  hinge_constraint_resolution : RigidBodyWorldHingeConstraintFrame
  after : RigidBodyHeightfieldWorld
  status : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldHingeMotorTrace {
  trace_id : String
  frame_count : Int32
  driven_joint_count : Int32
  review_count : Int32
  max_abs_angle_delta_rad : Double
  max_abs_velocity_delta_rad_s : Double
  initial_world : RigidBodyHeightfieldWorld
  frames : Array[RigidBodyWorldHingeMotorFrame]
  final_world : RigidBodyHeightfieldWorld
  status : String
  note : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyHeightfieldWorldHingeMotorStep {
  frame_index : Int32
  time_s : Double
  dt_s : Double
  before : RigidBodyHeightfieldWorld
  motor_frame : JointMotorFrame
  motor_drive : RigidBodyWorldHingeMotorFrame
  world_step : RigidBodyHeightfieldWorldStep
  after : RigidBodyHeightfieldWorld
  driven_joint_count : Int32
  contact_count : Int32
  resolved_hinge_constraint_count : Int32
  review_count : Int32
  status : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyHeightfieldWorldHingeMotorTrace {
  trace_id : String
  heightfield_id : String
  frame_count : Int32
  motor_frame_count : Int32
  driven_joint_count : Int32
  contact_count : Int32
  resolved_hinge_constraint_count : Int32
  review_count : Int32
  initial_world : RigidBodyHeightfieldWorld
  frames : Array[RigidBodyHeightfieldWorldHingeMotorStep]
  final_world : RigidBodyHeightfieldWorld
  status : String
  note : String
}

///|
fn angular_correction_basis(correction_rad : Vec3) -> Basis3 {
  let angle = correction_rad.length()
  if angle > 0.0 {
    axis_angle_basis3(correction_rad.scale(1.0 / angle), angle)
  } else {
    identity_basis3()
  }
}

///|
fn corrected_motion_state(
  state : RigidBodyMotionState,
  linear_after : RigidBodyState,
  correction_rad : Vec3,
  velocity_delta_rad_s : Vec3,
) -> RigidBodyMotionState {
  let correction = angular_correction_basis(correction_rad)
  {
    body_id: state.body_id,
    linear: linear_after,
    angular: {
      body_id: state.angular.body_id,
      orientation: correction.mul_basis3(state.angular.orientation),
      angular_velocity_rad_s: state.angular.angular_velocity_rad_s.add(
        velocity_delta_rad_s,
      ),
    },
  }
}

///|
fn rigid_body_world_hinge_status(
  assessment : RigidBodyHingeJointAssessment,
) -> String {
  if assessment.status.contains("review") {
    "world-hinge-review"
  } else if assessment.status == "hinge-joint-correction-estimated" {
    "world-hinge-resolved"
  } else {
    "world-hinge-satisfied"
  }
}

///|
fn rigid_body_world_hinge_resolution(
  joint : RigidBodyHingeJointConstraint,
  body_a : RigidBodyJointFrameBody,
  body_b : RigidBodyJointFrameBody,
) -> RigidBodyWorldHingeJointResolution {
  let assessment = rigid_body_hinge_joint_assessment(
    joint,
    body_a.state,
    body_a.inertia,
    body_b.state,
    body_b.inertia,
  )
  let status = rigid_body_world_hinge_status(assessment)
  let after_a = if status == "world-hinge-resolved" {
    corrected_motion_state(
      body_a.state,
      assessment.position.after_a,
      assessment.axis.correction_a_rad,
      assessment.axis.velocity_delta_a_rad_s,
    )
  } else {
    body_a.state
  }
  let after_b = if status == "world-hinge-resolved" {
    corrected_motion_state(
      body_b.state,
      assessment.position.after_b,
      assessment.axis.correction_b_rad,
      assessment.axis.velocity_delta_b_rad_s,
    )
  } else {
    body_b.state
  }
  {
    joint_id: joint.joint_id,
    before_a: body_a.state,
    before_b: body_b.state,
    assessment,
    after_a,
    after_b,
    correction_a_rad: if status == "world-hinge-resolved" {
      assessment.axis.correction_a_rad
    } else {
      vec3(0.0, 0.0, 0.0)
    },
    correction_b_rad: if status == "world-hinge-resolved" {
      assessment.axis.correction_b_rad
    } else {
      vec3(0.0, 0.0, 0.0)
    },
    velocity_delta_a_rad_s: if status == "world-hinge-resolved" {
      assessment.axis.velocity_delta_a_rad_s
    } else {
      vec3(0.0, 0.0, 0.0)
    },
    velocity_delta_b_rad_s: if status == "world-hinge-resolved" {
      assessment.axis.velocity_delta_b_rad_s
    } else {
      vec3(0.0, 0.0, 0.0)
    },
    status,
  }
}

///|
fn rigid_body_world_motion_body_find_index(
  bodies : Array[RigidBodyJointFrameBody],
  body_id : String,
) -> Int32 {
  for index, body in bodies {
    if body.body_id == body_id {
      return index
    }
  }
  0 - 1
}

///|
fn rigid_body_world_motion_body_for_state(
  body_id : String,
) -> RigidBodyJointFrameBody {
  rigid_body_joint_frame_body(
    rigid_body_motion_state(
      body_id,
      0.0,
      0.0,
      vec3(0.0, 0.0, 0.0),
      vec3(0.0, 0.0, 0.0),
      identity_basis3(),
      vec3(0.0, 0.0, 0.0),
    ),
    rigid_body_inertia(body_id, vec3(0.0, 0.0, 0.0)),
  )
}

///|
fn rigid_body_world_motion_body(
  bodies : Array[RigidBodyJointFrameBody],
  body_id : String,
) -> RigidBodyJointFrameBody {
  let index = rigid_body_world_motion_body_find_index(bodies, body_id)
  if index >= 0 {
    bodies[index]
  } else {
    rigid_body_world_motion_body_for_state(body_id)
  }
}

///|
fn rigid_body_world_replace_motion_body(
  bodies : Array[RigidBodyJointFrameBody],
  state : RigidBodyMotionState,
) -> Unit {
  let index = rigid_body_world_motion_body_find_index(bodies, state.body_id)
  if index >= 0 {
    let body = bodies[index]
    bodies[index] = { body_id: state.body_id, state, inertia: body.inertia, }
  }
}

///|
fn rigid_body_world_sync_motion_bodies(
  world : RigidBodyHeightfieldWorld,
) -> Array[RigidBodyJointFrameBody] {
  let synced : Array[RigidBodyJointFrameBody] = []
  for motion in world.motion_bodies {
    let body_index = rigid_body_world_body_array_find_index(
      world.bodies,
      motion.body_id,
    )
    let linear = if body_index >= 0 {
      world.bodies[body_index].state
    } else {
      motion.state.linear
    }
    synced.push({
      body_id: motion.body_id,
      state: {
        body_id: motion.state.body_id,
        linear,
        angular: motion.state.angular,
      },
      inertia: motion.inertia,
    })
  }
  synced
}

///|
fn rigid_body_world_hinge_constraint_frame_status(
  resolved_count : Int32,
  review_count : Int32,
) -> String {
  if review_count > 0 {
    "world-hinge-constraint-review"
  } else if resolved_count > 0 {
    "world-hinge-constraint-resolved"
  } else {
    "world-hinge-constraint-satisfied"
  }
}

///|
fn rigid_body_world_hinge_joint(
  joints : Array[RigidBodyHingeJointConstraint],
  joint_id : String,
) -> RigidBodyHingeJointConstraint? {
  for joint in joints {
    if joint.joint_id == joint_id {
      return Some(joint)
    }
  }
  None
}

///|
fn rigid_body_world_hinge_motor_status(
  matched : Bool,
  motor_status : String,
  body_a_index : Int32,
  body_b_index : Int32,
) -> String {
  if !matched {
    "world-hinge-motor-missing-joint-review"
  } else if body_a_index < 0 || body_b_index < 0 {
    "world-hinge-motor-missing-body-review"
  } else if motor_status.contains("review") {
    "world-hinge-motor-command-review"
  } else {
    "world-hinge-motor-driven"
  }
}

///|
fn motion_state_with_motor_delta(
  state : RigidBodyMotionState,
  axis : Vec3,
  angle_delta_rad : Double,
  velocity_delta_rad_s : Double,
) -> RigidBodyMotionState {
  corrected_motion_state(
    state,
    state.linear,
    axis.scale(angle_delta_rad),
    axis.scale(velocity_delta_rad_s),
  )
}

///|
fn rigid_body_world_hinge_motor_step(
  joint : RigidBodyHingeJointConstraint?,
  motor_frame_step : JointMotorFrameStep,
  motion_bodies : Array[RigidBodyJointFrameBody],
) -> RigidBodyWorldHingeMotorStep {
  match joint {
    None => {
      let fallback = rigid_body_world_motion_body_for_state(
        motor_frame_step.command.joint_id,
      )
      {
        joint_id: motor_frame_step.command.joint_id,
        motor_step: motor_frame_step,
        axis: vec3(0.0, 0.0, 0.0),
        angle_delta_rad: 0.0,
        velocity_delta_rad_s: 0.0,
        before_a: fallback.state,
        before_b: fallback.state,
        after_a: fallback.state,
        after_b: fallback.state,
        status: rigid_body_world_hinge_motor_status(
          false,
          motor_frame_step.status,
          -1,
          -1,
        ),
      }
    }
    Some(hinge) => {
      let index_a = rigid_body_world_motion_body_find_index(
        motion_bodies,
        hinge.position.body_a_id,
      )
      let index_b = rigid_body_world_motion_body_find_index(
        motion_bodies,
        hinge.position.body_b_id,
      )
      let body_a = rigid_body_world_motion_body(
        motion_bodies,
        hinge.position.body_a_id,
      )
      let body_b = rigid_body_world_motion_body(
        motion_bodies,
        hinge.position.body_b_id,
      )
      let status = rigid_body_world_hinge_motor_status(
        true,
        motor_frame_step.status,
        index_a,
        index_b,
      )
      let axis = normalized_axis(
        body_a.state.angular.orientation.mul_vec3(hinge.axis.local_axis_a),
      )
      let angle_delta = motor_frame_step.motor_step.after.position_rad -
        motor_frame_step.motor_step.before.position_rad
      let velocity_delta = motor_frame_step.motor_step.after.velocity_rad_s -
        motor_frame_step.motor_step.before.velocity_rad_s
      let driven_b = if status == "world-hinge-motor-driven" ||
        status == "world-hinge-motor-command-review" {
        motion_state_with_motor_delta(
          body_b.state,
          axis,
          angle_delta,
          velocity_delta,
        )
      } else {
        body_b.state
      }
      {
        joint_id: hinge.joint_id,
        motor_step: motor_frame_step,
        axis,
        angle_delta_rad: if status == "world-hinge-motor-driven" ||
          status == "world-hinge-motor-command-review" {
          angle_delta
        } else {
          0.0
        },
        velocity_delta_rad_s: if status == "world-hinge-motor-driven" ||
          status == "world-hinge-motor-command-review" {
          velocity_delta
        } else {
          0.0
        },
        before_a: body_a.state,
        before_b: body_b.state,
        after_a: body_a.state,
        after_b: driven_b,
        status,
      }
    }
  }
}

///|
fn rigid_body_world_hinge_motor_frame_status(
  driven_count : Int32,
  review_count : Int32,
  hinge_resolution : RigidBodyWorldHingeConstraintFrame,
) -> String {
  if review_count > 0 || hinge_resolution.status.contains("review") {
    "world-hinge-motor-review"
  } else if driven_count > 0 {
    "world-hinge-motor-driven"
  } else {
    "world-hinge-motor-idle"
  }
}

///|
fn rigid_body_world_hinge_motor_trace_status(
  frame_count : Int32,
  driven_count : Int32,
  review_count : Int32,
) -> String {
  if frame_count == 0 {
    "world-hinge-motor-trace-empty"
  } else if review_count > 0 {
    "world-hinge-motor-trace-review"
  } else if driven_count > 0 {
    "world-hinge-motor-trace-driven"
  } else {
    "world-hinge-motor-trace-idle"
  }
}

///|
fn rigid_body_heightfield_world_hinge_motor_step_status(
  motor_drive : RigidBodyWorldHingeMotorFrame,
  world_step : RigidBodyHeightfieldWorldStep,
  review_count : Int32,
) -> String {
  if review_count > 0 {
    "world-heightfield-hinge-motor-review"
  } else if motor_drive.driven_joint_count > 0 && world_step.contact_count > 0 {
    "world-heightfield-hinge-motor-contact"
  } else if motor_drive.driven_joint_count > 0 {
    "world-heightfield-hinge-motor-driven"
  } else if world_step.contact_count > 0 {
    "world-heightfield-hinge-motor-passive-contact"
  } else {
    "world-heightfield-hinge-motor-idle"
  }
}

///|
fn rigid_body_heightfield_world_hinge_motor_trace_status(
  frame_count : Int32,
  motor_frame_count : Int32,
  driven_count : Int32,
  review_count : Int32,
) -> String {
  if frame_count == 0 {
    "world-heightfield-hinge-motor-trace-empty"
  } else if frame_count != motor_frame_count {
    "world-heightfield-hinge-motor-trace-truncated"
  } else if review_count > 0 {
    "world-heightfield-hinge-motor-trace-review"
  } else if driven_count > 0 {
    "world-heightfield-hinge-motor-trace-driven"
  } else {
    "world-heightfield-hinge-motor-trace-idle"
  }
}

///|
pub fn rigid_body_world_integrate_hinge_motors(
  world : RigidBodyHeightfieldWorld,
  motor_frame : JointMotorFrame,
) -> RigidBodyWorldHingeMotorFrame {
  let motion_bodies = rigid_body_world_sync_motion_bodies(world)
  let steps : Array[RigidBodyWorldHingeMotorStep] = []
  let mut driven_count = 0
  let mut review_count = 0
  let mut max_angle_delta = 0.0
  let mut max_velocity_delta = 0.0
  for motor_step in motor_frame.steps {
    let step = rigid_body_world_hinge_motor_step(
      rigid_body_world_hinge_joint(
        world.hinge_constraints,
        motor_step.command.joint_id,
      ),
      motor_step,
      motion_bodies,
    )
    if step.status == "world-hinge-motor-driven" {
      driven_count += 1
    } else if step.status.contains("review") {
      review_count += 1
    }
    let angle_delta = hinge_abs(step.angle_delta_rad)
    if angle_delta > max_angle_delta {
      max_angle_delta = angle_delta
    }
    let velocity_delta = hinge_abs(step.velocity_delta_rad_s)
    if velocity_delta > max_velocity_delta {
      max_velocity_delta = velocity_delta
    }
    if step.status == "world-hinge-motor-driven" ||
      step.status == "world-hinge-motor-command-review" {
      rigid_body_world_replace_motion_body(motion_bodies, step.after_b)
    }
    steps.push(step)
  }
  let driven_world = {
    world_id: world.world_id,
    environment: world.environment,
    material: world.material,
    heightfield_id: world.heightfield_id,
    bodies: world.bodies,
    constraints: world.constraints,
    motion_bodies,
    hinge_constraints: world.hinge_constraints,
  }
  let hinge_resolution = rigid_body_world_resolve_hinge_constraints(
    driven_world,
  )
  let after = hinge_resolution.after
  {
    world_id: world.world_id,
    motor_frame,
    driven_joint_count: driven_count,
    review_count,
    max_abs_angle_delta_rad: max_angle_delta,
    max_abs_velocity_delta_rad_s: max_velocity_delta,
    steps,
    before: world,
    driven: driven_world,
    hinge_constraint_resolution: hinge_resolution,
    after,
    status: rigid_body_world_hinge_motor_frame_status(
      driven_count, review_count, hinge_resolution,
    ),
  }
}

///|
pub fn rigid_body_heightfield_world_hinge_motor_step(
  world : RigidBodyHeightfieldWorld,
  field : Heightfield,
  motor_frame : JointMotorFrame,
  frame_index~ : Int32 = 0,
  time_s~ : Double = 0.0,
) -> RigidBodyHeightfieldWorldHingeMotorStep {
  let motor_drive = rigid_body_world_integrate_hinge_motors(world, motor_frame)
  let world_step = rigid_body_heightfield_world_step(
    motor_drive.after,
    field,
    motor_frame.dt_s,
    frame_index~,
    time_s~,
  )
  let review_count = motor_drive.review_count +
    motor_drive.hinge_constraint_resolution.review_count +
    world_step.review_count
  {
    frame_index,
    time_s,
    dt_s: motor_frame.dt_s,
    before: world,
    motor_frame,
    motor_drive,
    world_step,
    after: world_step.after,
    driven_joint_count: motor_drive.driven_joint_count,
    contact_count: world_step.contact_count,
    resolved_hinge_constraint_count: motor_drive.hinge_constraint_resolution.resolved_hinge_constraint_count +
    world_step.hinge_constraint_resolution.resolved_hinge_constraint_count,
    review_count,
    status: rigid_body_heightfield_world_hinge_motor_step_status(
      motor_drive, world_step, review_count,
    ),
  }
}

///|
pub fn rigid_body_heightfield_world_hinge_motor_trace(
  trace_id : String,
  initial_world : RigidBodyHeightfieldWorld,
  field : Heightfield,
  motor_frames : Array[JointMotorFrame],
  note~ : String = "",
) -> RigidBodyHeightfieldWorldHingeMotorTrace {
  let frames : Array[RigidBodyHeightfieldWorldHingeMotorStep] = []
  let mut world = initial_world
  let mut time_s = 0.0
  let mut driven_count = 0
  let mut contact_count = 0
  let mut resolved_hinge_count = 0
  let mut review_count = 0
  for index, motor_frame in motor_frames {
    let frame = rigid_body_heightfield_world_hinge_motor_step(
      world,
      field,
      motor_frame,
      frame_index=index,
      time_s~,
    )
    frames.push(frame)
    driven_count += frame.driven_joint_count
    contact_count += frame.contact_count
    resolved_hinge_count += frame.resolved_hinge_constraint_count
    review_count += frame.review_count
    world = frame.after
    time_s += motor_frame.dt_s
  }
  {
    trace_id,
    heightfield_id: field.field_id,
    frame_count: frames.length(),
    motor_frame_count: motor_frames.length(),
    driven_joint_count: driven_count,
    contact_count,
    resolved_hinge_constraint_count: resolved_hinge_count,
    review_count,
    initial_world,
    frames,
    final_world: world,
    status: rigid_body_heightfield_world_hinge_motor_trace_status(
      frames.length(),
      motor_frames.length(),
      driven_count,
      review_count,
    ),
    note,
  }
}

///|
pub fn rigid_body_world_integrate_hinge_motor_trace(
  trace_id : String,
  initial_world : RigidBodyHeightfieldWorld,
  motor_frames : Array[JointMotorFrame],
  note~ : String = "",
) -> RigidBodyWorldHingeMotorTrace {
  let frames : Array[RigidBodyWorldHingeMotorFrame] = []
  let mut world = initial_world
  let mut driven_count = 0
  let mut review_count = 0
  let mut max_angle_delta = 0.0
  let mut max_velocity_delta = 0.0
  for motor_frame in motor_frames {
    let frame = rigid_body_world_integrate_hinge_motors(world, motor_frame)
    frames.push(frame)
    driven_count += frame.driven_joint_count
    review_count += frame.review_count
    if frame.hinge_constraint_resolution.status.contains("review") {
      review_count += 1
    }
    if frame.max_abs_angle_delta_rad > max_angle_delta {
      max_angle_delta = frame.max_abs_angle_delta_rad
    }
    if frame.max_abs_velocity_delta_rad_s > max_velocity_delta {
      max_velocity_delta = frame.max_abs_velocity_delta_rad_s
    }
    world = frame.after
  }
  {
    trace_id,
    frame_count: frames.length(),
    driven_joint_count: driven_count,
    review_count,
    max_abs_angle_delta_rad: max_angle_delta,
    max_abs_velocity_delta_rad_s: max_velocity_delta,
    initial_world,
    frames,
    final_world: world,
    status: rigid_body_world_hinge_motor_trace_status(
      frames.length(),
      driven_count,
      review_count,
    ),
    note,
  }
}

///|
pub fn rigid_body_world_resolve_hinge_constraints(
  world : RigidBodyHeightfieldWorld,
) -> RigidBodyWorldHingeConstraintFrame {
  let motion_bodies = rigid_body_world_sync_motion_bodies(world)
  let linear_bodies : Array[RigidBodyWorldBody] = []
  for body in world.bodies {
    linear_bodies.push(body)
  }
  let resolutions : Array[RigidBodyWorldHingeJointResolution] = []
  let mut resolved_count = 0
  let mut review_count = 0
  let mut max_position_error = 0.0
  let mut max_angular_error = 0.0
  let mut linear_impulse = 0.0
  let mut angular_impulse = 0.0
  for joint in world.hinge_constraints {
    let body_a = rigid_body_world_motion_body(
      motion_bodies,
      joint.position.body_a_id,
    )
    let body_b = rigid_body_world_motion_body(
      motion_bodies,
      joint.position.body_b_id,
    )
    let resolution = rigid_body_world_hinge_resolution(joint, body_a, body_b)
    if resolution.assessment.position_error_m > max_position_error {
      max_position_error = resolution.assessment.position_error_m
    }
    if resolution.assessment.angular_error_rad > max_angular_error {
      max_angular_error = resolution.assessment.angular_error_rad
    }
    if resolution.status == "world-hinge-resolved" {
      resolved_count += 1
      linear_impulse += resolution.assessment.linear_impulse_ns
      angular_impulse += resolution.assessment.angular_impulse_nms
      rigid_body_world_replace_motion_body(motion_bodies, resolution.after_a)
      rigid_body_world_replace_motion_body(motion_bodies, resolution.after_b)
      let index_a = rigid_body_world_body_array_find_index(
        linear_bodies,
        resolution.after_a.body_id,
      )
      let index_b = rigid_body_world_body_array_find_index(
        linear_bodies,
        resolution.after_b.body_id,
      )
      if index_a >= 0 {
        rigid_body_world_replace_body(
          linear_bodies,
          index_a,
          resolution.after_a.linear,
        )
      }
      if index_b >= 0 {
        rigid_body_world_replace_body(
          linear_bodies,
          index_b,
          resolution.after_b.linear,
        )
      }
    } else if resolution.status.contains("review") {
      review_count += 1
    }
    resolutions.push(resolution)
  }
  let after = {
    world_id: world.world_id,
    environment: world.environment,
    material: world.material,
    heightfield_id: world.heightfield_id,
    bodies: linear_bodies,
    constraints: world.constraints,
    motion_bodies,
    hinge_constraints: world.hinge_constraints,
  }
  {
    world_id: world.world_id,
    hinge_constraint_count: world.hinge_constraints.length(),
    resolved_hinge_constraint_count: resolved_count,
    review_count,
    max_position_error_m: max_position_error,
    max_angular_error_rad: max_angular_error,
    linear_impulse_ns: linear_impulse,
    angular_impulse_nms: angular_impulse,
    resolutions,
    before: world,
    after,
    status: rigid_body_world_hinge_constraint_frame_status(
      resolved_count, review_count,
    ),
  }
}
