///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldDynamicSupportFrame {
  frame_index : Int32
  time_s : Double
  body_count : Int32
  contact_count : Int32
  center_of_mass : Vec3
  center_of_mass_velocity : Vec3
  capture_point_assessment : CapturePointAssessment
  capture_support_recovery : SupportRecoveryCorrection
  status : String
}

///|
#derive(Debug, Eq, ToJson, FromJson)
pub(all) struct RigidBodyWorldDynamicSupportTrace {
  trace_id : String
  frame_count : Int32
  body_count : Int32
  contact_count : Int32
  capture_stable_frame_count : Int32
  review_frame_count : Int32
  worst_capture_margin_m : Double
  max_capture_recovery_shift_m : Double
  frames : Array[RigidBodyWorldDynamicSupportFrame]
  status : String
}

///|
fn rigid_body_world_dynamic_support_frame_status(
  assessment : CapturePointAssessment,
) -> String {
  if assessment.stable {
    "world-capture-point-stable"
  } else {
    "world-capture-point-review"
  }
}

///|
fn rigid_body_world_dynamic_support_trace_status(
  frame_count : Int32,
  review_count : Int32,
) -> String {
  if frame_count <= 0 {
    "world-dynamic-support-trace-empty"
  } else if review_count > 0 {
    "world-dynamic-support-trace-review"
  } else {
    "world-dynamic-support-trace-stable"
  }
}

///|
pub fn rigid_body_world_dynamic_support_frame(
  step : RigidBodyHeightfieldWorldStep,
) -> RigidBodyWorldDynamicSupportFrame {
  rigid_body_world_dynamic_support_frame_with_footprints(
    step,
    rigid_body_world_support_frame(step).footprints,
  )
}

///|
pub fn rigid_body_world_dynamic_support_frame_with_footprints(
  step : RigidBodyHeightfieldWorldStep,
  footprints : Array[SupportFootprint],
) -> RigidBodyWorldDynamicSupportFrame {
  rigid_body_world_dynamic_support_frame_with_targets(step, footprints, None)
}

///|
pub fn rigid_body_world_dynamic_support_frame_with_targets(
  step : RigidBodyHeightfieldWorldStep,
  footprints : Array[SupportFootprint],
  center_of_mass_target : RigidBodyWorldCenterOfMassTarget?,
) -> RigidBodyWorldDynamicSupportFrame {
  let target = rigid_body_world_center_of_mass_target_or_world(
    step.after,
    center_of_mass_target,
  )
  let support_frame = rigid_body_world_support_frame_with_targets(
    step,
    footprints,
    Some(target),
  )
  let center = target.center_of_mass
  let velocity = target.center_of_mass_velocity
  let assessment = capture_point_assessment(
    step.after.environment,
    center,
    velocity,
    support_frame.footprints,
    nominal_com_height_m=target.nominal_com_height_m,
  )
  let recovery = support_recovery_correction(
    assessment.capture_point,
    support_frame.footprints,
  )
  {
    frame_index: step.frame_index,
    time_s: step.time_s,
    body_count: step.body_count,
    contact_count: support_frame.contact_count,
    center_of_mass: center,
    center_of_mass_velocity: velocity,
    capture_point_assessment: assessment,
    capture_support_recovery: recovery,
    status: rigid_body_world_dynamic_support_frame_status(assessment),
  }
}

///|
fn rigid_body_world_dynamic_support_trace_from_frames(
  trace_id : String,
  body_count : Int32,
  steps : Array[RigidBodyHeightfieldWorldStep],
) -> RigidBodyWorldDynamicSupportTrace {
  let frames : Array[RigidBodyWorldDynamicSupportFrame] = []
  let mut contact_count = 0
  let mut stable_count = 0
  let mut review_count = 0
  let mut worst_margin = 0.0
  let mut max_recovery_shift = 0.0
  for index, step in steps {
    let frame = rigid_body_world_dynamic_support_frame(step)
    contact_count += frame.contact_count
    if frame.capture_point_assessment.stable {
      stable_count += 1
    } else {
      review_count += 1
    }
    if index == 0 ||
      frame.capture_point_assessment.capture_margin_m < worst_margin {
      worst_margin = frame.capture_point_assessment.capture_margin_m
    }
    if frame.capture_support_recovery.required_shift_m > max_recovery_shift {
      max_recovery_shift = frame.capture_support_recovery.required_shift_m
    }
    frames.push(frame)
  }
  {
    trace_id,
    frame_count: steps.length(),
    body_count,
    contact_count,
    capture_stable_frame_count: stable_count,
    review_frame_count: review_count,
    worst_capture_margin_m: worst_margin,
    max_capture_recovery_shift_m: max_recovery_shift,
    frames,
    status: rigid_body_world_dynamic_support_trace_status(
      frames.length(),
      review_count,
    ),
  }
}

///|
fn rigid_body_world_dynamic_support_trace_target_footprints(
  footprint_frames : Array[Array[SupportFootprint]],
  index : Int32,
) -> Array[SupportFootprint] {
  if index < footprint_frames.length() {
    footprint_frames[index]
  } else {
    []
  }
}

///|
fn rigid_body_world_dynamic_support_trace_from_footprint_frames(
  trace_id : String,
  body_count : Int32,
  steps : Array[RigidBodyHeightfieldWorldStep],
  footprint_frames : Array[Array[SupportFootprint]],
  center_of_mass_targets~ : Array[RigidBodyWorldCenterOfMassTarget] = [],
) -> RigidBodyWorldDynamicSupportTrace {
  let frames : Array[RigidBodyWorldDynamicSupportFrame] = []
  let mut contact_count = 0
  let mut stable_count = 0
  let mut review_count = 0
  let mut worst_margin = 0.0
  let mut max_recovery_shift = 0.0
  for index, step in steps {
    let target_footprints = rigid_body_world_dynamic_support_trace_target_footprints(
      footprint_frames, index,
    )
    let frame = if target_footprints.is_empty() {
      rigid_body_world_dynamic_support_frame(step)
    } else {
      rigid_body_world_dynamic_support_frame_with_targets(
        step,
        target_footprints,
        rigid_body_world_center_of_mass_target_frame(
          center_of_mass_targets, index,
        ),
      )
    }
    contact_count += frame.contact_count
    if frame.capture_point_assessment.stable {
      stable_count += 1
    } else {
      review_count += 1
    }
    if index == 0 ||
      frame.capture_point_assessment.capture_margin_m < worst_margin {
      worst_margin = frame.capture_point_assessment.capture_margin_m
    }
    if frame.capture_support_recovery.required_shift_m > max_recovery_shift {
      max_recovery_shift = frame.capture_support_recovery.required_shift_m
    }
    frames.push(frame)
  }
  {
    trace_id,
    frame_count: steps.length(),
    body_count,
    contact_count,
    capture_stable_frame_count: stable_count,
    review_frame_count: review_count,
    worst_capture_margin_m: worst_margin,
    max_capture_recovery_shift_m: max_recovery_shift,
    frames,
    status: rigid_body_world_dynamic_support_trace_status(
      frames.length(),
      review_count,
    ),
  }
}

///|
pub fn rigid_body_heightfield_world_dynamic_support_trace(
  trace : RigidBodyHeightfieldWorldTrace,
) -> RigidBodyWorldDynamicSupportTrace {
  rigid_body_world_dynamic_support_trace_from_frames(
    trace.trace_id,
    trace.final_world.bodies.length(),
    trace.frames,
  )
}

///|
pub fn rigid_body_heightfield_world_dynamic_support_trace_with_footprints(
  trace : RigidBodyHeightfieldWorldTrace,
  footprint_frames : Array[Array[SupportFootprint]],
) -> RigidBodyWorldDynamicSupportTrace {
  rigid_body_world_dynamic_support_trace_from_footprint_frames(
    trace.trace_id,
    trace.final_world.bodies.length(),
    trace.frames,
    footprint_frames,
  )
}

///|
pub fn rigid_body_heightfield_world_dynamic_support_trace_with_targets(
  trace : RigidBodyHeightfieldWorldTrace,
  footprint_frames : Array[Array[SupportFootprint]],
  center_of_mass_targets : Array[RigidBodyWorldCenterOfMassTarget],
) -> RigidBodyWorldDynamicSupportTrace {
  rigid_body_world_dynamic_support_trace_from_footprint_frames(
    trace.trace_id,
    trace.final_world.bodies.length(),
    trace.frames,
    footprint_frames,
    center_of_mass_targets~,
  )
}

///|
pub fn rigid_body_heightfield_world_hinge_motor_dynamic_support_trace(
  trace : RigidBodyHeightfieldWorldHingeMotorTrace,
) -> RigidBodyWorldDynamicSupportTrace {
  let steps : Array[RigidBodyHeightfieldWorldStep] = []
  for frame in trace.frames {
    steps.push(frame.world_step)
  }
  rigid_body_world_dynamic_support_trace_from_frames(
    trace.trace_id,
    trace.final_world.bodies.length(),
    steps,
  )
}

///|
pub fn rigid_body_heightfield_world_hinge_motor_dynamic_support_trace_with_footprints(
  trace : RigidBodyHeightfieldWorldHingeMotorTrace,
  footprint_frames : Array[Array[SupportFootprint]],
) -> RigidBodyWorldDynamicSupportTrace {
  let steps : Array[RigidBodyHeightfieldWorldStep] = []
  for frame in trace.frames {
    steps.push(frame.world_step)
  }
  rigid_body_world_dynamic_support_trace_from_footprint_frames(
    trace.trace_id,
    trace.final_world.bodies.length(),
    steps,
    footprint_frames,
  )
}

///|
pub fn rigid_body_heightfield_world_hinge_motor_dynamic_support_trace_with_targets(
  trace : RigidBodyHeightfieldWorldHingeMotorTrace,
  footprint_frames : Array[Array[SupportFootprint]],
  center_of_mass_targets : Array[RigidBodyWorldCenterOfMassTarget],
) -> RigidBodyWorldDynamicSupportTrace {
  let steps : Array[RigidBodyHeightfieldWorldStep] = []
  for frame in trace.frames {
    steps.push(frame.world_step)
  }
  rigid_body_world_dynamic_support_trace_from_footprint_frames(
    trace.trace_id,
    trace.final_world.bodies.length(),
    steps,
    footprint_frames,
    center_of_mass_targets~,
  )
}
