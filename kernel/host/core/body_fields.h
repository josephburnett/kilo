// The one body model's fields, for the laptop: included inside a namespace that has `BodyModel` (core.cpp's
// float one, the Pi's; exact.cpp's double one).
// The one body model, its fields named as protocol/spec.toml's [model] keys ([model.correction]'s without
// their table; the LEG_* params as the model has them). Each gait's numbers in the gaits' order.
#define B(label, member) KC_MEMBER(BodyModel, label, member)
#define S(member) KC_MEMBER(BodyModel, #member, member)
const kc_field kBody[] = {
    S(l1_mm), S(l2_mm), S(foot_r_mm), S(length_mm), S(track_mm), S(stand_com_x_mm),
    B("body.grams", body.grams), B("body.x", body.x), B("body.y", body.y), B("body.z", body.z),
    B("battery.grams", battery.grams), B("battery.x", battery.x), B("battery.y", battery.y), B("battery.z", battery.z),
    B("pi.grams", pi.grams), B("pi.x", pi.x), B("pi.y", pi.y), B("pi.z", pi.z),
    S(upper_leg_g), S(upper_leg_at), S(lower_leg_g), S(lower_leg_at), S(servo_lag_ms), S(servo_tau_ms),
    S(slew_deg_per_tick), S(reach_frac), S(knee_max_deg), S(com_dx_mm), S(com_dy_mm), S(com_dz_mm),
    B("sag_deg_per_kg_cm", sag_deg_per_kgcm), S(leg_dz_mm), S(imu_pitch_deg), S(imu_roll_deg),
    S(servo_lag_d_ms), S(servo_tau_d_ms), S(servo_give), S(sway_pitch_hz), S(sway_pitch_damp), S(sway_roll_hz),
    S(sway_roll_damp), S(tripod_lean_deg), S(czp), S(reseated_rb_shoulder_czp), S(servo_dir), S(a2p_x1000), S(b_us),
    S(pulse_us), S(hold_kgcm), S(hold_over_s), S(link_ms), S(on_back_pitch_deg), S(on_back_roll_deg), S(rear_shank_mm),
    B("tail.pivot_x_mm", tail.pivot_x), B("tail.pivot_z_mm", tail.pivot_z), B("tail.len_mm", tail.len),
    B("tail.droop_deg", tail.droop_deg), B("tail.axis_deg", tail.axis_deg), B("tail.sign", tail.sign),
    B("tail.g", tail.g), B("tail.com_frac", tail.com_frac), B("tail.servo_kgcm", tail.servo_kgcm),
    B("tail.mu", tail.mu),
    B("outline.rear_x_mm", outline.rear_x), B("outline.belly_z_mm", outline.belly_z),
    B("outline.haunch_z_mm", outline.haunch_z), B("outline.back_z_mm", outline.back_z),
    B("outline.pi_rear_x_mm", outline.pi_rear_x), B("outline.pi_top_z_mm", outline.pi_top_z),
    B("outline.top_half_width_mm", outline.top_half_width), B("outline.nose_x_mm", outline.nose_x),
    B("outline.nose_z_mm", outline.nose_z), B("outline.half_width_mm", outline.half_width),
    B("outline.hip_r_mm", outline.hip_r), B("outline.knee_r_mm", outline.knee_r),
    B("outline.floor_mu", outline.floor_mu), B("outline.leg_clear_mm", leg_clear_mm),
    B("head.neck_x_mm", head.neck_x_mm), B("head.neck_z_mm", head.neck_z_mm), B("head.len_mm", head.len_mm),
    B("head.half_width_mm", head.half_width_mm), B("head.pan_sign", head.pan_sign), B("head.ear_x_mm", head.ear_x_mm),
    B("head.ear_z_mm", head.ear_z_mm), B("head.chin_z_mm", head.chin_z_mm), B("head.g", head.g),
    B("head.com_x_mm", head.com_x_mm), B("head.com_z_mm", head.com_z_mm), S(frame_box_mm),
    B("contact.foot_mu", contact.foot_mu), B("contact.stiffness_g_s2", contact.stiffness_g_s2),
    B("contact.damping_g_s", contact.damping_g_s),
    B("ultrasonic_height_mm", sensor.height_mm), B("ultrasonic_floor_tilt_deg", sensor.floor_tilt_deg),
    S(ground_frac), S(steer_frac), S(turn_frac), S(yaw_dps), S(turn_yaw_dps), S(trot_rock_extra_ms),
};
#undef B
#undef S
