#include "robot_balance/balance_node.hpp"

#include <math.h>

#include "robot_balance/config.hpp"
#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

/*
  Two-wheel balance commissioning firmware (_new).
  Inspired by M创动工坊 / macolin007/mcdgf, commit fce0cbe12ae6b3b5d47ac5b12c97d7ae58bf952d.
  Uses the user's homework wiring and SimpleFOC 2.3.3, not the upstream drawings.
  STS3215 joints must already be mechanically supported / held in a fixed stance.
  No STS3215 packets are sent. This is balance from an upright pose, not self-righting.

  IMPORTANT: startup FOC alignment moves BOTH wheels before A is accepted.
  Support the chassis with wheels free, then hold it upright and still for IMU
  calibration. After Ready, L/R run short individual direction tests; A balances;
  X stops. See README_balance_new.md before putting the wheels on the floor.
*/

bool BalanceNode::driving() const { return armed_ || test_wheel_ != 0; }
void BalanceNode::stop_motors(const char* reason) {
  const bool wasDriving = driving();
  disable_drive_enables(); // Cut power-stage enable before any library or serial call.
  if (left_linked_) {
    left_motor_.disable();
    left_motor_.controller = MotionControlType::torque;
    left_motor_.target = 0;
    left_motor_.voltage.q = left_motor_.voltage.d = 0;
  }
  if (right_linked_) {
    right_motor_.disable();
    right_motor_.controller = MotionControlType::torque;
    right_motor_.target = 0;
    right_motor_.voltage.q = right_motor_.voltage.d = 0;
  }
  armed_ = false;
  test_wheel_ = 0;
  test_speed_rad_s_ = 0.0f;
  finish_body_id_trial(reason);
  controller_.stop();
  if (wasDriving) Serial.printf("STOP: %s\n", reason);
}
void BalanceNode::latch_fault(const char* reason) {
  stop_motors(reason);
  if (!fault_latched_) {
    fault_latched_ = true;
    fault_reason_ = reason;
    Serial.printf("FAULT: %s. Check wiring/sensors, then reset.\n", reason);
  }
}

void BalanceNode::print_encoder_diagnostics(bool include_healthy) const {
  if (include_healthy || left_sensor_.failed)
    print_encoder_diagnostic("LEFT", LEFT_I2C_SDA, LEFT_I2C_SCL, left_sensor_);
  if (include_healthy || right_sensor_.failed)
    print_encoder_diagnostic("RIGHT", RIGHT_I2C_SDA, RIGHT_I2C_SCL, right_sensor_);
}

bool BalanceNode::can_start() {
  if (driving()) return false;
  if (autotune_guard_ && millis() - last_autotune_heartbeat_ms_ > AUTOTUNE_HEARTBEAT_TIMEOUT_MS) {
    Serial.println("Cannot start: autotune heartbeat expired.");
    return false;
  }
  if (fault_latched_) {
    Serial.printf("Cannot start: %s. Correct the fault and reset.\n", fault_reason_);
    print_encoder_diagnostics();
    return false;
  }
  if (!motors_ready_ || !estimator_.ready() || left_sensor_.failed || right_sensor_.failed) {
    Serial.println("Cannot start: initialization/sensor fault; check and reset.");
    return false;
  }
  // Calibration can block for seconds. Refresh wheel feedback before arming.
  left_motor_.loopFOC(); right_motor_.loopFOC();
  if (left_sensor_.failed || right_sensor_.failed) {
    latch_fault("MT6701 angle read"); print_encoder_diagnostics(); return false;
  }
  left_motor_.move(0); right_motor_.move(0);
  if (micros() - estimator_.last_sample_us() > 15000 || !isfinite(estimator_.pitch_deg()) ||
      !isfinite(estimator_.rate_deg_s()) || !isfinite(left_motor_.shaft_velocity) ||
      !isfinite(right_motor_.shaft_velocity) ||
      fabsf(left_motor_.shaft_velocity) > 1.0f ||
      fabsf(right_motor_.shaft_velocity) > 1.0f) {
    Serial.println("Cannot start: hold upright, stop wheels, and wait for fresh IMU readings.");
    return false;
  }
  const float pitch_error = control_math::wrapDeg(estimator_.pitch_deg() - trim_deg_);
  if (fabsf(pitch_error) > ARM_PITCH_WARNING_DEG ||
      fabsf(estimator_.rate_deg_s()) > ARM_RATE_WARNING_DEG_S) {
    Serial.printf("WARNING: arm pitch=%.1f deg, rate=%.1f deg/s. Hold upright and still.\n",
                  pitch_error, estimator_.rate_deg_s());
  }
  pitch_history_count_ = 0;
  pitch_history_next_ = 0;
  pitch_change_exceeded(micros());
  controller_.reset();
  last_foc_us_ = max_foc_gap_us_ = 0;
  left_motor_.voltage.q = left_motor_.voltage.d = right_motor_.voltage.q = right_motor_.voltage.d = 0;
  left_motor_.target = right_motor_.target = 0;
  return true;
}

void BalanceNode::setup() {
  left_motor_.PID_velocity.P = LEFT_MOTOR_SPEED_KP;
  left_motor_.PID_velocity.I = LEFT_MOTOR_SPEED_KI;
  right_motor_.PID_velocity.P = RIGHT_MOTOR_SPEED_KP;
  right_motor_.PID_velocity.I = RIGHT_MOTOR_SPEED_KI;
  // EN is active HIGH on SimpleFOC Mini. GPIO12 is a boot strap pin inherited
  // from the homework: external circuitry must not force it HIGH at ESP32 reset.
  digitalWrite(LEFT_EN, LOW); digitalWrite(RIGHT_EN, LOW);
  pinMode(LEFT_EN, OUTPUT); pinMode(RIGHT_EN, OUTPUT); disable_drive_enables();
#ifdef BODY_ID_EXPERIMENT
  Serial.setTxBufferSize(1024);
  Serial.begin(460800);
#else
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
#endif
  delay(500);
  Serial.println("V1_06_TwoWheel_Balance_Car_new / ESP32 / SimpleFOC 2.3.3 / encoder diagnostics v2");
  Serial.printf("Left PWM 32/33/25 EN12 I2C21/22; Right PWM14/27/26 EN13 I2C%d/%d\n",
                RIGHT_I2C_SDA, RIGHT_I2C_SCL);
  Serial.println("MPU6050 shares LEFT hardware I2C SDA21/SCL22, AD0=GND");
  Serial.printf("I2C clock: LEFT %lu kHz, RIGHT %lu kHz\n",
                static_cast<unsigned long>(LEFT_I2C_HZ / 1000),
                static_cast<unsigned long>(RIGHT_I2C_HZ / 1000));
#ifdef BODY_ID_EXPERIMENT
  Serial.println("Body ID: @INFO, @CFG radius_m trim_deg, @ZERO, @SIN hz amplitude_m_s, @PUL amplitude_v");
  Serial.println("X=stop, H=heartbeat, C=calibrate, ?=ready; end framed commands with newline.");
#else
  Serial.println("Commands: L/R=voltage test, B/b=left speed +/-, N/n=right speed +/-, M=motor settings");
  Serial.println("A=balance, X=stop, C=calibrate, +/-=trim");
  Serial.println("Disarmed tuning: 1/0=Kp +/-0.5, 5/4=Ki +/-0.1, 3/2=Kd +/-0.02, V=show zero-speed settings, ?=settings");
#endif
  if (!Wire.begin(LEFT_I2C_SDA, LEFT_I2C_SCL, LEFT_I2C_HZ) ||
      !Wire1.begin(RIGHT_I2C_SDA, RIGHT_I2C_SCL, RIGHT_I2C_HZ)) {
    latch_fault("I2C initialization"); return;
  }
  Wire.setTimeOut(3); Wire1.setTimeOut(3);
  left_sensor_.init(); right_sensor_.init();
  if (left_sensor_.failed || right_sensor_.failed) {
    latch_fault("MT6701 angle initialization"); print_encoder_diagnostics(true); return;
  }
  print_encoder_diagnostics(true);
  if (!estimator_.initialize()) {
    latch_fault("MPU6050 initialization; see details above"); return;
  }
  SimpleFOCDebug::enable(&Serial);
  const bool leftOk = initialize_motor(left_motor_, left_driver_, left_sensor_, left_linked_, "LEFT");
  bool rightOk = false;
  bool rightAttempted = false;
  if (!left_sensor_.failed && !right_sensor_.failed) {
    if (!leftOk) Serial.println("LEFT failed; continuing RIGHT alignment. Both wheels must be free.");
    rightAttempted = true;
    rightOk = initialize_motor(right_motor_, right_driver_, right_sensor_, right_linked_, "RIGHT");
  } else {
    Serial.println("RIGHT alignment skipped because of encoder communication fault.");
  }
  SimpleFOCDebug::enable(nullptr);
  if (!leftOk || !rightOk) {
    Serial.printf("Alignment summary: LEFT=%s RIGHT=%s\n", leftOk ? "OK" : "FAILED",
                  rightOk ? "OK" : (rightAttempted ? "FAILED" : "SKIPPED"));
    if (left_sensor_.failed) latch_fault("LEFT MT6701 I2C during FOC alignment");
    else if (right_sensor_.failed) latch_fault("RIGHT MT6701 I2C during FOC alignment");
    else if (leftOk) latch_fault("RIGHT motor initialization or FOC alignment failed");
    else if (rightOk) latch_fault("LEFT motor initialization or FOC alignment failed");
    else latch_fault("both motor initializations or FOC alignments failed");
    print_encoder_diagnostics(); return;
  }
  motors_ready_ = true;
  stop_motors("startup");
  if (!calibrate_imu()) {
    Serial.println("IMU calibration failed; motors remain disabled. Send C or A to retry.");
    return;
  }
  last_telemetry_ms_ = millis();
  print_settings();
  print_motor_settings();
  last_control_us_ = micros();
#ifdef BODY_ID_EXPERIMENT
  Serial.println("#READY,body_id_v2");
#else
  Serial.println("Ready but disarmed. Verify pitch and L/R direction before A.");
  Serial.println("Body ID available after A: @INFO, @IDCFG radius_m, @SIN hz amplitude_m_s, @ZERO, @PUL volts, D=end measurement.");
#endif
}

void BalanceNode::spin_once() {
  if (!motors_ready_ || !estimator_.ready() || fault_latched_) {
    process_serial();
    delay(2);
    return;
  }
  if (driving() && autotune_guard_ && millis() - last_autotune_heartbeat_ms_ > AUTOTUNE_HEARTBEAT_TIMEOUT_MS) {
    latch_fault("autotune heartbeat timeout"); return;
  }
  if (driving() && micros() - last_control_us_ > MAX_CONTROL_GAP_US) {
    latch_fault("control loop overdue"); return;
  }
  if (body_id_trial_.active() &&
      millis() - last_body_id_heartbeat_ms_ > AUTOTUNE_HEARTBEAT_TIMEOUT_MS) {
    latch_fault("body-id heartbeat timeout"); return;
  }
  if (body_id_trial_.active() &&
      micros() - body_id_trial_.start_us >= body_id::PREPARE_US +
        static_cast<uint32_t>(body_id_trial_.active_s * 1.0e6f) + body_id::RECOVERY_US) {
#ifdef BODY_ID_EXPERIMENT
    stop_motors("trial complete");
#else
    finish_body_id_trial("trial complete");
#endif
  }
  const uint32_t test_duration_ms = test_speed_rad_s_ != 0.0f ? SPEED_TEST_DURATION_MS : TEST_DURATION_MS;
  if (test_wheel_ != 0 && millis() - test_start_ms_ >= test_duration_ms) stop_motors("wheel test complete");

  // Sensor updates also run while disarmed, so wheel telemetry is never stale.
  const uint32_t focUs = micros();
  if (driving() && last_foc_us_ != 0)
    max_foc_gap_us_ = (focUs - last_foc_us_ > max_foc_gap_us_) ? focUs - last_foc_us_ : max_foc_gap_us_;
  last_foc_us_ = focUs;
  left_motor_.loopFOC();
  if (left_sensor_.failed) { latch_fault("LEFT MT6701 I2C read"); print_encoder_diagnostics(); return; }
  right_motor_.loopFOC();
  if (right_sensor_.failed) { latch_fault("RIGHT MT6701 I2C read"); print_encoder_diagnostics(); return; }
  // move() refreshes shaft_velocity even while disabled, using the latest sensor.
  // A wheel in the speed test accepts rad/s. All other modes accept q-axis volts.
  const float test_target = test_speed_rad_s_ != 0.0f ? test_speed_rad_s_ : TEST_VOLTAGE;
  const float balance_voltage = controller_.output().voltage_v;
  left_motor_.move(LEFT_MOTOR_SIGN * (armed_ ? balance_voltage : (test_wheel_ == 1 ? test_target : 0.0f)));
  right_motor_.move(RIGHT_MOTOR_SIGN * (armed_ ? balance_voltage : (test_wheel_ == 2 ? test_target : 0.0f)));
  if (!isfinite(left_motor_.shaft_velocity) || !isfinite(right_motor_.shaft_velocity)) {
    latch_fault("invalid wheel speed"); return;
  }

  const uint32_t nowUs = micros(), elapsed = nowUs - last_control_us_;
  if (elapsed >= BALANCE_PERIOD_US) {
    if (driving() && elapsed > MAX_CONTROL_GAP_US) { latch_fault("control loop overdue"); return; }
    last_control_us_ = nowUs;
    const float dt = elapsed * 1.0e-6f;
    if (!update_pitch(dt)) {
      if (!fault_latched_) process_serial();
      return;
    }
    if (driving() && pitch_change_exceeded(estimator_.last_sample_us())) {
      latch_fault("pitch changed more than 90 deg within 0.5 s");
      return;
    }
    if (armed_) update_control(dt);
  }
  process_serial();
#ifndef BODY_ID_EXPERIMENT
  publish_telemetry();
#endif
}

bool BalanceNode::calibrate_imu() {
  if (!estimator_.calibrate()) return false;
  trim_deg_ = 0.0f;
  last_control_us_ = estimator_.last_sample_us();
  return true;
}

bool BalanceNode::update_pitch(float dt_s) {
  const PitchUpdate update = estimator_.update(dt_s);
  if (update.fault) {
    latch_fault(update.fault);
    estimator_.print_read_diagnostic(update.sample);
  }
  return update.valid;
}

bool BalanceNode::pitch_change_exceeded(uint32_t time_us) {
  const float pitch = estimator_.pitch_deg();
  for (unsigned i = 0; i < pitch_history_count_; ++i) {
    const auto& past = pitch_history_[i];
    if (time_us - past.time_us > PITCH_CHANGE_WINDOW_US) continue;
    const float separation = fabsf(pitch - past.angle_deg);
    const float change = separation > 180.0f ? 360.0f - separation : separation;
    if (change > MAX_PITCH_CHANGE_DEG) return true;
  }
  pitch_history_[pitch_history_next_] = {time_us, pitch};
  pitch_history_next_ = (pitch_history_next_ + 1) % PITCH_HISTORY_SIZE;
  if (pitch_history_count_ < PITCH_HISTORY_SIZE) ++pitch_history_count_;
  return false;
}

void BalanceNode::update_control(float dt_s) {
  const float wheel_speed_rad_s = 0.5f * (LEFT_MOTOR_SIGN * left_motor_.shaft_velocity +
                                         RIGHT_MOTOR_SIGN * right_motor_.shaft_velocity);
  const uint32_t now_us = micros();
  float vref_m_s = 0.0f;
  float voltage_disturbance_v = 0.0f;
  int phase = -1;
  if (body_id_trial_.active()) {
    const uint32_t elapsed_us = now_us - body_id_trial_.start_us;
    const uint32_t active_start_us = body_id::PREPARE_US;
    const uint32_t active_end_us = active_start_us +
      static_cast<uint32_t>(body_id_trial_.active_s * 1.0e6f);
    phase = elapsed_us < active_start_us ? 0 : (elapsed_us < active_end_us ? 1 : 2);
    if (body_id_trial_.mode == body_id::Mode::sine && phase == 1) {
      const float active_t = (elapsed_us - active_start_us) * 1.0e-6f;
      vref_m_s = body_id_trial_.amplitude *
        sinf(_2PI * body_id_trial_.frequency_hz * active_t);
    } else if (body_id_trial_.mode == body_id::Mode::pulse && phase == 1) {
      voltage_disturbance_v = elapsed_us - active_start_us < body_id::PULSE_WIDTH_US ?
        body_id_trial_.amplitude : -body_id_trial_.amplitude;
    }
  }
  // Extend the existing filtered-speed minus reference error in wheel rad/s.
  const float speed_reference_rad_s = vref_m_s / body_id_trial_.radius_m;
  const BalanceInput input{estimator_.pitch_deg(), estimator_.control_rate_deg_s(),
    trim_deg_, wheel_speed_rad_s, dt_s, speed_reference_rad_s, voltage_disturbance_v};
  const BalanceOutput output = controller_.update(input);
  if (!isfinite(output.voltage_v)) { latch_fault("non-finite controller output"); return; }
  if (body_id_trial_.active()) {
    const float q_rad_s = estimator_.rate_deg_s() * control_math::RAD_PER_DEG;
    const float axle_speed_m_s = body_id_trial_.radius_m * (wheel_speed_rad_s + q_rad_s);
    body_id_trial_.distance_m += dt_s * axle_speed_m_s;
    if (fabsf(control_math::wrapDeg(estimator_.pitch_deg() - trim_deg_)) > body_id::MAX_TILT_DEG ||
        fabsf(left_motor_.shaft_velocity) > body_id::MAX_WHEEL_SPEED_RAD_S ||
        fabsf(right_motor_.shaft_velocity) > body_id::MAX_WHEEL_SPEED_RAD_S ||
        fabsf(body_id_trial_.distance_m) > body_id::MAX_TRAVEL_M) {
      stop_motors("body-id trial limit");
      return;
    }
    const bool limited = fabsf(output.voltage_v) >= MOTOR_VOLTAGE_LIMIT - 1.0e-4f;
    body_id_trial_.saturated_us = limited ? body_id_trial_.saturated_us +
      static_cast<uint32_t>(dt_s * 1.0e6f) : 0;
    if (body_id_trial_.saturated_us >= body_id::MAX_SATURATION_US) {
      stop_motors("persistent voltage limit");
      return;
    }
    publish_body_id_sample(now_us, phase, vref_m_s, voltage_disturbance_v, axle_speed_m_s);
  }
}

}  // namespace robot_balance
