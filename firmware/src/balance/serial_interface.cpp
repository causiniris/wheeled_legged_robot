#include "robot_balance/balance_node.hpp"

#include <math.h>
#include <string.h>

#include "robot_balance/config.hpp"
#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

void BalanceNode::print_settings() const {
  Serial.printf("Kp=%.2f Ki=%.2f Kd=%.2f speedAssist=1 set=%.2f axis=%c signs=%.0f/%.0f/%.0f\n",
    controller_.gains.kp, controller_.gains.ki, controller_.gains.kd, trim_deg_, IMU_PITCH_AXIS,
    IMU_PITCH_SIGN, LEFT_MOTOR_SIGN, RIGHT_MOTOR_SIGN);
}
void BalanceNode::print_motor_settings() const {
  char line[384];
  const int length = snprintf(line, sizeof(line),
    "MOTOR_CFG mode=voltage current_sense=0 bus_v=%.2f uq_max_v=%.2f driver_max_v=%.2f "
    "poles=%d align_v=%.2f filter_ms=%.1f motor_kp=%.3f motor_ki=%.3f test_max_v=%.2f "
    "test_ref=%.1f speed_kp=%.2f speed_ki=%.2f lean_deg=%.2f "
    "right_motor_kp=%.3f right_motor_ki=%.3f motor_pi_edit=1 body_id=1\n",
    SUPPLY_VOLTAGE, MOTOR_VOLTAGE_LIMIT, DRIVER_VOLTAGE_LIMIT, POLE_PAIRS, FOC_ALIGN_VOLTAGE,
    1000.0f * WHEEL_VELOCITY_FILTER_S, left_motor_.PID_velocity.P, left_motor_.PID_velocity.I, SPEED_TEST_VOLTAGE_LIMIT,
    SPEED_TEST_REFERENCE_RAD_S, SPEED_KP, SPEED_KI, MAX_SPEED_LEAN_DEG,
    right_motor_.PID_velocity.P, right_motor_.PID_velocity.I);
  if (length > 0 && length < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
  }
}

void BalanceNode::apply_wheel_pi() {
  if (discard_wheel_pi_ || driving() || autotune_guard_ || fault_latched_) {
    const char message[] = "Wheel PI rejected. Stop the motors and resend a valid command.";
    if (Serial.availableForWrite() >= static_cast<int>(sizeof(message) + 1)) Serial.println(message);
    return;
  }
  char side, extra;
  float kp, ki;
  if (sscanf(wheel_pi_command_, " %c %f %f %c", &side, &kp, &ki, &extra) != 3 ||
      (side != '<' && side != '>') || !isfinite(kp) || !isfinite(ki) ||
      kp < 0.0f || kp > 1.0f || ki < 0.0f || ki > 1.0f) {
    Serial.println("Wheel PI rejected. Enter Kp and Ki between 0 and 1.");
    return;
  }
  BLDCMotor& motor = side == '<' ? left_motor_ : right_motor_;
  motor.PID_velocity.P = kp;
  motor.PID_velocity.I = ki;
  Serial.printf("Wheel PI applied: %s Kp=%.3f Ki=%.3f\n", side == '<' ? "LEFT" : "RIGHT", kp, ki);
  print_motor_settings();
}

void BalanceNode::start_wheel_test(uint8_t wheel, float speed_reference_rad_s) {
  if (!can_start()) return;
  BLDCMotor& motor = wheel == 1 ? left_motor_ : right_motor_;
  const char* side = wheel == 1 ? "LEFT" : "RIGHT";
  if (speed_reference_rad_s != 0.0f) {
    motor.controller = MotionControlType::velocity;
    motor.PID_velocity.D = 0.0f;
    // The voltage-mode motor has no configured phase resistance or current sensor.
    // SimpleFOC 2.3.3 therefore uses the speed PID output as Uq in volts.
    motor.PID_velocity.limit = SPEED_TEST_VOLTAGE_LIMIT;
    motor.PID_velocity.output_ramp = 0.0f;
    Serial.printf("Wheel speed test: %s %+.1f rad/s for %lu ms (Uq limit %.2f V). Wheels off the floor. X stops.\n",
                  side, speed_reference_rad_s, static_cast<unsigned long>(SPEED_TEST_DURATION_MS),
                  SPEED_TEST_VOLTAGE_LIMIT);
  } else {
    Serial.printf("Wheel test: %s %.1f V for %lu ms. Keep wheels off the floor. X stops.\n",
                  side, TEST_VOLTAGE, static_cast<unsigned long>(TEST_DURATION_MS));
  }
  test_wheel_ = wheel;
  test_speed_rad_s_ = speed_reference_rad_s;
  test_start_ms_ = millis();
  motor.enable();
}

void BalanceNode::process_serial() {
#ifdef BODY_ID_EXPERIMENT
  for (int n = 0; n < 16 && Serial.available() > 0; ++n) {
    const char c = Serial.read();
    if (c == 'X' || c == 'x') {
      receiving_body_id_command_ = false;
      body_id_command_length_ = 0;
      stop_motors("serial X");
      return;
    }
    if (c == 'H') {
      if (body_id_trial_.active()) last_body_id_heartbeat_ms_ = millis();
      if (!fault_latched_ && (autotune_guard_ || (!driving() && motors_ready_ && estimator_.ready()))) {
        autotune_guard_ = true;
        last_autotune_heartbeat_ms_ = millis();
      }
      continue;
    }
    if (receiving_body_id_command_) {
      if (c == char(13)) continue;
      if (c == char(10)) {
        body_id_command_[body_id_command_length_] = char(0);
        if (!discard_body_id_command_ && body_id_command_length_ > 0)
          process_body_id_command(body_id_command_);
        receiving_body_id_command_ = false;
        discard_body_id_command_ = false;
        body_id_command_length_ = 0;
        return;
      }
      if (body_id_command_length_ + 1u >= sizeof(body_id_command_) || c == char(0))
        discard_body_id_command_ = true;
      else if (!discard_body_id_command_)
        body_id_command_[body_id_command_length_++] = c;
      continue;
    }
    if (c == '@' && !driving()) {
      receiving_body_id_command_ = true;
      discard_body_id_command_ = false;
      body_id_command_length_ = 0;
      continue;
    }
    if (c == '?' && !driving()) {
      if (fault_latched_)
        Serial.printf("#ERR,latched fault: %s; support chassis and reset to inspect startup\n", fault_reason_);
      else if (!motors_ready_)
        Serial.println("#ERR,motor initialization incomplete; support chassis and reset to inspect startup");
      else if (!estimator_.ready())
        Serial.println("#ERR,IMU calibration incomplete; hold chassis upright and still, send C to retry");
      else
        Serial.println("#READY,body_id_v2");
      continue;
    }
    if (c == 'C' && !driving() && !fault_latched_ && motors_ready_) {
      body_id_configured_ = false;
      if (!calibrate_imu()) Serial.println("#ERR,IMU recalibration failed");
      else Serial.println("#READY,body_id_v2");
      return;
    }
  }
#else
  // Bound serial work; no readString()/parseFloat() or unbounded serial draining.
  for (int n = 0; n < 16 && Serial.available() > 0; ++n) {
    const char c = Serial.read();
    if (c == 'X' || c == 'x') {
      discard_wheel_pi_ = true;
      stop_motors("serial X");
      return;
    }
    if (c == '@') {
      receiving_wheel_pi_ = true;
      discard_wheel_pi_ = false;
      wheel_pi_command_length_ = 0;
      continue;
    }
    if (receiving_wheel_pi_) {
      if (c == '\n') {
        receiving_wheel_pi_ = false;
        wheel_pi_command_[wheel_pi_command_length_] = '\0';
        if (wheel_pi_command_[0] == '<' || wheel_pi_command_[0] == '>')
          apply_wheel_pi();
        else if (!discard_wheel_pi_)
          process_body_id_command(wheel_pi_command_);
        return;
      }
      // Never interpret bytes inside a parameter frame as individual motor commands.
      if (wheel_pi_command_length_ + 1u >= sizeof(wheel_pi_command_) || c == '\0') discard_wheel_pi_ = true;
      if (!discard_wheel_pi_) wheel_pi_command_[wheel_pi_command_length_++] = c;
      continue;
    }
    if (c == 'H') {
      if (body_id_trial_.active()) {
        last_body_id_heartbeat_ms_ = millis();
        continue;
      }
      if (!fault_latched_ && (autotune_guard_ || (!driving() && motors_ready_ && estimator_.ready()))) {
        if (!autotune_guard_) Serial.println("AUTOTUNE GUARD ON");
        autotune_guard_ = true;
        last_autotune_heartbeat_ms_ = millis();
      }
      continue;
    }
    if (c == '\n' || c == '\r' || c == ' ') continue;
    if (c == 'D' || c == 'd') {
      finish_body_id_trial("operator ended measurement");
      return;
    }
    if (driving()) continue; // Only X and the heartbeat are accepted while driving.
    if (c == 'Q' && autotune_guard_) {
      autotune_guard_ = false;
      Serial.println("AUTOTUNE GUARD OFF");
      return;
    }
    if (c == 'A' || c == 'a') {
      if (!estimator_.ready() && motors_ready_ && !fault_latched_) {
        Serial.println("A: retrying IMU calibration; keep chassis still.");
        if (!calibrate_imu()) {
          Serial.println("Cannot start: IMU calibration failed; motors remain disabled. Send A to retry.");
          return;
        }
      }
      if (can_start()) {
        Serial.println("BALANCE ARMED; X stops.");
        left_motor_.enable(); right_motor_.enable(); armed_ = true;
      }
      return;
    }
    if (c == 'M' || c == 'm') {
      print_motor_settings();
      return;
    }
    if (c == 'L' || c == 'l' || c == 'R' || c == 'r') {
      start_wheel_test((c == 'L' || c == 'l') ? 1 : 2, 0.0f);
      return;
    }
    if (c == 'B' || c == 'b' || c == 'N' || c == 'n') {
      if (!autotune_guard_) {
        const uint8_t wheel = (c == 'B' || c == 'b') ? 1 : 2;
        const float direction = (c == 'B' || c == 'N') ? 1.0f : -1.0f;
        start_wheel_test(wheel, direction * SPEED_TEST_REFERENCE_RAD_S);
      }
      return;
    }
    if (c == 'C' || c == 'c') {
      if (!fault_latched_ && motors_ready_) {
        stop_motors("recalibration");
        if (!calibrate_imu()) Serial.println("IMU calibration failed; motors remain disabled. Send C or A to retry.");
        else Serial.println("IMU calibrated. Ready but disarmed.");
      }
      return;
    }
    if (c == '+') trim_deg_ = control_math::clamp(trim_deg_ + 0.1f, -5, 5);
    else if (c == '-') trim_deg_ = control_math::clamp(trim_deg_ - 0.1f, -5, 5);
    else if (c == '1') controller_.gains.kp = fminf(MAX_ANGLE_KP, controller_.gains.kp + 0.5f);
    else if (c == '0') controller_.gains.kp = fmaxf(0.0f, controller_.gains.kp - 0.5f);
    else if (c == '3') controller_.gains.kd = fminf(5.0f, controller_.gains.kd + 0.02f);
    else if (c == '2') controller_.gains.kd = fmaxf(0.0f, controller_.gains.kd - 0.02f);
    else if (c == '5') controller_.gains.ki = fminf(10.0f, controller_.gains.ki + 0.1f);
    else if (c == '4') controller_.gains.ki = fmaxf(0.0f, controller_.gains.ki - 0.1f);
    else if (c != '?' && c != 'V' && c != 'v') continue;
    print_settings();
    return; // At most one reply per control iteration.
  }
#endif
}

void BalanceNode::process_body_id_command(const char* line) {
#ifdef BODY_ID_EXPERIMENT
  if (driving()) return;
#else
  if (body_id_trial_.active()) return;
#endif
  if (strcmp(line, "INFO") == 0) {
#ifndef BODY_ID_EXPERIMENT
    if (driving()) return;
#endif
    Serial.printf("#INFO,axis=%c,imu_sign=%.0f,left_sign=%.0f,right_sign=%.0f,"
                  "angle_kp=%.3f,angle_ki=%.3f,angle_kd=%.3f,speed_kp=%.5f,speed_ki=%.5f,"
                  "left_test_kp=%.5f,left_test_ki=%.5f,right_test_kp=%.5f,right_test_ki=%.5f,"
                  "period_us=%lu,uq_limit_v=%.3f,rate_filter_s=%.6f,"
                  "wheel_filter_s=%.6f,speed_filter_s=0.100000,"
                  "pitch_filter_s=%.6f,lean_limit_deg=%.3f,data_period_us=%lu\n",
                  IMU_PITCH_AXIS, IMU_PITCH_SIGN, LEFT_MOTOR_SIGN, RIGHT_MOTOR_SIGN,
                  controller_.gains.kp, controller_.gains.ki, controller_.gains.kd,
                  SPEED_KP, SPEED_KI, left_motor_.PID_velocity.P, left_motor_.PID_velocity.I,
                  right_motor_.PID_velocity.P, right_motor_.PID_velocity.I,
                  static_cast<unsigned long>(BALANCE_PERIOD_US), MOTOR_VOLTAGE_LIMIT,
                  PITCH_RATE_FILTER_S, WHEEL_VELOCITY_FILTER_S, FILTER_TIME_CONSTANT,
                  MAX_SPEED_LEAN_DEG, static_cast<unsigned long>(body_id::SAMPLE_PERIOD_US));
    return;
  }
  float radius;
  char extra;
#ifndef BODY_ID_EXPERIMENT
  if (sscanf(line, "IDCFG %f %c", &radius, &extra) == 1 &&
      !driving() && !fault_latched_ && isfinite(radius) && radius >= 0.015f && radius <= 0.12f) {
    body_id_trial_.radius_m = radius;
    body_id_configured_ = true;
    Serial.printf("#CFG,accepted,radius_m=%.7f\n", radius);
    return;
  }
  if (strncmp(line, "CFG ", 4) == 0) {
    Serial.println("#ERR,use IDCFG radius_m before A; trim is controlled by balance_car_new");
    return;
  }
#else
  float trim;
  if (sscanf(line, "CFG %f %f %c", &radius, &trim, &extra) == 2 &&
      isfinite(radius) && radius >= 0.015f && radius <= 0.12f &&
      isfinite(trim) && trim >= -3.0f && trim <= 3.0f) {
    body_id_trial_.radius_m = radius;
    body_id_trial_.trim_deg = trim;
    trim_deg_ = trim;
    body_id_configured_ = true;
    Serial.println("#CFG,accepted");
    return;
  }
#endif
  if (strcmp(line, "ZERO") == 0) {
    start_body_id_trial(body_id::Mode::zero, 0.0f, 0.0f, 3.0f);
    return;
  }
  float hz, amplitude;
  char trailing;
  if (sscanf(line, "SIN %f %f %c", &hz, &amplitude, &trailing) == 2 &&
      isfinite(hz) && hz >= 0.20f && hz <= 3.0f &&
      isfinite(amplitude) && amplitude >= 0.001f && amplitude <= 0.08f) {
    start_body_id_trial(body_id::Mode::sine, amplitude, hz, 4.0f / hz);
    return;
  }
  if (sscanf(line, "PUL %f %c", &amplitude, &trailing) == 1 &&
      isfinite(amplitude) && fabsf(amplitude) >= 0.05f && fabsf(amplitude) <= 0.50f) {
    start_body_id_trial(body_id::Mode::pulse, amplitude, 0.0f, 0.5f);
    return;
  }
  Serial.println("#ERR,unknown command or invalid parameter");
}

void BalanceNode::start_body_id_trial(body_id::Mode mode, float amplitude,
                                      float frequency_hz, float active_s) {
#ifdef BODY_ID_EXPERIMENT
  if (!body_id_configured_ || !autotune_guard_ || !can_start()) {
    Serial.println("#ERR,configure_and_send_heartbeat");
    return;
  }
#else
  if (!armed_ || test_wheel_ || fault_latched_ || !motors_ready_ ||
      !estimator_.ready() || autotune_guard_ || body_id_trial_.active()) {
    Serial.println("#ERR,start balance with A and wait until steady before measurement");
    return;
  }
  if (!body_id_configured_) {
    Serial.println("#ERR,configure wheel radius with IDCFG before A");
    return;
  }
#endif
  const float pitch_error = control_math::wrapDeg(estimator_.pitch_deg() - trim_deg_);
  if (fabsf(pitch_error) > body_id::MAX_TILT_DEG ||
      fabsf(estimator_.rate_deg_s()) > ARM_RATE_WARNING_DEG_S) {
    Serial.printf("#ERR,hold_upright_and_still_before_start,pitch_error_deg=%.2f,"
                  "rate_deg_s=%.2f,pitch_limit_deg=%.2f,rate_limit_deg_s=%.2f\n",
                  pitch_error, estimator_.rate_deg_s(), body_id::MAX_TILT_DEG,
                  ARM_RATE_WARNING_DEG_S);
    return;
  }
  body_id_trial_.mode = mode;
  body_id_trial_.amplitude = amplitude;
  body_id_trial_.frequency_hz = frequency_hz;
  body_id_trial_.active_s = active_s;
  body_id_trial_.start_us = micros();
  body_id_trial_.last_sample_us = body_id_trial_.start_us - body_id::SAMPLE_PERIOD_US;
  last_body_id_heartbeat_ms_ = millis();
  body_id_trial_.sample = 0;
  body_id_trial_.dropped = 0;
  body_id_trial_.saturated_us = 0;
  body_id_trial_.distance_m = 0.0f;
#ifdef BODY_ID_EXPERIMENT
  left_motor_.enable();
  right_motor_.enable();
  armed_ = true;
#endif
  const char* name = mode == body_id::Mode::sine ? "sine" :
                     mode == body_id::Mode::pulse ? "pulse" : "zero";
  Serial.printf("#BEGIN,%s,%.6f,%.7f,%.6f,%.6f\n", name, frequency_hz,
                amplitude, active_s, body_id_trial_.radius_m);
}

void BalanceNode::finish_body_id_trial(const char* reason) {
  if (!body_id_trial_.active()) return;
  const bool complete = strcmp(reason, "trial complete") == 0;
  // A framework I2C error can interrupt a queued CSV line on the debug UART.
  Serial.println("");
  Serial.printf("#END,%s,%s,%lu,%lu\n", complete ? "ok" : "aborted", reason,
                static_cast<unsigned long>(body_id_trial_.sample),
                static_cast<unsigned long>(body_id_trial_.dropped));
  body_id_trial_.mode = body_id::Mode::idle;
}

void BalanceNode::publish_body_id_sample(uint32_t now_us, int phase, float vref_m_s,
                                         float voltage_disturbance_v, float axle_speed_m_s) {
  if (now_us - body_id_trial_.last_sample_us < body_id::SAMPLE_PERIOD_US) return;
  body_id_trial_.last_sample_us = now_us;
  char line[300];
  const BalanceOutput& output = controller_.output();
  const float wl = LEFT_MOTOR_SIGN * left_motor_.shaft_velocity;
  const float wr = RIGHT_MOTOR_SIGN * right_motor_.shaft_velocity;
  const float q_raw = estimator_.rate_deg_s() * control_math::RAD_PER_DEG;
  const float q_control = estimator_.control_rate_deg_s() * control_math::RAD_PER_DEG;
  const bool limited = fabsf(output.voltage_v) >= MOTOR_VOLTAGE_LIMIT - 1e-4f;
  const int length = snprintf(line, sizeof(line),
#ifdef BODY_ID_EXPERIMENT
    "%lu,%lu,%d,%.7f,%.7f,%.7f,%.5f,%.7f,%.7f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d\n",
#else
    "#DATA,%lu,%lu,%d,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d\n",
#endif
    static_cast<unsigned long>(body_id_trial_.sample++),
    static_cast<unsigned long>(now_us - body_id_trial_.start_us), phase,
    vref_m_s, voltage_disturbance_v, axle_speed_m_s, estimator_.pitch_deg(),
    q_raw, q_control, wl, wr, 0.5f * (wl + wr), output.controller_voltage_v,
    output.voltage_v - output.controller_voltage_v, output.voltage_v,
    output.speed_lean_deg, int(limited));
  if (length > 0 && length < static_cast<int>(sizeof(line)) &&
      Serial.availableForWrite() >= length)
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
  else ++body_id_trial_.dropped;
}

void BalanceNode::publish_telemetry() {
  const uint32_t now = millis();
  const uint32_t period_ms = body_id_trial_.active() ? 100 : TELEMETRY_PERIOD_MS;
  if (now - last_telemetry_ms_ < period_ms) return;
  last_telemetry_ms_ = now;
  const float test_voltage = test_wheel_ == 1 ? LEFT_MOTOR_SIGN * left_motor_.voltage.q :
                             test_wheel_ == 2 ? RIGHT_MOTOR_SIGN * right_motor_.voltage.q : 0.0f;
  char line[256];
  const int length = snprintf(line, sizeof(line),
    "ms=%lu pitch=%.2f set=%.2f rate=%.2f wl=%.2f wr=%.2f u=%.2f lean=%.2f A=%d T=%u F=%d kp=%.2f ki=%.2f kd=%.2f imu_us=%lu foc_us=%lu guard=%d speed_ref=%.2f test_u=%.2f\n",
    static_cast<unsigned long>(now),
    estimator_.pitch_deg(), trim_deg_, estimator_.control_rate_deg_s(),
    LEFT_MOTOR_SIGN * left_motor_.shaft_velocity, RIGHT_MOTOR_SIGN * right_motor_.shaft_velocity,
    controller_.output().voltage_v, controller_.output().speed_lean_deg, armed_, test_wheel_, fault_latched_, controller_.gains.kp, controller_.gains.ki, controller_.gains.kd,
    static_cast<unsigned long>(estimator_.read_duration_us()), static_cast<unsigned long>(max_foc_gap_us_), autotune_guard_, test_speed_rad_s_, test_voltage);
  // Drop telemetry if full; never wait for the UART while balancing.
  if (length > 0 && length < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
    max_foc_gap_us_ = 0;
  }
}

}  // namespace robot_balance
