#ifdef ROBOT_LEG_PWM
#include "../lqr_legs/legs.hpp"
#endif
#ifdef ROBOT_BLE_REMOTE
#include "../lqr_ble/remote.hpp"
#endif
#include "robot_balance/balance_node.hpp"

#include <math.h>

#include "robot_balance/config.hpp"
#include "robot_balance/control_math.hpp"
#include "robot_balance/wifi_remote.hpp"

namespace robot_balance {
using namespace config;

void BalanceNode::print_settings() const {
#ifdef ROBOT_LQR
#ifdef ROBOT_WIFI_REMOTE
  Serial.printf("LQR Wi-Fi, trim=%.2f axis=%c signs=%.0f/%.0f/%.0f\n",
#else
  Serial.printf("LQR zero speed, trim=%.2f axis=%c signs=%.0f/%.0f/%.0f\n",
#endif
                trim_deg_, IMU_PITCH_AXIS, IMU_PITCH_SIGN, LEFT_MOTOR_SIGN, RIGHT_MOTOR_SIGN);
#else
  Serial.printf("Kp=%.2f Ki=%.2f Kd=%.2f speedAssist=%d set=%.2f axis=%c signs=%.0f/%.0f/%.0f\n",
    controller_.gains.kp, controller_.gains.ki, controller_.gains.kd, armed_ && (controller_.speed_kp > 0 || controller_.speed_ki > 0), trim_deg_, IMU_PITCH_AXIS,
    IMU_PITCH_SIGN, LEFT_MOTOR_SIGN, RIGHT_MOTOR_SIGN);
#endif
}
void BalanceNode::print_motor_settings() const {
  char line[384];
  const int length = snprintf(line, sizeof(line),
    "MOTOR_CFG mode=voltage current_sense=0 bus_v=%.2f uq_max_v=%.2f driver_max_v=%.2f "
    "poles=%d align_v=%.2f filter_ms=%.1f motor_kp=%.3f motor_ki=%.3f test_max_v=%.2f "
    "test_ref=%.1f speed_kp=%.3f speed_ki=%.3f lean_deg=%.2f "
    "right_motor_kp=%.3f right_motor_ki=%.3f motor_pi_edit=1 "
#ifdef ROBOT_LQR
    "body_pi_edit=0\n",
#else
    "body_pi_edit=1\n",
#endif
    SUPPLY_VOLTAGE, MOTOR_VOLTAGE_LIMIT, DRIVER_VOLTAGE_LIMIT, POLE_PAIRS, FOC_ALIGN_VOLTAGE,
    1000.0f * WHEEL_VELOCITY_FILTER_S, left_motor_.PID_velocity.P, left_motor_.PID_velocity.I, SPEED_TEST_VOLTAGE_LIMIT,
    SPEED_TEST_REFERENCE_RAD_S, controller_.speed_kp, controller_.speed_ki, MAX_SPEED_LEAN_DEG,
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
      (side != '<' && side != '>' && side != 'S') || !isfinite(kp) || !isfinite(ki) ||
      kp < 0.0f || kp > 1.0f || ki < 0.0f || ki > 1.0f) {
    Serial.println("Wheel PI rejected. Enter Kp and Ki between 0 and 1.");
    return;
  }
  if (side == 'S') {
#ifdef ROBOT_LQR
    Serial.println("Body PI unavailable in LQR mode.");
#else
    controller_.speed_kp = kp;
    controller_.speed_ki = ki;
    controller_.reset();
    print_motor_settings();
#endif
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

void BalanceNode::adjust_trim(char key) {
  if (test_wheel_ || fault_latched_ || autotune_guard_) return;
  const int delta = key == 'J' ? -1 : key == 'K' ? 1 : key == '-' ? -10 : 10;
  const float ticks = roundf(trim_deg_ * 100.0f) + delta;
  trim_deg_ = control_math::clamp(ticks, -500.0f, 500.0f) / 100.0f;
}

void BalanceNode::process_serial() {
  // Bound serial work; no readString()/parseFloat() or unbounded serial draining.
#ifdef ROBOT_BLE_REMOTE
  char wireless = ble_remote::take();
  if (wireless == '!') {
    remote_speed_ = remote_turn_ = 0.0f;
    wireless = 0;
  }
  if (wireless != 'X' && (receiving_wheel_pi_ || Serial.available())) wireless = 0;
  for (int n = 0; n < 16 && (wireless || Serial.available()); ++n) {
    const char c = wireless ? wireless : Serial.read();
    wireless = 0;
#else
  for (int n = 0; n < 16 && Serial.available() > 0; ++n) {
    const char c = Serial.read();
#endif
    if (c == 'X' || c == 'x') {
      discard_wheel_pi_ = true;
      stop_motors("serial X");
      return;
    }
    if (c == '@') {
      receiving_wheel_pi_ = true;
      discard_wheel_pi_ = driving() || autotune_guard_ || fault_latched_;
      wheel_pi_command_length_ = 0;
      continue;
    }
    if (receiving_wheel_pi_) {
      if (c == '\n') {
        receiving_wheel_pi_ = false;
        wheel_pi_command_[wheel_pi_command_length_] = '\0';
        apply_wheel_pi();
        return;
      }
      // Never interpret bytes inside a parameter frame as individual motor commands.
      if (wheel_pi_command_length_ + 1u >= sizeof(wheel_pi_command_) || c == '\0') discard_wheel_pi_ = true;
      if (!discard_wheel_pi_) wheel_pi_command_[wheel_pi_command_length_++] = c;
      continue;
    }
#ifdef ROBOT_LEG_PWM
    if (legs::command(c, armed_, fault_latched_ || !motors_ready_ || !estimator_.ready() || test_wheel_ || autotune_guard_)) continue;
#endif
    if (c == 'H') {
#ifdef ROBOT_LQR
      if (!driving()) Serial.println("PID autotune unavailable in LQR mode.");
      continue;
#else
      if (!fault_latched_ && (autotune_guard_ || (!driving() && motors_ready_ && estimator_.ready()))) {
        if (!autotune_guard_) Serial.println("AUTOTUNE GUARD ON");
        autotune_guard_ = true;
        last_autotune_heartbeat_ms_ = millis();
      }
      continue;
#endif
    }
    if (c == '\n' || c == '\r' || c == ' ') continue;
#ifdef ROBOT_LQR
    // '=' is the unshifted '+' key. Telemetry reports set without blocking FOC.
    if ((c == '+' || c == '=' || c == '-' || c == 'J' || c == 'K' || c == 'j' || c == 'k') && !fault_latched_ && !autotune_guard_ && !test_wheel_) {
      adjust_trim(c == 'j' ? 'J' : c == 'k' ? 'K' : c);
      if (!armed_) print_settings();
      continue;
    }
#endif
#ifdef ROBOT_LQR
    const bool left = c == 'A' || c == 'a';
    const bool right = c == 'D' || c == 'd';
    if (left || right || c == 'W' || c == 'w' || c == 'S' || c == 's') {
      const uint32_t now = millis();
      // Monitor sends key repeats but no key-up event. Never extend a move.
      const bool repeat = move_key_seen_ && uint32_t(now - last_move_key_ms_) < 300;
      move_key_seen_ = true;
      last_move_key_ms_ = now;
      if (armed_ && !remote_owned_ && !fault_latched_ && !repeat && remote_speed_ == 0.0f && remote_turn_ == 0.0f) {
        move_started_ms_ = now;
        if (left || right) remote_turn_ = left ? -1.0f : 1.0f;
        else remote_speed_ = (c == 'W' || c == 'w') ? 5.0f : -5.0f;
      }
      continue;
    }
#endif
    if (driving()) continue;
    if (c == 'Q' && autotune_guard_) {
      autotune_guard_ = false;
      Serial.println("AUTOTUNE GUARD OFF");
      return;
    }
#ifdef ROBOT_LQR
    if (c == 'P' || c == 'p') {
#else
    if (c == 'A' || c == 'a') {
#endif
      if (!estimator_.ready() && motors_ready_ && !fault_latched_) {
        Serial.println("Retrying IMU calibration; keep chassis still.");
        if (!calibrate_imu()) {
          Serial.println("Cannot start: IMU calibration failed; motors remain disabled. Send C to retry.");
          return;
        }
      }
#ifdef ROBOT_LQR
      if (fabsf(control_math::wrapDeg(estimator_.pitch_deg() - trim_deg_)) > ARM_PITCH_WARNING_DEG ||
          fabsf(estimator_.rate_deg_s()) > ARM_RATE_WARNING_DEG_S) {
        Serial.println("LQR start rejected: hold upright and still.");
        return;
      }
#endif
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
      recalibrate();
      return;
    }
#ifndef ROBOT_LQR
    if (c == '+') trim_deg_ = control_math::clamp(trim_deg_ + 0.1f, -5, 5);
    else if (c == '-') trim_deg_ = control_math::clamp(trim_deg_ - 0.1f, -5, 5);
    else if (c == '1') controller_.gains.kp = fminf(MAX_ANGLE_KP, controller_.gains.kp + 0.5f);
    else if (c == '0') controller_.gains.kp = fmaxf(0.0f, controller_.gains.kp - 0.5f);
    else if (c == '3') controller_.gains.kd = fminf(5.0f, controller_.gains.kd + 0.02f);
    else if (c == '2') controller_.gains.kd = fmaxf(0.0f, controller_.gains.kd - 0.02f);
    else if (c == '5') controller_.gains.ki = fminf(10.0f, controller_.gains.ki + 0.1f);
    else if (c == '4') controller_.gains.ki = fmaxf(0.0f, controller_.gains.ki - 0.1f);
    else if (c != '?' && c != 'V' && c != 'v') continue;
#else
    if (c != '?' && c != 'V' && c != 'v') continue;
#endif
    print_settings();
    return; // At most one reply per control iteration.
  }
}

void BalanceNode::publish_telemetry() {
  const uint32_t now = millis();
  if (now - last_telemetry_ms_ < TELEMETRY_PERIOD_MS) return;
  last_telemetry_ms_ = now;
#ifdef ROBOT_WIFI_REMOTE
  wifi_remote::publish({estimator_.pitch_deg(), trim_deg_, estimator_.zero_deg(),
                        0.5f * (LEFT_MOTOR_SIGN * left_motor_.shaft_velocity +
                                RIGHT_MOTOR_SIGN * right_motor_.shaft_velocity),
                        remote_speed_, remote_turn_});
#endif
  const float test_voltage = test_wheel_ == 1 ? LEFT_MOTOR_SIGN * left_motor_.voltage.q :
                             test_wheel_ == 2 ? RIGHT_MOTOR_SIGN * right_motor_.voltage.q : 0.0f;
  char line[320];
  const int length = snprintf(line, sizeof(line),
    "ms=%lu pitch=%.2f set=%.2f rate=%.2f wl=%.2f wr=%.2f u=%.2f lean=%.2f A=%d T=%u F=%d kp=%.2f ki=%.2f kd=%.2f imu_us=%lu foc_us=%lu guard=%d speed_ref=%.2f test_u=%.2f body_kp=%.3f body_ki=%.3f raw_zero=%.2f\n",
    static_cast<unsigned long>(now),
    estimator_.pitch_deg(), trim_deg_, estimator_.control_rate_deg_s(),
    LEFT_MOTOR_SIGN * left_motor_.shaft_velocity, RIGHT_MOTOR_SIGN * right_motor_.shaft_velocity,
    controller_.output().voltage_v, controller_.output().speed_lean_deg, armed_, test_wheel_, fault_latched_, controller_.gains.kp, controller_.gains.ki, controller_.gains.kd,
    static_cast<unsigned long>(estimator_.read_duration_us()), static_cast<unsigned long>(max_foc_gap_us_), autotune_guard_, armed_ ? remote_speed_ : test_speed_rad_s_, test_voltage,
    controller_.speed_kp, controller_.speed_ki, estimator_.zero_deg());
  // Drop telemetry if full; never wait for the UART while balancing.
  if (length > 0 && length < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
    max_foc_gap_us_ = 0;
  }
}

}  // namespace robot_balance
