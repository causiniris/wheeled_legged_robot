// Host regression of the task 9 protocol and shared standing controller.
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include "robot_balance/balance_node.hpp"
#include "robot_balance/control_math.hpp"

#ifndef BODY_ID_EXPERIMENT
#error Compile this test with BODY_ID_EXPERIMENT enabled.
#endif

namespace robot_balance {
struct BalanceNodeFixture {
  static void send(BalanceNode& node, const std::string& line) {
    Serial.input.insert(Serial.input.end(), line.begin(), line.end());
    while (Serial.available()) node.process_serial();
  }

  static void run() {
    using namespace config;
    BalanceController controller;
    float speed_filter = 0, speed_integral = 0, angle_integral = 0;
    for (int i = 0; i < 2000; ++i) {
      const float t = i * .005f;
      const float pitch = 1.2f * std::sin(3*t);
      const float rate = 3.6f * std::cos(3*t);
      const float speed = 2 * std::sin(2*t);
      speed_filter += .005f / (.1f + .005f) * (speed-speed_filter);
      const float lean = control_math::speedLeanDeg(speed_filter,.005f,SPEED_KP,SPEED_KI,
                                                   MAX_SPEED_LEAN_DEG,speed_integral);
      const float expected = control_math::voltagePid(pitch,.1f+lean,rate,60,0,2.26,.005f,
                                                      MOTOR_VOLTAGE_LIMIT,angle_integral);
      const auto actual = controller.update({pitch,rate,.1f,speed,.005f});
      assert(actual.voltage_v == expected);
      assert(actual.controller_voltage_v == expected);
      assert(actual.speed_lean_deg == lean);
    }
    controller.reset();
    const auto tracking = controller.update({0,0,0,0,.005f,1.0f,.2f});
    assert(tracking.speed_lean_deg > 0);
    assert(tracking.controller_voltage_v < 0);
    assert(std::fabs(tracking.voltage_v-tracking.controller_voltage_v-.2f) < 1e-6f);
    const auto clipped = controller.update({20,0,0,0,.005f,0,1});
    assert(clipped.controller_voltage_v == MOTOR_VOLTAGE_LIMIT);
    assert(clipped.voltage_v == MOTOR_VOLTAGE_LIMIT);

    BalanceNode node;
    Wire.registers[0x68][0x75] = 0x68;
    Wire.registers[0x68][0x3F] = 0x20;
    node.setup();
    assert(node.motors_ready_ && node.estimator_.ready_ && !node.fault_latched_);
    assert(Serial.output.find("#READY,body_id_v2") != std::string::npos);
    Serial.output.clear();
    send(node,"@INFO\n");
    assert(Serial.output.find("axis=X,imu_sign=1,left_sign=-1,right_sign=1") != std::string::npos);
    assert(Serial.output.find("angle_kp=60.000,angle_ki=0.000,angle_kd=2.260") != std::string::npos);
    assert(Serial.output.find("lean_limit_deg=1.000") != std::string::npos);
    send(node,"@CFG .0425 0 extra\n");
    assert(!node.body_id_configured_);
    send(node,"@CFG .0425 0\n");
    assert(node.body_id_configured_);
    for (float pitch : {-20.0f, 20.0f}) {
      node.estimator_.pitch_deg_ = pitch;
      node.estimator_.last_sample_us_ = micros();
      send(node,"H\n@ZERO\n");
      assert(node.armed_ && node.body_id_trial_.active());
      node.update_control(.005f);
      assert(node.armed_ && node.body_id_trial_.active());
      node.estimator_.pitch_deg_ = std::copysign(20.1f, pitch);
      node.update_control(.005f);
      assert(!node.driving() && !node.body_id_trial_.active());
      assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    }
    for (float pitch : {-20.1f, 20.1f}) {
      node.estimator_.pitch_deg_ = pitch;
      node.estimator_.last_sample_us_ = micros();
      send(node,"H\n@ZERO\n");
      assert(!node.driving() && !node.body_id_trial_.active());
    }
    node.estimator_.pitch_deg_ = 0;
    node.estimator_.rate_deg_s_ = 20.1f;
    node.estimator_.last_sample_us_ = micros();
    Serial.output.clear();
    send(node,"H\n@ZERO\n");
    assert(!node.driving() && !node.body_id_trial_.active());
    assert(Serial.output.find("pitch_limit_deg=20.00,rate_limit_deg_s=20.00") != std::string::npos);
    node.estimator_.rate_deg_s_ = 0;
    send(node,"H\n@PUL .1\n");
    assert(node.armed_ && node.body_id_trial_.active());
    assert(node.left_motor_.controller == MotionControlType::torque);
    hostTimeUs = node.body_id_trial_.start_us + 2100000;
    node.update_control(.005f);
    assert(std::fabs(node.controller_.output().voltage_v-.1f) < 1e-6f);
    hostTimeUs = node.body_id_trial_.start_us + 2300000;
    node.update_control(.005f);
    assert(std::fabs(node.controller_.output().voltage_v+.1f) < 1e-6f);
    send(node,"X");
    assert(!node.driving() && !node.body_id_trial_.active());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("#END,aborted,serial X") != std::string::npos);

    node.estimator_.last_sample_us_ = micros();
    send(node,"H\n@SIN 1 .01\n");
    hostTimeUs = node.body_id_trial_.start_us + 2250000;
    node.update_control(.005f);
    assert(node.controller_.output().speed_lean_deg > 0);
    assert(node.controller_.output().voltage_v < 0);
    node.last_control_us_ = micros();
    hostTimeUs += 600000;
    node.spin_once();
    assert(node.fault_latched_ && !node.driving());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("#END,aborted,autotune heartbeat timeout") != std::string::npos);
    Serial.output.clear();
    send(node,"?");
    assert(Serial.output.find("#ERR,latched fault: autotune heartbeat timeout") != std::string::npos);
    assert(Serial.output.find("#READY") == std::string::npos);
    node.fault_latched_ = false;
    node.estimator_.ready_ = false;
    Serial.output.clear();
    send(node,"?");
    assert(Serial.output.find("#ERR,IMU calibration incomplete") != std::string::npos);
    std::cout << "PASS: exact standing-output regression, v2 parameters, pulse units, stop and heartbeat\n";
  }
};
}  // namespace robot_balance

int main() { robot_balance::BalanceNodeFixture::run(); }
