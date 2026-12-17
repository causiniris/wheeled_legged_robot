// Task 9 starts on an already-running balance_car_new instance.
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include "robot_balance/balance_node.hpp"

namespace robot_balance {
struct BalanceNodeFixture {
  static void send(BalanceNode& node, const std::string& text) {
    Serial.input.insert(Serial.input.end(), text.begin(), text.end());
    while (Serial.available()) node.process_serial();
  }

  static void run() {
    using namespace config;
    Wire.registers[0x68][0x75] = 0x68;
    Wire.registers[0x68][0x3F] = 0x20;
    BalanceNode node;
    node.setup();
    assert(node.motors_ready_ && !node.driving() && !node.fault_latched_);
    send(node,"@INFO\n@IDCFG .0425\n");
    assert(Serial.output.find("data_period_us=20000") != std::string::npos);
    assert(Serial.output.find("body_id=1") != std::string::npos);
    assert(node.body_id_configured_);
    send(node,"@SIN 1 .01\n");
    assert(!node.armed_ && !node.body_id_trial_.active());
    assert(Serial.output.find("start balance with A") != std::string::npos);
    send(node,"A");
    assert(node.armed_ && !node.autotune_guard_);
    node.controller_.speed_integral_ = .25f;
    node.controller_.angle_integral_ = .15f;
    node.controller_.filtered_speed_rad_s_ = .3f;
    const BalanceController prior = node.controller_;
    send(node,"@SIN 1 .01\n");
    assert(node.armed_ && node.body_id_trial_.active());
    assert(node.controller_.speed_integral_ == prior.speed_integral_);
    assert(node.controller_.angle_integral_ == prior.angle_integral_);
    assert(node.controller_.filtered_speed_rad_s_ == prior.filtered_speed_rad_s_);
    assert(node.left_motor_.enabled && node.right_motor_.enabled);
    assert(node.left_motor_.controller == MotionControlType::torque);
    auto baseline = prior;
    const auto expected = baseline.update({0,0,0,0,.005f});
    node.update_control(.005f);
    assert(node.controller_.output().voltage_v == expected.voltage_v);
    assert(Serial.output.find("#DATA,") != std::string::npos);
    assert(node.body_id_trial_.sample == 1);
    hostTimeUs += 5000;
    node.update_control(.005f);
    assert(node.body_id_trial_.sample == 1);
    hostTimeUs += 15000;
    node.update_control(.005f);
    assert(node.body_id_trial_.sample == 2);
    const auto integral = node.controller_.speed_integral_;
    send(node,"D");
    assert(node.armed_ && !node.body_id_trial_.active());
    assert(node.controller_.speed_integral_ == integral);
    assert(node.left_motor_.enabled && node.right_motor_.enabled);
    assert(!node.autotune_guard_);

    send(node,"@SIN 1 .01\n");
    node.body_id_trial_.start_us = micros()-2250000;
    baseline = node.controller_;
    const auto driven = baseline.update({0,0,0,0,.005f,.01f/.0425f,0});
    node.update_control(.005f);
    assert(std::fabs(node.controller_.output().voltage_v-driven.voltage_v) < 1e-6f);
    assert(std::fabs(node.controller_.output().speed_lean_deg-driven.speed_lean_deg) < 1e-6f);
    node.body_id_trial_.start_us = micros()-8000000;
    node.last_control_us_ = micros();
    node.spin_once();
    assert(node.armed_ && !node.body_id_trial_.active());
    assert(node.left_motor_.enabled && node.right_motor_.enabled);
    assert(Serial.output.find("#END,ok,trial complete") != std::string::npos);

    send(node,"@PUL -0.10\n");
    assert(node.armed_ && node.body_id_trial_.mode == body_id::Mode::pulse);
    assert(Serial.output.find("#BEGIN,pulse,0.000000,-0.1000000,0.500000") != std::string::npos);
    for (uint32_t elapsed : {1950000u, 2100000u, 2300000u, 2600000u}) {
      hostTimeUs = node.body_id_trial_.start_us + elapsed;
      baseline = node.controller_;
      const auto undisturbed = baseline.update({0,0,0,0,.005f});
      node.update_control(.005f);
      const float disturbance = elapsed < 2000000u || elapsed >= 2500000u ? 0.0f :
                                elapsed < 2250000u ? -.10f : .10f;
      const auto output = node.controller_.output();
      assert(std::fabs(output.controller_voltage_v - undisturbed.voltage_v) < 1e-6f);
      assert(std::fabs(output.voltage_v - undisturbed.voltage_v - disturbance) < 1e-6f);
    }
    hostTimeUs = node.body_id_trial_.start_us + 4500000u;
    send(node,"H");
    node.last_control_us_ = micros();
    node.spin_once();
    assert(node.armed_ && !node.body_id_trial_.active());

    send(node,"@SIN 1 .01\n");
    hostTimeUs += 120000;
    send(node,"H");
    assert(node.last_body_id_heartbeat_ms_ == millis());
    node.last_control_us_ = micros();
    node.spin_once();
    assert(node.armed_ && node.body_id_trial_.active());
    assert(!node.autotune_guard_);
    send(node,"X");
    assert(!node.armed_ && !node.body_id_trial_.active());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);

    node.estimator_.last_sample_us_ = micros();
    send(node,"A@SIN 1 .01\n");
    assert(node.armed_ && node.body_id_trial_.active());
    hostTimeUs += 501000;
    node.last_control_us_ = micros();
    node.spin_once();
    assert(node.fault_latched_ && !node.driving());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("body-id heartbeat timeout") != std::string::npos);
    std::cout << "PASS: integrated sine and pulse, running balance, sample cadence, stop and heartbeat\n";
  }
};
}
int main() { robot_balance::BalanceNodeFixture::run(); }
