#include <cassert>
#include <cmath>
#include "robot_balance/balance_node.hpp"

namespace robot_balance {
struct BalanceNodeFixture {
  static void check() {
    BalanceNode node;
    Wire.registers[0x68][0x75] = 0x68;
    Wire.registers[0x68][0x3F] = 0x20;
    node.setup();
    assert(node.estimator_.ready() && !node.driving());
    auto command = [&](char key) {
      Serial.input.push_back(key);
      node.process_serial();
    };
    assert(node.estimator_.zero_deg() == 0 && node.trim_deg_ == -0.12f);
    command('K');
    Wire.registers[0x68][0x3D] = 1;
    command('C');
    assert(node.estimator_.zero_deg() == 0 && node.trim_deg_ == -0.12f);
    assert(std::abs(node.estimator_.pitch_deg()) > 0.1f);
    Wire.registers[0x68][0x3D] = 0;
    command('C');
    command('A');
    assert(!node.armed_);
    delay(301);
    node.estimator_.last_sample_us_ = micros();
    node.trim_deg_ = node.estimator_.pitch_deg() - 9;
    command('P');
    assert(!node.driving());
    node.trim_deg_ = node.estimator_.pitch_deg() - 2;
    command('P');
    assert(node.armed_);
    node.update_control(0.005f);
    assert(std::abs(node.controller_.output().voltage_v - 2.54818f) < 0.0001f);
    const float saved_trim = node.trim_deg_;
    node.trim_deg_ = node.estimator_.pitch_deg();
    for (char key : {'w', 'S'}) {
      command(key);
      const float ref = key == 'w' ? 5.0f : -5.0f;
      assert(node.remote_speed_ == ref);
      node.update_control(.005f);
      assert(std::abs(node.controller_.output().voltage_v + .424873f*ref) < 1e-5f);
      delay(500);
      command(key);
      delay(1499);
      node.expire_move();
      assert(node.remote_speed_ == ref);
      delay(1);
      node.expire_move();
      node.update_control(.005f);
      assert(node.armed_ && node.remote_speed_ == 0 && node.controller_.output().voltage_v == 0);
    }
    node.estimator_.last_sample_us_ = micros();
    for (char key : {'a','D'}) {
      command(key);
      const float turn = key == 'a' ? -1.0f : 1.0f;
      delay(999);
      node.expire_move();
      assert(node.remote_turn_ == turn && node.remote_speed_ == 0);
      delay(1);
      node.expire_move();
      assert(node.armed_ && node.remote_turn_ == 0);
    }
    node.estimator_.last_sample_us_ = micros();
    node.trim_deg_ = saved_trim;
    const float before = node.trim_deg_;
    const float zero = node.estimator_.zero_deg();
    command('j');
    assert(node.armed_ && std::abs(node.trim_deg_-before+.01f)<1e-5f);
    command('K');
    assert(std::abs(node.trim_deg_-before)<1e-5f);
    command('=');
    assert(node.armed_ && std::abs(node.trim_deg_ - before - .1f) < 1e-5f);
    node.update_control(.005f);
    assert(node.controller_.output().voltage_v < 2.43f);
    command('-');
    assert(std::abs(node.trim_deg_ - before) < 1e-5f);
    for (int i = 0; i < 120; ++i) command('+');
    assert(node.trim_deg_ == 5);
    for (int i = 0; i < 120; ++i) command('-');
    assert(node.trim_deg_ == -5 && node.armed_ && node.estimator_.zero_deg() == zero);
    node.trim_deg_ = before;
    command('W');
    assert(node.remote_speed_ == 5.0f);
    command('X');
    assert(node.remote_speed_ == 0);
    assert(!node.driving() && node.controller_.output().voltage_v == 0);
    command('P');
    assert(node.armed_);
    node.trim_deg_ -= 20;
    node.update_control(0.005f);
    assert(!node.fault_latched_ && !node.driving());
    assert(!hostPins[config::LEFT_EN] && !hostPins[config::RIGHT_EN]);
    command('P');
    assert(!node.armed_);
    node.trim_deg_ = before;
    command('P');
    assert(node.armed_);
  }
};
}

int main() {
  robot_balance::BalanceController controller;
  auto voltage = [&](float pitch, float rate, float shaft) {
    return controller.update({pitch, rate, 0, shaft, 0.005f}).voltage_v;
  };
  assert(voltage(0, 0, 0) == 0);
  assert(std::abs(voltage(0, 0, 1) - 0.424873f) < 1e-5f);
  assert(std::abs(voltage(0, 10, 0) - 1.45916f) < 0.0001f);
  assert(voltage(5, 0, 0) == 3 && voltage(-5, 0, 0) == -3);
  robot_balance::BalanceNodeFixture::check();
}
