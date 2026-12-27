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
    assert(node.estimator_.zero_deg() == 0 && node.trim_deg_ == -2.12f);
    command('K');
    Wire.registers[0x68][0x3D] = 1;
    command('C');
    assert(node.estimator_.zero_deg() == 0 && node.trim_deg_ == -2.12f);
    assert(std::abs(node.estimator_.pitch_deg()) > 0.1f);
    Wire.registers[0x68][0x3D] = 0;
    command('C');
    node.trim_deg_ = node.estimator_.pitch_deg() - 9;
    command('A');
    assert(!node.driving());
    node.trim_deg_ = node.estimator_.pitch_deg() - 2;
    command('A');
    assert(node.armed_);
    node.update_control(0.005f);
    assert(std::abs(node.controller_.output().voltage_v - 2.54818f) < 0.0001f);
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
    command('X');
    assert(!node.driving() && node.controller_.output().voltage_v == 0);
    command('A');
    assert(node.armed_);
    node.trim_deg_ -= 20;
    node.update_control(0.005f);
    assert(!node.fault_latched_ && !node.driving());
    assert(!hostPins[config::LEFT_EN] && !hostPins[config::RIGHT_EN]);
    command('A');
    assert(!node.armed_);
    node.trim_deg_ = before;
    command('A');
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
