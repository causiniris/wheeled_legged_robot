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
    node.trim_deg_ = node.estimator_.pitch_deg() - 9;
    command('A');
    assert(!node.driving());
    node.trim_deg_ = node.estimator_.pitch_deg() - 2;
    command('A');
    assert(node.armed_);
    node.update_control(0.005f);
    assert(std::abs(node.controller_.output().voltage_v - 2.54818f) < 0.0001f);
    command('X');
    assert(!node.driving() && node.controller_.output().voltage_v == 0);
    command('A');
    assert(node.armed_);
    node.trim_deg_ -= 20;
    node.update_control(0.005f);
    assert(node.fault_latched_ && !node.driving());
    assert(!hostPins[config::LEFT_EN] && !hostPins[config::RIGHT_EN]);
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
