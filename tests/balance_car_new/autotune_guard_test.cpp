#include <cassert>
#include <iostream>
#include "robot_balance/balance_node.hpp"
#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

struct BalanceNodeFixture {
  static inline BalanceNode node;

  static void command(char c) { Serial.input.push_back(c); node.process_serial(); }

  static void run() {
    Wire.registers[0x68][0x75] = 0x68;
    Wire.registers[0x68][0x3F] = 0x20;
    node.setup();
    assert(node.motors_ready_ && node.estimator_.ready_ && !node.driving());

    command('H');
    assert(Serial.output.find("AUTOTUNE GUARD ON") != std::string::npos);
    for (int i = 0; i < 110; ++i) { hostTimeUs += 5000; node.spin_once(); }
    command('A');
    assert(!node.armed_);
    assert(Serial.output.find("Cannot start: autotune heartbeat expired") != std::string::npos);
    command('H');
    command('A');
    assert(node.armed_);
    for (int i = 0; i < 80; ++i) {
      hostTimeUs += 5000;
      if (i == 40) command('H');
      node.spin_once();
    }
    assert(node.armed_);
    for (int i = 0; i < 110; ++i) {
      hostTimeUs += 5000;
      node.spin_once();
    }
    assert(node.fault_latched_ && !node.driving());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("autotune heartbeat timeout") != std::string::npos);
    command('H'); command('A');
    assert(!node.armed_);
    assert(node.fault_latched_);
    std::cout << "PASS: autotune heartbeat timeout disables motors and latches fault\n";
  }
};

}  // namespace robot_balance

int main() {
  robot_balance::BalanceNodeFixture::run();
}
