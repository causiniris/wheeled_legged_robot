#include "robot_balance/balance_node.hpp"

namespace {
robot_balance::BalanceNode balance_node;
}  // namespace

void setup() {
  balance_node.setup();
}

void loop() {
  balance_node.spin_once();
}
