#ifdef ROBOT_BLE_REMOTE
#include "../lqr_ble/remote.hpp"
#endif
#include "robot_balance/balance_node.hpp"

namespace {
robot_balance::BalanceNode balance_node;
}  // namespace

void setup() {
  balance_node.setup();
#ifdef ROBOT_BLE_REMOTE
  ble_remote::begin();
#endif
}

void loop() {
  balance_node.spin_once();
}
