#include <cassert>
#include <cmath>
#include "robot_balance/balance_controller.hpp"
int main() {
  robot_balance::BalanceController zero, forward, reverse;
  assert(zero.speed_kp == 0.20f && zero.speed_ki == 0.0f);
  const auto z = zero.update({0, 0, 0, 0, 0.005f});
  const auto f = forward.update({0, 0, 0, 0, 0.005f, 1});
  const auto r = reverse.update({0, 0, 0, 0, 0.005f, -1});
  for (int i = 0; i < 100; ++i) forward.update({0, 0, 0, 0, 0.005f, 1});
  const auto released = forward.update({0, 0, 0, 0, 0.005f});
  assert(released.speed_lean_deg == 0 && released.voltage_v == 0);
  assert(forward.update({0, 0, 0, 0, 0.005f, -1}).speed_lean_deg == r.speed_lean_deg);
  assert(reverse.update({0, 0, 0, -5, 0.005f}).speed_lean_deg > 0);
  assert(z.speed_lean_deg == 0);
  assert(f.speed_lean_deg * r.speed_lean_deg < 0);
  assert(std::fabs(f.speed_lean_deg + r.speed_lean_deg) < 1e-6f);
  assert(std::fabs(f.voltage_v) <= robot_balance::config::MOTOR_VOLTAGE_LIMIT);
}
