#include <cassert>
#include <cmath>
#include <iostream>
#include "robot_balance/balance_node.hpp"
#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

struct BalanceNodeFixture {
  static inline BalanceNode node;

  static void run() {
    static_assert(LEFT_I2C_SDA == 21 && LEFT_I2C_SCL == 22, "shared left bus pins");
    static_assert(RIGHT_I2C_SDA == 17 && RIGHT_I2C_SCL == 16, "right bus pins");
    Wire.registers[0x06][0x03] = 0x80;
    Wire1.registers[0x06][0x03] = 0x40;
    Wire.registers[0x68][0x75] = 0x68;
    Wire.registers[0x68][0x3F] = 0x20;
    Wire.registers[0x68][0x1B] = 0xFF;
    Wire.registers[0x68][0x1C] = 0xFF;
    node.setup();
    assert(Wire.sdaPin == 21 && Wire.sclPin == 22);
    assert(Wire1.sdaPin == 17 && Wire1.sclPin == 16);
    assert(Wire.clockHz == 100000 && Wire1.clockHz == 100000);
    assert(node.motors_ready_ && node.estimator_.ready_ && !node.fault_latched_);
    assert(std::fabs(node.left_sensor_.getSensorAngle() - _2PI * 0.5f) < 0.0001f);
    assert(std::fabs(node.right_sensor_.getSensorAngle() - _2PI * 0.25f) < 0.0001f);
    assert(Wire.registers[0x68][0x6B] == 1);
    assert(Wire.registers[0x68][0x19] == 4);
    assert(Wire.registers[0x68][0x1B] == 0xE7);
    assert(Wire.registers[0x68][0x1C] == 0xEF);
    assert(Wire.lastStopByAddress[0x68]); // The supplied I2Cdev reads use STOP before requestFrom.
    Serial.input.push_back('A');
    node.process_serial();
    assert(node.armed_);
    Wire.shortReadAddress = 0x68;
    hostTimeUs += 5000;
    node.spin_once();
    assert(node.fault_latched_ && !node.armed_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    std::cout << "PASS: shared MT6701/MPU6050 bus, angle decode, IMU failure stop\n";
  }
};

}  // namespace robot_balance

int main() {
  robot_balance::BalanceNodeFixture::run();
}
