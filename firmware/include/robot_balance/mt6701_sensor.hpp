#pragma once

#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>

#include "robot_balance/config.hpp"
#include "robot_balance/i2c_bus_diagnostic.hpp"

namespace robot_balance {

inline void disable_drive_enables() {
  digitalWrite(config::LEFT_EN, LOW);
  digitalWrite(config::RIGHT_EN, LOW);
}

struct I2cReadDiagnostic {
  uint8_t reg = 0, expected = 0, writeCode = 0;
  size_t received = 0;
  int available = 0;
};
inline bool read_registers(TwoWire& bus, uint8_t address, uint8_t reg,
                   uint8_t* data, uint8_t length, I2cReadDiagnostic& diagnostic) {
  diagnostic = {};
  diagnostic.reg = reg;
  diagnostic.expected = length;
  bus.beginTransmission(address);
  bus.write(reg);
  diagnostic.writeCode = bus.endTransmission(false);
  if (diagnostic.writeCode != 0) return false;
  diagnostic.received = bus.requestFrom(address, length, static_cast<uint8_t>(true));
  diagnostic.available = bus.available();
  if (diagnostic.received != length || diagnostic.available < length) {
    while (bus.available()) bus.read();
    return false;
  }
  for (uint8_t i = 0; i < length; ++i) data[i] = bus.read();
  return true;
}

// SimpleFOC 2.3.3's stock I2C sensor checks the register-address write but not
// a short data read. This adapter rejects both and keeps errors latched.
class Mt6701Sensor : public Sensor {
 public:
  enum class Failure { none, i2c };
  explicit Mt6701Sensor(TwoWire& bus) : bus_(bus) {}
  void init() override { Sensor::init(); }
  bool failed = false;
  Failure failure = Failure::none;
  I2cReadDiagnostic diagnostic;
  float getSensorAngle() override {
    if (failed) { disable_drive_enables(); return -1.0f; }
    uint8_t data[2];
    if (!read_registers(bus_, 0x06, 0x03, &data[0], 1, diagnostic) ||
        !read_registers(bus_, 0x06, 0x04, &data[1], 1, diagnostic)) {
      latch_failure(Failure::i2c);
      return -1.0f; // Sensor::update ignores this sample instead of inventing an angle.
    }
    return ((static_cast<uint16_t>(data[0]) << 6) | (data[1] >> 2)) * (_2PI / 16384.0f);
  }
 private:
  TwoWire& bus_;
  void latch_failure(Failure reason) {
    failed = true;
    failure = reason;
    disable_drive_enables(); // Disable both power stages before serial reporting.
  }
};

inline void print_encoder_diagnostic(const char* side, int sda, int scl, const Mt6701Sensor& sensor) {
  Serial.printf("MT6701 %s SDA%d/SCL%d addr=0x06: ", side, sda, scl);
  if (sensor.failure == Mt6701Sensor::Failure::i2c) {
    const I2cReadDiagnostic& d = sensor.diagnostic;
    if (d.writeCode != 0) {
      const char* reason = d.writeCode == 2 ? "address NACK" :
                           d.writeCode == 3 ? "data NACK" :
                           d.writeCode == 4 ? "bus error" :
                           d.writeCode == 5 ? "timeout" : "Wire error";
      Serial.printf("I2C_WRITE_FAILED reg=0x%02X wire_code=%u (%s)\n",
                    unsigned(d.reg), unsigned(d.writeCode), reason);
    } else {
      Serial.printf("I2C_SHORT_READ reg=0x%02X received=%u available=%d expected=%u\n",
                    unsigned(d.reg), unsigned(d.received), d.available, unsigned(d.expected));
    }
    print_i2c_bus_pin_levels(side, sda, scl);
    return;
  }
  Serial.println("angle read OK (magnetic field not checked)");
}

}  // namespace robot_balance
