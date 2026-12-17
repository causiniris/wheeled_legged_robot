#pragma once

#include <Arduino.h>

namespace robot_balance {

inline void print_i2c_bus_pin_levels(const char* bus, int sda_pin, int scl_pin) {
  const bool sda_high = digitalRead(sda_pin) == HIGH;
  const bool scl_high = digitalRead(scl_pin) == HIGH;
  Serial.printf("I2C_LINE_STATUS %s SDA_GPIO%d=%s SCL_GPIO%d=%s\n",
                bus, sda_pin, sda_high ? "HIGH" : "LOW",
                scl_pin, scl_high ? "HIGH" : "LOW");

  if (!sda_high && !scl_high) {
    Serial.printf("I2C_HINT %s both lines read LOW after the failed transfer; check for a bus short or a sensor holding the bus.\n",
                  bus);
  } else if (!sda_high) {
    Serial.printf("I2C_HINT %s SDA on GPIO%d reads LOW; check the SDA wire, connector, and connected sensors.\n",
                  bus, sda_pin);
  } else if (!scl_high) {
    Serial.printf("I2C_HINT %s SCL on GPIO%d reads LOW; check the SCL wire, connector, and connected sensors.\n",
                  bus, scl_pin);
  } else {
    Serial.printf("I2C_HINT %s SDA and SCL both read HIGH after the failed transfer; the pin snapshot cannot isolate a line. Check sensor power, connection, and intermittent faults.\n",
                  bus);
  }
}

}  // namespace robot_balance
