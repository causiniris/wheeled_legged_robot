#include "robot_balance/balance_node.hpp"

#include "robot_balance/config.hpp"

namespace robot_balance {
using namespace config;

bool BalanceNode::initialize_motor(BLDCMotor& motor, BLDCDriver3PWM& driver,
                     Mt6701Sensor& sensor, bool& linked, const char* label) {
  motor.linkSensor(&sensor);
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = DRIVER_VOLTAGE_LIMIT;
  driver.pwm_frequency = PWM_FREQUENCY_HZ;
  if (!driver.init()) {
    disable_drive_enables();
    Serial.printf("%s driver initialization FAILED\n", label);
    return false;
  }
  motor.linkDriver(&driver);
  linked = true; // Only now is motor.disable() safe to call.
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::torque;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  motor.voltage_sensor_align = FOC_ALIGN_VOLTAGE;
  motor.LPF_velocity.Tf = WHEEL_VELOCITY_FILTER_S;
  motor.init();
  if (motor.motor_status != FOCMotorStatus::motor_uncalibrated) {
    motor.disable();
    disable_drive_enables();
    Serial.printf("%s motor initialization FAILED\n", label);
    return false;
  }
  Serial.printf("%s FOC alignment: keep wheel free; it WILL move.\n", label);
  Serial.printf("%s configuration: supply=%.2f V (configured, not measured), alignment=%.2f V, pole_pairs=%d\n",
                label, SUPPLY_VOLTAGE, motor.voltage_sensor_align, POLE_PAIRS);
  const float startAngle = sensor.getSensorAngle();
  if (sensor.failed) {
    motor.disable();
    Serial.printf("%s FOC result: FAILED (encoder read before alignment)\n", label);
    return false;
  }
  const bool aligned = motor.initFOC();
  motor.disable();
  motor.target = 0;
  motor.voltage.q = motor.voltage.d = 0;
  const float endAngle = sensor.failed ? -1.0f : sensor.getSensorAngle();
  if (startAngle >= 0 && endAngle >= 0)
    Serial.printf("%s encoder start=%.3f rad end=%.3f rad (endpoint readings only)\n",
                  label, startAngle, endAngle);
  if (!aligned || sensor.failed) {
    Serial.printf("%s FOC result: FAILED (initFOC=%d encoder_fault=%d)\n",
                  label, int(aligned), int(sensor.failed));
    return false;
  }
  Serial.printf("%s FOC result: OK\n", label);
  Serial.printf("%s ready: sensor_direction=%d, electrical_zero=%.4f\n",
                label, static_cast<int>(motor.sensor_direction), motor.zero_electric_angle);
  return true;
}

}  // namespace robot_balance
