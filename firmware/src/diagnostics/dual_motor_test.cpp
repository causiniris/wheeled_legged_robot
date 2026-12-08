/*
  Independent two-wheel motor test.
  Support the chassis with both wheels off the floor before reset or power-up.
  Both wheels move during FOC alignment, then run forward at 0.5 V until X.
*/
#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>
#include <atomic>
#include <math.h>

#include "robot_balance/mt6701_sensor.hpp"

namespace {
using namespace robot_balance::config;
using robot_balance::disable_drive_enables;
using robot_balance::Mt6701Sensor;
using robot_balance::print_encoder_diagnostic;

constexpr float MAX_WHEEL_SPEED = 30.0f;
constexpr uint32_t DIAGNOSTIC_TELEMETRY_MS = 200;

static_assert(LEFT_MOTOR_SIGN * LEFT_MOTOR_SIGN == 1.0f, "Left sign must be +/-1");
static_assert(RIGHT_MOTOR_SIGN * RIGHT_MOTOR_SIGN == 1.0f, "Right sign must be +/-1");

Mt6701Sensor leftSensor(Wire), rightSensor(Wire1);
BLDCMotor leftMotor(POLE_PAIRS), rightMotor(POLE_PAIRS);
BLDCDriver3PWM leftDriver(LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_EN);
BLDCDriver3PWM rightDriver(RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_EN);
bool leftLinked = false, rightLinked = false;
bool running = false, faultLatched = false;
std::atomic<bool> stopRequested{false};
uint32_t lastTelemetryMs = 0;

void printEncoderDiagnostics(bool includeHealthy = false) {
  if (includeHealthy || leftSensor.failed)
    print_encoder_diagnostic("LEFT", LEFT_I2C_SDA, LEFT_I2C_SCL, leftSensor);
  if (includeHealthy || rightSensor.failed)
    print_encoder_diagnostic("RIGHT", RIGHT_I2C_SDA, RIGHT_I2C_SCL, rightSensor);
}

void stopMotors(const char* reason) {
  const bool wasRunning = running;
  disable_drive_enables();
  if (leftLinked) {
    leftMotor.disable();
    leftMotor.target = 0;
    leftMotor.voltage.q = leftMotor.voltage.d = 0;
  }
  if (rightLinked) {
    rightMotor.disable();
    rightMotor.target = 0;
    rightMotor.voltage.q = rightMotor.voltage.d = 0;
  }
  running = false;
  if (wasRunning) Serial.printf("STOP: %s\n", reason);
}

void fault(const char* reason) {
  stopMotors(reason);
  if (!faultLatched) Serial.printf("FAULT: %s. Reset after inspection.\n", reason);
  faultLatched = true;
}

void pollStopRequest() {
  for (int n = 0; n < 16 && Serial.available() > 0; ++n) {
    const char c = Serial.read();
    if (c == 'X' || c == 'x') {
      stopRequested.store(true, std::memory_order_release);
      disable_drive_enables();
    }
  }
}

#if defined(ARDUINO_ARCH_ESP32)
void serialStopTask(void*) {
  for (;;) {
    pollStopRequest();
    if (stopRequested.load(std::memory_order_acquire)) disable_drive_enables();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

bool startStopMonitor() {
  return xTaskCreatePinnedToCore(serialStopTask, "motor-stop", 2048, nullptr, 2,
                                nullptr, 0) == pdPASS;
}
#else
bool startStopMonitor() { return true; }
#endif

bool stopIfRequested() {
#if !defined(ARDUINO_ARCH_ESP32)
  pollStopRequest();
#endif
  if (!stopRequested.load(std::memory_order_acquire)) return false;
  stopMotors("serial X");
  return true;
}

bool initializeMotor(BLDCMotor& motor, BLDCDriver3PWM& driver,
                     Mt6701Sensor& sensor, bool& linked, const char* label) {
  if (stopIfRequested()) return false;
  motor.linkSensor(&sensor);
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = DRIVER_VOLTAGE_LIMIT;
  driver.pwm_frequency = PWM_FREQUENCY_HZ;
  if (!driver.init()) return false;

  motor.linkDriver(&driver);
  linked = true;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::torque;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  motor.voltage_sensor_align = 2.0f;
  motor.LPF_velocity.Tf = 0.02f;
  motor.init();
  if (stopIfRequested()) return false;
  if (motor.motor_status != FOCMotorStatus::motor_uncalibrated) return false;

  Serial.printf("%s FOC alignment: keep wheel free; it WILL move.\n", label);
  const bool aligned = motor.initFOC();
  motor.disable();
  motor.target = 0;
  motor.voltage.q = motor.voltage.d = 0;
  if (stopIfRequested()) return false;
  if (!aligned || sensor.failed) return false;

  Serial.printf("%s ready: sensor_direction=%d, electrical_zero=%.4f\n",
                label, static_cast<int>(motor.sensor_direction), motor.zero_electric_angle);
  return true;
}

void printTelemetry() {
  if (millis() - lastTelemetryMs < DIAGNOSTIC_TELEMETRY_MS) return;
  lastTelemetryMs = millis();
  Serial.printf("state=RUN wl=%.3f wr=%.3f ul=%.2f ur=%.2f\n",
                LEFT_MOTOR_SIGN * leftMotor.shaft_velocity,
                RIGHT_MOTOR_SIGN * rightMotor.shaft_velocity,
                LEFT_MOTOR_SIGN * TEST_VOLTAGE,
                RIGHT_MOTOR_SIGN * TEST_VOLTAGE);
}
}  // namespace

void setup() {
  digitalWrite(LEFT_EN, LOW);
  digitalWrite(RIGHT_EN, LOW);
  pinMode(LEFT_EN, OUTPUT);
  pinMode(RIGHT_EN, OUTPUT);
  disable_drive_enables();

  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  if (!startStopMonitor()) {
    fault("serial stop monitor task");
    return;
  }
  delay(500);
  if (stopIfRequested()) return;
  Serial.println("V1_07_DualMotor_Test_new / ESP32 / SimpleFOC 2.3.3");
  Serial.println("Support chassis; both wheels must be off the floor.");
  Serial.printf("Left PWM32/33/25 EN12 I2C21/22; Right PWM14/27/26 EN13 I2C%d/%d\n",
                RIGHT_I2C_SDA, RIGHT_I2C_SCL);
  Serial.println("After checks and FOC alignment both wheels run at 0.5 V; X stops until reset.");

  if (!Wire.begin(LEFT_I2C_SDA, LEFT_I2C_SCL, 400000) ||
      !Wire1.begin(RIGHT_I2C_SDA, RIGHT_I2C_SCL, 400000)) {
    fault("I2C initialization");
    return;
  }
  Wire.setTimeOut(3);
  Wire1.setTimeOut(3);

  leftSensor.init();
  rightSensor.init();
  if (leftSensor.failed || rightSensor.failed) {
    fault("MT6701 angle initialization");
    printEncoderDiagnostics(true);
    return;
  }
  printEncoderDiagnostics(true);

  if (!initializeMotor(leftMotor, leftDriver, leftSensor, leftLinked, "LEFT")) {
    if (stopRequested.load(std::memory_order_acquire)) return;
    fault("motor alignment; check phases, magnets, supply and pole pairs");
    printEncoderDiagnostics();
    return;
  }
  if (!initializeMotor(rightMotor, rightDriver, rightSensor, rightLinked, "RIGHT")) {
    if (stopRequested.load(std::memory_order_acquire)) return;
    fault("motor alignment; check phases, magnets, supply and pole pairs");
    printEncoderDiagnostics();
    return;
  }

  if (stopIfRequested()) return;
  leftMotor.enable();
  if (stopIfRequested()) return;
  rightMotor.enable();
  if (stopIfRequested()) return;
  running = true;
  leftMotor.move(LEFT_MOTOR_SIGN * TEST_VOLTAGE);
  rightMotor.move(RIGHT_MOTOR_SIGN * TEST_VOLTAGE);
  lastTelemetryMs = millis();
  Serial.println("BOTH MOTORS RUNNING FORWARD AT 0.5 V; X stops until reset.");
}

void loop() {
#if !defined(ARDUINO_ARCH_ESP32)
  pollStopRequest();
#endif
  if (stopRequested.load(std::memory_order_acquire)) stopMotors("serial X");
  if (!running || faultLatched) {
    delay(2);
    return;
  }

  leftMotor.loopFOC();
  if (leftSensor.failed) {
    fault("LEFT MT6701 I2C read");
    printEncoderDiagnostics();
    return;
  }
  rightMotor.loopFOC();
  if (rightSensor.failed) {
    fault("RIGHT MT6701 I2C read");
    printEncoderDiagnostics();
    return;
  }

  if (!isfinite(leftMotor.shaft_velocity) || !isfinite(rightMotor.shaft_velocity)) {
    fault("invalid wheel speed");
    return;
  }
  if (fabsf(leftMotor.shaft_velocity) > MAX_WHEEL_SPEED ||
      fabsf(rightMotor.shaft_velocity) > MAX_WHEEL_SPEED) {
    fault("wheel overspeed");
    return;
  }

  leftMotor.move(LEFT_MOTOR_SIGN * TEST_VOLTAGE);
  rightMotor.move(RIGHT_MOTOR_SIGN * TEST_VOLTAGE);

  printTelemetry();
}
