// Host checks of the controller; they do not simulate physical balance.
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "robot_balance/balance_node.hpp"
#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

struct BalanceNodeFixture {
  static inline BalanceNode node;

  static void command(char c) { Serial.input.push_back(c); node.process_serial(); }
  static void command_line(const std::string& text) {
    Serial.input.insert(Serial.input.end(), text.begin(), text.end());
    while (Serial.available()) node.process_serial();
  }
  static void setImuWord(uint8_t reg, int16_t raw) {
    Wire.registers[0x68][reg] = static_cast<uint16_t>(raw) >> 8;
    Wire.registers[0x68][reg + 1] = static_cast<uint8_t>(raw);
  }
  static void setAccelZ(int16_t raw) { setImuWord(0x3F, raw); }
  static void setPitchGyro(int16_t raw) { setImuWord(0x43, raw); }
  static void setAccelPitchDeg(float deg) {
    const float radians = deg * control_math::RAD_PER_DEG;
    setImuWord(0x3B, 0);
    setImuWord(0x3D, static_cast<int16_t>(std::lround(8192 * std::sin(radians))));
    setAccelZ(static_cast<int16_t>(std::lround(8192 * std::cos(radians))));
  }
  static void failLeftSensorDuringAlignment() { Wire.shortReadAddress = 0x06; }
  static void failRightSensorDuringAlignment() {
    if (hostInitFocCalls == 2) Wire1.shortReadAddress = 0x06;
  }
  static void prepareHealthyDevices() {
    Serial.output.clear(); Serial.input.clear();
    node.fault_latched_ = false; node.estimator_.ready_ = node.motors_ready_ = node.armed_ = false; node.test_wheel_ = 0;
    node.left_sensor_.failed = node.right_sensor_.failed = false;
    node.left_sensor_.failure = node.right_sensor_.failure = Mt6701Sensor::Failure::none;
    node.left_driver_.failInit = node.right_driver_.failInit = false;
    node.left_motor_.failInitFoc = node.right_motor_.failInitFoc = false;
    hostInitFocCalls = 0; hostInitFocHook = nullptr;
    Wire.nackAddress = Wire.shortReadAddress = Wire1.nackAddress = Wire1.shortReadAddress = -1;
    Wire.nackCode = Wire1.nackCode = 2;
    Wire.registers[0x68][0x75] = 0x68;
    setAccelPitchDeg(0);
    setImuWord(0x43, 0);
    setImuWord(0x45, 0);
    setImuWord(0x47, 0);
    node.left_motor_.shaft_velocity = node.right_motor_.shaft_velocity = 0;
  }
  static void healthySetup() {
    prepareHealthyDevices();
    node.setup();
    assert(node.motors_ready_ && node.estimator_.ready_ && !node.fault_latched_ && !node.driving());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
  }
  static void check_motor_speed_test() {
    healthySetup();
    assert(Serial.output.find("MOTOR_CFG ") != std::string::npos);
    Serial.output.clear();
    command('M');
    assert(Serial.output.find("bus_v=12.00 uq_max_v=3.00") != std::string::npos);
    assert(Serial.output.find("motor_kp=0.031 motor_ki=0.043") != std::string::npos);
    assert(Serial.output.find("right_motor_kp=0.012 right_motor_ki=0.052") != std::string::npos);
    assert(!node.driving());

    for (char key : {'B', 'b', 'N', 'n'}) {
      healthySetup();
      const bool left = key == 'B' || key == 'b';
      const float reference = (key == 'B' || key == 'N') ? 10.0f : -10.0f;
      command(key);
      node.spin_once();
      assert(node.test_wheel_ == (left ? 1 : 2) && !node.armed_);
      assert(hostPins[LEFT_EN] == left && hostPins[RIGHT_EN] != left);
      auto& motor = left ? node.left_motor_ : node.right_motor_;
      assert(motor.controller == MotionControlType::velocity);
      assert(motor.PID_velocity.P == (left ? 0.031f : 0.012f));
      assert(motor.PID_velocity.I == (left ? 0.043f : 0.052f));
      assert(motor.PID_velocity.limit == SPEED_TEST_VOLTAGE_LIMIT);
      const float shaft_sign = left ? -1.0f : 1.0f;
      assert(motor.target == reference * shaft_sign);
      assert(motor.voltage.q * motor.target > 0.0f);
      Serial.output.clear();
      command('A'); assert(!node.armed_);
      motor.shaft_velocity = 0.5f * reference * shaft_sign;
      for (int i = 0; i < 4; ++i) { hostTimeUs += 20000; node.spin_once(); }
      assert(Serial.output.find("speed_ref=") != std::string::npos);
      assert(Serial.output.find("test_u=") != std::string::npos);
      const std::string speed_field = std::string(left ? "wl=" : "wr=") + (reference > 0 ? "5.00 " : "-5.00 ");
      assert(Serial.output.find(speed_field) != std::string::npos);
      motor.shaft_velocity = 0.0f;
      // Stop through both paths, then confirm the normal commands are voltage again.
      if (key == 'B') {
        for (int i = 0; i < 200; ++i) { hostTimeUs += 20000; node.spin_once(); }
        assert(Serial.output.find("STOP: wheel test complete") != std::string::npos);
      } else {
        command('X');
      }
      assert(!node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
      command('A');
      assert(node.armed_ && hostPins[LEFT_EN] && hostPins[RIGHT_EN]);
      assert(node.left_motor_.controller == MotionControlType::torque);
      assert(node.right_motor_.controller == MotionControlType::torque);
      command('X');
    }

    healthySetup();
    command('b'); Wire.shortReadAddress = 0x06; node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
  }

  static void run() {
    check_motor_speed_test();
    healthySetup();
    Serial.output.clear();
    command_line("@> 0.029 0.039\n");
    assert(!node.driving());
    assert(Serial.output.find("motor_pi_edit=1") != std::string::npos);
    assert(Serial.output.find("right_motor_kp=0.029 right_motor_ki=0.039") != std::string::npos);
    assert(node.left_motor_.PID_velocity.P == 0.031f);
    command_line("@< 0.028 0.041\n");
    assert(node.left_motor_.PID_velocity.P == 0.028f && node.left_motor_.PID_velocity.I == 0.041f);
    command_line("@> nan 0.040\n");
    command_line("@> 0.035 2.000\n");
    command_line("@> 0.035 0.040 " + std::string(40, 'A') + "\n");
    assert(node.right_motor_.PID_velocity.P == 0.029f && !node.driving());
    command('N'); node.spin_once();
    assert(node.right_motor_.PID_velocity.P == 0.029f && node.right_motor_.PID_velocity.I == 0.039f);
    command_line("@> 0.035 0.044\n");
    assert(node.driving() && node.right_motor_.PID_velocity.P == 0.029f);
    command_line("@> 0.035 X0.044A\n");
    assert(!node.driving() && node.right_motor_.PID_velocity.P == 0.029f);

    healthySetup();
    setPitchGyro(1310);
    assert(node.estimator_.update(0.005f).valid);
    assert(std::abs(node.estimator_.pitch_deg() - 0.05f) < 0.001f);
    assert(node.estimator_.rate_deg_s() == 10.0f);
    assert(node.estimator_.control_rate_deg_s() > 0.0f && node.estimator_.control_rate_deg_s() < 5.0f);
    for (int i = 0; i < 20; ++i) assert(node.estimator_.update(0.005f).valid);
    assert(std::abs(node.estimator_.control_rate_deg_s() - 10.0f) < 0.01f);
    setPitchGyro(32767);
    assert(node.estimator_.update(0.005f).valid);
    assert(node.estimator_.control_rate_deg_s() == 0.0f);
    prepareHealthyDevices();
    setAccelPitchDeg(25); // Board mounted at 25 degrees when the body is upright.
    node.setup();
    assert(node.estimator_.ready_ && !node.driving() && node.estimator_.pitch_deg_ == 0 && node.trim_deg_ == 0);
    hostTimeUs += 50000; node.spin_once(); // An estimator restart also uses the saved zero.
    assert(std::abs(node.estimator_.pitch_deg_) < 0.01f);
    assert(Serial.output.find("pitch=0.00 set=0.00") != std::string::npos);
    setAccelPitchDeg(35);
    hostTimeUs += 50000; node.spin_once();
    assert(std::abs(node.estimator_.pitch_deg_ - 10) < 0.01f);
    command('A'); assert(node.armed_);
    assert(Serial.output.find("WARNING: arm pitch") != std::string::npos);
    command('X');
    assert(Serial.output.find("axis=X signs=1/") != std::string::npos);
    assert(Serial.output.find("Kp=60.00 Ki=0.00 Kd=2.26") != std::string::npos);
    command('1'); assert(node.controller_.gains.kp == 60.5f);
    node.controller_.gains.kp = 99.5f;
    command('1'); command('1'); assert(node.controller_.gains.kp == 100.0f);
    command('0'); assert(node.controller_.gains.kp == 99.5f);
    node.controller_.gains.kp = INITIAL_ANGLE_KP;

    setImuWord(0x47, 2620);
    setImuWord(0x45, -3930);
    setPitchGyro(1310);
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(std::abs(node.estimator_.rate_deg_s_ - 10) < 0.01f);
    setPitchGyro(-1310);
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(std::abs(node.estimator_.rate_deg_s_ + 10) < 0.01f);
    setImuWord(0x43, 0); setImuWord(0x45, 0); setImuWord(0x47, 0);

    command('+'); assert(std::abs(node.trim_deg_ - 0.1f) < 0.001f);
    setAccelPitchDeg(175);
    command('C');
    assert(node.estimator_.ready_ && !node.driving() && node.estimator_.pitch_deg_ == 0 && node.trim_deg_ == 0);
    setAccelPitchDeg(-175);
    hostTimeUs += 5000; node.spin_once();
    assert(node.estimator_.pitch_deg_ > 0 && node.estimator_.pitch_deg_ < 0.2f); // +10 degrees through the wrap.
    hostTimeUs += 50000; node.spin_once();
    assert(std::abs(node.estimator_.pitch_deg_ - 10) < 0.01f);

    prepareHealthyDevices();
    setAccelZ(5898); // 0.72 g: accepted in the expanded range
    assert(node.calibrate_imu());
    setAccelZ(11305); // 1.38 g: accepted in the expanded range
    assert(node.calibrate_imu());
    setAccelZ(5652); // 0.69 g: warn only
    assert(node.calibrate_imu());
    setAccelZ(11551); // 1.41 g: warn only
    assert(node.calibrate_imu());
    setAccelZ(8192);
    setPitchGyro(1441); // 1441 / 131 = 11 deg/s: bias warn only
    assert(node.calibrate_imu());
    setPitchGyro(0);

    prepareHealthyDevices();
    setAccelZ(12288); // 1.5 g: warn and calibrate at startup
    node.setup();
    assert(node.motors_ready_ && node.estimator_.ready_ && !node.fault_latched_ && !node.driving());
    assert(Serial.output.find("CALIBRATION WARNING: acceleration") != std::string::npos);
    setAccelZ(8192);
    command('A');
    assert(node.armed_ && node.estimator_.ready_ && !node.fault_latched_);
    command('X');
    assert(!node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);

    prepareHealthyDevices();
    setAccelZ(0); // No usable acceleration for an entire calibration.
    node.setup();
    assert(node.motors_ready_ && !node.estimator_.ready_ && !node.fault_latched_ && !node.driving());
    setAccelZ(8192);
    command('C'); // permit checking telemetry and direction before arming
    assert(node.estimator_.ready_ && !node.fault_latched_ && !node.driving());
    assert(Serial.output.find("IMU calibrated. Ready but disarmed.") != std::string::npos);
    node.left_motor_.shaft_velocity = std::numeric_limits<float>::quiet_NaN();
    command('A');
    assert(!node.armed_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    node.left_motor_.shaft_velocity = 0;

    prepareHealthyDevices();
    node.left_motor_.failInitFoc = true;
    node.setup();
    assert(hostInitFocCalls == 2);
    assert(Serial.output.find("LEFT FOC result: FAILED") != std::string::npos);
    assert(Serial.output.find("RIGHT FOC result: OK") != std::string::npos);
    assert(node.fault_latched_ && !node.motors_ready_ && !node.estimator_.ready_ && !node.driving());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    command('A'); assert(!node.armed_);

    prepareHealthyDevices();
    node.left_driver_.failInit = true;
    node.setup();
    assert(hostInitFocCalls == 1);
    assert(Serial.output.find("LEFT driver initialization FAILED") != std::string::npos);
    assert(Serial.output.find("RIGHT FOC result: OK") != std::string::npos);
    assert(node.fault_latched_ && !node.motors_ready_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);

    prepareHealthyDevices();
    node.left_motor_.failInitFoc = node.right_motor_.failInitFoc = true;
    node.setup();
    assert(hostInitFocCalls == 2);
    assert(Serial.output.find("Alignment summary: LEFT=FAILED RIGHT=FAILED") != std::string::npos);
    assert(node.fault_latched_ && !node.motors_ready_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);

    prepareHealthyDevices();
    node.right_motor_.failInitFoc = true;
    node.setup();
    assert(hostInitFocCalls == 2);
    assert(Serial.output.find("LEFT FOC result: OK") != std::string::npos);
    assert(Serial.output.find("RIGHT FOC result: FAILED") != std::string::npos);
    assert(node.fault_latched_ && !node.motors_ready_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);

    prepareHealthyDevices();
    hostInitFocHook = failRightSensorDuringAlignment;
    hostPinReadHook = [](int pin) { return pin == RIGHT_I2C_SCL ? LOW : HIGH; };
    node.setup();
    assert(node.fault_latched_ && !node.motors_ready_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("I2C_LINE_STATUS RIGHT SDA_GPIO17=HIGH SCL_GPIO16=LOW")
           != std::string::npos);
    assert(Serial.output.find("SCL on GPIO16 reads LOW") != std::string::npos);
    hostPinReadHook = nullptr;
    Serial.output.clear();
    command('A');
    assert(!node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("Cannot start: RIGHT MT6701 I2C during FOC alignment")
           != std::string::npos);
    assert(Serial.output.find("I2C_SHORT_READ reg=0x03") != std::string::npos);

    prepareHealthyDevices();
    hostInitFocHook = failLeftSensorDuringAlignment;
    node.setup();
    assert(hostInitFocCalls == 1); // do not run the other motor after an I2C fault
    assert(node.fault_latched_ && !node.motors_ready_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);

    prepareHealthyDevices();
    Wire.registers[0x68][0x75] = 0x70;
    assert(node.estimator_.initialize());
    assert(Serial.output.find("WHO_AM_I=0x70") != std::string::npos);

    prepareHealthyDevices();
    Wire.nackAddress = 0x68;
    assert(!node.estimator_.initialize());
    assert(Serial.output.find("MPU6050 I2C_ERROR: WHO_AM_I read failed") != std::string::npos);

    prepareHealthyDevices();
    Wire.registers[0x68][0x75] = 0xFF;
    assert(!node.estimator_.initialize());
    assert(Serial.output.find("WHO_AM_I=0xFF") != std::string::npos);

    prepareHealthyDevices();
    node.left_linked_ = node.right_linked_ = false;
    node.left_driver_.failInit = true;
    assert(!node.initialize_motor(node.left_motor_, node.left_driver_, node.left_sensor_, node.left_linked_, "LEFT"));
    node.latch_fault("test failed initialization");
    assert(!node.left_linked_ && !node.right_linked_ && node.fault_latched_);

    prepareHealthyDevices();
    Wire.nackAddress = 0x06; Wire1.shortReadAddress = 0x06;
    node.setup();
    assert(node.fault_latched_ && !node.motors_ready_ && !node.driving());
    assert(!hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("MT6701 LEFT SDA21/SCL22 addr=0x06: I2C_WRITE_FAILED") != std::string::npos);
    assert(Serial.output.find("MT6701 RIGHT SDA17/SCL16 addr=0x06: I2C_SHORT_READ") != std::string::npos);
    command('A'); assert(!node.armed_);

    healthySetup();
    command('5');
    assert(fabsf(node.controller_.gains.ki - 0.1f) < 0.001f);
    command('4');
    assert(fabsf(node.controller_.gains.ki) < 0.001f);
    hostTimeUs += 50000;
    node.publish_telemetry();
    assert(Serial.output.find("ms=") != std::string::npos);
    assert(Serial.output.find("kp=") != std::string::npos);
    assert(Serial.output.find("ki=") != std::string::npos);
    assert(Serial.output.find("kd=") != std::string::npos);
    assert(node.update_pitch(0.005f)); node.last_control_us_ = micros();
    hostTimeUs += 20000;
    command('A'); assert(!node.armed_);
    assert(node.update_pitch(0.005f)); node.last_control_us_ = micros();
    command('A'); assert(node.armed_ && hostPins[LEFT_EN] && hostPins[RIGHT_EN]);
    const float armedKp = node.controller_.gains.kp;
    command('1'); assert(node.controller_.gains.kp == armedKp); // gains only change while disarmed
    command('C'); assert(node.armed_);
    node.controller_.angle_integral_ = 0.5f;
    command('X'); assert(!node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(node.controller_.angle_integral_ == 0);
    assert(node.left_motor_.voltage.q == 0 && node.right_motor_.voltage.q == 0);

    healthySetup(); command('L'); assert(node.test_wheel_ == 1 && hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    for (int i = 0; i < 41; ++i) { hostTimeUs += 5000; node.spin_once(); }
    assert(!node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN] && !node.fault_latched_);

    healthySetup(); command('A'); Wire.shortReadAddress = 0x06; node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("MT6701 LEFT SDA21/SCL22 addr=0x06: I2C_SHORT_READ") != std::string::npos);
    Wire.shortReadAddress = -1; command('A'); assert(!node.armed_);

    healthySetup(); command('A'); Wire1.nackAddress = 0x06; node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("MT6701 RIGHT SDA17/SCL16 addr=0x06: I2C_WRITE_FAILED") != std::string::npos);

    healthySetup(); command('A'); Wire.nackAddress = 0x68; hostTimeUs += 5000; node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("FAULT: MPU6050 I2C_ERROR: register write failed") != std::string::npos);
    assert(Serial.output.find("reg=0x3B wire_code=2 received=0 expected=14") != std::string::npos);

    healthySetup(); command('A');
    hostPinReadHook = [](int pin) { return pin == LEFT_I2C_SDA ? LOW : HIGH; };
    Wire.shortReadAddress = 0x68; hostTimeUs += 5000; node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("FAULT: MPU6050 I2C_ERROR: short read") != std::string::npos);
    assert(Serial.output.find("reg=0x3B wire_code=0 received=13 expected=14") != std::string::npos);
    assert(Serial.output.find("I2C_LINE_STATUS LEFT MPU6050/MT6701 SDA_GPIO21=LOW SCL_GPIO22=HIGH")
           != std::string::npos);
    assert(Serial.output.find("SDA on GPIO21 reads LOW") != std::string::npos);
    hostPinReadHook = nullptr;

    healthySetup(); command('A'); setAccelZ(20480); // 2.5 g is within the new full scale.
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(node.armed_ && !node.fault_latched_);

    healthySetup(); command('A'); setAccelZ(32767);
    for (int i = 0; i < 24; ++i) { hostTimeUs += BALANCE_PERIOD_US; node.spin_once(); }
    assert(node.armed_ && !node.fault_latched_ && hostPins[LEFT_EN] && hostPins[RIGHT_EN]);
    auto warning = Serial.output.find("WARNING: MPU6050 DATA_RANGE: accelerometer saturation");
    assert(warning != std::string::npos);
    assert(Serial.output.find("WARNING: MPU6050 DATA_RANGE:", warning + 1) == std::string::npos);

    healthySetup(); setAccelZ(32767);
    Serial.input.push_back('A');
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(node.armed_ && !node.fault_latched_ && Serial.input.empty());

    healthySetup(); command('A');
    setImuWord(0x3B, 11710); setAccelZ(214); setPitchGyro(1310);
    for (int i = 0; i < 20; ++i) { hostTimeUs += BALANCE_PERIOD_US; node.spin_once(); }
    assert(node.armed_ && !node.fault_latched_);
    assert(std::abs(node.estimator_.pitch_deg_ - 1.0f) < 0.01f);
    assert(Serial.output.find("pitch-plane acceleration too low") != std::string::npos);
    setPitchGyro(32767);
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(node.armed_ && !node.fault_latched_ && node.estimator_.rate_deg_s_ == 0.0f);
    assert(std::abs(node.estimator_.pitch_deg_ - 1.0f) < 0.01f);

    healthySetup(); command('A'); setPitchGyro(32767);
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(node.armed_ && !node.fault_latched_);
    assert(Serial.output.find("WARNING: MPU6050 DATA_RANGE: gyroscope saturation") != std::string::npos);

    healthySetup(); command('A'); setAccelZ(0);
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(node.armed_ && !node.fault_latched_);
    assert(Serial.output.find("WARNING: MPU6050 DATA_RANGE: acceleration near zero") != std::string::npos);

    healthySetup(); command('A'); hostTimeUs += MAX_CONTROL_GAP_US + 1; node.spin_once();
    assert(node.fault_latched_ && !node.armed_ && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    healthySetup(); command('V'); command('A');
    hostTimeUs += BALANCE_PERIOD_US;
    node.left_motor_.shaft_velocity = 31.0f * LEFT_MOTOR_SIGN;
    node.right_motor_.shaft_velocity = 32.0f * RIGHT_MOTOR_SIGN;
    for (int i = 0; i < 40; ++i) { node.spin_once(); hostTimeUs += BALANCE_PERIOD_US; }
    assert(node.armed_ && !node.fault_latched_ && hostPins[LEFT_EN] && hostPins[RIGHT_EN]);
    assert(std::abs(node.controller_.output().speed_lean_deg + 1.0f) < 0.001f);
    // A 1-degree lean reference contributes Kp * pi/180 volts (about 1.05 V at Kp=60).
    assert(std::abs(node.controller_.output().voltage_v -
                    node.controller_.gains.kp * control_math::RAD_PER_DEG) < 0.01f);
    assert(node.controller_.output().voltage_v < MOTOR_VOLTAGE_LIMIT);
    node.right_motor_.shaft_velocity = std::numeric_limits<float>::quiet_NaN();
    node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("FAULT: invalid wheel speed") != std::string::npos);
    const auto set_pitch = [](float angle) {
      node.estimator_.pitch_deg_ = angle;
      setAccelPitchDeg(angle);
    };
    healthySetup(); command('A');
    for (float angle : {45.0f, 90.0f}) {
      set_pitch(angle);
      hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
      assert(node.driving() && !node.fault_latched_);
    }
    set_pitch(91.0f);
    hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
    assert(node.fault_latched_ && !node.driving() && !hostPins[LEFT_EN] && !hostPins[RIGHT_EN]);
    assert(Serial.output.find("FAULT: pitch changed more than 90 deg within 0.5 s") != std::string::npos);

    healthySetup(); command('A');
    for (int i = 1; i <= 205; ++i) {
      set_pitch(control_math::wrapDeg(i * 1.0f));
      hostTimeUs += 20000; node.spin_once();
      assert(node.driving() && !node.fault_latched_);
    }

    healthySetup();
    hostTimeUs = UINT32_MAX - 249999;
    node.last_control_us_ = micros();
    assert(node.update_pitch(0.005f));
    command('A');
    for (int i = 1; i <= 25; ++i) {
      set_pitch(i == 25 ? -91.0f : -i * 3.0f);
      hostTimeUs += 20000; node.spin_once();
    }
    assert(node.fault_latched_ && !node.driving());

    float forward_voltage = 0.0f;
    for (float angle : {2.0f, -2.0f}) {
      healthySetup(); command('A');
      assert(node.controller_.output().voltage_v == 0.0f);
      set_pitch(angle);
      hostTimeUs += BALANCE_PERIOD_US; node.spin_once();
      node.spin_once();
      const float voltage = node.controller_.output().voltage_v;
      assert(voltage * angle > 0 && std::abs(voltage) > 1.5f);
      assert(node.left_motor_.target == -voltage && node.right_motor_.target == voltage);
      if (angle > 0.0f) forward_voltage = voltage;
      else assert(std::abs(voltage + forward_voltage) < 1e-5f);
    }
    healthySetup(); command('A');
    node.left_motor_.shaft_velocity = -4.0f * LEFT_MOTOR_SIGN;
    node.right_motor_.shaft_velocity = -4.0f * RIGHT_MOTOR_SIGN;
    for (int i = 0; i < 40; ++i) { hostTimeUs += BALANCE_PERIOD_US; node.spin_once(); }
    assert(node.controller_.output().speed_lean_deg > 0.0f);
    assert(node.controller_.output().voltage_v < 0.0f);

    using namespace control_math;
    assert(fabsf(wrapDeg(181) + 179) < 0.001f);
    assert(fabsf(wrapDeg(-181) - 179) < 0.001f);
    assert(fabsf(fuseDeg(179, 0, -179, 0.005f, 0.245f) - 179.04f) < 0.01f);
    assert(voltage(5, 0, 0, 8.8f, 0.29f, 3) > 0);
    assert(voltage(-5, 0, 0, 8.8f, 0.29f, 3) < 0);
    assert(fabsf(voltage(0, 0, 10, 8.8f, 0.29f, 3) - 0.0506145f) < 0.0001f);
    assert(voltage(45, 0, 100, 8.8f, 0.29f, 3) == 3);
    float angleIntegral = 0;
    assert(voltagePid(5, 0, 0, 0, 1, 0, 0.1f, 3, angleIntegral) > 0);
    assert(angleIntegral > 0);
    angleIntegral = 0;
    assert(voltagePid(45, 0, 0, 60, 1, 0, 0.1f, 3, angleIntegral) == 3);
    assert(angleIntegral == 0); // No integral windup into saturation.
    float integral = 0;
    assert(speedLeanDeg(5, 0.005f, 0.2f, 0.05f, 3, integral) < 0);
    integral = 0;
    for (int i = 0; i < 10000; ++i) speedLeanDeg(100, 0.005f, 0.2f, 0.05f, 3, integral);
    assert(integral == 0);
    std::cout << "PASS: balance startup, arming, stop, encoder and IMU faults, timing and control math\n";
  }
};

}  // namespace robot_balance

int main() {
  robot_balance::BalanceNodeFixture::run();
}
