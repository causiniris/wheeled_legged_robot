#pragma once

#include <stdint.h>

namespace robot_balance {
namespace config {

constexpr int LEFT_IN1 = 32, LEFT_IN2 = 33, LEFT_IN3 = 25, LEFT_EN = 12;
constexpr int RIGHT_IN1 = 14, RIGHT_IN2 = 27, RIGHT_IN3 = 26, RIGHT_EN = 13;
constexpr int LEFT_I2C_SDA = 21, LEFT_I2C_SCL = 22;
constexpr int RIGHT_I2C_SDA = 17, RIGHT_I2C_SCL = 16;
constexpr uint32_t LEFT_I2C_HZ = 100000, RIGHT_I2C_HZ = 100000;
constexpr uint8_t MPU6050_ADDRESS = 0x68;  // AD0=GND; use 0x69 if AD0=3.3V.
constexpr int POLE_PAIRS = 7;              // Inherited homework value; verify both motors.
constexpr float SUPPLY_VOLTAGE = 12.0f;
constexpr float DRIVER_VOLTAGE_LIMIT = 6.0f;
constexpr float MOTOR_VOLTAGE_LIMIT = 3.0f; // q-axis voltage, NOT a current limit.
constexpr long PWM_FREQUENCY_HZ = 10000;
constexpr float FOC_ALIGN_VOLTAGE = 2.0f;
constexpr float WHEEL_VELOCITY_FILTER_S = 0.02f;

// Select the IMU axis parallel to the wheel axle. Startup calibration accounts
// for a fixed mounting angle around that axis.
// The sign must make a physical forward lean read positive pitch AND rate.
constexpr char IMU_PITCH_AXIS = 'X';
constexpr float IMU_PITCH_SIGN = 1.0f;
// Each positive signed wheel command must propel the chassis forward.
// Use the sides as seen from behind the chassis, facing its front.
constexpr float LEFT_MOTOR_SIGN = -1.0f;
constexpr float RIGHT_MOTOR_SIGN = 1.0f;
static_assert(IMU_PITCH_AXIS == 'X' || IMU_PITCH_AXIS == 'Y' || IMU_PITCH_AXIS == 'Z',
              "Use X, Y or Z IMU axis");
static_assert(IMU_PITCH_SIGN == 1.0f || IMU_PITCH_SIGN == -1.0f, "IMU sign must be +/-1");
static_assert(LEFT_MOTOR_SIGN * LEFT_MOTOR_SIGN == 1.0f, "Left sign must be +/-1");
static_assert(RIGHT_MOTOR_SIGN * RIGHT_MOTOR_SIGN == 1.0f, "Right sign must be +/-1");

// Upright-loop gains selected in the fixed-leg robot trials.
// Angle gains use radians. The wheel-speed PI gives a lean correction in degrees.
constexpr float MAX_ANGLE_KP = 100.0f;
#ifdef ROBOT_LQR
// Gravity-referenced MPU6050 pitch.
constexpr float IMU_BOOT_ZERO_DEG = 0.0f;
#ifdef ROBOT_WIFI_REMOTE
constexpr float INITIAL_TRIM_DEG = -2.12f;
#else
constexpr float INITIAL_TRIM_DEG = -0.12f;
#endif
#else
constexpr float IMU_BOOT_ZERO_DEG = -2.59f;
constexpr float INITIAL_TRIM_DEG = -0.80f; // Relative to the calibrated IMU zero.
#endif
constexpr float INITIAL_ANGLE_KP = 60.0f, INITIAL_ANGLE_KI = 0.0f, INITIAL_ANGLE_KD = 2.26f;
constexpr float SPEED_KP = 0.20f; // deg / (wheel rad/s)
constexpr float SPEED_KI = 0.00f; // deg / wheel rad
constexpr float MAX_SPEED_LEAN_DEG = 1.0f;
constexpr float ARM_PITCH_WARNING_DEG = 8.0f, ARM_RATE_WARNING_DEG_S = 20.0f;
constexpr float MAX_PITCH_CHANGE_DEG = 90.0f;
constexpr uint32_t PITCH_CHANGE_WINDOW_US = 500000;
constexpr float TEST_VOLTAGE = 0.5f;
constexpr uint32_t TEST_DURATION_MS = 200;
// Single-wheel test gains only. Left uses new_homework run 14.
// Right uses the user-selected PI gains for closed-loop wheel-speed tuning.
constexpr float LEFT_MOTOR_SPEED_KP = 0.031f, RIGHT_MOTOR_SPEED_KP = 0.012f; // V / (rad/s)
constexpr float LEFT_MOTOR_SPEED_KI = 0.043f, RIGHT_MOTOR_SPEED_KI = 0.052f; // V / rad
constexpr float SPEED_TEST_REFERENCE_RAD_S = 10.0f;
constexpr float SPEED_TEST_VOLTAGE_LIMIT = 0.5f;
constexpr uint32_t SPEED_TEST_DURATION_MS = 4000;
constexpr uint32_t BALANCE_PERIOD_US = 5000, MAX_CONTROL_GAP_US = 30000;
constexpr uint32_t IMU_WARNING_INTERVAL_MS = 1000;
constexpr uint32_t TELEMETRY_PERIOD_MS = 50;
constexpr uint32_t AUTOTUNE_HEARTBEAT_TIMEOUT_MS = 500;
constexpr float FILTER_TIME_CONSTANT = 1.75f; // Slow gravity correction during wheel acceleration.
constexpr float PITCH_RATE_FILTER_S = 0.010f; // Extra low-pass for the D term.
constexpr float GYRO_SCALE = 131.0f; // +/-250 deg/s

}  // namespace config
}  // namespace robot_balance
