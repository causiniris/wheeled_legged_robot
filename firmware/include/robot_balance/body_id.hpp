#pragma once

#include <stdint.h>

namespace robot_balance {
namespace body_id {

enum class Mode : uint8_t { idle, zero, sine, pulse };

struct Trial {
  Mode mode = Mode::idle;
  float radius_m = 0.0425f;
  float trim_deg = 0.0f;
  float amplitude = 0.0f;
  float frequency_hz = 0.0f;
  float active_s = 0.0f;
  uint32_t start_us = 0;
  uint32_t last_sample_us = 0;
  uint32_t sample = 0;
  uint32_t dropped = 0;
  uint32_t saturated_us = 0;
  float distance_m = 0.0f;

  bool active() const { return mode != Mode::idle; }
  void reset() { *this = Trial{}; }
};

constexpr uint32_t PREPARE_US = 2000000UL;
constexpr uint32_t RECOVERY_US = 2000000UL;
constexpr uint32_t PULSE_WIDTH_US = 250000UL;
#ifdef BODY_ID_EXPERIMENT
constexpr uint32_t SAMPLE_PERIOD_US = 5000UL;
#else
// Leave UART bandwidth for the existing viewer telemetry at 115200 baud.
constexpr uint32_t SAMPLE_PERIOD_US = 20000UL;
#endif
constexpr float MAX_TRAVEL_M = 0.60f;
// Use the same pitch limit for arming and an active trial.
constexpr float MAX_TILT_DEG = 20.0f;
constexpr float MAX_WHEEL_SPEED_RAD_S = 13.0f;
constexpr uint32_t MAX_SATURATION_US = 150000UL;

}  // namespace body_id
}  // namespace robot_balance
