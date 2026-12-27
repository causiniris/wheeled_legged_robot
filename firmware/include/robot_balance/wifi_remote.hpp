#pragma once
namespace robot_balance { namespace wifi_remote {
struct Command { char kind; float speed; float turn; unsigned long time_ms; };
constexpr unsigned long COMMAND_TTL_MS = 200;
constexpr unsigned long HEARTBEAT_TIMEOUT_MS = 500;
#ifdef ROBOT_WIFI_REMOTE
struct Readings {
  float pitch_deg, trim_deg, zero_deg, wheel_rad_s, target_rad_s, turn_v;
};
void publish(const Readings& readings);
void calibration(int state);
void begin();
bool receive(Command& command);
void status(bool armed, bool fault, bool ready, bool remote = false);
#else
inline void calibration(int) {}
inline void begin() {}
inline bool receive(Command&) { return false; }
inline void status(bool, bool, bool, bool = false) {}
#endif
// Future calibrated leg actuator hook. Currently performs no hardware writes.
inline bool adjust_height(float normalized_height) { (void)normalized_height; return false; }
} }
