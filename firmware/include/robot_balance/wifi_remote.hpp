#pragma once
namespace robot_balance { namespace wifi_remote {
struct Command { char kind; float speed; float turn; unsigned long time_ms; };
#ifdef ROBOT_WIFI_REMOTE
void calibration(int state);
void begin();
bool receive(Command& command);
void status(bool armed, bool fault, bool ready);
#else
inline void calibration(int) {}
inline void begin() {}
inline bool receive(Command&) { return false; }
inline void status(bool, bool, bool) {}
#endif
// Future calibrated leg actuator hook. Currently performs no hardware writes.
inline bool adjust_height(float normalized_height) { (void)normalized_height; return false; }
} }
