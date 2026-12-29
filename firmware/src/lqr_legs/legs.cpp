#include "legs.hpp"
#include <Arduino.h>
#include <driver/ledc.h>

namespace legs {
namespace {
// Bench defaults only. Calibrate each horn with the linkage disconnected.
struct Joint { int pin, sign, center_us, min_us, max_us; };
constexpr Joint joints[] = {
  {18, +1, 1500, 1400, 1600}, // left front
  {19, -1, 1500, 1400, 1600}, // left rear
  {23, -1, 1500, 1400, 1600}, // right front
  { 4, +1, 1500, 1400, 1600}  // right rear
};
constexpr auto mode = LEDC_LOW_SPEED_MODE;
constexpr auto timer = LEDC_TIMER_3;
constexpr int count = 4;
bool active = false;
int target = 0, position = 0;
uint32_t last = 0;

ledc_channel_t channel(int i) { return static_cast<ledc_channel_t>(i); }
uint32_t duty(int us) { return (uint32_t(us) * 65536u + 10000u) / 20000u; }
bool valid(int offset) {
  for (const Joint& j : joints) {
    const int pulse = j.center_us + j.sign * offset;
    if (pulse < j.min_us || pulse > j.max_us) return false;
  }
  return true;
}
bool enable() {
  if (!valid(0)) return false;
  ledc_timer_config_t t{};
  t.speed_mode = mode;
  t.timer_num = timer;
  t.duty_resolution = LEDC_TIMER_16_BIT;
  t.freq_hz = 50;
  t.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&t) != ESP_OK) return false;
  for (int i=0; i<count; ++i) {
    ledc_channel_config_t c{};
    c.speed_mode = mode;
    c.gpio_num = joints[i].pin;
    c.channel = channel(i);
    c.timer_sel = timer;
    c.duty = duty(joints[i].center_us);
    if (ledc_channel_config(&c) != ESP_OK) {
      for (int k=0; k<i; ++k) ledc_stop(mode,channel(k),0);
      return false;
    }
  }
  position = target = 0;
  last = millis();
  return true;
}
}
void hold() { target = position; }
bool command(char key, bool balancing, bool blocked) {
  if (key!='E' && key!='U' && key!='I' && key!='O' && key!='Z') return false;
  if (key=='O') { hold(); return true; }
  if (blocked) return true;
  if (key=='E') {
    if (!active && !balancing) {
      active = enable();
      Serial.println(active ? "LEG PWM ON: U up, I down, O hold, Z center" : "LEG PWM setup failed");
    }
    return true;
  }
  if (!active) return true;
  const int next = key=='Z' ? 0 : target + (key=='U' ? 10 : -10);
  if (valid(next)) target = next;
  return true;
}
void tick() {
  if (!active || position == target || uint32_t(millis()-last)<20) return;
  last = millis();
  position += target > position ? 1 : -1;
  for (int i=0; i<count; ++i) {
    const Joint& j = joints[i];
    ledc_set_duty(mode,channel(i),duty(j.center_us + j.sign*position));
    ledc_update_duty(mode,channel(i));
  }
  // LEDC repeats the last pulse indefinitely, including while the CPU is busy.
}
}
