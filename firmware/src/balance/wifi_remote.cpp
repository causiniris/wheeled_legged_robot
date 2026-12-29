#include "robot_balance/wifi_remote.hpp"
#ifdef ROBOT_WIFI_REMOTE
#include <WiFi.h>
#include <WebServer.h>
#include <atomic>
#include <math.h>
#include "robot_balance/remote_page.hpp"
namespace robot_balance { namespace wifi_remote {
namespace {
std::atomic<int> cal_state{0}; // idle, calibrating, done, failed
QueueHandle_t commands = nullptr;
QueueHandle_t latest = nullptr;
std::atomic<bool> remote_state{false};
#ifdef ROBOT_LQR
constexpr const char* mode = "LQR";
// Control task only. A heartbeat refreshes the link, never the move deadline.
Command motion{};
bool moving = false;
unsigned long last_packet = 0;
#else
constexpr const char* mode = "PID";
#endif
std::atomic<bool> stopped{false}, armed_state{false}, fault_state{false}, ready_state{false};
void serve(void*) {
  WebServer server(80);
  server.on("/", HTTP_GET, [&]() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", REMOTE_PAGE);
  });
  server.on("/status", HTTP_GET, [&]() {
    server.sendHeader("Cache-Control", "no-store");
    Readings r{};
    const bool valid = xQueuePeek(latest, &r, 0) == pdTRUE;
    char json[320];
    const int n = snprintf(json, sizeof(json),
        "{\"mode\":\"%s\",\"armed\":%s,\"remote\":%s,\"fault\":%s,\"cal\":%d,\"ready\":%s,"
        "\"valid\":%s,\"pitch\":%.2f,\"trim\":%.2f,\"zero\":%.2f,\"wheel\":%.2f,\"target\":%.2f,\"turn\":%.2f}",
        mode, armed_state ? "true" : "false", remote_state ? "true" : "false",
        fault_state ? "true" : "false", cal_state.load(), ready_state ? "true" : "false",
        valid ? "true" : "false", r.pitch_deg, r.trim_deg, r.zero_deg, r.wheel_rad_s, r.target_rad_s, r.turn_v);
    if (n < 0 || n >= static_cast<int>(sizeof(json))) {
      server.send(500, "text/plain", "status overflow"); return;
    }
    server.send(200, "application/json", json);
  });
  server.on("/command", HTTP_POST, [&]() {
    const String body = server.arg("plain");
    if (body == "X") { stopped = true; server.send(200, "text/plain", "stop requested"); return; }
    Command c{}; c.time_ms = millis();
    if (cal_state.load() == 1) { server.send(409, "text/plain", "calibrating"); return; }
    if (fault_state || (!ready_state && !(body == "C" && cal_state == 3))) {
      server.send(409, "text/plain", "not ready"); return;
    }
    if (body == "H") c.kind = 'H';  // Neutral heartbeat, no direction payload.
#ifdef ROBOT_LQR
    else if (body == "F" || body == "B" || body == "L" || body == "R") {
      c.kind = 'M';
      if (body == "F") c.speed = 5.0f;
      if (body == "B") c.speed = -5.0f;
      if (body == "L") c.turn = -1.0f;
      if (body == "R") c.turn = 1.0f;
    }
    else if (body == "+" || body == "-" || body == "J" || body == "K") c.kind = body.c_str()[0];
#endif
    else if (body == "C") c.kind = 'C';
    else if (body == "A") c.kind = 'A';
    else {
      char extra;
      if (sscanf(body.c_str(), "D %f %f %c", &c.speed, &c.turn, &extra) != 2 ||
          !isfinite(c.speed) || !isfinite(c.turn) || fabsf(c.speed) > 3.0f || fabsf(c.turn) > 0.3f) {
        server.send(400, "text/plain", "invalid command"); return;
      }
      c.kind = 'D';
    }
    const bool driving_command = c.kind == 'D' || c.kind == 'H' || c.kind == 'M';
    if ((driving_command && !remote_state) || ((c.kind == 'A' || c.kind == 'C') && armed_state) ||
        stopped || xQueueSend(commands, &c, 0) != pdTRUE) {
      server.send(409, "text/plain", "retry"); return;
    }
    server.send(202, "text/plain", "queued");
  });
  server.begin();
  for (;;) { server.handleClient(); vTaskDelay(pdMS_TO_TICKS(2)); }
}
}
void calibration(int state) { cal_state = state; }
void publish(const Readings& readings) {
  if (latest) xQueueOverwrite(latest, &readings);
}
void begin() {
  commands = xQueueCreate(4, sizeof(Command));
  latest = xQueueCreate(1, sizeof(Readings));
  if (!commands || !latest) return;
  WiFi.mode(WIFI_AP);
  // One station only; change this password before use in a shared space.
  if (!WiFi.softAP("WheelLegged-Robot", "robot3215", 6, false, 1)) return;
  xTaskCreatePinnedToCore(serve, "remote_http", 6144, nullptr, 1, nullptr, 0);
}
bool receive(Command& c) {
  if (!commands) return false;
  if (stopped.exchange(false)) {
#ifdef ROBOT_LQR
    moving = false;
#endif
    xQueueReset(commands); c = {'X', 0, 0, millis()}; return true;
  }
#ifdef ROBOT_LQR
  const unsigned long now = millis();
  if (moving && (now - motion.time_ms >= (motion.speed != 0.0f ? 2000u : 1000u) || now - last_packet > COMMAND_TTL_MS)) {
    moving = false;
    c = {'H', 0, 0, last_packet}; // Return to balance without extending link timeout.
    return true;
  }
#endif
  if (xQueueReceive(commands, &c, 0) != pdTRUE || millis() - c.time_ms > COMMAND_TTL_MS) return false;
#ifdef ROBOT_LQR
  if (c.kind == 'M') {
    if (!remote_state || moving) return false;
    motion = c;
    motion.time_ms = millis();
    moving = true;
    c.kind = 'D';
  } else if (c.kind == 'H' && moving) {
    c.kind = 'D';
    c.speed = motion.speed;
    c.turn = motion.turn;
  } else if (c.kind == 'D' && moving) {
    return false;
  }
  if (c.kind == 'D' || c.kind == 'H') last_packet = c.time_ms;
#endif
  return true;
}
void status(bool armed, bool fault, bool ready, bool remote) {
  if (armed) cal_state = 0;
#ifdef ROBOT_LQR
  if (!remote || !armed || fault) moving = false;
#endif
  remote_state = remote;
  armed_state = armed;
  fault_state = fault;
  ready_state = ready && !fault;
}
} }
#endif
