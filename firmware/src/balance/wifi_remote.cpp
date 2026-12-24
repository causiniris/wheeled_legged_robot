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
std::atomic<bool> stopped{false}, armed_state{false}, fault_state{false}, ready_state{false};
void serve(void*) {
  WebServer server(80);
  server.on("/", HTTP_GET, [&]() { server.send_P(200, "text/html; charset=utf-8", REMOTE_PAGE); });
  server.on("/status", HTTP_GET, [&]() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", String("{\"armed\":") + (armed_state ? "true" : "false") +
                ",\"fault\":" + (fault_state ? "true" : "false") + ",\"cal\":" + String(cal_state.load()) +
                ",\"ready\":" + (ready_state ? "true" : "false") + "}");
  });
  server.on("/command", HTTP_POST, [&]() {
    const String body = server.arg("plain");
    if (body == "X") { stopped = true; server.send(200, "text/plain", "stop requested"); return; }
    Command c{}; c.time_ms = millis();
    if (cal_state.load() == 1) { server.send(409, "text/plain", "calibrating"); return; }
    if (fault_state || (!ready_state && !(body == "C" && cal_state == 3))) {
      server.send(409, "text/plain", "not ready"); return;
    }
    if (body == "C") c.kind = 'C';
    else if (body == "A") c.kind = 'A';
    else {
      char extra;
      if (sscanf(body.c_str(), "D %f %f %c", &c.speed, &c.turn, &extra) != 2 ||
          !isfinite(c.speed) || !isfinite(c.turn) || fabsf(c.speed) > 3.0f || fabsf(c.turn) > 0.3f) {
        server.send(400, "text/plain", "invalid command"); return;
      }
      c.kind = 'D';
    }
    if (stopped || xQueueSend(commands, &c, 0) != pdTRUE) {
      server.send(409, "text/plain", "retry"); return;
    }
    server.send(202, "text/plain", "queued");
  });
  server.begin();
  for (;;) { server.handleClient(); vTaskDelay(pdMS_TO_TICKS(2)); }
}
}
void calibration(int state) { cal_state = state; }
void begin() {
  commands = xQueueCreate(4, sizeof(Command));
  if (!commands) return;
  WiFi.mode(WIFI_AP);
  // One station only; change this password before use in a shared space.
  if (!WiFi.softAP("WheelLegged-Robot", "robot3215", 6, false, 1)) return;
  xTaskCreatePinnedToCore(serve, "remote_http", 6144, nullptr, 1, nullptr, 0);
}
bool receive(Command& c) {
  if (!commands) return false;
  if (stopped.exchange(false)) {
    xQueueReset(commands); c = {'X', 0, 0, millis()}; return true;
  }
  if (xQueueReceive(commands, &c, 0) != pdTRUE) return false;
  return millis() - c.time_ms <= 200;
}
void status(bool armed, bool fault, bool ready) {
  if (armed) cal_state = 0;
  armed_state = armed;
  fault_state = fault;
  ready_state = ready && !fault;
}
} }
#endif
