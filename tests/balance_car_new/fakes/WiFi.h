#pragma once
// Single-threaded host doubles for the two queues and ESP32 AP task.
#include "Arduino.h"
#include <cstring>
#include <vector>

constexpr int WIFI_AP = 2, pdTRUE = 1;
struct HostAP {
  void mode(int) {}
  bool softAP(const char*, const char*, int, bool, int) { return true; }
};
inline HostAP WiFi;
inline void (*hostHttpTask)(void*) = nullptr;
inline void xTaskCreatePinnedToCore(void (*task)(void*), const char*, int, void*, int, void*, int) {
  hostHttpTask = task;
}
inline int pdMS_TO_TICKS(int ms) { return ms; }
inline void vTaskDelay(int ms) { delay(ms); }

struct HostQueue {
  size_t capacity, bytes;
  std::deque<std::vector<unsigned char>> items;
};
using QueueHandle_t = HostQueue*;
inline QueueHandle_t xQueueCreate(size_t capacity, size_t bytes) {
  static std::deque<HostQueue> queues;
  queues.push_back({capacity, bytes, {}});
  return &queues.back();
}
inline void xQueueReset(QueueHandle_t q) { q->items.clear(); }
inline int xQueueSend(QueueHandle_t q, const void* src, int) {
  if (q->items.size() == q->capacity) return 0;
  const auto* p = static_cast<const unsigned char*>(src);
  q->items.emplace_back(p, p + q->bytes);
  return pdTRUE;
}
inline int xQueueOverwrite(QueueHandle_t q, const void* src) {
  xQueueReset(q);
  return xQueueSend(q, src, 0);
}
inline int xQueuePeek(QueueHandle_t q, void* dst, int) {
  if (q->items.empty()) return 0;
  std::memcpy(dst, q->items.front().data(), q->bytes);
  return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void* dst, int timeout) {
  if (!xQueuePeek(q, dst, timeout)) return 0;
  q->items.pop_front();
  return pdTRUE;
}
