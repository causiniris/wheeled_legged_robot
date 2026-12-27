#pragma once
#include <functional>
#include <map>
#include <string>
#define PROGMEM
using String = std::string;
enum HTTPMethod { HTTP_GET, HTTP_POST };
struct WebServer {
  explicit WebServer(int) {}
  std::map<std::pair<HTTPMethod, String>, std::function<void()>> handlers;
  String body, response;
  int code = 0;
  void on(String route, HTTPMethod method, std::function<void()> fn) {
    handlers[{method,route}] = fn;
  }
  void begin() {}
  String arg(const char*) { return body; }
  void sendHeader(const char*, const char*) {}
  void send(int status, const char*, const char* data) { code = status; response = data; }
  void send_P(int status, const char* mime, const char* data) { send(status,mime,data); }
  int request(HTTPMethod method, const String& route, String value = {}) {
    body = value;
    code = 0;
    handlers.at({method,route})();
    return code;
  }
  // Run all requests while the real HTTP task's local server is alive.
  inline static std::function<void(WebServer&)> exercise;
  struct Done {};
  void handleClient() { exercise(*this); throw Done{}; }
};
