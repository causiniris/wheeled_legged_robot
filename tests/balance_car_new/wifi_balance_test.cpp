#include <cassert>
#include <cmath>
#include <WiFi.h>
#include <WebServer.h>
#include "robot_balance/balance_node.hpp"
#include "robot_balance/control_math.hpp"

namespace robot_balance {
struct BalanceNodeFixture {
  static void check() {
    Wire.registers[0x68][0x75] = 0x68;
    Wire.registers[0x68][0x3f] = 0x20;
    BalanceNode node;
    node.setup();
    assert(hostHttpTask && !node.driving());
    node.process_remote();
    WebServer::exercise = [&](WebServer& http) {
      auto post = [&](const char* body, int expected = 202) {
        assert(http.request(HTTP_POST, "/command", body) == expected);
        node.process_remote();
      };
      assert(http.request(HTTP_GET, "/") == 200);
      assert(http.response.find("data-v") != String::npos);
      assert(http.request(HTTP_GET, "/status") == 200);
#ifdef ROBOT_LQR
      assert(http.response.find("\"mode\":\"LQR\"") != String::npos);
#else
      assert(http.response.find("\"mode\":\"PID\"") != String::npos);
#endif
      post("D 1 0", 409);
      post("C");
      assert(node.estimator_.ready() && !node.driving());
      node.trim_deg_ = node.estimator_.pitch_deg() - 9;
      post("A");
      assert(!node.driving());
      node.trim_deg_ = node.estimator_.pitch_deg();
      post("A");
      assert(node.armed_ && node.remote_owned_);
      assert(node.left_motor_.controller == MotionControlType::torque);
      assert(node.right_motor_.controller == MotionControlType::torque);
#ifdef ROBOT_LQR
      const float base = node.trim_deg_, zero = node.estimator_.zero_deg();
      for (int i=0; i<12; ++i) {
        post("H"); post("K");
        assert(node.armed_ && std::abs(node.trim_deg_-base-.01f)<1e-5f);
        post("J"); post("+");
        assert(node.armed_ && std::abs(node.trim_deg_-base-.1f)<1e-5f);
        post("-");
        assert(node.armed_ && std::abs(node.trim_deg_-base)<1e-5f);
      }
      assert(node.estimator_.zero_deg()==zero);
#else
      post("+", 400);
#endif
      post("C", 409);
      post("D nan 0", 400);
      post("D 4 0", 400);
      post("D 0 0.4", 400);
      for (int i = 0; i < 100; ++i) {
        post("H");
        node.update_control(.005f);
        assert(node.remote_speed_ == 0 && node.remote_turn_ == 0);
        assert(node.controller_.output().voltage_v == 0);
      }
#ifdef ROBOT_LQR
      // Unmodified wired LQR, including nonzero measured wheel feedback.
      for (float pitch : {-4.f, -0.5f, 0.f, 1.5f, 5.f})
        for (float rate : {-12.f, 0.f, 5.f})
          for (float wheel : {-2.f, 0.f, 3.f}) {
            const float q = rate * control_math::RAD_PER_DEG;
            const float theta = control_math::wrapDeg(pitch) * control_math::RAD_PER_DEG;
            const float expected = control_math::clamp(
                9.997018f * (.0425f * (wheel + q)) + 72.999945f * theta + 7.935527f * q, -3, 3);
            assert(node.controller_.update({pitch,rate,0,wheel,.005f,0}).voltage_v == expected);
          }
#endif
      post("D 1 0");
      node.update_control(.005f);
      const float forward = node.controller_.output().voltage_v;
#ifdef ROBOT_LQR
      assert(std::abs(forward + .424873f) < 1e-5f);
      assert(node.controller_.output().speed_lean_deg == 0);
#endif
      post("D -1 0");
      node.update_control(.005f);
      assert(forward != 0 && std::abs(node.controller_.output().voltage_v + forward) < 1e-5f);
      post("D 0 0.3");
      node.update_control(.005f);
      assert(node.remote_turn_ == .3f && node.remote_speed_ == 0);
      node.spin_once();
      assert(node.left_motor_.target * config::LEFT_MOTOR_SIGN == .3f);
      assert(node.right_motor_.target * config::RIGHT_MOTOR_SIGN == -.3f);
      post("H");
      node.update_control(.005f);
      assert(node.controller_.output().voltage_v == 0 && node.remote_turn_ == 0);
      node.publish_telemetry();
      assert(http.request(HTTP_GET, "/status") == 200);
      assert(http.response.find("\"target\":0.00") != String::npos);
      assert(http.request(HTTP_POST, "/command", "D 3 0") == 202);
      post("X", 200);
      node.process_remote();
      assert(!node.armed_ && !node.remote_owned_);
      post("A");
      assert(node.armed_ && node.remote_speed_ == 0);
      post("D 1 -0.3");
      delay(201);
      node.process_remote();
      assert(node.armed_ && node.remote_turn_ == 0 && node.remote_speed_ == 0);
      post("H");
      delay(400);
      node.process_remote();
      assert(node.armed_);
      delay(101);
      node.process_remote();
      assert(!node.driving() && !hostPins[config::LEFT_EN] && !hostPins[config::RIGHT_EN]);
      post("C");
#ifdef ROBOT_LQR
      Serial.input.push_back('P');
#else
      Serial.input.push_back('A');
#endif
      node.process_serial();
      assert(node.armed_ && !node.remote_owned_);
#ifdef ROBOT_LQR
      for (char key : {'w','s','a','d'}) {
        Serial.input.push_back(key);
        node.process_serial();
        const bool travel = key=='w'||key=='s';
        assert(node.remote_speed_ == (travel ? (key=='w'?5:-5) : 0));
        assert(node.remote_turn_ == (travel ? 0 : (key=='a'?-1:1)));
        delay(travel?2000:1000);
        node.expire_move();
        assert(node.armed_ && !node.remote_speed_ && !node.remote_turn_);
      }
#endif
      post("D 1 0", 409);
      delay(501);
      node.process_remote();
      assert(node.armed_ && node.remote_speed_ == 0);
      post("X", 200);
      assert(!node.driving());
    };
    try { hostHttpTask(nullptr); } catch (const WebServer::Done&) { return; }
    assert(false);
  }
};
}
int main() { robot_balance::BalanceNodeFixture::check(); }
