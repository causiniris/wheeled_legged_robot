#include "remote.hpp"
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

namespace ble_remote {
namespace {
constexpr char service_id[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
char pending = 0;
uint32_t received = 0;

// Only the control loop may change the motor state. Never queue a sequence of moves.
void post(char c) {
  if (!c) return;
  portENTER_CRITICAL(&lock);
  if (!pending || c == 'X' || (c == '!' && pending != 'X')) {
    pending = c;
    received = millis();
  }
  portEXIT_CRITICAL(&lock);
}

struct Receiver : BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* rx) override {
    auto bytes = rx->getValue();
    post(decode(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()));
  }
} receiver;

struct Connections : BLEServerCallbacks {
  void onDisconnect(BLEServer* server) override {
    post('!');
    server->startAdvertising();
  }
} connections;
}

char take() {
  portENTER_CRITICAL(&lock);
  char c = pending;
  pending = 0;
  if (c != 'X' && c != '!' && uint32_t(millis()-received) > 200) c = 0;
  portEXIT_CRITICAL(&lock);
  return c;
}

void begin() {
  BLEDevice::init("balance_car");
  auto server = BLEDevice::createServer();
  server->setCallbacks(&connections);
  auto service = server->createService(service_id);
  auto rx = service->createCharacteristic("6e400002-b5a3-f393-e0a9-e50e24dcca9e",
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(&receiver);
  auto tx = service->createCharacteristic("6e400003-b5a3-f393-e0a9-e50e24dcca9e",
      BLECharacteristic::PROPERTY_NOTIFY);
  tx->addDescriptor(new BLE2902());
  service->start();
  auto adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(service_id);
  adv->setScanResponse(true);
  adv->start();
}
}
