#include <cassert>
#include <string>

#if defined(TEST_COASTDOWN)
#include "../firmware/src/experiments/coastdown.cpp"
#else
#include "../firmware/src/experiments/identification_step.cpp"
#endif

void fail_encoder_during_alignment() {
  Wire.shortReadAddress = 0x06;
}

int main(int argc, char** argv) {
  assert(argc == 2);
  const std::string scenario(argv[1]);
  if (scenario == "alignment-fault") {
    hostInitFocHook = fail_encoder_during_alignment;
    setup();
    assert(!motorReady && !hostPins[12] && !hostPins[13]);
    assert(Serial.output.find("I2C_SHORT_READ") != std::string::npos);
    return 0;
  }

  Wire.registers[0x06][0x03] = 0x80;
  setup();
  assert(motorReady && !hostPins[12] && !hostPins[13]);
  assert(Wire.sdaPin == 21 && Wire.sclPin == 22 && Wire.clockHz == 100000);
  assert(sensor.getSensorAngle() > 3.14f && sensor.getSensorAngle() < 3.15f);

  Serial.input.push_back('S');
  loop();
  assert(hostPins[12] && !hostPins[13]);

  Wire.shortReadAddress = 0x06;
  loop();
  assert(!hostPins[12] && !hostPins[13]);
  assert(Serial.output.find("MT6701") != std::string::npos);
  assert(Serial.output.find("# ABORTED") != std::string::npos);
}
