#include "robot_balance/pitch_estimator.hpp"

#include <math.h>

#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

namespace {

constexpr char IMU_PITCH_PLANE_LOW[] = "MPU6050 DATA_RANGE: pitch-plane acceleration too low";
constexpr char IMU_ACCEL_SATURATION[] = "MPU6050 DATA_RANGE: accelerometer saturation";
constexpr char IMU_GYRO_SATURATION[] = "MPU6050 DATA_RANGE: gyroscope saturation";

float raw_gyro(const ImuSample& s) {
  if (IMU_PITCH_AXIS == 'X') return s.gx;
  if (IMU_PITCH_AXIS == 'Y') return s.gy;
  return s.gz;
}
struct PitchAccel {
  float numerator, denominator;
};
PitchAccel project_pitch_accel(const ImuSample& s) {
  // Order the components so atan2 follows the positive gyro rotation.
  if (IMU_PITCH_AXIS == 'X') return {float(s.ay), float(s.az)};
  if (IMU_PITCH_AXIS == 'Y') return {-float(s.ax), float(s.az)};
  return {float(s.ax), float(s.ay)};
}
float accel_pitch(const ImuSample& s) {
  const PitchAccel pitch = project_pitch_accel(s);
  return control_math::wrapDeg(IMU_PITCH_SIGN * atan2f(pitch.numerator, pitch.denominator) /
                              control_math::RAD_PER_DEG);
}

struct ImuRange {
  const char* accel_warning;
  bool gyro_saturated;
  bool pitch_gyro_saturated;

  const char* warning() const {
    return accel_warning ? accel_warning : (gyro_saturated ? IMU_GYRO_SATURATION : nullptr);
  }
};

bool saturated(int16_t value) {
  return abs(int(value)) >= 32700;
}

float acceleration_squared(const ImuSample& s) {
  return float(s.ax) * s.ax + float(s.ay) * s.ay + float(s.az) * s.az;
}

ImuRange classify_range(const ImuSample& s) {
  const PitchAccel pitch = project_pitch_accel(s);
  const float plane2 = pitch.numerator * pitch.numerator + pitch.denominator * pitch.denominator;
  constexpr float minAccelCounts = 0.1f * Mpu6050::ACCEL_COUNTS_PER_G;
  constexpr float minAccelSquared = minAccelCounts * minAccelCounts;
  const char* accel_warning = nullptr;
  if (acceleration_squared(s) <= minAccelSquared)
    accel_warning = "MPU6050 DATA_RANGE: acceleration near zero";
  else if (saturated(s.ax) || saturated(s.ay) || saturated(s.az))
    accel_warning = IMU_ACCEL_SATURATION;
  else if (plane2 <= minAccelSquared)
    accel_warning = IMU_PITCH_PLANE_LOW;
  return {accel_warning, saturated(s.gx) || saturated(s.gy) || saturated(s.gz),
          saturated(raw_gyro(s))};
}

}  // namespace

const char* PitchEstimator::read(ImuSample& s) {
  const uint32_t start = micros();
  const bool readOk = mpu_.getMotion6(s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
  read_duration_us_ = micros() - start;
  if (!readOk) {
    return mpu_.diagnostic.writeCode != 0 ? "MPU6050 I2C_ERROR: register write failed"
                                         : "MPU6050 I2C_ERROR: short read";
  }
  return nullptr;
}

void PitchEstimator::warn_data_range(const char* reason) {
  if (!reason) return;
  const uint32_t now_ms = millis();
  if (range_warning_sent_ && now_ms - last_warning_ms_ < IMU_WARNING_INTERVAL_MS) return;

  char line[112];
  const int length = snprintf(line, sizeof(line), "WARNING: %s\n", reason);
  if (length > 0 && length < static_cast<int>(sizeof(line)) &&
      Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
    last_warning_ms_ = now_ms;
    range_warning_sent_ = true;
  }
}

void PitchEstimator::print_read_diagnostic(const ImuSample& s) const {
  const auto& d = mpu_.diagnostic;
  Serial.printf("IMU DETAIL: addr=0x%02X reg=0x%02X wire_code=%u received=%u expected=%u available=%d read_us=%lu\n",
                unsigned(MPU6050_ADDRESS), unsigned(d.reg), unsigned(d.writeCode), unsigned(d.received),
                unsigned(d.expected), d.available, static_cast<unsigned long>(read_duration_us_));
  if (d.writeCode == 0 && d.received == d.expected && d.available >= d.expected) {
    Serial.printf("IMU SAMPLE: accel_raw=%d/%d/%d gyro_raw=%d/%d/%d pitch_axis=%c\n",
                  s.ax, s.ay, s.az, s.gx, s.gy, s.gz, IMU_PITCH_AXIS);
  }
}
bool PitchEstimator::initialize() {
  uint8_t identity = 0;
  if (!mpu_.readBytes(0x75, &identity, 1)) {
    Serial.printf("MPU6050 I2C_ERROR: WHO_AM_I read failed addr=0x%02X reg=0x%02X wire_code=%u received=%u expected=%u\n",
                  unsigned(MPU6050_ADDRESS), unsigned(mpu_.diagnostic.reg),
                  unsigned(mpu_.diagnostic.writeCode), unsigned(mpu_.diagnostic.received),
                  unsigned(mpu_.diagnostic.expected));
    return false;
  }
  Serial.printf("MPU6050 WHO_AM_I=0x%02X\n", unsigned(identity));
  if (identity == 0x00 || identity == 0xFF) {
    Serial.println("MPU6050 invalid identity; check wiring and sensor");
    return false;
  }
  if (identity != 0x68)
    Serial.println("WARNING: unverified MPU6050-compatible identity; verify sensor output before use");
  if (!mpu_.initialize()) {
    Serial.printf("MPU6050 I2C_ERROR: config failed reg=0x%02X wire_code=%u received=%u expected=%u\n",
                  unsigned(mpu_.diagnostic.reg), unsigned(mpu_.diagnostic.writeCode),
                  unsigned(mpu_.diagnostic.received), unsigned(mpu_.diagnostic.expected));
    return false;
  }
  Serial.printf("IMU accel range configured: +/-%.0f g\n", 32768.0f / Mpu6050::ACCEL_COUNTS_PER_G);
  delay(100);
  ImuSample s{};
  if (const char* error = read(s)) {
    Serial.printf("Initial IMU sample failed: %s\n", error);
    print_read_diagnostic(s);
    return false;
  }
  warn_data_range(classify_range(s).warning());
  return true;
}
bool PitchEstimator::calibrate(bool manual_zero) {
  ready_ = false;
  constexpr int SAMPLES = 300;
  double gyroSum = 0, gyroSquares = 0, sinSum = 0, cosSum = 0;
  float minAngle = 0, maxAngle = 0, firstAngle = 0;
  int accel_count = 0, gyro_count = 0, unusual_norm_count = 0;
  const char* range_warning = nullptr;
  Serial.println("CALIBRATE: hold the chassis upright with minimal motion for about 2 seconds for gyro calibration.");
  for (int i = 0; i < SAMPLES; ++i) {
    ImuSample s{};
    if (const char* error = read(s)) {
      Serial.printf("CALIBRATION FAILED sample=%d: %s\n", i, error);
      print_read_diagnostic(s);
      return false;
    }
    const ImuRange range = classify_range(s);
    if (range.warning()) range_warning = range.warning();
    if (!range.pitch_gyro_saturated) {
      const float g = raw_gyro(s);
      gyroSum += g;
      gyroSquares += double(g) * g;
      ++gyro_count;
    }
    if (!range.accel_warning) {
      const float magnitude_g = sqrtf(acceleration_squared(s)) / Mpu6050::ACCEL_COUNTS_PER_G;
      if (magnitude_g < 0.70f || magnitude_g > 1.40f) ++unusual_norm_count;
      const float angle = accel_pitch(s);
      if (accel_count == 0) firstAngle = angle;
      const float relative = control_math::wrapDeg(angle - firstAngle);
      minAngle = fminf(minAngle, relative);
      maxAngle = fmaxf(maxAngle, relative);
      sinSum += sinf(angle * control_math::RAD_PER_DEG);
      cosSum += cosf(angle * control_math::RAD_PER_DEG);
      ++accel_count;
    }
    delay(5);
  }
  if (range_warning) Serial.printf("CALIBRATION WARNING: %s\n", range_warning);
  if (unusual_norm_count)
    Serial.printf("CALIBRATION WARNING: acceleration outside 0.70-1.40 g in %d samples.\n",
                  unusual_norm_count);
  if (accel_count == 0 || gyro_count == 0) {
    Serial.println("CALIBRATION WARNING: no usable pitch or pitch gyro samples to establish zero.");
    return false;
  }
  const double mean = gyroSum / gyro_count;
  const double variance = fmax(0.0, gyroSquares / gyro_count - mean * mean);
  const float gyroStd = sqrt(variance) / GYRO_SCALE;
  const float gyroMean = mean / GYRO_SCALE;
  const float angleSpan = maxAngle - minAngle;
  Serial.printf("CALIBRATION stats: gyro_mean=%.3f dps std=%.3f dps angle_span=%.3f deg\n",
                gyroMean, gyroStd, angleSpan);
  if (gyroStd > 5.0f || fabsf(gyroMean) > 10.0f || angleSpan > 30.0f) {
    Serial.println("CALIBRATION WARNING: motion exceeds std>5.0 dps, |mean|>10 dps or angle_span>30 deg guideline.");
  } else if (gyroStd > 1.5f) {
    Serial.printf("CALIBRATION WARNING: gyro std=%.3f dps. Handheld calibration accepted.\n", gyroStd);
  }
  gyro_bias_ = mean;
  const float measured = atan2f(sinSum, cosSum) / control_math::RAD_PER_DEG;
#ifdef ROBOT_LQR
  // CAL refreshes gyro bias but must not redefine gravity as the current pose.
  (void)manual_zero;
  zero_deg_ = IMU_BOOT_ZERO_DEG;
#else
  zero_deg_ = manual_zero ? measured : IMU_BOOT_ZERO_DEG;
#endif
  pitch_deg_ = control_math::wrapDeg(measured - zero_deg_);
  rate_deg_s_ = 0;
  control_rate_deg_s_ = 0;
  last_sample_us_ = micros();
  range_warning_sent_ = false;
  ready_ = true;
  Serial.printf("IMU ready: pitch=%.2f deg, raw_zero=%.2f deg, bias=%.2f deg/s\n",
                pitch_deg_, zero_deg_, gyro_bias_ / GYRO_SCALE);
  return true;
}
PitchUpdate PitchEstimator::update(float dt_s) {
  ImuSample sample{};
  if (const char* error = read(sample)) return {false, error, sample};

  last_sample_us_ = micros();
  const ImuRange range = classify_range(sample);
  warn_data_range(range.warning());

  // Ignore a clipped pitch gyro. If the gravity observation is also unusable,
  // keep the last angle until either signal recovers.
  rate_deg_s_ = range.pitch_gyro_saturated ? 0.0f :
    IMU_PITCH_SIGN * (raw_gyro(sample) - gyro_bias_) / GYRO_SCALE;
  const bool sample_gap = dt_s > MAX_CONTROL_GAP_US * 1.0e-6f;
  // Filter the D input independently of the gyro integration used for pitch.
  if (range.pitch_gyro_saturated || sample_gap) {
    control_rate_deg_s_ = rate_deg_s_;
  } else {
    control_rate_deg_s_ += dt_s / (PITCH_RATE_FILTER_S + dt_s) * (rate_deg_s_ - control_rate_deg_s_);
  }
  if (range.accel_warning) {
    pitch_deg_ = control_math::wrapDeg(pitch_deg_ + rate_deg_s_ * dt_s);
  } else {
    const float accel_relative_deg = control_math::wrapDeg(accel_pitch(sample) - zero_deg_);
    if (sample_gap) pitch_deg_ = accel_relative_deg;
    else pitch_deg_ = control_math::fuseDeg(
      pitch_deg_, rate_deg_s_, accel_relative_deg, dt_s, FILTER_TIME_CONSTANT);
  }

  if (!isfinite(pitch_deg_) || !isfinite(rate_deg_s_))
    return {false, "MPU6050 invalid pitch estimate", sample};
  return {true, nullptr, sample};
}

}  // namespace robot_balance
