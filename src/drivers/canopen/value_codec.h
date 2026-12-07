// How one SI value (rad, rad/s, N m, ...) is stored in a CANopen object: the smallest piece of the
// translation layer. Profiles (cia402_profile.h) pick one per quantity.
//
//   ScaledInt   integer = round(value * scale), `bits` wide, signed or not (standard CiA 402:
//               counts per rad, per-mille of rated torque)
//   Float32     the IEEE-754 float's bits in a 32-bit object (Damiao's CANopen firmware)
//   Float16Hi   the upper half of the float's bits in a 16-bit object (Damiao: some 16-bit objects)

#ifndef MOTORLAB_DRIVERS_CANOPEN_VALUE_CODEC_H
#define MOTORLAB_DRIVERS_CANOPEN_VALUE_CODEC_H

#include "drivers/canopen/canopen.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

namespace motorlab::canopen {

class ValueCodec {
public:
  virtual ~ValueCodec() = default;
  virtual uint64_t encode(double value) const = 0;  // the object's raw bits
  virtual double decode(uint64_t raw) const = 0;
  virtual int bits() const = 0;                     // the object's size
  int bytes() const { return bits() / 8; }
};

class ScaledInt : public ValueCodec {
public:
  ScaledInt(double scale, int bits, bool is_signed) : scale_(scale), bits_(bits), signed_(is_signed) {}
  uint64_t encode(double value) const override {
    const double hi = signed_ ? std::ldexp(1.0, bits_ - 1) - 1 : std::ldexp(1.0, bits_) - 1;
    const double lo = signed_ ? -std::ldexp(1.0, bits_ - 1) : 0.0;
    const auto v = int64_t(std::clamp(std::round(value * scale_), lo, hi));
    return uint64_t(v) & (bits_ >= 64 ? ~0ull : ((1ull << bits_) - 1));
  }
  double decode(uint64_t raw) const override {
    const double v = signed_ ? double(signExtend(raw, bits_)) : double(raw & ((1ull << bits_) - 1));
    return v / scale_;
  }
  int bits() const override { return bits_; }
  double scale() const { return scale_; }

private:
  double scale_;
  int bits_;
  bool signed_;
};

class Float32 : public ValueCodec {
public:
  uint64_t encode(double value) const override {
    const float f = float(value);
    uint32_t raw;
    std::memcpy(&raw, &f, 4);
    return raw;
  }
  double decode(uint64_t raw) const override {
    const uint32_t r = uint32_t(raw);
    float f;
    std::memcpy(&f, &r, 4);
    return double(f);
  }
  int bits() const override { return 32; }
};

class Float16Hi : public ValueCodec {
public:
  uint64_t encode(double value) const override { return Float32().encode(value) >> 16; }
  double decode(uint64_t raw) const override { return Float32().decode((raw & 0xFFFF) << 16); }
  int bits() const override { return 16; }
};

}  // namespace motorlab::canopen

#endif  // MOTORLAB_DRIVERS_CANOPEN_VALUE_CODEC_H
