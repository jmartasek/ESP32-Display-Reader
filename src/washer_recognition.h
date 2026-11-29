#pragma once
#include "registration_core.h"

namespace washer {
enum class Kind { None, Countdown, End };
struct Reading {
  Kind kind = Kind::None;
  int minutes = -1;
  registration::Result alignment;
};
// Canonical order: hours tens, hours ones, minute tens, minute ones.
// Numeric full-search rules stay strict. Sparse reads are allowed only at a
// recent alignment learned from at least two real, fully recognised digits.
class Reader {
 public:
  void reset() { anchored_ = false; }
  Reading read(registration::Frame frame,
               const std::vector<registration::Digit> &digits,
               const registration::Result &normal, uint32_t now,
               int radius_x, int radius_y, int contrast = 45, int separation = 5) {
    Reading out;
    if (digits.size() != 4) return out;
    radius_x = std::max(0, std::min(radius_x, 32));
    radius_y = std::max(0, std::min(radius_y, 20));
    uint32_t signature = uint32_t(frame.width * 31 + frame.height);
    for (const auto &digit : digits) {
      for (const auto &box : digit.samples)
        signature = signature * 31 + uint32_t(box.x * 17 + box.y * 13 + box.w * 7 + box.h);
    }
    if (signature != signature_) { reset(); signature_ = signature; }
    auto end_digits = digits;
    const int end_bits[] = {0, 0x79, 0x54, 0x5e};
    for (size_t i = 0; i < 4; ++i) {
      end_digits[i].expected_bits = end_bits[i];
      end_digits[i].allow_blank = false;
    }
    registration::Result end;
    if (!normal.found) {
      const int x = anchored_ ? dx_ : 0, y = anchored_ ? dy_ : 0;
      end = registration::searchWindow(frame, end_digits,
          std::max(-96, x - radius_x), std::min(96, x + radius_x),
          std::max(-48, y - radius_y), std::min(48, y + radius_y),
          contrast, separation, 98);
      if (!end.found)
        end = registration::searchWindow(frame, end_digits, -96, 96, -48, 48,
                                         contrast, separation, 98, true);
    }
    if (!normal.found && end.found) {
      out.kind = Kind::End; out.alignment = end;
      return out;
    }
    if (normal.found && normal.values.size() == 4) {
      int lit = 0;
      for (int value : normal.values) if (value >= 0) ++lit;
      const int hours = std::max(0, normal.values[0]) * 10 + std::max(0, normal.values[1]);
      const int minutes = normal.values[2] * 10 + normal.values[3];
      if (lit >= 2 && minutes >= 0 && minutes < 60 && hours * 60 + minutes > 0) {
        dx_ = normal.dx; dy_ = normal.dy; learned_ = now; anchored_ = true;
      }
    }
    if (!anchored_ || uint32_t(now - learned_) > 30UL * 60 * 1000) return out;
    auto sparse = digits;
    for (size_t i = 0; i < 4; ++i) {
      sparse[i].bounds = registration::shifted(sparse[i].bounds, dx_, dy_);
      for (auto &sample : sparse[i].samples)
        sample = registration::shifted(sample, dx_, dy_);
      sparse[i].allow_blank = i < 3;
    }
    auto single = registration::search(frame, sparse, 0, 0, contrast, separation, 98);
    if (single.found && single.values.size() == 4 &&
        single.values[0] == -2 && single.values[1] == -2 &&
        single.values[2] == -2 && single.values[3] >= 0) {
      out.kind = Kind::Countdown; out.minutes = single.values[3];
      single.dx = dx_; single.dy = dy_;
      out.alignment = single;
    }
    return out;
  }
 private:
  bool anchored_ = false;
  int dx_ = 0, dy_ = 0;
  uint32_t learned_ = 0, signature_ = 0;
};
} // namespace washer
