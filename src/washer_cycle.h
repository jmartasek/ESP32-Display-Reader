#pragma once
namespace washer {
// The observation is three-frame confirmed before reaching this latch.
// Unknown/off does not acknowledge laundry; a new positive countdown does.
class Cycle {
 public:
  explicit Cycle(bool restored = false) : finished_(restored) {}
  bool finished() const { return finished_; }
  bool update(bool end_confirmed, bool numeric_valid, int total_minutes) {
    const bool before = finished_;
    if (end_confirmed) finished_ = true;
    else if (numeric_valid && total_minutes > 0) finished_ = false;
    return before != finished_;
  }
 private:
  bool finished_;
};
}
