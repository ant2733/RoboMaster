#pragma once

#include <chrono>
#include <list>
#include <optional>
#include <stdexcept>
#include <string>

#include "tasks/auto_aim/armor.hpp"

namespace dual_camera
{
using Clock = std::chrono::steady_clock;
using Millis = std::chrono::milliseconds;
using auto_aim::Armor;

class CameraSwitch
{
public:
  CameraSwitch(const std::string & color, int lost_frames, Millis delay)
  : limit_(lost_frames), delay_(delay)
  {
    if (color == "red") color_ = auto_aim::red;
    else if (color == "blue") color_ = auto_aim::blue;
    else if (color != "any") throw std::invalid_argument("Invalid target_color");
    if (limit_ <= 0 || delay.count() < 0) throw std::invalid_argument("Invalid switch settings");
  }

  bool tele() const { return target_.has_value(); }
  int misses() const { return misses_; }

  void lost(Clock::time_point now)
  {
    target_.reset();
    misses_ = 0;
    retry_at_ = now + delay_;
  }

  // Call once per fresh inferred frame. The result refers to that frame's detections.
  const Armor * update(const std::list<Armor> & detections, Clock::time_point now, bool tele_ready)
  {
    const Armor * best = nullptr;
    for (const auto & a : detections) {
      if (a.color != auto_aim::red && a.color != auto_aim::blue) continue;
      if (a.name == auto_aim::not_armor || (color_ && a.color != *color_)) continue;
      if (target_ && (a.color != target_->color || a.name != target_->name)) continue;
      if (!best || a.confidence > best->confidence) best = &a;
    }

    if (tele()) {
      if (best) misses_ = 0;
      else if (++misses_ >= limit_) lost(now);
    } else if (best && tele_ready && now >= retry_at_) {
      target_ = Label{best->color, best->name};
    }
    return best;
  }

private:
  struct Label
  {
    auto_aim::Color color;
    auto_aim::ArmorName name;
  };
  std::optional<auto_aim::Color> color_;
  std::optional<Label> target_;
  int limit_;
  int misses_ = 0;
  Millis delay_;
  Clock::time_point retry_at_{};
};
}  // namespace dual_camera
