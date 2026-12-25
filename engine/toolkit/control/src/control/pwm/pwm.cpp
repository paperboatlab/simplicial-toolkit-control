// control/pwm: pulse-width modulation. Each period it is on for the share u of it, u read at the
// period's start. What a step rounds off an on time is made up in the next period, so the average
// is u at any step; on a solver a step ends where it goes off, and nothing is rounded.

#include <algorithm>
#include <memory>
#include <stdexcept>

#include "control/sampler.hpp"

namespace paperboat::toolkit::control {
namespace {

class Pwm : public Block {
 public:
  Pwm(double period, double on, double off) : on_(on), off_(off) {
    if (!(period > 0)) throw std::invalid_argument("period: expected more than 0");
    sampler_.period = period;
  }
  Values step(const Context& ctx, const Values& in) override {
    if (sampler_.due(ctx.t)) {
      share_ = std::clamp(get_or(in, "u"), 0.0, 1.0);
      left_ += share_ * sampler_.period;
      off_at_ = ctx.t + left_;
    }
    const bool on = share_ >= 1 || (share_ > 0 && ctx.t < off_at_ - 1e-9 * sampler_.period);
    if (on) left_ -= ctx.dt;
    if (share_ <= 0 || share_ >= 1) left_ = 0;
    return {{"y", on ? on_ : off_}};
  }
  std::vector<double> zero_crossings(const Context& ctx, const Values&) const override { return {ctx.t - off_at_}; }

 private:
  double on_, off_;
  Sampler sampler_;
  double share_ = 0.0, off_at_ = 0.0;
  double left_ = 0.0;  // on time still owed (below 0: given too much)
};

}  // namespace

void add_pwm(Registry& registry) {
  add_signal(registry, make_template(
      "control", "pwm", "PWM", {"u"}, {"y"},
      {{.id = "period", .default_value = 1.0, .unit = "s"},
       {.id = "on_value", .default_value = 1.0},
       {.id = "off_value", .default_value = 0.0}},
      [](const Values& p, const Config&) {
        return std::make_unique<Pwm>(get_or(p, "period", 1.0), get_or(p, "on_value", 1.0), get_or(p, "off_value", 0.0));
      },
      "Pulse-width modulation: turns u from 0 to 1 into on and off times, for a heater, a valve or a motor driver that is only "
      "on or off. Each period, on_value for the share u of it and off_value for the rest. After a PID with limits 0 and 1."));
}

}  // namespace paperboat::toolkit::control
