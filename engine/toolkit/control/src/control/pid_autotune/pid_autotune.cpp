// control/pid_autotune: finds a PID's gains on the running plant by Åström and Hägglund's relay test.
//
// It stands beside a PID that takes its gains by wire. At the start of the test it sets them all
// to 0, so the PID holds what its integral had reached, and adds a relay's ±amplitude to that. The
// loop then swings at the period where the plant's phase is −180°. Once two swings are alike, the
// plant's gain there is the ratio of the first harmonics of the last one (exact for a linear plant,
// where the usual 4d/πa takes the swing for a sine). A rule turns that ultimate gain and period
// into gains, the relay stops and the PID goes on with them.

#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "control/matrix.hpp"

namespace paperboat::toolkit::control {
namespace {

// kp by the ultimate gain, Ti and Td by the ultimate period (Td 0: a PI).
struct Rule {
  double kp, Ti, Td;
};

class PidAutotune : public Block {
 public:
  PidAutotune(double kp, double ki, double kd, double amplitude, double hysteresis, Rule rule)
      : gains_{kp, ki, kd}, amplitude_(kp < 0 ? -amplitude : amplitude), hysteresis_(hysteresis), rule_(rule) {
    if (!(amplitude > 0)) throw std::invalid_argument("amplitude: expected more than 0");
    if (hysteresis < 0) throw std::invalid_argument("hysteresis: expected 0 or more");
  }

  Values step(const Context& ctx, const Values& in) override {
    const double e = get_or(in, "e");
    const bool start = get_or(in, "start", 1.0) > 0.5;  // no wire: at once
    if (start && !started_) testing_ = true, done_ = false, up_ = e >= 0, cycles_ = 0, swing_.clear(), last_ = {};
    started_ = start;
    if (!testing_) return out(0.0);
    if (up_ && e < -hysteresis_) {
      up_ = false;
    } else if (!up_ && e > hysteresis_) {
      up_ = true;
      if (swing_ended(ctx, e)) return testing_ = false, done_ = true, out(0.0);
    }
    const double u = up_ ? amplitude_ : -amplitude_;
    swing_.push_back({ctx.t, e, u});
    return out(u);
  }

 private:
  struct Sample {
    double t, e, u;
  };
  struct Swing {
    double period = 0.0, height = 0.0;
  };

  Values out(double u) const {
    const auto gain = [&](int i) { return testing_ ? 0.0 : gains_[i]; };
    return {{"u", u}, {"kp", gain(0)}, {"ki", gain(1)}, {"kd", gain(2)}, {"done", done_ ? 1.0 : 0.0}};
  }

  // A swing ends where the relay goes up again. True once the gains are found.
  bool swing_ended(const Context& ctx, double e) {
    std::vector<Sample> swing;
    swing.swap(swing_);
    if (++cycles_ == 1) return false;  // from the start to the first turn: not a whole one
    const auto [low, high] = std::ranges::minmax_element(swing, {}, &Sample::e);
    const Swing now{ctx.t - swing.front().t, high->e - low->e};
    const Swing before = std::exchange(last_, now);
    const bool alike = std::abs(now.period - before.period) <= std::max(0.02 * now.period, 1.5 * ctx.dt) &&
                       std::abs(now.height - before.height) <= 0.02 * now.height;
    if (!alike && cycles_ < 50) return false;
    swing.push_back({ctx.t, e, 0.0});
    const double w = 2.0 * std::numbers::pi / now.period;
    std::complex<double> error = 0.0, relay = 0.0;
    const auto turn = [&](const Sample& s) { return std::polar(1.0, -w * (s.t - swing.front().t)); };
    for (std::size_t i = 0; i + 1 < swing.size(); ++i) {
      const Sample &a = swing[i], &b = swing[i + 1];
      error += 0.5 * (b.t - a.t) * (a.e * turn(a) + b.e * turn(b));
      relay += a.u * (turn(a) - turn(b)) / std::complex<double>(0.0, w);
    }
    const double ultimate = std::abs(relay) / std::abs(error), kp = std::copysign(rule_.kp * ultimate, amplitude_);
    gains_[0] = kp;
    gains_[1] = kp / (rule_.Ti * now.period);
    gains_[2] = kp * rule_.Td * now.period;
    return true;
  }

  double gains_[3];
  double amplitude_, hysteresis_;
  Rule rule_;
  bool started_ = false, testing_ = false, done_ = false, up_ = false;
  int cycles_ = 0;
  std::vector<Sample> swing_;
  Swing last_;
};

}  // namespace

void add_pid_autotune(Registry& registry) {
  auto t = make_template(
      "control", "pid_autotune", "PID autotuner", {"e", "start"}, {"u", "kp", "ki", "kd", "done"},
      {{.id = "type", .type = "enum", .default_text = "PI", .options = {"PI", "PID"}},
       {.id = "rule", .type = "enum", .default_text = "tyreus_luyben", .options = {"tyreus_luyben", "ziegler_nichols"}},
       {.id = "amplitude", .default_value = 1.0},
       {.id = "hysteresis", .default_value = 0.01},
       {.id = "kp", .default_value = 1.0},
       {.id = "ki", .default_value = 0.0},
       {.id = "kd", .default_value = 0.0}},
      [](const Values& p, const Config& c) {
        const bool pid = enum_text(p, c, "type", {"PI", "PID"}, "PI") == "PID";
        const bool calm = enum_text(p, c, "rule", {"tyreus_luyben", "ziegler_nichols"}, "tyreus_luyben") == "tyreus_luyben";
        const Rule rule = calm ? (pid ? Rule{1 / 2.2, 2.2, 1 / 6.3} : Rule{1 / 3.2, 2.2, 0.0})
                               : (pid ? Rule{0.6, 0.5, 0.125} : Rule{0.45, 1 / 1.2, 0.0});
        return std::make_unique<PidAutotune>(get_or(p, "kp", 1.0), get_or(p, "ki", 0.0), get_or(p, "kd", 0.0),
                                             get_or(p, "amplitude", 1.0), get_or(p, "hysteresis", 0.01), rule);
      },
      "Finds a PID's gains on the running plant by a relay test, like MATLAB's PID Autotuner. Wire kp, ki and kd into a PID "
      "with external_gains on, and add u to the PID's output. When start goes on (no wire: at once), the PID holds and u "
      "switches between amplitude and −amplitude with the sign of the error e, until the loop swings evenly. From that swing "
      "come the gains, by Tyreus and Luyben's rule (calm) or Ziegler and Nichols' (fast), and done goes to 1. "
      "kp, ki and kd are the gains before the test; a negative kp says that the plant falls when u rises. "
      "hysteresis: more than the noise on e, and much less than the swing.");
  t.def.flows = {"signal"};
  registry.add(std::move(t));
}

}  // namespace paperboat::toolkit::control
