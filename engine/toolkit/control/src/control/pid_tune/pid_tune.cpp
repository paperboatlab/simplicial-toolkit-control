// control/pid_tune: the gains of a PI, PID or PD for a plant num/den with a dead time, by loop
// shaping: at the frequency w the loop crosses |L| = 1 with its phase phase_margin above −180°.
//
// That is two equations. A PI and a PD have two gains; a PID's third is fixed by Ti = 4 Td, both
// of the controller's zeros in one place. ControlSystemsBase.jl's loopshapingPI and
// loopshapingPD with rl = 1 and form = :parallel give the same PI and PD, its margin(P C) the same
// margin at w. The outputs behind `margins`: crossover (rad/s) is where the phase margin is
// smallest, then the margins (dB, degrees, s), the rise time (10 to 90 %), the overshoot (%) and the
// settling time (2 %).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

#include "common.hpp"
#include "control/loop.hpp"

namespace paperboat::toolkit::control {
namespace {

enum class Type { PI, PID, PD };

struct Ask {
  Type type = Type::PI;
  double phase_margin = 60.0;
};

std::string short_text(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}
double radians(double degrees) { return degrees * std::numbers::pi / 180.0; }

Gains gains_at(const Plant& plant, const Ask& ask, double w) {
  const Complex c = std::polar(1.0, radians(ask.phase_margin - 180.0)) / response(plant, w);  // C(jw) = kp + j (kd w − ki/w)
  const double kp = c.real();
  if (ask.type == Type::PI) return {kp, -c.imag() * w, 0.0};
  if (ask.type == Type::PD) return {kp, 0.0, c.imag() / w};
  const double t = c.imag() / kp, x = (t + std::sqrt(1.0 + t * t)) / 2.0;  // x = w Td, and x − 1/(4x) = t
  return {kp, w * kp / (4.0 * x), x * kp / w};
}

struct Tuned {
  Gains gains;
  Margins margins;
  StepNumbers step;
};

// Which way the plant answers: its gain at low frequency, or at high for one that runs away.
double plant_sign(const Plant& plant) {
  const auto last = [](const Coefficients& p) { return *std::find_if(p.rbegin(), p.rend(), [](double c) { return c != 0.0; }); };
  return (last(plant.den) > 0 ? last(plant.num) : plant.num[0]) < 0 ? -1.0 : 1.0;
}

// The first frequency where the plant's phase, followed from its integrators' −90° each, has
// fallen to `degrees`; none when it never does, or is there from the start.
std::optional<double> phase_falls_to(const Plant& plant, double degrees) {
  const auto zeros_at_0 = [](const Coefficients& p) {
    std::size_t k = 0;
    while (k + 1 < p.size() && p[p.size() - 1 - k] == 0.0) ++k;
    return static_cast<double>(k);
  };
  const auto [low, high] = corners(plant);
  const double to = std::max(high * 1e3, plant.delay > 0 ? 10.0 / plant.delay : 0.0), ratio = std::pow(10.0, 1.0 / 200.0);
  double w = plant.delay > 0 ? std::min(low * 1e-3, 1e-3 / plant.delay) : low * 1e-3;
  Complex v = response(plant, w);
  const double start = -90.0 * (zeros_at_0(plant.den) - zeros_at_0(plant.num));
  double phase = start + std::arg(plant_sign(plant) * v / std::polar(1.0, radians(start))) * 180.0 / std::numbers::pi;
  if (phase <= degrees) return std::nullopt;
  while (w < to) {
    const Complex u = response(plant, w * ratio);
    const double next = phase + std::arg(u / v) * 180.0 / std::numbers::pi;
    if (next <= degrees) {  // between w and w ratio: bisect
      double a = w, b = w * ratio;
      for (int i = 0; i < 50; ++i) {
        const double m = std::sqrt(a * b);
        (phase + std::arg(response(plant, m) / v) * 180.0 / std::numbers::pi <= degrees ? b : a) = m;
      }
      return b;
    }
    w *= ratio, phase = next, v = u;
  }
  return std::nullopt;
}

// The loop with these gains is good: stable, the gains of the plant's sign, 6 dB of gain margin,
// and w its crossover: past a light resonance a loop may cross 1 again, with less phase margin.
bool good(const Plant& plant, const Gains& g, double w) {
  const double sign = plant_sign(plant);
  if (g.kp * sign < 0 || g.ki * sign < 0 || g.kd * sign < 0) return false;
  const Plant loop = loop_of(plant, g);
  if (!stable(loop)) return false;
  const Margins m = margins(loop);
  return std::abs(m.gain) >= 6.0 && std::abs(m.crossover / w - 1.0) < 1e-6;
}

// The frequency to design at when none is given: where the plant's phase has fallen to −135° for
// a PID, to 20° short of the margin for a PI and 30° past it for a PD; for a plant that never
// gets there (one lag), three times that lag's corner, −72° (not for a PD). Then lower, 5 % at a
// time, until the loop is good.
double own_frequency(const Plant& plant, const Ask& ask) {
  const double margin = ask.phase_margin - 180.0;
  std::optional<double> w = phase_falls_to(plant, ask.type == Type::PID ? -135.0 : ask.type == Type::PI ? margin + 20.0 : margin - 30.0);
  if (!w && ask.type != Type::PD) w = phase_falls_to(plant, -std::atan(3.0) * 180.0 / std::numbers::pi);
  if (!w) throw std::invalid_argument("w: this plant has no frequency of its own to start from; give the one to design at, in rad/s");
  for (int i = 0; i < 150; ++i, *w *= 0.95)
    if (good(plant, gains_at(plant, ask, *w), *w)) return *w;
  throw std::invalid_argument("w: no frequency was found where these gains make a good loop; give one, or try another type");
}

Tuned tune(const Plant& plant, const Ask& ask, double w) {
  Tuned out;
  if (w == 0) w = own_frequency(plant, ask);
  out.gains = gains_at(plant, ask, w);
  const Plant loop = loop_of(plant, out.gains);
  if (!stable(loop))
    throw std::invalid_argument("w: the loop is not stable with the gains for " + short_text(w) + " rad/s; give another w, or 0");
  out.margins = margins(loop);
  out.step = step_numbers(loop, w);
  return out;
}

class PidTune : public Block {
 public:
  PidTune(const Values& p, const Config& c) {
    const ProperTransfer tf = proper_transfer(parse_coefficients(param_text(p, c, "num", "1"), "num"),
                                              parse_coefficients(param_text(p, c, "den", "1 1"), "den"));
    const Plant plant{trim_leading_zeros(tf.num), tf.den, get_or(p, "delay", 0.0)};
    if (plant.num[0] == 0.0) throw std::invalid_argument("num: the plant must not be zero");
    if (tf.order == 0 && plant.delay == 0.0) throw std::invalid_argument("den: expected a plant with at least one pole");
    if (plant.delay < 0) throw std::invalid_argument("delay: expected 0 or more");
    const std::string type = enum_text(p, c, "type", {"PI", "PID", "PD"}, "PI");
    const Ask ask{type == "PID" ? Type::PID : type == "PD" ? Type::PD : Type::PI, get_or(p, "phase_margin", 60.0)};
    if (ask.type != Type::PI && plant.den.size() == plant.num.size())
      throw std::invalid_argument("den: a " + type + " needs a plant with more poles than zeros; try a PI");
    if (!(ask.phase_margin > 0 && ask.phase_margin < 90)) throw std::invalid_argument("phase_margin: expected between 0 and 90 degrees");
    const double w = get_or(p, "w", 0.0);
    if (w < 0) throw std::invalid_argument("w: expected 0 or more");
    const Tuned t = tune(plant, ask, w);
    out_ = {{"kp", t.gains.kp}, {"ki", t.gains.ki}, {"kd", t.gains.kd},
            {"crossover", t.margins.crossover}, {"gain_margin", t.margins.gain}, {"phase_margin", t.margins.phase},
            {"delay_margin", t.margins.delay}, {"rise_time", t.step.rise}, {"overshoot", t.step.overshoot},
            {"settling_time", t.step.settling}};
  }
  Values step(const Context&, const Values&) override { return out_; }
  bool stateless() const override { return true; }

 private:
  Values out_;
};

}  // namespace

void add_pid_tune(Registry& registry) {
  auto t = make_template(
      "control", "pid_tune", "PID tuning", {}, {},
      {{.id = "num", .type = "text", .default_text = "1"},
       {.id = "den", .type = "text", .default_text = "1 1"},
       {.id = "delay", .default_value = 0.0, .unit = "s"},
       {.id = "type", .type = "enum", .default_text = "PI", .options = {"PI", "PID", "PD"}},
       {.id = "w", .default_value = 0.0, .unit = "rad/s"},
       {.id = "phase_margin", .default_value = 60.0, .unit = "deg"},
       {.id = "margins", .default_value = 0.0, .type = "boolean"}},
      [](const Values& p, const Config& c) { return std::make_unique<PidTune>(p, c); },
      "The gains of a PI, PID or PD for the plant num/den with a dead time delay, like MATLAB's pidtune: wire kp, ki and kd "
      "into a PID with external_gains on. The loop crosses 1 at the frequency w with phase_margin; w = 0 finds one, with at "
      "least 6 dB of gain margin. margins adds outputs that say how good the loop is: its margins and its step response. One "
      "without a value has no limit.");
  t.def.flows = {"signal"};
  t.def.outputs = {{.id = "kp"}, {.id = "ki"}, {.id = "kd"}};
  for (const char* id : {"crossover", "gain_margin", "phase_margin", "delay_margin", "rise_time", "overshoot", "settling_time"})
    t.def.outputs.push_back({.id = id, .if_param = "margins"});
  registry.add(std::move(t));
}

}  // namespace paperboat::toolkit::control
