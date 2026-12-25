// The PID autotuner on plants whose ultimate gain and period are known by hand.

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/registry.hpp"

using namespace paperboat::toolkit;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

std::unique_ptr<Block> autotuner(const Values& params) {
  static const Registry registry = [] {
    Registry out = builtins();
    control::register_control(out);
    return out;
  }();
  const Template* t = registry.find("control/pid_autotune");
  REQUIRE(t != nullptr);
  return t->make(params, t->config);
}

struct Loop {
  double kp = 0, ki = 0, kd = 0, y = 0, held = 0, done_at = -1, after = 0;
};

// gain/(s + 1)³ under a PI whose integral holds ki·∑e: at rest at the set point 1 with a load of 0.3, then tuned.
Loop run(const Values& params, double gain, double noise = 0.0, double end = 120.0) {
  auto tuner = autotuner(params);
  const double dt = 0.005, load = 0.3;
  double x[3] = {1, 1, 1}, integral = 1.0 / gain - load;
  Loop out;
  for (int k = 0; k * dt < end; ++k) {
    const double t = k * dt, e = 1.0 - x[2] + noise * std::sin(977.0 * t);
    const Values v = tuner->step(Context{.t = t, .dt = dt}, {{"e", e}, {"start", t >= 1.0 ? 1.0 : 0.0}});
    const double kp = get_or(v, "kp"), ki = get_or(v, "ki"), done = get_or(v, "done");
    if (done > 0 && out.done_at < 0) out = {.kp = kp, .ki = ki, .kd = get_or(v, "kd"), .held = integral, .done_at = t};
    const double u = kp * e + integral + get_or(v, "u");
    integral += dt * ki * e;
    for (int i = 0; i < 10; ++i) {  // Euler, ten steps to one of the block
      const double h = dt / 10, in = gain * (u + load);
      const double d0 = in - x[0], d1 = x[0] - x[1], d2 = x[1] - x[2];
      x[0] += h * d0, x[1] += h * d1, x[2] += h * d2;
    }
    out.y = x[2];
    if (out.done_at > 0 && t > end - 10) out.after = std::max(out.after, std::abs(1.0 - x[2]));
  }
  return out;
}

}  // namespace

TEST_CASE("the PID autotuner finds the ultimate gain and period, and its rules' gains") {
  // 1/(s + 1)³: phase −180° at √3 rad/s, where its gain is 1/8. A relay swings a little slower than
  // that (2 %), where the gain is higher (5 %), so the gains come out a little careful.
  const double Ku = 8, Tu = 2 * std::numbers::pi / std::sqrt(3.0);
  const Values quiet = {{"kp", 1.0}, {"ki", 0.3}, {"hysteresis", 0.001}};
  const auto with = [&](Values more) { return more.insert(quiet.begin(), quiet.end()), more; };

  const Loop pi = run(quiet, 1);
  CHECK_THAT(pi.kp, WithinRel(Ku / 3.2, 0.06));
  CHECK_THAT(pi.kp / pi.ki, WithinRel(2.2 * Tu, 0.03));
  // at the period it found, the gain it measured is the plant's own
  const double w = 2 * std::numbers::pi / (pi.kp / pi.ki / 2.2);
  CHECK_THAT(3.2 * pi.kp, WithinRel(std::pow(1 + w * w, 1.5), 0.005));
  CHECK(pi.kd == 0);
  CHECK(pi.done_at < 40);
  CHECK_THAT(pi.held, WithinAbs(0.7, 1e-6));  // the integral stood still during the test
  CHECK(pi.after < 1e-3);                     // and the loop is quiet with the new gains

  const Loop pid = run(with({{"type", "PID"}}), 1);
  CHECK_THAT(pid.kp, WithinRel(Ku / 2.2, 0.06));
  CHECK_THAT(pid.kd / pid.kp, WithinRel(Tu / 6.3, 0.03));

  const Loop fast = run(with({{"type", "PID"}, {"rule", "ziegler_nichols"}}), 1);
  CHECK_THAT(fast.kp, WithinRel(0.6 * Ku, 0.06));
  CHECK_THAT(fast.kp / fast.ki, WithinRel(Tu / 2, 0.03));
  CHECK_THAT(fast.kd / fast.kp, WithinRel(Tu / 8, 0.03));
}

TEST_CASE("the PID autotuner on a plant that falls when u rises, and with noise") {
  const Loop back = run({{"kp", -0.2}, {"ki", -0.05}, {"hysteresis", 0.001}}, -4);
  CHECK_THAT(back.kp, WithinRel(-8.0 / 4 / 3.2, 0.06));
  CHECK(back.ki < 0);
  CHECK(back.after < 1e-2);
  const Loop noisy = run({{"kp", 1.0}, {"ki", 0.3}, {"amplitude", 2.0}, {"hysteresis", 0.02}}, 1, 0.01);
  CHECK_THAT(noisy.kp, WithinRel(8.0 / 3.2, 0.1));
}

TEST_CASE("the PID autotuner keeps its first gains until it starts, and starts again when asked") {
  auto tuner = autotuner({{"kp", 3.0}, {"ki", 2.0}, {"kd", 1.0}});
  Values v = tuner->step(Context{.t = 0, .dt = 0.1}, {{"e", 0.5}, {"start", 0.0}});
  CHECK(get_or(v, "kp") == 3);
  CHECK(get_or(v, "kd") == 1);
  CHECK(get_or(v, "u") == 0);
  v = tuner->step(Context{.t = 0.1, .dt = 0.1}, {{"e", 0.5}, {"start", 1.0}});
  CHECK(get_or(v, "ki") == 0);
  CHECK(get_or(v, "u") == 1);
  CHECK(get_or(v, "done") == 0);
  CHECK_THROWS(autotuner({{"amplitude", 0.0}}));
}
