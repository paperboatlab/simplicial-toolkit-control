// The PID upgrade (filter, limits, anti-windup) and the nonlinear and discrete blocks.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/registry.hpp"

using namespace paperboat::toolkit;
using Catch::Matchers::WithinAbs;

namespace {

const Registry& registry() {
  static const Registry r = [] {
    Registry out = builtins();
    control::register_control(out);
    return out;
  }();
  return r;
}

std::unique_ptr<Block> make(const std::string& name, const Values& params) {
  const Template* t = registry().find(name);
  REQUIRE(t != nullptr);
  return t->make(params, t->config);
}

template <class U>
std::vector<double> run(Block& block, int steps, double dt, U u, const std::string& port = "y") {
  std::vector<double> ys;
  for (int k = 0; k < steps; ++k) {
    Values in = u(k * dt, k);
    ys.push_back(get_or(block.step(Context{.t = k * dt, .dt = dt}, in), port));
  }
  return ys;
}

Values u_is(double v) { return {{"u", v}}; }

void check_series(const std::vector<double>& got, const std::vector<double>& want, double tol = 1e-12) {
  REQUIRE(got.size() == want.size());
  for (std::size_t i = 0; i < want.size(); ++i) CHECK_THAT(got[i], WithinAbs(want[i], tol));
}

}  // namespace

TEST_CASE("rate_limiter, backlash, quantizer, friction") {
  auto rate = make("control/rate_limiter", {{"rise", 1.0}, {"fall", 2.0}});
  check_series(run(*rate, 4, 0.5, [](double, int k) { return u_is(k == 0 ? 0.0 : k < 3 ? 10.0 : -10.0); }), {0, 0.5, 1.0, 0.0});

  auto gap = make("control/backlash", {{"width", 1.0}});
  check_series(run(*gap, 5, 0.1, [](double, int k) { return u_is(std::vector<double>{0.3, 1.0, 0.8, 0.2, -1.0}[k]); }),
               {0, 0.5, 0.5, 0.5, -0.5});

  auto adc = make("control/quantizer", {{"interval", 0.25}});
  check_series(run(*adc, 3, 0.1, [](double, int k) { return u_is(std::vector<double>{0.1, 0.13, -0.4}[k]); }), {0, 0.25, -0.5});

  auto f = make("control/friction", {{"coulomb", 1.0}, {"viscous", 0.5}, {"static", 2.0}, {"stribeck_v", 0.1}});
  check_series(run(*f, 3, 0.1, [](double, int k) { return u_is(std::vector<double>{0, 1e-9, -10}[k]); }), {0, 2.0, -6.0}, 1e-6);
}

TEST_CASE("foh, discrete_derivative and tapped_delay sample every sample_time") {
  const auto ramp = [](double t, int) { return u_is(t); };
  auto foh = make("control/foh", {{"sample_time", 0.3}});
  check_series(run(*foh, 7, 0.1, ramp), {0, 0, 0, 0.3, 0.4, 0.5, 0.6}, 1e-9);
  auto d = make("control/discrete_derivative", {});
  check_series(run(*d, 3, 0.1, [](double t, int) { return u_is(3 * t); }), {0, 3, 3}, 1e-9);
  auto taps = make("control/tapped_delay", {{"taps", 3.0}});
  run(*taps, 3, 0.1, [](double, int k) { return u_is(k + 1); });
  const auto last = taps->step(Context{.t = 0.3, .dt = 0.1}, u_is(4));
  CHECK(std::get<std::vector<double>>(last.at("y")) == std::vector<double>{4, 3, 2});
}

TEST_CASE("pwm is on for the share u of each period, exactly on the average") {
  auto pwm = make("control/pwm", {{"period", 1.0}, {"on_value", 5.0}, {"off_value", -5.0}});
  // u is read at the period's start: 0.5, then 0.25
  check_series(run(*pwm, 8, 0.25, [](double t, int) { return u_is(t < 0.3 ? 0.5 : 0.25); }), {5, 5, -5, -5, 5, -5, -5, -5});
  // steps that don't fit the on time: the average still is u
  for (const double u : {0.0, 0.123, 0.5, 0.77, 1.0, 1.4}) {
    auto rough = make("control/pwm", {{"period", 1.0}});
    double sum = 0;
    for (const double y : run(*rough, 30000, 0.07, [&](double, int) { return u_is(u); })) sum += y;
    CHECK_THAT(sum / 30000, WithinAbs(std::min(u, 1.0), 1e-3));
  }
  CHECK_THROWS(make("control/pwm", {{"period", 0.0}}));
}
