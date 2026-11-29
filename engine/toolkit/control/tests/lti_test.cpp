// The shared LTI core (control/lti.hpp): Tustin against SciPy, sample-and-hold, and a
// steady start, through transfer_fn.

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "control/lti.hpp"
#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/registry.hpp"

using namespace paperboat::toolkit;
using namespace paperboat::toolkit::control;
using Catch::Matchers::WithinAbs;

namespace {

const Registry& registry() {
  static const Registry r = [] {
    Registry out = builtins();
    register_control(out);
    return out;
  }();
  return r;
}

std::unique_ptr<Block> make(const std::string& name, const Values& params) {
  const Template* t = registry().find(name);
  REQUIRE(t != nullptr);
  return t->make(params, t->config);
}

void check_close(const Coefficients& got, const std::vector<double>& want) {
  REQUIRE(got.size() == want.size());
  for (std::size_t i = 0; i < want.size(); ++i) CHECK_THAT(got[i], WithinAbs(want[i], 1e-12));
}

}  // namespace

TEST_CASE("bilinear matches scipy.signal.bilinear") {
  // scipy.signal.bilinear([1], [1, 1, 1], fs=10)
  Polynomials z = bilinear({1}, {1, 1, 1}, 0.1);
  check_close(z.num, {0.002375296912114, 0.004750593824228, 0.002375296912114});
  check_close(z.den, {1.0, -1.895486935866983, 0.904988123515439});

  // A 2nd-order Butterworth at 5 Hz, prewarped, 100 Hz: scipy.signal.butter(2, 5, fs=100)
  const double w = warp(2 * std::numbers::pi * 5, 0.01);
  z = bilinear({w * w}, {1, std::sqrt(2.0) * w, w * w}, 0.01);
  check_close(z.num, {0.020083365564211, 0.040166731128422, 0.020083365564211});
  check_close(z.den, {1.0, -1.561018075800718, 0.641351538057563});

  CHECK_THROWS(warp(2 * std::numbers::pi * 60, 0.01));  // 60 Hz is above a 100 Hz step's Nyquist
}

TEST_CASE("poly_from_roots expands conjugate pairs and refuses an unpaired one") {
  check_close(poly_from_roots({{-1, 2}, {-1, -2}}, "poles"), {1, 2, 5});
  CHECK_THROWS(poly_from_roots({{-1, 2}}, "poles"));
}

TEST_CASE("transfer_fn tustin reaches the dc gain") {
  auto lag = make("control/transfer_fn", {{"num", "2"}, {"den", "1 1"}, {"realize", "tustin"}});
  double y = 0;
  for (int k = 0; k < 2000; ++k) y = get_or(lag->step(Context{.t = k * 0.01, .dt = 0.01}, {{"u", 1.0}}), "y");
  CHECK_THAT(y, WithinAbs(2.0, 1e-6));
}

TEST_CASE("sample_time holds the output between samples") {
  // y[k] = u[k-1] at 0.1 s samples, in a 0.01 s run.
  auto delay = make("control/transfer_fn", {{"num", "1"}, {"den", "1 0"}, {"domain", "z"}, {"sample_time", 0.1}});
  std::vector<double> ys;
  for (int k = 0; k < 25; ++k) ys.push_back(get_or(delay->step(Context{.t = k * 0.01, .dt = 0.01}, {{"u", double(k)}}), "y"));
  CHECK(ys[0] == 0.0);
  CHECK(ys[9] == 0.0);   // held
  CHECK(ys[10] == 0.0);  // second sample: the input at t = 0
  CHECK(ys[19] == 0.0);
  CHECK(ys[20] == 10.0);  // third sample: the input at t = 0.1
  CHECK(ys[24] == 10.0);
}

TEST_CASE("start = steady begins at the steady state for the first input") {
  for (const char* realize : {"solver", "tustin"}) {
    auto lag = make("control/transfer_fn", {{"num", "2"}, {"den", "1 1"}, {"realize", realize}, {"start", "steady"}});
    for (int k = 0; k < 5; ++k)
      CHECK_THAT(get_or(lag->step(Context{.t = k * 0.01, .dt = 0.01}, {{"u", 3.0}}), "y"), WithinAbs(6.0, 1e-9));
  }
  auto z = make("control/transfer_fn", {{"num", "0.5"}, {"den", "1 -0.5"}, {"domain", "z"}, {"start", "steady"}});
  CHECK_THAT(get_or(z->step(Context{.t = 0, .dt = 0.01}, {{"u", 4.0}}), "y"), WithinAbs(4.0, 1e-12));
}

TEST_CASE("a strictly proper transfer_fn has no feedthrough: outputs() is what step() returns") {
  for (const Values& params : std::vector<Values>{{{"num", "2"}, {"den", "1 1"}}, {{"num", "0.5"}, {"den", "1 -0.5"}, {"domain", "z"}}}) {
    auto lag = make("control/transfer_fn", params);
    CHECK_FALSE(lag->feedthrough());
    for (int k = 0; k < 50; ++k) {
      const double before = get_or(lag->outputs(), "y");
      CHECK(get_or(lag->step(Context{.t = k * 0.01, .dt = 0.01}, {{"u", 1.0}}), "y") == before);
    }
  }
  CHECK(make("control/transfer_fn", {{"num", "1 0"}, {"den", "1 1"}})->feedthrough());                       // biproper
  CHECK(make("control/transfer_fn", {{"num", "1"}, {"den", "1 1"}, {"realize", "tustin"}})->feedthrough());  // Tustin
  CHECK(make("control/transfer_fn", {{"num", "1"}, {"den", "1 1"}, {"start", "steady"}})->feedthrough());
}

TEST_CASE("a biproper transfer_fn gives outputs_for(u) without stepping") {
  auto h = make("control/transfer_fn", {{"num", "1 2"}, {"den", "1 1"}});  // D = 1
  const Context ctx{.t = 0, .dt = 0.01};
  for (int k = 0; k < 20; ++k) {
    const auto peek = h->outputs_for(Context{.t = k * 0.01, .dt = 0.01}, {{"u", 3.0}});
    REQUIRE(peek);
    CHECK(get_or(*peek, "y") == get_or(h->step(Context{.t = k * 0.01, .dt = 0.01}, {{"u", 3.0}}), "y"));
  }
  CHECK_FALSE(make("control/transfer_fn", {{"num", "1"}, {"den", "1 0"}, {"domain", "z"}, {"sample_time", 0.1}})->outputs_for(ctx, {}));
}

namespace {

// What a run does with blocks in continuous form (simplicial#108), here without the engine: one
// solver over every block's states, the blocks' outputs from step() at each minor step. Templates
// on the Block type, so an engine without those virtuals compiles them away (and skips).
template <class B>
concept HasStates = requires(const B& b) { b.states(); };

// PID (kp 2, ki 1, kd 0.5, n 20) on e = 1 - y around the plant 1/(s² + 0.4 s + 1), for 10 s with
// `solver` at `rtol`. Returns y(10).
template <HasStates B>
double closed_loop(const std::string& solver, double rtol) {
  std::unique_ptr<B> pid = make("control/pid", {{"kp", 2}, {"ki", 1}, {"kd", 0.5}, {"n", 20}});
  std::unique_ptr<B> plant = make("control/second_order", {{"wn", 1.0}, {"zeta", 0.2}});
  REQUIRE(pid->states() == 2);
  REQUIRE(plant->states() == 2);
  pid->integrated();
  plant->integrated();
  Context ctx{0, 0.01};
  const auto outputs = [&](double t) {
    ctx.t = t;
    const double y = get_or(plant->outputs(), "y");  // strictly proper: from its state alone
    const double u = get_or(pid->step(ctx, {{"e", 1 - y}}), "u");
    return std::pair{y, u};
  };
  outputs(0);  // the first step: the PID's derivative filter starts at e, no kick
  const auto f = [&](double t, const solve::State& s) {
    pid->set_state({s[0], s[1]});
    plant->set_state({s[2], s[3]});
    const auto [y, u] = outputs(t);
    const auto dp = pid->derivatives(ctx, {{"e", 1 - y}});
    const auto dq = plant->derivatives(ctx, {{"u", u}});
    return solve::State{dp[0], dp[1], dq[0], dq[1]};
  };
  const auto s = pid->state(), q = plant->state();
  solve::State x = {s[0], s[1], q[0], q[1]};
  auto stepper = solve::make(solver, {.rtol = rtol, .atol = rtol * 1e-3, .max_steps = 1000000});
  for (double t = 0; t < 10 - 1e-9;) {
    const double h = std::min(stepper->next_step() > 0 ? stepper->next_step() : 0.01, 10 - t);
    stepper->step(x, t, h, f);
    t += h;
  }
  plant->set_state({x[2], x[3]});
  return get_or(plant->outputs(), "y");
}

template <class B>
void continuous_form() {
  if constexpr (!HasStates<B>) {
    SKIP("an engine without continuous states (simplicial#108)");
  } else {
    std::unique_ptr<B> integ = make("control/integrator", {});
    CHECK(integ->states() == 1);
    CHECK(std::unique_ptr<B>(make("control/integrator", {{"solver", "rk4"}}))->states() == 0);  // its own solver: discrete
    CHECK(std::unique_ptr<B>(make("control/pid", {{"kd", 1}, {"n", 0}}))->states() == 0);  // an unfiltered derivative: discrete
    integ->integrated();
    integ->set_state({2.5});
    CHECK(get_or(integ->step(Context{0, 0.01}, {{"u", 3}}), "y") == 2.5);  // outputs only: the run integrates
    CHECK(integ->derivatives(Context{0, 0.01}, {{"u", 3}}) == std::vector<double>{3});
    // The loop settles y to 1 (integral action); the error at t = 10 tracks rtol on rk45, and cvode agrees.
    const double reference = closed_loop<B>("rk45", 1e-12);
    const double loose = std::abs(closed_loop<B>("rk45", 1e-3) - reference), tight = std::abs(closed_loop<B>("rk45", 1e-7) - reference);
    INFO("y(10) " << reference << ": rk45 off by " << loose << " at rtol 1e-3, " << tight << " at 1e-7");
    CHECK(loose > 10 * tight);
    CHECK(tight < 1e-6);
    CHECK(std::abs(reference - 1) < 0.1);
    if (std::ranges::find(solve::names(), "cvode") != solve::names().end())
      CHECK(std::abs(closed_loop<B>("cvode", 1e-8) - reference) < 1e-5);
  }
}

}  // namespace

TEST_CASE("PID, Integrator and a transfer function in continuous form follow the solver's tolerance (simplicial#108)") {
  continuous_form<Block>();
}
