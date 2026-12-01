// Frequency-domain and state-space blocks: transfer_fn, state_space, bode, controllability
// and observability, plus the coefficient and matrix text parsers they share.

#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "control/matrix.hpp"
#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/descriptor.hpp"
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

double out(Block& block, double t, const Values& in = {}, const std::string& port = "y", double dt = 0.01) {
  return get_or(block.step(Context{.t = t, .dt = dt}, in), port);
}

template <class Fn>
std::string error_of(Fn fn) {
  try {
    fn();
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  return {};
}

}  // namespace

TEST_CASE("frequency and state-space blocks are registered as Signal blocks") {
  for (const char* name : {"control/bode", "control/controllability", "control/observability"}) {
    const Template* t = registry().find(name);
    REQUIRE(t != nullptr);
    CHECK(std::string(name).ends_with("/" + t->def.type));
    CHECK(t->def.flows == std::vector<std::string>{"signal"});
  }

  const auto catalog = load_descriptor("domain = \"d\"\nimport = [\"control\"]\n", registry());
  CHECK(catalog.find("controllability")->def.inputs.empty());
  CHECK(catalog.find("observability")->def.inputs.empty());
}

TEST_CASE("bode gives -3.0103 dB and -45 degrees at the corner") {
  auto response = make("control/bode", {{"num", "1"}, {"den", "1 1"}, {"domain", "s"}});
  REQUIRE(response != nullptr);
  const Values values = response->step(Context{}, {{"w", Vector{1.0}}});
  const Vector* magnitude = get_vector(values, "magnitude");
  const Vector* phase = get_vector(values, "phase");
  REQUIRE(magnitude != nullptr);
  REQUIRE(phase != nullptr);
  REQUIRE(magnitude->size() == 1);
  REQUIRE(phase->size() == 1);
  CHECK_THAT((*magnitude)[0], WithinAbs(-3.010299956639812, 1e-9));
  CHECK_THAT((*phase)[0], WithinAbs(-45.0, 1e-9));
}

TEST_CASE("bode z uses z = exp(j w sample_time)") {
  auto response = make("control/bode", {{"num", "1 0"}, {"den", "1"}, {"domain", "z"}, {"sample_time", 0.5}});
  REQUIRE(response != nullptr);
  const Values values = response->step(Context{}, {{"w", Vector{1.0}}});
  const Vector* magnitude = get_vector(values, "magnitude");
  const Vector* phase = get_vector(values, "phase");
  REQUIRE(magnitude != nullptr);
  REQUIRE(phase != nullptr);
  CHECK_THAT((*magnitude)[0], WithinAbs(0.0, 1e-12));
  CHECK_THAT((*phase)[0], WithinAbs(0.5 * 180.0 / std::numbers::pi, 1e-9));
}

TEST_CASE("controllability and observability rank a 2-state system") {
  auto controllable = make("control/controllability", {{"A", "0 1; 0 0"}, {"B", "0; 1"}});
  REQUIRE(controllable != nullptr);
  Values values = controllable->step(Context{}, {});
  CHECK(get_or(values, "rank") == 2.0);
  CHECK(get_or(values, "order") == 2.0);
  CHECK(get_or(values, "controllable") == 1.0);

  auto not_controllable = make("control/controllability", {{"A", "0 1; 0 0"}, {"B", "1; 0"}});
  values = not_controllable->step(Context{}, {});
  CHECK(get_or(values, "rank") == 1.0);
  CHECK(get_or(values, "order") == 2.0);
  CHECK(get_or(values, "controllable") == 0.0);

  auto observable = make("control/observability", {{"A", "0 1; 0 0"}, {"C", "1 0"}});
  REQUIRE(observable != nullptr);
  values = observable->step(Context{}, {});
  CHECK(get_or(values, "rank") == 2.0);
  CHECK(get_or(values, "order") == 2.0);
  CHECK(get_or(values, "observable") == 1.0);

  auto not_observable = make("control/observability", {{"A", "0 1; 0 0"}, {"C", "0 1"}});
  values = not_observable->step(Context{}, {});
  CHECK(get_or(values, "rank") == 1.0);
  CHECK(get_or(values, "observable") == 0.0);
}

TEST_CASE("coefficient and matrix text parse in MATLAB style") {
  CHECK(control::parse_coefficients("1 2 1", "num") == control::Coefficients{1.0, 2.0, 1.0});
  CHECK(control::parse_coefficients("[1, 2, 1]", "num") == control::Coefficients{1.0, 2.0, 1.0});
  CHECK(control::parse_coefficients("[1 2 1]", "num") == control::Coefficients{1.0, 2.0, 1.0});
  // A column too: a Julia vector from Squero MX arrives as one (`1; 2; 1`), and so does [1; 2; 1].
  CHECK(control::parse_coefficients("1; 2; 1", "num") == control::Coefficients{1.0, 2.0, 1.0});
  CHECK(control::parse_coefficients("[1; 2; 1]", "num") == control::Coefficients{1.0, 2.0, 1.0});
  CHECK(control::parse_coefficients("3", "num") == control::Coefficients{3.0});

  const control::Matrix matrix = control::parse_matrix("[[1, 2], [3, 4]]", "A");
  CHECK(matrix.rows == 2);
  CHECK(matrix.cols == 2);
  CHECK(matrix(0, 0) == 1.0);
  CHECK(matrix(0, 1) == 2.0);
  CHECK(matrix(1, 0) == 3.0);
  CHECK(matrix(1, 1) == 4.0);
  CHECK(control::parse_matrix("1 2; 3 4", "A").values == matrix.values);
}

TEST_CASE("rhs integrates user ODE expressions from x0") {
  // Mass-spring-damper free decay from x0 = [1; 0]: x1' = x2, x2' = -4*x1 - 0.6*x2, against its closed form
  // (with state_space, which Simplicial now has built in, simplicial#166)
  auto rhs = make("control/rhs", {{"f", "x2; -4 * x1 - 0.6 * x2 + u"}, {"x0", "1 0"}, {"solver", "rk45"}});
  REQUIRE(rhs != nullptr);
  CHECK_FALSE(registry().find("control/rhs")->def.feedthrough);
  const double dt = 0.02;
  Values last;
  for (int k = 0; k < 50; ++k) last = rhs->step(Context{.t = k * dt, .dt = dt}, {});
  const Vector* x = get_vector(last, "x");
  REQUIRE(x != nullptr);
  REQUIRE(x->size() == 2);
  const double w = std::sqrt(4 - 0.09);
  CHECK_THAT((*x)[0], WithinAbs(std::exp(-0.3) * (std::cos(w) + 0.3 / w * std::sin(w)), 1e-6));

  // 1D rhs using scalar alias `x` and `t`.
  auto rhs1d = make("control/rhs", {{"f", "-x + u"}, {"x0", "2"}, {"solver", "rk4"}});
  Values out1;
  for (int k = 0; k < 100; ++k) out1 = rhs1d->step(Context{.t = k * 0.01, .dt = 0.01}, {{"u", Vector{1.0}}});
  const Vector* x1 = get_vector(out1, "x");
  REQUIRE(x1 != nullptr);
  CHECK_THAT((*x1)[0], WithinAbs(1.0 + std::exp(-1.0), 1e-4));
  CHECK_THROWS(make("control/rhs", {{"f", "bogus"}, {"x0", "0"}}));
  CHECK_THROWS(make("control/rhs", {{"f", "x1; x2"}, {"x0", "1"}}));
}

TEST_CASE("bad coefficient, matrix and dimension text names its parameter") {
  CHECK(error_of([] {
          make("control/controllability", {{"A", "1"}, {"B", "1; 0"}});
        }).find("B") != std::string::npos);

  CHECK(error_of([] { control::parse_matrix("1 2; 3", "A"); }).find("row 1") != std::string::npos);
  CHECK(error_of([] { control::parse_coefficients("[1, 2; 3, 4]", "num"); }).find("num") != std::string::npos);
}
