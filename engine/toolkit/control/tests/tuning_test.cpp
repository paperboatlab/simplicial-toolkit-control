// PID tuning against ControlSystemsBase.jl 1.25.7 (loopshapingPI, loopshapingPD, evalfr, margin,
// stepinfo) and MATLAB's page for pidtune, and the frequency it picks by itself.

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "control/loop.hpp"
#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/registry.hpp"

using namespace paperboat::toolkit;
using namespace paperboat::toolkit::control;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::MessageMatches;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

Values tune(const Values& params) {
  static const Registry registry = [] {
    Registry out = builtins();
    register_control(out);
    return out;
  }();
  const Template* t = registry.find("control/pid_tune");
  REQUIRE(t != nullptr);
  return t->make(params, t->config)->step(Context{}, {});
}

double at(const Values& v, const char* id) { return std::get<double>(v.at(id)); }

const std::string motor_speed = "0.005 0.06 0.1001", motor_position = "0.005 0.06 0.1001 0", three_lags = "1 3 3 1";

}  // namespace

TEST_CASE("PID tuning gives ControlSystemsBase's gains") {
  struct Row {
    Values params;
    double kp, ki, kd;
  };
  const Row rows[] = {
      {{{"den", three_lags}, {"w", 0.5205}}, 1.1365573, 0.45408261, 0},  // MATLAB's page: 1.14 and 0.454
      {{{"num", "0.01"}, {"den", motor_speed}, {"w", 5.66}}, 32.414123, 66.658344, 0},
      {{{"den", "100 101 1"}, {"w", 0.2234}}, 21.535856, 1.7482399, 0},
      {{{"den", "10 1"}, {"delay", 2.0}, {"w", 0.25}}, 2.4757073, 0.26467826, 0},
      {{{"num", "0.01"}, {"den", motor_position}, {"type", "PID"}, {"w", 1.5}}, 18.29195357, 10.45702978, 7.999297423},
      {{{"den", three_lags}, {"type", "PID"}, {"w", 1.0}}, 2.732050808, 1.048188159, 1.780238966},
      {{{"num", "2"}, {"den", "5 1"}, {"type", "PID"}, {"w", 0.6}}, 1.049038106, 0.8292454596, 0.3317717735},
      {{{"num", "-2"}, {"den", "4 5 1"}, {"type", "PID"}, {"w", 1.4}}, -4.741088913, -2.577189314, -2.180468851},
      {{{"den", "10 1"}, {"delay", 2.0}, {"type", "PID"}, {"w", 0.35}}, 3.621173416, 0.7018076259, 4.671115141},
      {{{"num", "0.01"}, {"den", motor_position}, {"type", "PD"}, {"w", 2.0}}, 25.873727, 0, 6.3873048},
  };
  for (const Row& row : rows) {
    const Values out = tune(row.params);
    INFO("crossover " << at(out, "crossover"));
    CHECK_THAT(at(out, "kp"), WithinRel(row.kp, 1e-7));
    CHECK_THAT(at(out, "ki"), WithinRel(row.ki, 1e-7));
    CHECK_THAT(at(out, "kd"), WithinRel(row.kd, 1e-7));
  }
}

TEST_CASE("PID tuning crosses 1 at w with the margin asked for, whatever the type") {
  for (const char* type : {"PI", "PID", "PD"})
    for (const double margin : {45.0, 60.0, 70.0}) {
      // a PI only takes phase away and a PD only adds it: before and past the plant's own margin
      const double w = std::string(type) == "PI" ? 0.5 : std::string(type) == "PD" ? 1.6 : 0.8;
      const Values out = tune({{"den", three_lags}, {"type", type}, {"w", w}, {"phase_margin", margin}});
      INFO(type << " " << margin);
      CHECK_THAT(at(out, "crossover"), WithinRel(w, 1e-9));
      CHECK_THAT(at(out, "phase_margin"), WithinAbs(margin, 1e-7));
      if (std::string(type) == "PID") CHECK_THAT(at(out, "kp") * at(out, "kp"), WithinRel(4 * at(out, "ki") * at(out, "kd"), 1e-12));  // Ti = 4 Td
    }
}

TEST_CASE("PID tuning gives the loop's margins and step numbers") {
  // ControlSystemsBase reads them off a grid of frequencies and times, hence the tolerances
  const Values pi = tune({{"den", three_lags}, {"w", 0.5205}});
  CHECK_THAT(at(pi, "phase_margin"), WithinAbs(60, 1e-6));
  CHECK_THAT(at(pi, "crossover"), WithinRel(0.5205, 1e-9));
  CHECK_THAT(at(pi, "delay_margin"), WithinRel(std::acos(-1.0) / 3 / 0.5205, 1e-6));
  CHECK_THAT(at(pi, "gain_margin"), WithinAbs(12.877, 0.01));
  CHECK_THAT(at(pi, "rise_time"), WithinAbs(2.3477, 0.01));
  CHECK_THAT(at(pi, "overshoot"), WithinAbs(8.2421, 0.001));
  CHECK_THAT(at(pi, "settling_time"), WithinAbs(10.728, 0.03));
  const Values pid = tune({{"num", "0.01"}, {"den", motor_position}, {"type", "PID"}, {"w", 1.5}});
  CHECK_THAT(at(pid, "rise_time"), WithinAbs(0.76133, 0.001));
  CHECK_THAT(at(pid, "overshoot"), WithinAbs(23.656, 0.001));
  CHECK_THAT(at(pid, "settling_time"), WithinAbs(6.6107, 0.01));
  // a PID on one lag: the loop does not fall off at high frequency, so its step response starts with a jump
  const Values lag = tune({{"num", "2"}, {"den", "5 1"}, {"type", "PID"}, {"w", 0.6}});
  CHECK_THAT(at(lag, "rise_time"), WithinAbs(2.5467, 0.005));
  CHECK_THAT(at(lag, "overshoot"), WithinAbs(18.301, 0.001));
  CHECK_THAT(at(lag, "settling_time"), WithinAbs(13.74, 0.02));
  // and with a dead time it jumps again at each: the exact sum of the loop's echoes
  const Values late = tune({{"den", "10 1"}, {"delay", 2.0}, {"type", "PID"}, {"w", 0.35}});
  CHECK_THAT(at(late, "rise_time"), WithinAbs(1.28, 0.02));
  CHECK_THAT(at(late, "overshoot"), WithinAbs(17.3725, 0.002));
  CHECK_THAT(at(late, "settling_time"), WithinAbs(18.64, 0.03));
  // a loop whose phase never gets to −180° has no gain margin
  CHECK(std::isinf(at(tune({{"num", "0.01"}, {"den", motor_speed}}), "gain_margin")));
}

TEST_CASE("PID tuning picks its own frequency, by the plant's phase") {
  // one lag: three times its corner, 0.2 rad/s
  CHECK_THAT(at(tune({{"num", "2"}, {"den", "5 1"}}), "crossover"), WithinRel(0.6, 1e-6));
  // three lags, −100°: each −33.3°
  CHECK_THAT(at(tune({{"den", three_lags}}), "crossover"), WithinRel(std::tan(std::acos(-1.0) * 100 / 540), 1e-6));
  // a PID at −135°, each −45°; on one lag as a PI
  CHECK_THAT(at(tune({{"den", three_lags}, {"type", "PID"}}), "crossover"), WithinRel(1.0, 1e-6));
  CHECK_THAT(at(tune({{"num", "2"}, {"den", "5 1"}, {"type", "PID"}}), "crossover"), WithinRel(0.6, 1e-6));
  // a plant with much dead time, or that starts the wrong way: lower, until the loop has its 6 dB
  for (const char* type : {"PI", "PID"})
    for (const Values& plant : {Values{{"den", "1 1"}, {"delay", 5.0}}, Values{{"num", "-1 1"}, {"den", "1 2 1"}}}) {
      Values params = plant;
      params["type"] = type;
      const Values slow = tune(params);
      CHECK(at(slow, "gain_margin") >= 6.0);
      CHECK(at(slow, "gain_margin") < 7.0);
    }
  // past a light resonance, (s + 1)(s²/100 + 0.006 s + 1), the loop would cross 1 again, with less margin: lower, until it does not
  for (const char* type : {"PI", "PID"}) {
    const Values calm = tune({{"den", "0.01 0.016 1.006 1"}, {"delay", 0.2}, {"type", type}});
    CHECK_THAT(at(calm, "phase_margin"), WithinAbs(60, 1e-6));
    CHECK(at(calm, "gain_margin") >= 6.0);
  }
  // a plant that answers the wrong way round gets negative gains
  const Values back = tune({{"num", "-2"}, {"den", "4 5 1"}});
  CHECK(at(back, "kp") < 0);
  CHECK(at(back, "ki") < 0);
}

TEST_CASE("PID tuning says why it has no gains") {
  const auto says = [](const Values& params, const std::string& text) {
    CHECK_THROWS_MATCHES(tune(params), std::invalid_argument, MessageMatches(ContainsSubstring(text)));
  };
  says({{"den", "1 0"}}, "no frequency of its own");       // an integrator
  says({{"den", "1 0 0"}, {"type", "PID"}}, "no frequency of its own");
  says({{"den", "1 -1"}, {"type", "PID"}}, "no frequency of its own");
  says({{"den", "1 1"}, {"delay", 5.0}, {"w", 3.0}}, "not stable");
  says({{"den", "1 1.02 1.02 1"}, {"delay", 0.2}}, "no frequency was found");  // a resonance no PI with 60° keeps below 1
  says({{"den", "1 1"}, {"phase_margin", 120.0}}, "phase_margin");
  says({{"num", "1 2"}, {"den", "1 1"}, {"type", "PID"}}, "more poles than zeros");
  says({{"num", "0"}}, "num");
}

TEST_CASE("the loop's stability is that of its roots") {
  const auto loop = [](Coefficients num, Coefficients den, double delay = 0) { return Plant{std::move(num), std::move(den), delay}; };
  // k/(s+1)³ is stable up to k = 8
  CHECK(stable(loop({7.9}, {1, 3, 3, 1})));
  CHECK_FALSE(stable(loop({8.1}, {1, 3, 3, 1})));
  // k/(s − 1) needs k > 1
  CHECK(stable(loop({1.1}, {1, -1})));
  CHECK_FALSE(stable(loop({0.9}, {1, -1})));
  // e^(−s)/s is stable up to k = π/2
  CHECK(stable(loop({1.55}, {1, 0}, 1)));
  CHECK_FALSE(stable(loop({1.59}, {1, 0}, 1)));
  // k (s + 1/2)/(s + 1) with a dead time is stable while k < 1: each echo smaller than the last
  CHECK(stable(loop({0.95, 0.475}, {1, 1}, 0.3)));
  CHECK_FALSE(stable(loop({1.05, 0.525}, {1, 1}, 0.3)));
}
