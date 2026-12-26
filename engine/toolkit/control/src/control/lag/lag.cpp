// control/lag.

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <utility>

#include "common.hpp"
#include "paperboat/toolkit/control/simulator.hpp"
#include "paperboat/toolkit/solve.hpp"
#include "control/simulator_shared.hpp"

namespace paperboat::toolkit::control {
namespace {

// A first-order lag, tau y' = u - y, integrated with the run's solver. tau 0: a one-step delay.
class Lag : public Block {
 public:
  explicit Lag(double tau) : tau_(tau), solver_(solve::make()) {}
  Values outputs() const override { return {{"y", y_}}; }
  std::optional<LinearModel> linearize(const Values&) const override {
    if (tau_ <= 0) return std::nullopt;  // tau 0 is a one-step delay
    return LinearModel{.inputs = {"u"}, .outputs = {"y"}, .states = 1, .A = {-1 / tau_}, .B = {1 / tau_}, .C = {1}, .D = {0}};
  }
  // y is the run's to integrate, at its minor steps; step() then only gives it.
  std::size_t states() const override { return tau_ > 0 ? 1 : 0; }
  void integrated() override { by_run_ = true; }
  std::vector<double> state() const override { return {y_}; }
  void set_state(const std::vector<double>& x) override { y_ = x[0]; }
  std::vector<double> derivatives(const Context&, const Values& in) const override { return {(get_or(in, "u") - y_) / tau_}; }
  Values step(const Context& ctx, const Values& in) override {
    if (by_run_) return outputs();
    const double u = get_or(in, "u");
    if (tau_ <= 0) {
      y_ = u;
    } else {
      solve::State s = {y_};
      solver_->step(s, ctx.t, ctx.dt, [&](double, const solve::State& x) {
        return solve::State{(u - x[0]) / tau_};
      });
      y_ = s[0];
    }
    return outputs();
  }

 private:
  double tau_;
  double y_ = 0.0;
  bool by_run_ = false;  // the run integrates y (integrated())
  std::unique_ptr<solve::Solver> solver_;
};

}  // namespace

void add_lag(Registry& registry) {
  auto lag = make_template(
      "control", "lag", "Lag", {"u"}, {"y"},
      {{.id = "tau", .default_value = 1.0}},
      [](const Values& p, const Config&) { return std::make_unique<Lag>(get_or(p, "tau")); },
      "Smooths its input with a time constant: a first-order lag.");
  lag.def.gone_params = {"solver"};  // up to 0.3, a solver of its own
  add_without_feedthrough(registry, std::move(lag));
}

}  // namespace paperboat::toolkit::control
