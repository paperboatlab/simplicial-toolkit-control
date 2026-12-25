// The control package: each block is a folder, control/<block>/<block>.cpp, defining
// add_<block>. This registers them.

#include "paperboat/toolkit/control.hpp"

namespace paperboat::toolkit::control {

void add_lag(Registry&);
void add_mpc(Registry&);
void add_lp_step(Registry&);
void add_nmpc(Registry&);
void add_rhs(Registry&);
void add_bode(Registry&);
void add_controllability(Registry&);
void add_observability(Registry&);
void add_second_order(Registry&);
void add_lead_lag(Registry&);
void add_washout(Registry&);
void add_notch(Registry&);
void add_filter(Registry&);
void add_biquad(Registry&);
void add_moving_average(Registry&);
void add_median(Registry&);
void add_ema(Registry&);
void add_rate_limiter(Registry&);
void add_backlash(Registry&);
void add_quantizer(Registry&);
void add_friction(Registry&);
void add_foh(Registry&);
void add_discrete_derivative(Registry&);
void add_tapped_delay(Registry&);
void add_c2d(Registry&);
void add_lqr(Registry&);
void add_place(Registry&);
void add_gain_schedule(Registry&);
void add_kalman_gain(Registry&);
void add_state_feedback(Registry&);
void add_observer(Registry&);
void add_kalman(Registry&);
void add_linear(Registry&);

void register_blocks(Registry& registry) {
  add_lag(registry);
  registry.default_flows("control", {"signal", "step"});
  add_rhs(registry);
  add_bode(registry);
  add_controllability(registry);
  add_observability(registry);
  add_second_order(registry);
  add_lead_lag(registry);
  add_washout(registry);
  add_notch(registry);
  add_filter(registry);
  add_biquad(registry);
  add_moving_average(registry);
  add_median(registry);
  add_ema(registry);
  add_rate_limiter(registry);
  add_backlash(registry);
  add_quantizer(registry);
  add_friction(registry);
  add_foh(registry);
  add_discrete_derivative(registry);
  add_tapped_delay(registry);
  add_c2d(registry);
  add_lqr(registry);
  add_place(registry);
  add_gain_schedule(registry);
  add_kalman_gain(registry);
  add_state_feedback(registry);
  add_observer(registry);
  add_kalman(registry);
  add_mpc(registry);
  add_lp_step(registry);
  add_nmpc(registry);
}

void register_control(Registry& registry) {
  register_blocks(registry);
  add_linear(registry);  // the analysis (paperboat#370), not a block
}

}  // namespace paperboat::toolkit::control
