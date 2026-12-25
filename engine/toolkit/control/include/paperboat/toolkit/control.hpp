#pragma once

// The control package: model predictive control blocks that solve a QP, LP or NLP every clock
// step. It links paperboat::toolkit_optimization; the optimization toolkit owns the solver and
// workspace API, this package owns the control loop.
//
//   tk::Registry r = tk::builtins();
//   tk::optimization::register_optimization(r);
//   tk::control::register_control(r);

#include "paperboat/toolkit/registry.hpp"

namespace paperboat::toolkit::control {

void register_control(Registry& registry);
void register_blocks(Registry& registry);  // the blocks without the analysis: what its WebAssembly plugin has

}  // namespace paperboat::toolkit::control
