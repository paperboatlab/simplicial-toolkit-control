#pragma once

// Shared by several control blocks.

#include "control/compact.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <utility>

#include "common.hpp"
#include "paperboat/toolkit/control/simulator.hpp"
#include "paperboat/toolkit/solve.hpp"

namespace paperboat::toolkit::control {

// A dynamic block: no direct feedthrough; a vector gets one state per element.
inline void add_without_feedthrough(Registry& registry, Template t) {
  t.def.feedthrough = false;
  t.def.elementwise = true;
  apply_compact_view(t);
  registry.add(std::move(t));
}

}  // namespace paperboat::toolkit::control
