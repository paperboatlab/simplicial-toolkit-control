// control/gain_schedule: the gains of a PID read from a table along a measured value v, by
// straight lines between its rows and held at its ends.

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>

#include "common.hpp"
#include "control/compact.hpp"
#include "control/matrix.hpp"

namespace paperboat::toolkit::control {
namespace {

class GainSchedule : public Block {
 public:
  explicit GainSchedule(Matrix table) : table_(std::move(table)) {
    if (table_.rows == 0 || table_.cols < 2 || table_.cols > 4)
      matrix_error("table", "expected rows of v kp ki kd (kd, or ki and kd, may be left out), got " + shape_text(table_));
    for (std::size_t i = 1; i < table_.rows; ++i)
      if (table_(i, 0) <= table_(i - 1, 0)) throw std::invalid_argument("table: v must grow from row to row");
  }
  Values step(const Context&, const Values& in) override {
    const double v = get_or(in, "v");
    std::size_t i = 0;  // the row before v
    while (i + 2 < table_.rows && v >= table_(i + 1, 0)) ++i;
    const std::size_t j = std::min(i + 1, table_.rows - 1);
    const double part = i == j ? 0.0 : std::clamp((v - table_(i, 0)) / (table_(j, 0) - table_(i, 0)), 0.0, 1.0);
    const auto gain = [&](std::size_t c) { return c < table_.cols ? table_(i, c) + part * (table_(j, c) - table_(i, c)) : 0.0; };
    return {{"kp", gain(1)}, {"ki", gain(2)}, {"kd", gain(3)}};
  }
  bool stateless() const override { return true; }

 private:
  Matrix table_;
};

}  // namespace

void add_gain_schedule(Registry& registry) {
  auto t = make_template(
      "control", "gain_schedule", "Gain schedule", {"v"}, {"kp", "ki", "kd"},
      {{.id = "table", .type = "text", .default_text = "0 1 0 0; 1 2 0 0"}},
      [](const Values& p, const Config& c) { return std::make_unique<GainSchedule>(parse_matrix(param_text(p, c, "table", "0 1 0 0; 1 2 0 0"), "table")); },
      "The gains of a PID for a plant that changes with a measured value v, such as a speed or a level (gain scheduling, lookup "
      "table): one row of table per value, v kp ki kd, and straight lines between the rows; before the first and after the last "
      "row its gains stay. Wire kp, ki and kd into a PID with external_gains on.");
  apply_compact_view(t);
  registry.add(std::move(t));
}

}  // namespace paperboat::toolkit::control
