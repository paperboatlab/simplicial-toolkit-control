// The toolkit's WebAssembly plugin (wasm/build.sh, CONTROL_PLUGIN names it) against the toolkit compiled in: every block
// gives the same answers, step by step. Without CONTROL_PLUGIN the cases still run every block, compiled in.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/wasm_plugin.hpp"

namespace tk = paperboat::toolkit;
namespace fs = std::filesystem;

namespace {

// Settings that make a block do its work, and how many numbers a vector input carries (1 unless said).
struct Case {
  tk::Values numbers = {};
  tk::Config text = {};
  std::map<std::string, std::size_t> sizes = {};
};

const std::string kA = "0 1; -2 -0.4", kB = "0; 1", kC = "1 0", kQ = "1 0; 0 0.5";

fs::path problem(const std::string& name, const std::string& json) {
  const fs::path file = fs::temp_directory_path() / ("control_plugin_" + name + ".json");
  std::ofstream(file) << json;
  return file;
}

// Every block of the toolkit has a case; a new one without it fails the test.
std::map<std::string, Case> cases() {
  const std::string mpc = problem("mpc", R"({"A": [[1, 0.1], [0, 1]], "B": [[0], [0.1]], "Q": [[1, 0], [0, 0.1]],
                                             "R": [[0.1]], "N": 8, "u_min": [-1], "u_max": [1]})").string();
  const std::string lp = problem("lp", R"({"c": [-3, -2], "A": [[1, 1], [1, 0], [0, 1]], "l": [null, 0, 0],
                                           "u": [5, 3, null]})").string();
  const std::string nlp = problem("nlp", R"({"variables": [{"name": "u", "initial": 0, "lower": -2, "upper": 2}],
                                             "objective": "(u - 1)^2 + 0.1 * u^4", "constraints": []})").string();
  return {
      {"lag", {{{"tau", 0.3}}}},
      {"second_order", {}},
      {"lead_lag", {}},
      {"washout", {}},
      {"notch", {{{"freq", 5}}}},
      {"filter", {{{"order", 4}}}},
      {"biquad", {}},
      {"moving_average", {}},
      {"median", {}},
      {"ema", {}},
      {"rate_limiter", {}},
      {"backlash", {}},
      {"quantizer", {}},
      {"friction", {}},
      {"foh", {}},
      {"discrete_derivative", {}},
      {"tapped_delay", {}},
      {"rhs", {{}, {{"f", "x2; -2*x1 - 0.4*x2 + u1"}, {"x0", "1; 0"}}}},
      {"bode", {{}, {{"num", "1"}, {"den", "1 0.4 2"}}, {{"w", 3}}}},
      {"c2d", {{{"dt", 0.1}}, {{"A", kA}, {"B", kB}}}},
      {"lqr", {{}, {{"A", kA}, {"B", kB}, {"Q", kQ}, {"R", "0.1"}}}},
      {"place", {{}, {{"A", kA}, {"B", kB}, {"poles", "-2 -3"}}}},
      {"pid_tune", {{{"delay", 0.1}}, {{"num", "1"}, {"den", "1 3 3 1"}, {"type", "PID"}}}},
      {"kalman_gain", {{}, {{"A", kA}, {"C", kC}, {"Q", kQ}, {"R", "0.1"}}}},
      {"controllability", {{}, {{"A", kA}, {"B", kB}}}},
      {"observability", {{}, {{"A", kA}, {"C", kC}}}},
      {"state_feedback", {{}, {{"K", "2 3"}}, {{"x", 2}}}},
      {"observer", {{}, {{"A", kA}, {"B", kB}, {"C", kC}, {"L", "2; 1"}}}},
      {"kalman", {{}, {{"A", "1 0.1; 0 1"}, {"B", "0; 0.1"}, {"C", kC}, {"Q", "0.01 0; 0 0.01"}, {"R", "0.1"}}}},
      {"mpc", {{}, {{"file", mpc}}, {{"y", 2}, {"ref", 2}, {"x0", 2}}}},
      {"lp_step", {{}, {{"file", lp}}}},
      {"nmpc", {{}, {{"file", nlp}}}},
  };
}

// The toolkit as `compiled` in, or as its plugin (which reads the temp folder, as a station gives it its files).
const tk::Registry& registry(bool compiled) {
  static const tk::Registry in = [] {
    tk::Registry r = tk::builtins();
    tk::control::register_control(r);
    return r;
  }();
  static const tk::Registry plugin = [] {
    tk::Registry r = tk::builtins();
    if (const char* wasm = std::getenv("CONTROL_PLUGIN"); wasm && *wasm) {
      REQUIRE(tk::wasm_plugins_available());
      REQUIRE_FALSE(tk::load_wasm_plugin(r, wasm, {.read = {fs::temp_directory_path()}}).empty());
    }
    return r;
  }();
  return compiled ? in : plugin;
}

// A wave with a jump at 0.5 s, so the limits, the filters and the solvers all have something to do.
double wave(double t, std::size_t i) { return (t < 0.5 ? 0.4 : -0.7) + 1.5 * t * (1.0 - t) + 0.25 * static_cast<double>(i); }

std::unique_ptr<tk::Block> made(const tk::Template& t, const Case& c) {
  tk::Values numbers = c.numbers;
  tk::Config text = c.text;
  for (const auto& p : t.def.params) {  // a block gets all its settings, those not said at their default
    if (p.is_number()) numbers.try_emplace(p.id, p.default_value);
    else text.try_emplace(p.id, p.default_text);
  }
  return t.make(numbers, text);
}

// One step of `block`, each of its inputs at u(which of its numbers).
template <typename U>
tk::Values stepped(tk::Block& block, const tk::Template& t, const Case& c, double at, const U& u) {
  tk::Values in;
  for (const auto& p : t.def.inputs) {
    if (p.type == "text") continue;  // state_feedback's K: from its setting
    if (p.type == "signal") {
      in[p.id] = u(0);
      continue;
    }
    tk::Vector v(c.sizes.contains(p.id) ? c.sizes.at(p.id) : 1);
    for (std::size_t i = 0; i < v.size(); ++i) v[i] = u(i) + (t.def.type == "bode" ? 2.0 : 0.0);
    in[p.id] = std::move(v);
  }
  tk::Values out = block.step(tk::Context{.t = at, .dt = 0.01}, in);
  out.erase("solve_time");  // the only answer that is a clock's
  return out;
}

std::vector<tk::Values> answers(const tk::Template& t, const Case& c) {
  const auto block = made(t, c);
  std::vector<tk::Values> out;
  for (int k = 0; k < 100; ++k) out.push_back(stepped(*block, t, c, 0.01 * k, [&](std::size_t i) { return wave(0.01 * k, i); }));
  return out;
}

// 1e-9, relative above 1: the C library's exp, sin and pow round a few inputs differently (glibc, wasi-libc).
bool close(double a, double b) {
  return a == b || (std::isnan(a) && std::isnan(b)) || std::abs(a - b) <= 1e-9 * std::max({1.0, std::abs(a), std::abs(b)});
}

bool same(const tk::Values& a, const tk::Values& b) {
  if (a.size() != b.size()) return false;
  for (const auto& [id, x] : a) {
    const auto it = b.find(id);
    if (it == b.end() || it->second.index() != x.index()) return false;
    if (const double* d = std::get_if<double>(&x)) {
      if (!close(*d, std::get<double>(it->second))) return false;
    } else if (const tk::Vector* v = std::get_if<tk::Vector>(&x)) {
      const auto& w = std::get<tk::Vector>(it->second);
      if (!std::ranges::equal(*v, w, close)) return false;
    } else if (it->second != x) {
      return false;
    }
  }
  return true;
}

}  // namespace

TEST_CASE("every block runs, and its WebAssembly plugin gives the same answers") {
  const auto all = cases();
  const char* wasm = std::getenv("CONTROL_PLUGIN");
  const bool plugin = wasm && *wasm;
  std::size_t blocks = 0;
  for (const tk::Template* t : registry(true).package("control")) {
    const std::string& name = t->name;
    ++blocks;
    INFO(name);
    REQUIRE(all.contains(t->def.type));  // a new block needs a case
    const auto want = answers(*t, all.at(t->def.type));
    CHECK(std::ranges::any_of(want, [](const tk::Values& v) { return !v.empty(); }));
    if (!plugin) continue;
    const tk::Template* other = registry(false).find(name);
    REQUIRE(other != nullptr);
    const auto got = answers(*other, all.at(t->def.type));
    REQUIRE(got.size() == want.size());
    for (std::size_t k = 0; k < want.size(); ++k) {
      INFO("step " << k);
      REQUIRE(same(want[k], got[k]));
    }
  }
  CHECK(blocks == all.size());
}

// Such a block holds its output for a whole step if it doesn't say so: a delay nobody sees in a loop with a continuous plant.
TEST_CASE("a block whose output is only algebra of its inputs says so, and runs at the solver's steps") {
  const auto all = cases();
  std::vector<std::string> algebra;
  for (const tk::Template* t : registry(true).package("control")) {
    if (!t->def.feedthrough) continue;  // it answers from its state, or a step late by design (the optimizers)
    INFO(t->name);
    const Case& c = all.at(t->def.type);
    const auto a = made(*t, c), b = made(*t, c);
    for (int k = 0; k < 60; ++k) {  // two different pasts
      stepped(*a, *t, c, 0.01 * k, [&](std::size_t i) { return -3 + wave(0.01 * k, i); });
      stepped(*b, *t, c, 0.01 * k, [&](std::size_t i) { return 4 - 2 * wave(0.01 * k, i); });
    }
    bool same_now = true;  // and the same present
    for (int k = 60; k < 65; ++k) {
      const auto u = [&](std::size_t i) { return wave(0.01 * k, i); };
      same_now = same(stepped(*a, *t, c, 0.01 * k, u), stepped(*b, *t, c, 0.01 * k, u)) && same_now;
    }
    CHECK(a->stateless() == same_now);
    if (same_now) algebra.push_back(t->def.type);
    if (const tk::Template* other = registry(false).find(t->name); std::getenv("CONTROL_PLUGIN") && other)
      CHECK(made(*other, c)->stateless() == same_now);
  }
  for (const char* type : {"friction", "quantizer", "state_feedback"}) CHECK(std::ranges::find(algebra, type) != algebra.end());
}
