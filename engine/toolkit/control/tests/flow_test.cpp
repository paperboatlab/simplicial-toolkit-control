// Whole flows: Lag, ODE RHS and Observer in a closed loop give what the same loop gives with Transfer function or State
// space in their place, at the usual step. They are integrated by the run's solver, not once a step with their input held.
// A flow saved with the solver setting a block had of its own, or with realize (both up to 0.3), opens without it. The
// filters are integrated at sample_time 0, and above it work in samples.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "paperboat/core/page.hpp"
#include "paperboat/core/run.hpp"
#include "paperboat/toolkit/control.hpp"
#include "paperboat/toolkit/descriptor.hpp"
#include "paperboat/toolkit/registry.hpp"
#include "paperboat/toolkit/variables.hpp"

namespace core = paperboat::core;
namespace tk = paperboat::toolkit;
using core::json;

namespace {

const tk::Catalog& catalog() {
  static const tk::Registry registry = [] {
    tk::Registry r = tk::builtins();
    tk::control::register_control(r);
    return r;
  }();
  static const tk::Catalog c = [] {
    std::string packages;
    for (const auto& name : registry.packages()) packages += (packages.empty() ? "\"" : ", \"") + name + "\"";
    return tk::load_descriptor("domain = \"rig\"\nimport = [" + packages + "]\n", registry);
  }();
  return c;
}

struct Node {
  std::string id, type;
  json params = json::object();
};
using Wires = std::vector<std::pair<std::string, std::string>>;  // {"err.y", "pid.e"}

struct Flow {
  std::vector<Node> nodes;
  Wires wires;
};

Flow operator+(Flow a, const Flow& b) {
  a.nodes.insert(a.nodes.end(), b.nodes.begin(), b.nodes.end());
  a.wires.insert(a.wires.end(), b.wires.begin(), b.wires.end());
  return a;
}

// What the scope `y` shows at each step of 0.01 s, for 4 s, with a run's settings as they are in a new flow.
std::vector<double> response(const Flow& flow) {
  json nodes = {{{"id", "y"}, {"type", "scope"}, {"params", {{"inputs", 1}}}}}, edges = json::array();
  for (const auto& n : flow.nodes) nodes.push_back({{"id", n.id}, {"type", n.type}, {"params", n.params}});
  const auto port = [](const std::string& s) { return json{s.substr(0, s.find('.')), s.substr(s.find('.') + 1)}; };
  for (const auto& [from, to] : flow.wires) edges.push_back({{"from", port(from)}, {"to", port(to)}});
  const core::Station station{.engine = "test", .catalog = &catalog(), .run = {.dt = 0.01, .duration = 4, .emit_every = 1, .real_time = false}};
  std::vector<double> out;
  std::string errors;
  const auto emit = [&](const json& m) {
    if (m.at("type") == "signal" && m.at("node") == "y") out.push_back(m.at("v").get<double>());
    if (m.at("type") == "log" && m.value("level", "") == "error") errors += m.value("text", "") + "\n";
  };
  const auto status = core::run("r", {{"nodes", nodes}, {"edges", edges}}, json{{"objects", json::array()}}, station, emit, nullptr, {});
  INFO(errors);
  REQUIRE(status == "done");
  return out;
}

double difference(const Flow& a, const Flow& b) {
  const auto x = response(a), y = response(b);
  REQUIRE(x.size() == y.size());
  REQUIRE(x.size() > 300);
  double most = 0;
  for (std::size_t i = 0; i < x.size(); ++i) most = std::max(most, std::abs(x[i] - y[i]));
  return most;
}

const Flow set_point = {{{"ref", "step", {{"at", 0.5}, {"value", 1}}}, {"err", "sum", {{"signs", "+-"}}}}, {{"ref.y", "err.a"}}};
constexpr double kClose = 1e-9;  // of a set point of 1: with their input held they were 0.02 to 0.12 off

}  // namespace

TEST_CASE("a Lag under a PI is a Transfer function there") {
  const Flow loop = set_point + Flow{{{"pi", "pid", {{"kp", 4}, {"ki", 40}, {"kd", 0}, {"n", 0}}}},
                                     {{"err.y", "pi.e"}, {"pi.u", "plant.u"}, {"plant.y", "err.b"}, {"plant.y", "y.a"}}};
  CHECK(difference(loop + Flow{{{"plant", "lag", {{"tau", 0.1}}}}, {}},
                   loop + Flow{{{"plant", "transfer_fn", {{"num", "1"}, {"den", "0.1 1"}}}}, {}}) < kClose);
}

TEST_CASE("a mass written as an ODE RHS under a PID is a Transfer function there") {
  const Flow loop = set_point + Flow{{{"pid", "pid", {{"kp", 25}, {"ki", 15}, {"kd", 8}, {"n", 50}}}}, {{"err.y", "pid.e"}}};
  const Flow ode = {{{"in", "mux", {{"names", "a"}}}, {"plant", "rhs", {{"f", "x2; u1 - 0.4*x2"}, {"x0", "0 0"}}}, {"out", "demux", {{"names", "x v"}}}},
                    {{"pid.u", "in.a"}, {"in.y", "plant.u"}, {"plant.x", "out.u"}, {"out.x", "err.b"}, {"out.x", "y.a"}}};
  const Flow tf = {{{"plant", "transfer_fn", {{"num", "1"}, {"den", "1 0.4 0"}}}}, {{"pid.u", "plant.u"}, {"plant.y", "err.b"}, {"plant.y", "y.a"}}};
  CHECK(difference(loop + ode, loop + tf) < kClose);
}

TEST_CASE("an Observer whose estimate closes the loop is a State space block there") {
  // The mass again, only its position measured; the estimate goes back through the gains 16 and 5.6.
  const Flow loop = {{{"ref", "step", {{"at", 0.5}, {"value", 1}}}, {"r", "gain", {{"k", 16}}}, {"force", "sum", {{"signs", "+--"}}}, {"u", "mux", {{"names", "a"}}},
                      {"plant", "state_space", {{"A", "0 1; 0 -0.4"}, {"B", "0; 1"}, {"C", "1 0"}, {"D", "0"}, {"x0", "0 0"}}}, {"x", "demux", {{"names", "x"}}},
                      {"estimate", "demux", {{"names", "x v"}}}, {"k1", "gain", {{"k", 16}}}, {"k2", "gain", {{"k", 5.6}}}},
                     {{"ref.y", "r.u"}, {"r.y", "force.a"}, {"force.y", "u.a"}, {"u.y", "plant.u"}, {"plant.y", "x.u"}, {"x.x", "y.a"},
                      {"estimate.x", "k1.u"}, {"estimate.v", "k2.u"}, {"k1.y", "force.b"}, {"k2.y", "force.c"}}};
  const Flow observer = {{{"measured", "mux", {{"names", "a"}}}, {"o", "observer", {{"A", "0 1; 0 -0.4"}, {"B", "0; 1"}, {"C", "1 0"}, {"L", "19.6; 92.16"}}}},
                         {{"x.x", "measured.a"}, {"u.y", "o.u"}, {"measured.y", "o.y"}, {"o.x_hat", "estimate.u"}}};
  // x̂' = (A − L C) x̂ + [B L] [u; y]
  const Flow same = {{{"both", "mux", {{"names", "a b"}}}, {"o", "state_space", {{"A", "-19.6 1; -92.16 -0.4"}, {"B", "0 19.6; 1 92.16"}, {"C", "1 0; 0 1"}, {"D", "0 0; 0 0"}, {"x0", "0 0"}}}},
                     {{"force.y", "both.a"}, {"x.x", "both.b"}, {"both.y", "o.u"}, {"o.y", "estimate.u"}}};
  CHECK(difference(loop + observer, loop + same) < kClose);
}

TEST_CASE("a filter is integrated at sample_time 0 and exact; at 0.01 it works in samples, as it did with tustin") {
  // What each does to a 1 from rest.
  const auto second = [](double w, double z, double t) {
    const double r = std::sqrt(1 - z * z);
    return 1 - std::exp(-z * w * t) * (std::cos(w * r * t) + z / r * std::sin(w * r * t));
  };
  struct Filtered {
    std::string type;
    json params;
    std::function<double(double)> exact;
    std::array<double, 4> sampled;  // at steps 1, 5, 10 and 25, as 0.3 gave them with realize = tustin
  };
  constexpr double pi = std::numbers::pi;
  const std::vector<Filtered> six = {
      {"filter", {{"cutoff", 5}}, [&](double t) { return second(10 * pi, std::sqrt(0.5), t); }, {0.091600593361281138, 0.62361005951966608, 1.0003459208543719, 0.99879314825109866}},
      {"biquad", {{"freq", 5}}, [&](double t) { return second(10 * pi, 1 / (2 * 0.7071), t); }, {0.091600381917324128, 0.62360713451623861, 1.0003415812249796, 0.99879350365541975}},
      {"lead_lag", {{"zero", 2}, {"pole", 20}}, [](double t) { return 1 + 9 * std::exp(-20 * t); }, {7.6942148760330582, 3.9998458986170959, 2.0998869952216435, 1.0542120002063555}},
      {"notch", {{"freq", 5}},
       [&](double t) {
         const double r = std::sqrt(0.75);
         return 1 + 2 * (0.005 - 0.5) / r * std::exp(-0.5 * 10 * pi * t) * std::sin(10 * pi * r * t);
       },
       {0.64921988714710166, 0.51899305596390155, 0.94048652193557281, 0.98620289953377738}},
      {"second_order", {{"wn", 20}, {"zeta", 0.3}}, [&](double t) { return second(20, 0.3, t); }, {0.045331469997379678, 0.44391444457573759, 1.0673043750856879, 1.0376771623049017}},
      {"washout", {{"tau", 0.5}}, [](double t) { return std::exp(-t / 0.5); }, {0.97049308891285169, 0.89587564528245534, 0.81061910352835809, 0.60051539638215889}}};
  for (const auto& f : six) {
    INFO(f.type);
    const auto at = [&](double sample_time) {
      json params = f.params;
      params["sample_time"] = sample_time;
      return response({{{"in", "constant", {{"value", 1}}}, {"f", f.type, params}}, {{"in.y", "f.u"}, {"f.y", "y.a"}}});
    };
    const auto continuous = at(0);
    double worst = 0;
    for (std::size_t i = 0; i < continuous.size(); ++i) worst = std::max(worst, std::abs(continuous[i] - f.exact(0.01 * static_cast<double>(i))));
    CHECK(worst < 1e-4);
    const auto sampled = at(0.01);
    const std::size_t steps[] = {1, 5, 10, 25};
    for (std::size_t k = 0; k < 4; ++k) CHECK(std::abs(sampled.at(steps[k]) - f.sampled[k]) < 1e-12);
  }
}

TEST_CASE("a saved realize is read without, and with solver its sample_time too, which was not in use") {
  const std::vector<std::string> types = {"filter", "biquad", "lead_lag", "notch", "second_order", "washout"};
  const auto read = [&](const json& params) {
    json nodes = json::array();
    for (const auto& type : types) nodes.push_back({{"id", type}, {"type", type}, {"params", params}});
    return core::flow_start(catalog(), {{"paperboat", 1}, {"station", {{"name", "rig"}}}, {"flow", {{"nodes", nodes}, {"edges", json::array()}}}});
  };
  struct Saved {
    json saved, kept;
    std::string named;  // the setting each block is told it had, "" for none
  };
  const std::vector<Saved> cases = {
      {{{"realize", "solver"}, {"sample_time", 0.5}, {"start", "steady"}}, {{"start", "steady"}}, ""},
      // it works in samples, as it did
      {{{"realize", "tustin"}, {"sample_time", 0.5}}, {{"sample_time", 0.5}}, ""},
      {{{"sample_time", 0.5}}, {{"sample_time", 0.5}}, ""},
      // it took a sample every step, and is integrated now
      {{{"realize", "tustin"}}, json::object(), "realize = tustin"},
      // a variable may have said either
      {{{"realize", {{"var", "method"}}}, {"sample_time", 0.5}}, {{"sample_time", 0.5}}, "realize = the variable method"}};
  for (const auto& c : cases) {
    INFO(c.saved.dump());
    const auto start = read(c.saved);
    for (const auto& node : start.graph.at("nodes")) CHECK(node.at("params") == c.kept);
    std::vector<std::string> said;
    if (!c.named.empty())
      for (const auto& type : types) said.push_back(type + "." + c.named + ": the block has it no more");
    CHECK(start.misfits == said);
  }
}

TEST_CASE("at Discrete a filter is refused, and told it may take samples instead: with a sample_time it runs") {
  const auto run = [](const json& params) {
    const core::Station station{.engine = "test", .catalog = &catalog(), .run = {.dt = 0.01, .duration = 0.1, .real_time = false, .solver = "discrete"}};
    std::string errors;
    const json nodes = {{{"id", "f"}, {"type", "filter"}, {"params", params}}};
    const auto status = core::run("r", {{"nodes", nodes}, {"edges", json::array()}}, json{{"objects", json::array()}}, station,
                                  [&](const json& m) {
                                    if (m.at("type") == "log" && m.value("level", "") == "error") errors += m.value("text", "");
                                  },
                                  nullptr, {});
    return std::pair{status, errors};
  };
  const auto [status, errors] = run(json::object());
  CHECK(status == "failed");
  CHECK(errors.ends_with("in the run settings, or give it a sample_time"));
  CHECK(run({{"sample_time", 0.01}}).first == "done");
}

TEST_CASE("what was saved with a block's own solver is read without it, and said unless it was auto") {
  const std::vector<std::string> had = {"lag",   "observer", "rhs",     "second_order", "filter",
                                        "biquad", "lead_lag", "notch",   "washout"};
  for (const auto& entry : catalog().entries) {
    if (!entry.from->name.starts_with("control/")) continue;
    INFO(entry.def.type);
    CHECK(std::ranges::none_of(entry.def.params, [](const auto& p) { return p.id == "solver"; }));
    const bool listed = std::ranges::find(had, entry.def.type) != had.end();
    const bool realized = listed && entry.def.type != "lag" && entry.def.type != "observer" && entry.def.type != "rhs";
    CHECK(entry.def.gone_params == (realized ? std::vector<std::string>{"solver", "realize"}
                                   : listed ? std::vector<std::string>{"solver"}
                                            : std::vector<std::string>{}));
  }
  const auto saved = [&](const json& solver) {
    json nodes = json::array();
    for (const auto& type : had) nodes.push_back({{"id", type}, {"type", type}, {"params", {{"solver", solver}}}});
    return core::flow_start(catalog(), {{"paperboat", 1},
                                        {"station", {{"name", "rig"}}},
                                        {"flow", {{"nodes", nodes}, {"edges", json::array()}}}});
  };
  for (const auto* solver : {"auto", "cvode", "nope"}) {
    INFO(solver);
    const auto start = saved(solver);
    for (const auto& node : start.graph.at("nodes")) CHECK_FALSE(node.at("params").contains("solver"));
    std::vector<std::string> said;
    if (std::string(solver) != "auto")
      for (const auto& type : had)
        said.push_back(type + ".solver = " + solver + ": the block has it no more");
    CHECK(start.misfits == said);
  }
  // and it runs on the run's solver
  const Flow loop = set_point + Flow{{{"pi", "pid", {{"kp", 4}, {"ki", 40}, {"kd", 0}, {"n", 0}}}},
                                     {{"err.y", "pi.e"}, {"pi.u", "plant.u"}, {"plant.y", "err.b"}, {"plant.y", "y.a"}}};
  CHECK(difference(loop + Flow{{{"plant", "lag", {{"tau", 0.1}, {"solver", "cvode"}}}}, {}},
                   loop + Flow{{{"plant", "lag", {{"tau", 0.1}}}}, {}}) == 0.0);
}

// The design blocks' matrices were text settings. A flow saved then has the same text in them, or binds a text
// variable, which is read as a matrix variable: the block is given the same, so it gives the same, bit for bit.
TEST_CASE("each design block gives the same numbers from a flow saved with the text form and from one saved now") {
  struct Design {
    std::string type;
    std::vector<std::pair<std::string, std::string>> matrices;  // its matrix settings, as they are saved
    json others = json::object();
    tk::Values inputs = {};
  };
  const std::string A = "0 1; -2.1 -0.3", B = "0; 1.7", C = "1 0.1";
  const std::string F = "[[1, 0.1], [0, 1]]";  // rows in brackets, as a flow may have them
  const tk::Values measured = {{"u", tk::Vector{1}}, {"y", tk::Vector{0.3}}};
  const std::vector<Design> blocks = {
      {"c2d", {{"A", A}, {"B", B}}},
      {"controllability", {{"A", A}, {"B", B}}},
      {"observability", {{"A", A}, {"C", C}}},
      {"lqr", {{"A", A}, {"B", B}, {"Q", "2 0; 0 0.1"}, {"R", "0.3"}}},
      {"kalman_gain", {{"A", A}, {"C", C}, {"Q", "0.01 0; 0 0.02"}, {"R", "0.5"}}},
      {"place", {{"A", A}, {"B", B}}, {{"poles", "-1.1 -2.3"}}},
      {"observer", {{"A", F}, {"B", B}, {"C", C}, {"L", "0.31; 0.27"}}, {{"domain", "z"}}, measured},
      {"kalman",
       {{"A", F}, {"B", "0.005; 0.1"}, {"C", C}, {"Q", "0.001 0; 0 0.01"}, {"R", "0.04"}, {"x0", "0.5; -0.25"}},
       {},
       measured},
      {"state_feedback", {{"K", "3.3 1.9"}, {"N", "2.1"}}, {}, {{"x", tk::Vector{0.1, -0.7}}, {"r", tk::Vector{1}}}},
  };
  for (const auto& d : blocks) {
    INFO(d.type);
    const auto& defs = catalog().find(d.type)->def.params;
    CHECK(std::ranges::count(defs, "matrix", &tk::ParamDef::type) == static_cast<std::ptrdiff_t>(d.matrices.size()));
    json bound = d.others, literal = d.others, text = json::array(), matrix = json::array();
    for (const auto& [id, value] : d.matrices) {
      INFO(id);
      const auto def = std::ranges::find(defs, id, &tk::ParamDef::id);
      REQUIRE(def != defs.end());
      CHECK(def->type == "matrix");
      literal[id] = value;
      bound[id] = {{"var", "m_" + id}};
      text.push_back({{"name", "m_" + id}, {"type", "text"}, {"value", value}});
      matrix.push_back({{"name", "m_" + id}, {"type", "matrix"}, {"value", value}});
    }
    // What the block gives at its second step, made with what a saved flow gives it.
    const auto gives = [&](const json& params, const json& variables) {
      const json nodes = {{{"id", "b"}, {"type", d.type}, {"params", params}}};
      const auto start = core::flow_start(catalog(), {{"paperboat", 1},
                                                      {"station", {{"name", "rig"}}},
                                                      {"variables", variables},
                                                      {"flow", {{"nodes", nodes}, {"edges", json::array()}}}});
      for (const auto& v : start.variables) CHECK(v.at("type") == "matrix");
      const json graph = tk::resolve_graph(start.graph, catalog(), tk::Variables(start.variables));
      tk::Values numbers;
      tk::Config texts;
      for (const auto& [id, value] : graph.at("nodes").at(0).at("params").items()) {
        if (value.is_string()) texts[id] = value.get<std::string>();
        else numbers[id] = value.get<double>();
      }
      const auto block = catalog().find(d.type)->make(numbers, texts);
      block->step(tk::Context{.t = 0, .dt = 0.01}, d.inputs);
      return block->step(tk::Context{.t = 0.01, .dt = 0.01}, d.inputs);
    };
    const tk::Values saved_now = gives(bound, matrix);
    CHECK_FALSE(saved_now.empty());
    CHECK(gives(bound, text) == saved_now);
    CHECK(gives(literal, json::array()) == saved_now);
  }
}

TEST_CASE("a matrix setting with a text that is no matrix names the block and the setting") {
  const json nodes = {{{"id", "gain-1"}, {"type", "lqr"}, {"params", {{"A", "0 1; x"}}}}};
  const core::Station station{.engine = "test", .catalog = &catalog(), .run = {.dt = 0.01, .duration = 0.02, .real_time = false}};
  json said;
  const auto emit = [&](const json& m) {
    if (m.at("type") == "log" && m.value("level", "") == "error") said = m;
  };
  CHECK(core::run("r", {{"nodes", nodes}, {"edges", json::array()}}, json{{"objects", json::array()}}, station, emit, nullptr, {}) != "done");
  INFO(said.dump());
  CHECK(said.value("node", "") == "gain-1");
  CHECK(said.value("text", "").find("A: ") != std::string::npos);
}
