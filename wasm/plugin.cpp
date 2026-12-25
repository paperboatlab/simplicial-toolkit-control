// control.plugin.wasm's entry: the toolkit's blocks. Its analysis, control/linear, is not among them: plugin ABI 1 has
// blocks and steps only, and refuses a toolkit that registers more.
#include <paperboat/toolkit/control.hpp>
#include <paperboat/toolkit/plugin.hpp>

PAPERBOAT_TOOLKIT_PLUGIN(paperboat::toolkit::control::register_blocks)
