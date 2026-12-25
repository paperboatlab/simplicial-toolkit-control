> [!NOTE]
> Versions before 1.0.0 are pre-release software and may change.

# simplicial-toolkit-control

The optional control toolkit for [Paperboat](https://github.com/paperboatlab/paperboat): filters,
nonlinear and discrete blocks, LQR, observers and Kalman filters, and per-step MPC on the
optimization toolkit. PID, Integrator, transfer functions, state space and the discrete blocks are
Simplicial's own.

**Docs:** <https://paperboatlab.org/toolkits/control/>, also in the Help window (F1) of
Paperboat. Their sources live with the code: `engine/toolkit/control/docs/` for the toolkit's
pages, and a block's notes in its folder (`src/control/<block>/doc.rst`):
a block's ports and params come from the catalog, so write only what the catalog can't say.

## Install

```sh
paperboat package install control   # from the index: this toolkit and the optimization toolkit it needs
```

Then in a C++ station's `main`:

```cpp
tk::Registry r = tk::builtins();
tk::optimization::register_optimization(r);
tk::control::register_control(r);
```

and import `"optimization"` and `"control"` in `descriptor.toml`.

## Licence

GNU General Public License version 3 (see [LICENSE](LICENSE)). Installed by the user and never
bundled into a Paperboat release artifact.
