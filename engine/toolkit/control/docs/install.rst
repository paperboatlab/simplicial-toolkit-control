Install
=======

The package brings the toolkit and the optimization toolkit it links:

.. code-block:: sh

   paperboat package install control

A C++ station registers them in its ``main``:

.. code-block:: cpp

   tk::Registry r = tk::builtins();
   tk::optimization::register_optimization(r);
   tk::control::register_control(r);

and imports ``"optimization"`` and ``"control"`` in its ``descriptor.toml``:

.. code-block:: toml

   import = ["signal", "math", "optimization", "control"]
