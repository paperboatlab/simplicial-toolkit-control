control
=======

The optional control toolkit for Paperboat: ``lag`` and ``second_order``, filters, nonlinear and
discrete blocks, state-space design and estimation, and per-step MPC on the optimization toolkit.

PID, Integrator, Derivative, Transfer function, State space, Zero-pole-gain and Transport delay
(Simplicial's continuous package), and Unit delay, Zero-order hold, Discrete integrator and Relay
(its discrete package) are Simplicial's own. For a delay of z⁻ⁿ use ``discrete/unit_delay`` or
``base/delay``.

.. toctree::
   :maxdepth: 1

   install
   blocks/index

Dynamics and loops
------------------

``lag``, ``observer`` and ``rhs`` have no direct feedthrough, so a feedback
loop may pass through them; so it may through an integrated filter or ``second_order`` whose transfer
function is strictly proper. With a ``sample_time`` they have a direct term (Tustin gives one). A vector
signal gets one state per element.

Linear blocks
-------------

Polynomial coefficients and matrices are text params in MATLAB style, coefficients in descending
powers: a coefficient list is ``"1 2 1"`` or ``"[1, 2, 1]"``, a matrix ``"1 0; 0 1"`` or
``"[[1, 0], [0, 1]]"``. A number for ``Q`` or ``R`` is that times the identity.

The linear blocks share ``sample_time`` and ``start`` (``zero``, or ``steady``: begin at the steady
state for the first input, with no start-up transient). ``filter``, ``biquad``, ``lead_lag``,
``notch``, ``second_order`` and ``washout`` are continuous at ``sample_time = 0``, and the run's
solver integrates them. Above 0 they work in samples: they update every ``sample_time`` s and hold
between, by the Tustin transform with the edges prewarped for that sample time, so a cutoff is exact.
``ema`` and ``moving_average`` work in samples always: 0 is every clock step.

``rhs`` integrates an ODE you type, x' = f(t, x, u): ``f`` is one expression per state separated by
``;`` (``x1``…``xn``, ``u1``…``um``, ``t``), ``x0`` the start, and the run's solver integrates it.

Design blocks (``lqr``, ``place``, ``kalman_gain``, ``c2d``) have no inputs and give matrices as
text (``"1 2; 3 4"``), so their output wires into ``state_feedback``'s ``K`` input or binds like a
variable.

Predictive control
------------------

``mpc``, ``lp_step`` and ``nmpc`` solve a problem every clock step with the optimization toolkit's
``Workspace``. They have no feedthrough: they output the last ``u``, then read ``y`` and ``ref`` and
solve for the next one. Outputs are ``u``, ``status``, ``iterations`` and ``solve_time``; a
``max_time`` param turns a solve that misses the step into ``status = "late"`` while keeping the
last ``u``.
