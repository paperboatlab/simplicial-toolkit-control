#pragma once

// Private to the toolkit: a PID around a plant given as num/den with a dead time. Its loop's
// margins, whether the closed loop is stable, and its step response's numbers.
//
// The loop is L(s) = C(s) P(s) e^(−s delay) with C = kp + ki/s + kd s.

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>
#include <vector>

#include "control/lti.hpp"
#include "control/riccati.hpp"

namespace paperboat::toolkit::control {

struct Plant {
  Coefficients num, den;  // descending powers, den[0] = 1, num without leading zeros
  double delay = 0.0;
};

struct Gains {
  double kp = 0.0, ki = 0.0, kd = 0.0;
};

inline Complex evaluate(const Coefficients& p, Complex s) {
  Complex v = 0.0;
  for (double c : p) v = v * s + c;
  return v;
}

// P's value at s = jw.
inline Complex response(const Plant& p, double w) {
  const Complex s(0, w);
  return evaluate(p.num, s) / evaluate(p.den, s) * std::exp(-s * p.delay);
}

// The loop as one fraction (the dead time apart). With kd the plant needs more poles than zeros.
inline Plant loop_of(const Plant& p, const Gains& g) {
  // without an integral, s cancels: kd s + kp over 1
  const bool integral = g.ki != 0.0;
  Coefficients c = integral ? Coefficients{g.kd, g.kp, g.ki} : Coefficients{g.kd, g.kp};
  const Coefficients d = integral ? Coefficients{1.0, 0.0} : Coefficients{1.0};
  const ProperTransfer tf = proper_transfer(poly_mul(trim_leading_zeros(c), p.num), poly_mul(d, p.den));
  return {trim_leading_zeros(tf.num), tf.den, p.delay};
}

// The frequencies (rad/s) with every corner of the fraction inside, by Cauchy's bound on its roots.
inline std::pair<double, double> corners(const Coefficients& p) {
  std::size_t last = p.size();
  while (last > 1 && p[last - 1] == 0.0) --last;  // roots at 0 have no corner
  double high = 0.0, low = 0.0;
  for (std::size_t i = 1; i < last; ++i) high = std::max(high, std::pow(std::abs(p[i] / p[0]), 1.0 / static_cast<double>(i)));
  for (std::size_t i = 0; i + 1 < last; ++i)
    low = std::max(low, std::pow(std::abs(p[i] / p[last - 1]), 1.0 / static_cast<double>(last - 1 - i)));
  return {low > 0 ? 0.5 / low : 1.0, high > 0 ? 2.0 * high : 1.0};
}
inline std::pair<double, double> corners(const Plant& p) {
  const auto [a, b] = corners(p.den);
  const auto [c, d] = p.num.size() > 1 ? corners(p.num) : std::pair{a, b};
  return {std::min(a, c), std::max(b, d)};
}

// Mikhailov's criterion: all roots of den + num e^(−s delay) are in the left half plane when its
// angle turns by a quarter for each of its degrees as s goes up the imaginary axis.
inline bool stable(const Plant& loop) {
  // a loop that does not fall off at high frequency, with a dead time: each echo must be smaller than the last
  const bool echoes = loop.delay > 0 && loop.num.size() == loop.den.size();
  if (echoes && std::abs(loop.num[0]) >= std::abs(loop.den[0])) return false;
  Coefficients sum = loop.den;
  const std::size_t shift = sum.size() - loop.num.size();
  for (std::size_t i = 0; i < loop.num.size(); ++i) sum[shift + i] += loop.num[i];
  if (sum.back() == 0.0) return false;  // a root at 0
  const auto at = [&](double w) {
    const Complex s(0, w);
    return evaluate(loop.den, s) + evaluate(loop.num, s) * std::exp(-s * loop.delay);
  };
  const auto [low, high] = corners(loop);
  const auto [low2, high2] = corners(sum);
  // each step is cut in half until the angle turns by less than a radian in it
  const auto turned = [&](auto&& self, double a, Complex fa, double b, Complex fb, int deep) -> double {
    const double turn = std::arg(fb / fa);
    if (std::abs(turn) < 1.0 || deep == 0) return turn;
    const double m = std::sqrt(a * b);
    const Complex fm = at(m);
    return self(self, a, fa, m, fm, deep - 1) + self(self, m, fm, b, fb, deep - 1);
  };
  const double from = std::min(low, low2) * 1e-3, to = std::max(high, high2) * 1e3;
  const double ratio = std::pow(10.0, 1.0 / 60.0);
  double angle = std::arg(at(from) / Complex(sum.back(), 0.0)), w = from;
  Complex f = at(w);
  while (w < to) {
    const double next = w * ratio;
    const Complex g = at(next);
    angle += turned(turned, w, f, next, g, 30);
    w = next, f = g;
  }
  const double want = static_cast<double>(loop.den.size() - 1) * std::numbers::pi / 2.0;
  return std::abs(angle - want) < std::numbers::pi / 2.0;  // a root on the right takes π off; an echo sways it by less than π/2
}

struct Margins {
  double crossover = 0.0;                                     // rad/s
  double gain = std::numeric_limits<double>::infinity();      // dB; below 0 a gain that may fall
  double phase = std::numeric_limits<double>::infinity();     // degrees
  double delay = std::numeric_limits<double>::infinity();     // s
  double peak = 0.0;                                          // the largest |L/(1 + L)|
};

// The smallest margins over all the loop's crossings.
inline Margins margins(const Plant& loop) {
  const auto at = [&](double w) { return response(loop, w); };
  const auto root = [](auto&& f, double a, double b) {  // f changes sign between a and b
    const bool up = f(b) > 0;
    for (int i = 0; i < 60; ++i) (f(std::sqrt(a * b)) > 0) == up ? b = std::sqrt(a * b) : a = std::sqrt(a * b);
    return std::sqrt(a * b);
  };
  Margins out;
  const auto [low, high] = corners(loop);
  // a dead time goes on turning the phase: far enough for its first turns
  const double from = low * 1e-3, to = std::max(high * 1e2, loop.delay > 0 ? 20.0 / loop.delay : 0.0);
  const double ratio = std::pow(10.0, 1.0 / 200.0);
  double w = from;
  Complex v = at(w);
  while (w < to) {
    const double next = w * ratio;
    const Complex u = at(next);
    out.peak = std::max(out.peak, std::abs(u / (1.0 + u)));
    if ((std::abs(v) > 1) != (std::abs(u) > 1)) {
      const double wc = root([&](double x) { return std::abs(at(x)) - 1; }, w, next);
      const double phase = std::arg(-at(wc)) * 180.0 / std::numbers::pi;  // from −180°
      if (std::abs(phase) < std::abs(out.phase)) out.phase = phase, out.crossover = wc;
      const double turn = phase > 0 ? phase : phase + 360.0;
      out.delay = std::min(out.delay, turn * std::numbers::pi / 180.0 / wc);
    }
    if (v.imag() * u.imag() < 0 && v.real() < 0 && u.real() < 0) {
      const double wp = root([&](double x) { return at(x).imag(); }, w, next);
      const double gain = -20.0 * std::log10(std::abs(at(wp)));
      if (std::abs(gain) < std::abs(out.gain)) out.gain = gain;
    }
    w = next, v = u;
  }
  // a loop that does not fall off at high frequency: its last crossing of −180° is out there
  if (loop.num.size() == loop.den.size() && (loop.delay > 0 || loop.num[0] / loop.den[0] < 0)) {
    const double gain = -20.0 * std::log10(std::abs(loop.num[0] / loop.den[0]));
    if (std::abs(gain) < std::abs(out.gain)) out.gain = gain;
  }
  return out;
}

struct StepNumbers {
  double rise = 0.0, overshoot = 0.0, settling = 0.0;  // s (10 to 90 %), %, s (within 2 %)
};

// The closed loop's step response, exact between the samples without a dead time; with one, the
// error is taken as straight lines between them. For a stable loop.
inline StepNumbers step_numbers(const Plant& loop, double w) {
  const std::size_t n = loop.den.size() - 1;
  // Time in 1/w, so the coefficients stay near 1. Controllable canonical form, D its direct part.
  Matrix A = Matrix::zeros(n, n), C = Matrix::zeros(1, n);
  const auto scaled = [&](const Coefficients& p, std::size_t back) {  // the coefficient of s^back, by w^(back − n)
    return back < p.size() ? p[p.size() - 1 - back] * std::pow(w, static_cast<double>(back) - static_cast<double>(n)) : 0.0;
  };
  double D = scaled(loop.num, n), in = 1.0;
  for (std::size_t i = 0; i < n; ++i) {
    A(0, i) = -scaled(loop.den, n - 1 - i);
    C(0, i) = scaled(loop.num, n - 1 - i) + D * A(0, i);
    if (i > 0) A(i, i - 1) = 1.0;
  }
  const double L0 = loop.den.back() == 0.0 ? 0.0 : loop.num.back() / loop.den.back();
  const double end = loop.den.back() == 0.0 ? 1.0 : L0 / (1.0 + L0);
  const double delay = loop.delay * w;
  double h = 0.01;
  std::size_t lag = 0;
  if (delay > 0) {
    lag = static_cast<std::size_t>(std::ceil(delay / h)), h = delay / static_cast<double>(lag);
  } else {  // the loop closed at once: e = (1 − C x)/(1 + D)
    in = 1.0 / (1.0 + D), D *= in;
    for (std::size_t i = 0; i < n; ++i) C(0, i) *= in, A(0, i) -= C(0, i);
  }
  // x[k+1] = Φ x + g0 e[k] + g1 (e[k+1] − e[k]), from the exponential of [A B 0; 0 0 1; 0 0 0] h
  Matrix M = Matrix::zeros(n + 2, n + 2);
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = 0; j < n; ++j) M(i, j) = A(i, j) * h;
  M(0, n) = h * in, M(n, n + 1) = 1.0;
  const Matrix E = expm(M);
  Vector x(n, 0.0), next(n, 0.0);
  // with a direct part y jumps at each multiple of the dead time: its value just before a sample, and at it
  std::vector<double> before{0.0}, y{D};
  std::size_t out_of_band = 0;
  const auto e = [&](const std::vector<double>& v, std::size_t k) { return 1.0 - (lag > 0 && k >= lag ? v[k - lag] : 0.0); };
  const std::size_t most = 200000;
  for (std::size_t k = 0; k < most && (k < 3000 || k < 3 * out_of_band); ++k) {
    const double e0 = e(y, k), e1 = e(before, k + 1);
    double v = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      next[i] = E(i, n) * e0 + E(i, n + 1) * (e1 - e0);
      for (std::size_t j = 0; j < n; ++j) next[i] += E(i, j) * x[j];
      v += C(0, i) * next[i];
    }
    std::swap(x, next);
    before.push_back(v + D * e1);
    y.push_back(v + D * e(y, k + 1));
    if (std::max(std::abs(before.back() - end), std::abs(y.back() - end)) > 0.02 * std::abs(end)) out_of_band = k + 1;
  }
  // y above is before the dead time: rise time and overshoot don't change with it, settling does
  const auto reaches = [&](double part) {
    if (y[0] / end >= part) return 0.0;
    for (std::size_t k = 1; k < y.size(); ++k) {
      if (before[k] / end >= part) return static_cast<double>(k - 1) + (part * end - y[k - 1]) / (before[k] - y[k - 1]);
      if (y[k] / end >= part) return static_cast<double>(k);
    }
    return std::numeric_limits<double>::infinity();
  };
  StepNumbers out;
  out.rise = (reaches(0.9) - reaches(0.1)) * h / w;
  for (std::size_t k = 0; k < y.size(); ++k) out.overshoot = std::max(out.overshoot, (std::max(before[k] / end, y[k] / end) - 1.0) * 100.0);
  out.settling = (static_cast<double>(out_of_band + 1) * h) / w + loop.delay;
  return out;
}

}  // namespace paperboat::toolkit::control
