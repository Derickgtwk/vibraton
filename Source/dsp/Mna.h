// Mna.h - minimal nodal-analysis core (dense Newton-Raphson) used by the
// Magnatone vibrato circuit models. No JUCE dependency.
//
// Conventions
//   * Unknown nodes are numbered 0..N-1.
//   * Fixed-voltage nodes (supply rail, sources) are numbered N..N+NF-1.
//   * GND is -1.
//   * F[n] = sum of currents LEAVING node n (KCL residual). Newton solves J dx = -F.
//   * Capacitors use trapezoidal companion models (or "open" during DC solve).
#pragma once

#include <array>
#include <cmath>
#include <algorithm>

namespace mv
{

constexpr int GND = -1;

template <int N>
using Vec = std::array<double, (size_t) N>;

template <int N>
using Mat = std::array<std::array<double, (size_t) N>, (size_t) N>;

// Gaussian elimination with partial pivoting. Solves A x = b, result in b.
template <int N>
inline bool solveDense (Mat<N>& A, Vec<N>& b) noexcept
{
    constexpr size_t n = (size_t) N;
    for (size_t c = 0; c < n; ++c)
    {
        size_t piv = c;
        double best = std::abs (A[c][c]);
        for (size_t r = c + 1; r < n; ++r)
        {
            const double v = std::abs (A[r][c]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < 1e-300)
            return false;
        if (piv != c) { std::swap (A[piv], A[c]); std::swap (b[piv], b[c]); }

        const double inv = 1.0 / A[c][c];
        for (size_t r = c + 1; r < n; ++r)
        {
            const double f = A[r][c] * inv;
            for (size_t k = c + 1; k < n; ++k)
                A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (size_t r = n; r-- > 0;)
    {
        double s = b[r];
        for (size_t k = r + 1; k < n; ++k)
            s -= A[r][k] * b[k];
        b[r] = s / A[r][r];
    }
    return true;
}

struct Resistor  { int a, b; double g; };

struct Capacitor
{
    int a, b;
    double c;
    double gc = 0.0;    // companion conductance
    double v  = 0.0;    // voltage at previous step
    double i  = 0.0;    // current at previous step (a -> b)
};

// A netlist of linear R/C parts plus storage for node voltages.
// Nonlinear devices are stamped by the owning circuit.
template <int N, int NF, int NR, int NC>
struct Netlist
{
    static constexpr int numNodes = N;

    std::array<Resistor,  (size_t) NR> res {};
    std::array<Capacitor, (size_t) NC> caps {};
    Vec<N> x {};                       // unknown node voltages
    std::array<double, (size_t) NF> fixed {};   // fixed node voltages
    bool dcMode = false;

    double volt (int n) const noexcept
    {
        if (n < 0)  return 0.0;
        if (n < N)  return x[(size_t) n];
        return fixed[(size_t) (n - N)];
    }

    void setTimeStep (double dt) noexcept
    {
        for (auto& c : caps)
            c.gc = 2.0 * c.c / dt;     // trapezoidal
    }

    // Stamp a branch current i (a -> b) with incremental conductance g.
    static void stampBranch (Mat<N>& J, Vec<N>& F, int a, int b, double i, double g) noexcept
    {
        const bool ua = (a >= 0 && a < N), ub = (b >= 0 && b < N);
        if (ua) { F[(size_t) a] += i; J[(size_t) a][(size_t) a] += g; }
        if (ub) { F[(size_t) b] -= i; J[(size_t) b][(size_t) b] += g; }
        if (ua && ub) { J[(size_t) a][(size_t) b] -= g; J[(size_t) b][(size_t) a] -= g; }
    }

    void stampLinear (Mat<N>& J, Vec<N>& F) const noexcept
    {
        constexpr double gmin = 1e-12;
        for (size_t n = 0; n < (size_t) N; ++n)
        {
            J[n][n] += gmin;
            F[n] += gmin * x[n];
        }

        for (const auto& r : res)
            stampBranch (J, F, r.a, r.b, r.g * (volt (r.a) - volt (r.b)), r.g);

        if (dcMode)
            return;    // capacitors are open circuits at DC

        for (const auto& c : caps)
        {
            const double v = volt (c.a) - volt (c.b);
            const double i = c.gc * (v - c.v) - c.i;
            stampBranch (J, F, c.a, c.b, i, c.gc);
        }
    }

    // Call once per time step after Newton has converged.
    void commitCaps() noexcept
    {
        for (auto& c : caps)
        {
            const double v = volt (c.a) - volt (c.b);
            c.i = dcMode ? 0.0 : c.gc * (v - c.v) - c.i;
            c.v = v;
        }
    }
};

// Generic damped Newton-Raphson loop.
//   stampNonlinear(J, F) adds the nonlinear devices.
//   Returns the number of iterations used (negative if not converged).
template <typename NetT, typename StampFn>
inline int newtonSolve (NetT& net, StampFn&& stampNonlinear,
                        int maxIter, double tol, double maxStep) noexcept
{
    constexpr int N = NetT::numNodes;
    Mat<N> J;
    Vec<N> F;

    for (int it = 1; it <= maxIter; ++it)
    {
        for (auto& row : J) row.fill (0.0);
        F.fill (0.0);

        net.stampLinear (J, F);
        stampNonlinear (J, F);

        for (auto& f : F) f = -f;
        if (! solveDense<N> (J, F))
            return -it;

        double worst = 0.0;
        for (size_t n = 0; n < (size_t) N; ++n)
        {
            const double d = std::clamp (F[n], -maxStep, maxStep);
            net.x[n] += d;
            worst = std::max (worst, std::abs (d));
        }
        if (worst < tol)
            return it;
    }
    return -maxIter;
}

} // namespace mv
