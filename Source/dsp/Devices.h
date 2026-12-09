// Devices.h - nonlinear device models: Koren triode (+ grid conduction) and the
// Silicon-Carbide varistor used by Magnatone (Carborundum/Globar 233BNR-32).
#pragma once

#include "Mna.h"

namespace mv
{

//==============================================================================
// Norman Koren's triode model with a simple grid-conduction diode.
struct TriodeModel
{
    double mu, ex, kg1, kp, kvb;
    double gridK  = 4.0e-4;  // A / V^1.5, grid-cathode conduction (~2.5k at +1V)
    double gridV0 = 0.0;     // conduction onset (V)
    double count  = 1.0;     // number of identical sections in parallel

    static TriodeModel ecc82() { return { 21.5, 1.3, 1180.0, 84.0, 300.0 }; }   // 12AU7
    static TriodeModel ecc83() { return { 100.0, 1.4, 1060.0, 600.0, 300.0 }; } // 12AX7

    // Plate current and its partial derivatives.
    void plate (double vgk, double vpk, double& ip, double& dVgk, double& dVpk) const noexcept
    {
        ip = dVgk = dVpk = 0.0;
        if (vpk <= 1e-9)
            return;

        const double s = std::sqrt (kvb + vpk * vpk);
        const double u = kp * (1.0 / mu + vgk / s);

        double L, sig;
        if (u > 40.0)       { L = u;              sig = 1.0; }
        else if (u < -40.0) { L = std::exp (u);   sig = L;   }
        else                { const double e = std::exp (u); L = std::log1p (e); sig = e / (1.0 + e); }

        const double E1 = vpk / kp * L;
        if (E1 <= 1e-15)
            return;

        const double p = std::pow (E1, ex);
        ip = count * p / kg1;
        const double dIdE = count * ex * p / (E1 * kg1);
        const double dEdVgk = vpk * sig / s;
        const double dEdVpk = L / kp - vpk * vpk * vgk * sig / (s * s * s);
        dVgk = dIdE * dEdVgk;
        dVpk = dIdE * dEdVpk;
    }

    void grid (double vgk, double& ig, double& dig) const noexcept
    {
        const double d = vgk - gridV0;
        if (d <= 0.0) { ig = dig = 0.0; return; }
        const double r = std::sqrt (d);
        ig  = count * gridK * d * r;
        dig = count * 1.5 * gridK * r;
    }

    // Stamp a triode between plate p, grid g, cathode k.
    template <int N, typename NetT>
    void stamp (const NetT& net, Mat<N>& J, Vec<N>& F, int p, int g, int k) const noexcept
    {
        const double vp = net.volt (p), vg = net.volt (g), vk = net.volt (k);
        double ip, a1, a2;
        plate (vg - vk, vp - vk, ip, a1, a2);
        double ig, dg;
        grid (vg - vk, ig, dg);

        auto add = [&J] (int r, int c, double v)
        {
            if (r >= 0 && r < N && c >= 0 && c < N)
                J[(size_t) r][(size_t) c] += v;
        };
        auto addF = [&F] (int r, double v)
        {
            if (r >= 0 && r < N)
                F[(size_t) r] += v;
        };

        // Plate current flows p -> k inside the tube.
        addF (p, ip);
        addF (k, -ip);
        add (p, p, a2); add (p, g, a1); add (p, k, -(a1 + a2));
        add (k, p, -a2); add (k, g, -a1); add (k, k, a1 + a2);

        // Grid current flows g -> k.
        addF (g, ig);
        addF (k, -ig);
        add (g, g, dg); add (g, k, -dg);
        add (k, g, -dg); add (k, k, dg);
    }
};

//==============================================================================
// SiC varistor. The article gives the nominal Magnatone V-I points
//   0.01 mA @ 32 V, 0.05 mA @ 55 V, 0.1 mA @ 65 V, 1 mA @ 105 V.
// Least-squares fit in log-current of  I = Is * sinh(|V|/V0)^a  matches all
// four points within 3.6 %:  Is = 12.22 uA, V0 = 39.15 V, a = 2.222.
// A large shunt resistance models surface leakage (finite resistance at 0 V).
struct VaristorModel
{
    double is     = 12.2233e-6;
    double v0     = 39.1464;
    double a      = 2.22179;
    double rLeak  = 22.0e6;
    double scale  = 1.0;      // per-part tolerance (current multiplier)

    void current (double v, double& i, double& di) const noexcept
    {
        const double av = std::abs (v);
        const double x  = av / v0;
        const double sh = std::sinh (x);
        const double ch = std::cosh (x);
        double mag = 0.0, dmag = 0.0;
        if (sh > 0.0)
        {
            const double p = std::pow (sh, a - 1.0);
            mag  = is * p * sh;
            dmag = is * a * p * ch / v0;
        }
        i  = scale * (v >= 0.0 ? mag : -mag) + v / rLeak;
        di = scale * dmag + 1.0 / rLeak;
    }

    template <int N, typename NetT>
    void stamp (const NetT& net, Mat<N>& J, Vec<N>& F, int na, int nb) const noexcept
    {
        double i, g;
        current (net.volt (na) - net.volt (nb), i, g);
        NetT::stampBranch (J, F, na, nb, i, g);
    }
};

} // namespace mv
