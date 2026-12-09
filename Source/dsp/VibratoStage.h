// VibratoStage.h - audio-rate model of the Magnatone 213 vibrato stage:
// the 12AU7 signal phase modulator, the 12AU7 LFO modulator and the two
// varistors that form the variable "R" arm of Moses' resistance-reactance bridge.
//
// Netlist (Magnatone 213, Fig. 11; topology also Fig. 2, Bonham US 2,988,706):
//
//   SRC -150k- GS              driving 12AX7 plate (DC 155 V, Thevenin 270k||(rp+(mu+1)2k7))
//   12AU7 #1  plate PS, grid GS, cathode KS        signal cathodyne (split load)
//     PS -18k- A ;  KS -82k- GND
//   PS -820pF- O                                    "reactance" (C) arm
//   KS -.047- PL ;  KS -.047- KL                    signal into both varistor ends
//   12AU7 #2  plate PL, grid GL, cathode KL        LFO modulator cathodyne
//     PL -47k- A ;  KL -3k9- J ;  J -43k- GND ;  GL -2.2M- J (grid leak)
//     PL -.0022- GL  (stops the signal being amplified by the modulator)
//     ZC -2.2M- GL   (LFO in, ZC comes from LfoCircuit)
//   VAR1  PL -- O ;  VAR2  O -- KL                  "resistance" (R) arm
//   O -470pF- PI ;  PI -100M- GND                   grid-leak biased cathodyne PI:
//                                                   10M grid leak, bootstrapped (~x10)
#pragma once

#include "Devices.h"

namespace mv
{

class VibratoStage
{
public:
    enum Node { GS, PS, KS, PL, KL, J, GL, O, PI, NumNodes };
    enum Fixed { A = NumNodes, SRC, ZCN };

    enum ResIdx { rSrc, rPlateS, rCathS, rPlateL, rBias, rJ, rLeak, rIn, rPI, NumRes };
    enum CapIdx { cC, cK1, cK2, cMiller, cOut, NumCaps };

    using Net = Netlist<NumNodes, 3, NumRes, NumCaps>;

    double supply   = 300.0;
    double gridBias = 155.0;   // DC at the 12AX7 plate / 12AU7 grid (article, Fig. 13)

    VibratoStage()
    {
        sigTube = TriodeModel::ecc82();
        modTube = TriodeModel::ecc82();

        auto R = [] (int a, int b, double r) { return Resistor { a, b, 1.0 / r }; };
        net.res[rSrc]    = R (SRC, GS, 150e3);
        net.res[rPlateS] = R (A,  PS, 18e3);
        net.res[rCathS]  = R (KS, GND, 82e3);
        net.res[rPlateL] = R (A,  PL, 47e3);
        net.res[rBias]   = R (KL, J,  3.9e3);
        net.res[rJ]      = R (J,  GND, 43e3);
        net.res[rLeak]   = R (GL, J,  2.2e6);
        net.res[rIn]     = R (ZCN, GL, 2.2e6);
        net.res[rPI]     = R (PI, GND, 100e6);

        auto C = [] (int a, int b, double c) { Capacitor k; k.a = a; k.b = b; k.c = c; return k; };
        net.caps[cC]      = C (PS, O,  820e-12);
        net.caps[cK1]     = C (KS, PL, 0.047e-6);
        net.caps[cK2]     = C (KS, KL, 0.047e-6);
        net.caps[cMiller] = C (PL, GL, 0.0022e-6);
        net.caps[cOut]    = C (O,  PI, 470e-12);
    }

    // LFO modulator cathode bias resistor (stock 3k9). Lower = hotter.
    void setBiasResistor (double ohms) noexcept { net.res[rBias].g = 1.0 / std::max (ohms, 100.0); }

    // Load on the phase modulator output (stock: 10M grid leak bootstrapped by the
    // cathodyne PI, roughly 100M). The article's Fig. 18 test amp used 0.5M, which
    // turns part of the phase modulation into tremolo.
    void setLoad (double ohms) noexcept { net.res[rPI].g = 1.0 / std::max (ohms, 10e3); }

    // The driving 12AX7 plate (and so the signal grid) scales with the rail.
    void setSupply (double volts) noexcept
    {
        supply = volts;
        gridBias = 155.0 * volts / 300.0;
        net.fixed[A - NumNodes] = volts;
    }

    // Varistor tolerance: +m/2 on one part, -m/2 on the other.
    void setMismatch (double m) noexcept
    {
        var1.scale = 1.0 + 0.5 * m;
        var2.scale = 1.0 - 0.5 * m;
    }

    // Finds the DC operating point. Returns the modulator grid voltage.
    double reset (double dt)
    {
        net.fixed[A - NumNodes]   = supply;
        net.fixed[SRC - NumNodes] = gridBias;
        net.fixed[ZCN - NumNodes] = 0.0;

        // Rough guess from the article's load lines.
        net.x[GS] = gridBias; net.x[PS] = 265.0; net.x[KS] = 159.0;
        net.x[PL] = 200.0;    net.x[KL] = 95.0;  net.x[J] = 85.0;
        net.x[GL] = 85.0;     net.x[O] = 150.0;  net.x[PI] = 0.0;

        // At DC no current flows in the LFO input (it is behind .047uF).
        const double gIn = net.res[rIn].g;
        net.res[rIn].g = 0.0;
        net.dcMode = true;
        newtonSolve (net, [this] (auto& Jm, auto& Fv) { stampNonlinear (Jm, Fv); }, 2000, 1e-9, 2.0);
        net.dcMode = false;
        net.res[rIn].g = gIn;

        for (auto& c : net.caps) { c.v = net.volt (c.a) - net.volt (c.b); c.i = 0.0; }
        net.fixed[ZCN - NumNodes] = net.x[GL];
        net.setTimeStep (dt);
        return net.x[GL];
    }

    void setTimeStep (double dt) noexcept { net.setTimeStep (dt); }

    // One audio sample. vin = signal volts at the driving plate, zc = LFO input.
    // Returns the voltage at the phase-inverter grid.
    double process (double vin, double zc) noexcept
    {
        net.fixed[SRC - NumNodes] = gridBias + vin;
        net.fixed[ZCN - NumNodes] = zc;
        lastIters = newtonSolve (net, [this] (auto& Jm, auto& Fv) { stampNonlinear (Jm, Fv); }, 40, 1e-6, 25.0);
        net.commitCaps();
        return net.x[PI];
    }

    double modulatorGrid() const noexcept { return net.x[GL]; }
    double volts (int n) const noexcept { return net.volt (n); }
    int lastIterations() const noexcept { return lastIters; }

private:
    void stampNonlinear (Mat<NumNodes>& Jm, Vec<NumNodes>& F) noexcept
    {
        sigTube.stamp<NumNodes> (net, Jm, F, PS, GS, KS);
        modTube.stamp<NumNodes> (net, Jm, F, PL, GL, KL);
        var1.stamp<NumNodes> (net, Jm, F, PL, O);
        var2.stamp<NumNodes> (net, Jm, F, O, KL);
    }

    Net net;
    TriodeModel sigTube, modTube;
    VaristorModel var1, var2;
    int lastIters = 0;
};

} // namespace mv
