// LfoCircuit.h - the Magnatone 213 low-frequency oscillator, intensity pot,
// pedal switch and the two RC low-pass sections that feed the LFO modulator.
//
// Schematic (Magnatone 213, Fig. 11 of "Magnatone Vibrato Design"):
//
//   A(300V) -270k- P ==[12AX7 x2 in parallel, 1k unbypassed cathode, 3.3M grid leak]
//   P -.022- N1 ; N1 -(270k + 1M||RATE pot)- GND        (3-section CR phase shift
//   N1 -.01- N3 ; N3 -820k- GND                           network, plate -> grid)
//   N3 -.01- G  ; G -3.3M- GND
//   P -.1- Q ; Q -[1M VIB INT pot]- GND, wiper W
//   W -47k- X ; X -[pedal jack]- GND
//   X -330k- Y ; Y -.0047- GND ; Y -330k- Z ; Z -.0047- GND
//   Z -.047- ZC ; ZC -2.2M- (LFO modulator grid, in VibratoStage)
//
// The circuit runs at a decimated rate (a few kHz). ZC is handed to the audio-rate
// stage as a voltage source; the modulator grid voltage comes back one LFO step
// late. Both sides of that link are slow (time constants of milliseconds), so the
// lag does not matter.
#pragma once

#include "Devices.h"

namespace mv
{

class LfoCircuit
{
public:
    enum Node { P, N1, N3, G, K, Q, W, X, Y, Z, ZC, NumNodes };
    enum Fixed { A = NumNodes, VGL };

    enum ResIdx { rPlate, rN1, rN3, rGrid, rCath, rPotTop, rPotBot, rWiper, rPedal, rF1, rF2, rIn, NumRes };
    enum CapIdx { c1, c2, c3, cOut, cF1, cF2, cIn, NumCaps };

    using Net = Netlist<NumNodes, 2, NumRes, NumCaps>;

    double supply = 300.0;

    LfoCircuit()
    {
        tube = TriodeModel::ecc83();
        tube.count = 2.0;   // the 213 parallels both 12AX7 sections

        auto R = [] (int a, int b, double r) { return Resistor { a, b, 1.0 / r }; };
        net.res[rPlate]  = R (A,  P,  270e3);
        net.res[rN1]     = R (N1, GND, 1e6);
        net.res[rN3]     = R (N3, GND, 820e3);
        net.res[rGrid]   = R (G,  GND, 3.3e6);
        net.res[rCath]   = R (K,  GND, 1e3);
        net.res[rPotTop] = R (Q,  W,  0.5e6);
        net.res[rPotBot] = R (W,  GND, 0.5e6);
        net.res[rWiper]  = R (W,  X,  47e3);
        net.res[rPedal]  = R (X,  GND, 1e12);
        net.res[rF1]     = R (X,  Y,  330e3);
        net.res[rF2]     = R (Y,  Z,  330e3);
        net.res[rIn]     = R (ZC, VGL, 2.2e6);

        auto C = [] (int a, int b, double c) { Capacitor k; k.a = a; k.b = b; k.c = c; return k; };
        net.caps[c1]   = C (P,  N1,  0.022e-6);
        net.caps[c2]   = C (N1, N3,  0.01e-6);
        net.caps[c3]   = C (N3, G,   0.01e-6);
        net.caps[cOut] = C (P,  Q,   0.1e-6);
        net.caps[cF1]  = C (Y,  GND, 0.0047e-6);
        net.caps[cF2]  = C (Z,  GND, 0.0047e-6);
        net.caps[cIn]  = C (Z,  ZC,  0.047e-6);

        setSpeed (0.5);
        setIntensity (0.5);
    }

    // speed 0..1 -> 1M "VIB RATE" rheostat from full resistance to zero.
    void setSpeed (double s) noexcept
    {
        s = std::clamp (s, 0.0, 1.0);
        const double rate = (1.0 - s) * 1.0e6 + 50.0;
        const double par  = 1.0e6 * rate / (1.0e6 + rate);
        net.res[rN1].g = 1.0 / (270e3 + par);
    }

    // intensity 0..1 -> wiper position of the 1M "VIB INT" pot (linear taper).
    void setIntensity (double v) noexcept
    {
        const double a = std::clamp (v, 1e-4, 1.0 - 1e-4);
        net.res[rPotTop].g = 1.0 / ((1.0 - a) * 1.0e6);
        net.res[rPotBot].g = 1.0 / (a * 1.0e6);
    }

    // The remote pedal shorts the filter input to ground.
    void setEnabled (bool on) noexcept { net.res[rPedal].g = on ? 1e-12 : 1.0 / 10.0; }

    void setSupply (double volts) noexcept { supply = volts; net.fixed[A - NumNodes] = volts; }

    // DC operating point, then a small kick so the oscillator starts.
    void reset (double dt, double modulatorGridVolts)
    {
        net.fixed[A - NumNodes]   = supply;
        net.fixed[VGL - NumNodes] = modulatorGridVolts;

        net.x.fill (0.0);
        net.x[P] = 150.0; net.x[G] = 0.0; net.x[K] = 0.5;
        net.x[ZC] = modulatorGridVolts;

        net.dcMode = true;
        newtonSolve (net, [this] (auto& Jm, auto& Fv) { stampNonlinear (Jm, Fv); }, 2000, 1e-9, 2.0);
        for (auto& c : net.caps) { c.v = net.volt (c.a) - net.volt (c.b); c.i = 0.0; }
        net.dcMode = false;

        setTimeStep (dt);
        // Kick: put 1 V on the grid coupling capacitor.
        net.caps[c3].v += 1.0;
    }

    void setTimeStep (double dt) noexcept { net.setTimeStep (dt); }

    // Advance one LFO step. Returns the voltage at ZC.
    double step (double modulatorGridVolts) noexcept
    {
        net.fixed[VGL - NumNodes] = modulatorGridVolts;
        newtonSolve (net, [this] (auto& Jm, auto& Fv) { stampNonlinear (Jm, Fv); }, 30, 1e-7, 20.0);
        net.commitCaps();
        return net.x[ZC];
    }

    double zc() const noexcept { return net.x[ZC]; }
    double plateVolts() const noexcept { return net.x[P]; }
    double potTopVolts() const noexcept { return net.x[Q]; }

private:
    void stampNonlinear (Mat<NumNodes>& J, Vec<NumNodes>& F) noexcept
    {
        tube.stamp<NumNodes> (net, J, F, P, G, K);
    }

    Net net;
    TriodeModel tube;
};

} // namespace mv
