// MagnatoneVibrato.h - complete engine: shared LFO circuit + one vibrato stage
// per channel + the 10nF/470k coupling into the 6V6 grids. No JUCE dependency.
#pragma once

#include "LfoCircuit.h"
#include "VibratoStage.h"
#include <vector>

namespace mv
{

struct Params
{
    double speed       = 0.5;    // VIB RATE pot, 0..1
    double intensity   = 0.6;    // VIB INT pot, 0..1
    bool   enabled     = true;   // remote pedal
    double driveVolts  = 4.0;    // volts peak at the driving plate for a full-scale input
    double outputGain  = 1.0;    // linear
    double biasOhms    = 3.9e3;  // LFO modulator cathode resistor
    double mismatch    = 0.05;   // varistor tolerance (fraction)
    double supplyVolts = 300.0;  // rail 'A' (article estimate for the 213)
    double loadOhms    = 100e6;  // load on the phase modulator (PI input)
};

class Engine
{
public:
    void prepare (double sampleRate, int numChannels)
    {
        fs = sampleRate;
        const double dt = 1.0 / fs;
        decim = std::max (1, (int) std::lround (fs / 6000.0));
        const double dtLfo = decim * dt;

        stages.assign ((size_t) std::max (1, numChannels), VibratoStage {});
        for (auto& s : stages) applyStageParams (s);

        double vgl = 0.0;
        for (auto& s : stages) vgl = s.reset (dt);

        applyLfoParams();
        lfo.reset (dtLfo, vgl);

        // Let the oscillator reach its steady amplitude (the real one takes about
        // a second after power-up) before any audio is processed.
        const int warmSteps = (int) (3.0 / dtLfo);
        for (int i = 0; i < warmSteps; ++i)
            lfo.step (vgl);

        zPrev = zNext = lfo.zc();
        phase = 0;

        constexpr double pi = 3.14159265358979323846;
        const double wc = 2.0 * pi * 33.9;     // 10nF / 470k into each 6V6 grid
        hpCoeff = std::exp (-wc * dt);
        hpState.assign (stages.size(), { 0.0, 0.0 });

        // Couple the stage to the running LFO for half a second of silence.
        const int warmSamples = (int) (0.5 * fs);
        std::vector<float> silence ((size_t) warmSamples, 0.0f);
        std::vector<float*> ptrs (stages.size(), silence.data());
        const auto saved = params.outputGain;
        params.outputGain = 0.0;
        process (ptrs.data(), (int) ptrs.size(), warmSamples);
        params.outputGain = saved;
        for (auto& h : hpState) h = { 0.0, 0.0 };
    }

    void setParams (const Params& p)
    {
        params = p;
        applyLfoParams();
        for (auto& s : stages) applyStageParams (s);
    }

    // In-place processing of numChannels buffers of n samples.
    void process (float* const* ch, int numChannels, int n) noexcept
    {
        const int nc = std::min (numChannels, (int) stages.size());
        const double inScale  = params.driveVolts;
        const double outScale = params.outputGain / params.driveVolts;

        for (int i = 0; i < n; ++i)
        {
            if (phase == 0)
            {
                zPrev = zNext;
                zNext = lfo.step (stages[0].modulatorGrid());
            }
            const double t  = (double) phase / (double) decim;
            const double zc = zPrev + (zNext - zPrev) * t;
            if (++phase >= decim) phase = 0;

            for (int c = 0; c < nc; ++c)
            {
                const double v = stages[(size_t) c].process ((double) ch[c][i] * inScale, zc);

                // One-pole high-pass: 10nF/470k coupling to the output valves.
                auto& h = hpState[(size_t) c];
                const double y = hpCoeff * (h[1] + v - h[0]);
                h[0] = v; h[1] = y;

                ch[c][i] = (float) (y * outScale);
            }
        }
    }

    const VibratoStage& stage (int c) const { return stages[(size_t) c]; }
    const LfoCircuit& lfoCircuit() const { return lfo; }
    double lastZc() const { return zNext; }

private:
    void applyLfoParams()
    {
        lfo.setSpeed (params.speed);
        lfo.setIntensity (params.intensity);
        lfo.setEnabled (params.enabled);
        lfo.setSupply (params.supplyVolts);
    }

    void applyStageParams (VibratoStage& s)
    {
        s.setBiasResistor (params.biasOhms);
        s.setMismatch (params.mismatch);
        s.setLoad (params.loadOhms);
        s.setSupply (params.supplyVolts);
    }

    double fs = 48000.0;
    int decim = 8, phase = 0;
    double zPrev = 0.0, zNext = 0.0;
    double hpCoeff = 0.0;
    std::vector<std::array<double, 2>> hpState { { 0.0, 0.0 } };
    Params params;
    LfoCircuit lfo;
    std::vector<VibratoStage> stages;
};

} // namespace mv
