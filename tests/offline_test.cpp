// offline_test.cpp - checks the circuit model against the figures quoted in
// "Magnatone Vibrato Design" and writes test renders. No JUCE needed:
//   g++ -O2 -std=c++17 -I../Source tests/offline_test.cpp -o offline_test
#include "dsp/MagnatoneVibrato.h"
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

using namespace mv;

static void writeWav (const std::string& path, const std::vector<float>& x, int fs)
{
    FILE* f = std::fopen (path.c_str(), "wb");
    if (! f) return;
    auto w32 = [f] (uint32_t v) { std::fwrite (&v, 4, 1, f); };
    auto w16 = [f] (uint16_t v) { std::fwrite (&v, 2, 1, f); };
    const uint32_t bytes = (uint32_t) (x.size() * 4);
    std::fwrite ("RIFF", 1, 4, f); w32 (36 + bytes); std::fwrite ("WAVEfmt ", 1, 8, f);
    w32 (16); w16 (3); w16 (1); w32 ((uint32_t) fs); w32 ((uint32_t) fs * 4); w16 (4); w16 (32);
    std::fwrite ("data", 1, 4, f); w32 (bytes);
    std::fwrite (x.data(), 4, x.size(), f);
    std::fclose (f);
}

// LFO frequency and amplitude from zero crossings of the oscillator plate.
static void measureLfo (double speed, double fs)
{
    Engine e;
    Params p; p.speed = speed; p.intensity = 1.0;
    e.setParams (p);
    e.prepare (fs, 1);
    e.setParams (p);

    std::vector<float> buf (1, 0.0f);
    float* ptr = buf.data();
    double prev = 0, mean = 0, sq = 0, mx = -1e9, mn = 1e9;
    int crossings = 0; double firstT = -1, lastT = -1;
    const int n = (int) (4.0 * fs);
    std::vector<double> plate ((size_t) n);
    for (int i = 0; i < n; ++i) { buf[0] = 0; e.process (&ptr, 1, 1); plate[(size_t) i] = e.lfoCircuit().potTopVolts(); mean += plate[(size_t) i]; }
    mean /= n;
    for (int i = 0; i < n; ++i)
    {
        const double v = plate[(size_t) i] - mean;
        sq += v * v; mx = std::max (mx, v); mn = std::min (mn, v);
        if (i > 0 && prev < 0 && v >= 0) { const double t = i / fs; if (firstT < 0) firstT = t; lastT = t; ++crossings; }
        prev = v;
    }
    const double f = crossings > 1 ? (crossings - 1) / (lastT - firstT) : 0.0;
    std::printf ("  speed %.2f : LFO %.2f Hz, %.1f Vrms, %.0f Vpp at the VIB INT pot\n",
                 speed, f, std::sqrt (sq / n), mx - mn);
    if (speed == 0.5)
    {
        std::vector<float> w ((size_t) n);
        for (int i = 0; i < n; ++i) w[(size_t) i] = (float) ((plate[(size_t) i] - mean) / 200.0);
        writeWav ("lfo_speed0.5.wav", w, (int) fs);
    }
}

int main (int argc, char** argv)
{
    const double fs = argc > 1 ? std::atof (argv[1]) : 96000.0;
    std::printf ("Sample rate %.0f Hz\n", fs);

    {
        Engine e; Params p; p.enabled = false; e.setParams (p); e.prepare (fs, 1);
        const auto& s = e.stage (0);
        using V = VibratoStage;
        std::printf ("DC operating point (vibrato pedal off):\n");
        std::printf ("  signal 12AU7: grid %.1f  plate %.1f  cathode %.1f  -> Ik %.2f mA, Vak %.1f V\n",
                     s.volts (V::GS), s.volts (V::PS), s.volts (V::KS), s.volts (V::KS) / 82e3 * 1e3, s.volts (V::PS) - s.volts (V::KS));
        std::printf ("  LFO modulator 12AU7: plate %.1f  cathode %.1f  grid %.1f  Vak %.1f V\n",
                     s.volts (V::PL), s.volts (V::KL), s.volts (V::GL), s.volts (V::PL) - s.volts (V::KL));
        std::printf ("  varistors: %.1f V and %.1f V (article: ~55-65 V each at idle)\n",
                     s.volts (V::PL) - s.volts (V::O), s.volts (V::O) - s.volts (V::KL));
    }

    std::printf ("LFO (article: 213 gives ~69 Vrms, 12.6%% THD):\n");
    for (double sp : { 0.0, 0.25, 0.5, 0.75, 1.0 })
        measureLfo (sp, fs);

    // 1 kHz tone through the full engine, mono.
    for (double inten : { 0.0, 0.5, 1.0 })
    {
        Engine e; Params p; p.intensity = inten; p.speed = 0.5; p.driveVolts = 2.0; p.mismatch = 0.05;
        e.setParams (p); e.prepare (fs, 1); e.setParams (p);
        const int n = (int) (3.0 * fs);
        std::vector<float> x ((size_t) n);
        for (int i = 0; i < n; ++i) x[(size_t) i] = (float) (0.5 * std::sin (2 * 3.14159265358979 * 1000.0 * i / fs));
        std::vector<float> in = x;
        float* ptr = x.data();
        const auto t0 = std::chrono::steady_clock::now();
        e.process (&ptr, 1, n);
        const auto t1 = std::chrono::steady_clock::now();
        const double secs = std::chrono::duration<double> (t1 - t0).count();
        std::printf ("  Newton iterations on the last sample: %d\n", e.stage (0).lastIterations());
        std::printf ("1 kHz, intensity %.1f: CPU %.1f%% of one core (mono, %.0f Hz)\n", inten, 100.0 * secs / 3.0, fs);
        char name[64]; std::snprintf (name, sizeof name, "tone1k_int%.1f.wav", inten);
        writeWav (name, x, (int) fs);
        if (inten == 0.0) writeWav ("tone1k_dry.wav", in, (int) fs);
    }
    // Fig. 18 condition: 0.5M load, max intensity; and a 250 V rail (article's clone amp).
    for (int k = 0; k < 2; ++k)
    {
        Engine e; Params p; p.intensity = 1.0; p.driveVolts = 2.0;
        if (k == 0) p.loadOhms = 0.5e6; else p.supplyVolts = 250.0;
        e.setParams (p); e.prepare (fs, 1); e.setParams (p);
        const auto& s = e.stage (0);
        const int n = (int) (3.0 * fs);
        std::vector<float> x ((size_t) n);
        for (int i = 0; i < n; ++i) x[(size_t) i] = (float) (0.5 * std::sin (2 * 3.14159265358979 * 1000.0 * i / fs));
        double vmin = 1e9, vmax = -1e9, gmin = 1e9, gmax = -1e9;
        for (int i = 0; i < n; ++i)
        {
            float* p1 = x.data() + i;
            e.process (&p1, 1, 1);
            const double v = s.volts (VibratoStage::PL) - s.volts (VibratoStage::KL);
            vmin = std::min (vmin, v); vmax = std::max (vmax, v);
            gmin = std::min (gmin, s.volts (VibratoStage::GL)); gmax = std::max (gmax, s.volts (VibratoStage::GL));
        }
        std::printf ("%s: modulator Vak swings %.0f..%.0f V (article: ~40 V at saturation, droops to ~200 V at cut-off); grid %.0f..%.0f V\n",
                     k == 0 ? "0.5M load" : "250 V rail", vmin, vmax, gmin, gmax);
        writeWav (k == 0 ? "tone1k_load0.5M.wav" : "tone1k_250V.wav", x, (int) fs);
    }
    return 0;
}
