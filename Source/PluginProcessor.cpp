#include "PluginProcessor.h"

namespace
{
    juce::String u8 (const char* s) { return juce::String (juce::CharPointer_UTF8 (s)); }

    const juce::StringArray loadChoices { "Magnatone 213 (PI ~100M)", "Amp de teste do artigo (0.5M)" };
}

juce::AudioProcessorValueTreeState::ParameterLayout MagnatoneVibratoProcessor::createLayout()
{
    using namespace juce;
    std::vector<std::unique_ptr<RangedAudioParameter>> p;

    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "speed", 1 }, u8 ("Velocidade (VIB RATE)"),
                                                        NormalisableRange<float> (0.0f, 10.0f, 0.01f), 5.0f));
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "intensity", 1 }, u8 ("Intensidade (VIB INT)"),
                                                        NormalisableRange<float> (0.0f, 10.0f, 0.01f), 6.0f));
    p.push_back (std::make_unique<AudioParameterBool>  (ParameterID { "vibrato", 1 }, u8 ("Vibrato (pedal)"), true));
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "drive", 1 }, u8 ("Nível de entrada"),
                                                        NormalisableRange<float> (-12.0f, 24.0f, 0.1f), 6.0f,
                                                        AudioParameterFloatAttributes().withLabel ("dBV @ 0 dBFS")));
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "output", 1 }, u8 ("Saída"),
                                                        NormalisableRange<float> (-24.0f, 12.0f, 0.1f), 0.0f,
                                                        AudioParameterFloatAttributes().withLabel ("dB")));
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "bias", 1 }, u8 ("Resistor de bias do modulador"),
                                                        NormalisableRange<float> (2.0f, 6.8f, 0.01f), 3.9f,
                                                        AudioParameterFloatAttributes().withLabel ("kOhm")));
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "mismatch", 1 }, u8 ("Descasamento dos varistores"),
                                                        NormalisableRange<float> (0.0f, 20.0f, 0.1f), 5.0f,
                                                        AudioParameterFloatAttributes().withLabel ("%")));
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "supply", 1 }, u8 ("Tensão do ponto A"),
                                                        NormalisableRange<float> (240.0f, 340.0f, 1.0f), 300.0f,
                                                        AudioParameterFloatAttributes().withLabel ("V")));
    p.push_back (std::make_unique<AudioParameterChoice> (ParameterID { "load", 1 }, u8 ("Carga do modulador"),
                                                         loadChoices, 0));
    return { p.begin(), p.end() };
}

MagnatoneVibratoProcessor::MagnatoneVibratoProcessor()
    : AudioProcessor (BusesProperties()
                          .withInput  ("Input",  juce::AudioChannelSet::stereo(), true)
                          .withOutput ("Output", juce::AudioChannelSet::stereo(), true)),
      apvts (*this, nullptr, "STATE", createLayout())
{
    pSpeed     = apvts.getRawParameterValue ("speed");
    pIntensity = apvts.getRawParameterValue ("intensity");
    pVibrato   = apvts.getRawParameterValue ("vibrato");
    pDrive     = apvts.getRawParameterValue ("drive");
    pOutput    = apvts.getRawParameterValue ("output");
    pBias      = apvts.getRawParameterValue ("bias");
    pMismatch  = apvts.getRawParameterValue ("mismatch");
    pSupply    = apvts.getRawParameterValue ("supply");
    pLoad      = apvts.getRawParameterValue ("load");
}

bool MagnatoneVibratoProcessor::isBusesLayoutSupported (const BusesLayout& layouts) const
{
    const auto out = layouts.getMainOutputChannelSet();
    if (out != juce::AudioChannelSet::mono() && out != juce::AudioChannelSet::stereo())
        return false;
    return layouts.getMainInputChannelSet() == out;
}

mv::Params MagnatoneVibratoProcessor::readParams() const
{
    mv::Params p;
    p.speed       = pSpeed->load() / 10.0;
    p.intensity   = pIntensity->load() / 10.0;
    p.enabled     = pVibrato->load() > 0.5f;
    p.driveVolts  = juce::Decibels::decibelsToGain ((double) pDrive->load());
    p.outputGain  = juce::Decibels::decibelsToGain ((double) pOutput->load());
    p.biasOhms    = pBias->load() * 1000.0;
    p.mismatch    = pMismatch->load() / 100.0;
    p.supplyVolts = pSupply->load();
    p.loadOhms    = pLoad->load() > 0.5f ? 0.5e6 : 100e6;
    return p;
}

void MagnatoneVibratoProcessor::prepareToPlay (double sampleRate, int samplesPerBlock)
{
    const int numCh = getTotalNumOutputChannels();

    oversampler = std::make_unique<juce::dsp::Oversampling<float>> (
        (size_t) numCh, (size_t) oversamplingOrder,
        juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, false);
    oversampler->initProcessing ((size_t) samplesPerBlock);
    setLatencySamples ((int) std::lround (oversampler->getLatencyInSamples()));

    engine.setParams (readParams());
    engine.prepare (sampleRate * (double) (1 << oversamplingOrder), numCh);
}

void MagnatoneVibratoProcessor::processBlock (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&)
{
    juce::ScopedNoDenormals noDenormals;

    for (int c = getTotalNumInputChannels(); c < getTotalNumOutputChannels(); ++c)
        buffer.clear (c, 0, buffer.getNumSamples());

    engine.setParams (readParams());

    juce::dsp::AudioBlock<float> block (buffer);
    auto up = oversampler->processSamplesUp (block);

    const int numCh = (int) up.getNumChannels();
    float* ptrs[2] = { nullptr, nullptr };
    for (int c = 0; c < numCh && c < 2; ++c)
        ptrs[c] = up.getChannelPointer ((size_t) c);

    engine.process (ptrs, std::min (numCh, 2), (int) up.getNumSamples());

    oversampler->processSamplesDown (block);
}

void MagnatoneVibratoProcessor::getStateInformation (juce::MemoryBlock& destData)
{
    if (auto xml = apvts.copyState().createXml())
        copyXmlToBinary (*xml, destData);
}

void MagnatoneVibratoProcessor::setStateInformation (const void* data, int sizeInBytes)
{
    if (auto xml = getXmlFromBinary (data, sizeInBytes))
        if (xml->hasTagName (apvts.state.getType()))
            apvts.replaceState (juce::ValueTree::fromXml (*xml));
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new MagnatoneVibratoProcessor();
}
