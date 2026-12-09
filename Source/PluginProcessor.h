#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>
#include "dsp/MagnatoneVibrato.h"

class MagnatoneVibratoProcessor final : public juce::AudioProcessor
{
public:
    MagnatoneVibratoProcessor();

    void prepareToPlay (double sampleRate, int samplesPerBlock) override;
    void releaseResources() override {}
    bool isBusesLayoutSupported (const BusesLayout& layouts) const override;
    void processBlock (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
    using AudioProcessor::processBlock;

    juce::AudioProcessorEditor* createEditor() override { return new juce::GenericAudioProcessorEditor (*this); }
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return JucePlugin_Name; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override { return 0.1; }

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const juce::String getProgramName (int) override { return {}; }
    void changeProgramName (int, const juce::String&) override {}

    void getStateInformation (juce::MemoryBlock& destData) override;
    void setStateInformation (const void* data, int sizeInBytes) override;

    static juce::AudioProcessorValueTreeState::ParameterLayout createLayout();

private:
    mv::Params readParams() const;

    juce::AudioProcessorValueTreeState apvts;

    static constexpr int oversamplingOrder = 1;   // 2x
    std::unique_ptr<juce::dsp::Oversampling<float>> oversampler;
    mv::Engine engine;

    std::atomic<float>* pSpeed = nullptr;
    std::atomic<float>* pIntensity = nullptr;
    std::atomic<float>* pVibrato = nullptr;
    std::atomic<float>* pDrive = nullptr;
    std::atomic<float>* pOutput = nullptr;
    std::atomic<float>* pBias = nullptr;
    std::atomic<float>* pMismatch = nullptr;
    std::atomic<float>* pSupply = nullptr;
    std::atomic<float>* pLoad = nullptr;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (MagnatoneVibratoProcessor)
};
