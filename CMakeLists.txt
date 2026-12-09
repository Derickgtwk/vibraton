cmake_minimum_required(VERSION 3.22)
project(MagnatoneVibrato VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use a local JUCE checkout with -DJUCE_DIR=/path/to/JUCE, otherwise fetch it.
set(JUCE_DIR "" CACHE PATH "Path to a local JUCE checkout")
if(JUCE_DIR)
    add_subdirectory(${JUCE_DIR} ${CMAKE_BINARY_DIR}/JUCE)
else()
    include(FetchContent)
    FetchContent_Declare(JUCE
        GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
        GIT_TAG 8.0.4
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(JUCE)
endif()

juce_add_plugin(MagnatoneVibrato
    COMPANY_NAME "Vibraton"
    PLUGIN_MANUFACTURER_CODE Vbtn
    PLUGIN_CODE Mgvb
    FORMATS VST3 AU Standalone
    PRODUCT_NAME "Magnatone Vibrato"
    IS_SYNTH FALSE
    NEEDS_MIDI_INPUT FALSE
    NEEDS_MIDI_OUTPUT FALSE
    IS_MIDI_EFFECT FALSE
    COPY_PLUGIN_AFTER_BUILD FALSE)

target_sources(MagnatoneVibrato PRIVATE
    Source/PluginProcessor.cpp)

target_include_directories(MagnatoneVibrato PRIVATE Source)

target_compile_definitions(MagnatoneVibrato PUBLIC
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0
    JUCE_DISPLAY_SPLASH_SCREEN=0)

target_link_libraries(MagnatoneVibrato
    PRIVATE
        juce::juce_audio_utils
        juce::juce_dsp
    PUBLIC
        juce::juce_recommended_config_flags
        juce::juce_recommended_lto_flags
        juce::juce_recommended_warning_flags)

# Offline check of the circuit model (no JUCE).
add_executable(offline_test tests/offline_test.cpp)
target_include_directories(offline_test PRIVATE Source)
