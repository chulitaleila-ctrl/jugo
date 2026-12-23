cmake_minimum_required(VERSION 3.22)
project(Jugo VERSION 1.1.0 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

include(FetchContent)
FetchContent_Declare(JUCE GIT_REPOSITORY https://github.com/juce-framework/JUCE.git GIT_TAG 8.0.4 GIT_SHALLOW ON)
FetchContent_MakeAvailable(JUCE)

juce_add_plugin(Jugo
    PRODUCT_NAME "Jugo"
    COMPANY_NAME "Alejandro Feijoo"
    PLUGIN_MANUFACTURER_CODE Afei
    PLUGIN_CODE Jugo
    FORMATS VST3
    VST3_CATEGORIES Fx "Pitch Shift"
    NEEDS_MIDI_INPUT TRUE)

juce_add_binary_data(JugoArt SOURCES assets/drawing.png)
target_sources(Jugo PRIVATE Source/Plugin.cpp)
target_compile_definitions(Jugo PUBLIC JUCE_WEB_BROWSER=0 JUCE_USE_CURL=0 JUCE_VST3_CAN_REPLACE_VST2=0)
target_link_libraries(Jugo
    PRIVATE JugoArt juce::juce_audio_utils juce::juce_dsp
    PUBLIC juce::juce_recommended_config_flags juce::juce_recommended_lto_flags)
