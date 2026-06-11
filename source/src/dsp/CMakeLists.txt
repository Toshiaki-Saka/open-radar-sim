add_library(radarcore_dsp STATIC
    fft.cpp
    window.cpp
    filter.cpp
)
add_library(radarcore::dsp ALIAS radarcore_dsp)

target_include_directories(radarcore_dsp PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_compile_features(radarcore_dsp PUBLIC cxx_std_20)
