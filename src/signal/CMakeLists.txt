find_package(Threads REQUIRED)

add_library(radarcore_signal STATIC
    generator.cpp
    radar_engine.cpp
    multichannel.cpp
)
add_library(radarcore::signal ALIAS radarcore_signal)

target_include_directories(radarcore_signal PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(radarcore_signal PUBLIC
    radarcore::dsp
    Threads::Threads
)
target_compile_features(radarcore_signal PUBLIC cxx_std_20)
