# Eigen is used only inside angle_2d.cpp (ESPRIT); it stays out of the headers.
radarcore_require_eigen()

add_library(radarcore_processing STATIC
    range_doppler.cpp
    angle_fft.cpp
    angle_2d.cpp
    cfar.cpp
    cluster.cpp
)
add_library(radarcore::processing ALIAS radarcore_processing)

target_include_directories(radarcore_processing PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(radarcore_processing PUBLIC
    radarcore::dsp
    radarcore::signal
)
target_link_libraries(radarcore_processing PRIVATE
    Eigen3::Eigen
)
target_compile_features(radarcore_processing PUBLIC cxx_std_20)
