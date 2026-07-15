radarcore_require_eigen()

add_library(radarcore_tracking STATIC
    kalman.cpp
    hungarian.cpp
    tracker.cpp
)
add_library(radarcore::tracking ALIAS radarcore_tracking)

target_include_directories(radarcore_tracking PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(radarcore_tracking PUBLIC
    Eigen3::Eigen
)
target_compile_features(radarcore_tracking PUBLIC cxx_std_20)
