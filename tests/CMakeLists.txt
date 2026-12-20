include(GoogleTest)

add_executable(radarcore_tests
    test_fft.cpp
    test_window.cpp
    test_filter.cpp
    test_generator.cpp
    test_geometry.cpp
    test_intersection.cpp
    test_raytracer.cpp
    test_radar_engine.cpp
    test_fmcw_chirp.cpp
    test_multichannel.cpp
    test_range_doppler.cpp
    test_angle_fft.cpp
    test_cfar.cpp
    test_cluster.cpp
    test_kalman.cpp
    test_hungarian.cpp
    test_tracker.cpp
    test_doppler_ambiguity.cpp
    test_dynamic_scene.cpp
    test_scene_to_targets.cpp
    test_shape.cpp
    test_imaging_3d.cpp
)

target_link_libraries(radarcore_tests PRIVATE
    radarcore::dsp
    radarcore::signal
    radarcore::scene
    radarcore::processing
    radarcore::tracking
    radarcore::shape
    GTest::gtest_main
)

# GoogleTest's gmock headers trip a few of our strict warning flags
# (e.g. -Wsign-conversion in template instantiation). They are warnings
# on the dependency's code, not on ours, so silence them on this target.
if(NOT MSVC)
    target_compile_options(radarcore_tests PRIVATE
        -Wno-sign-conversion
        -Wno-conversion
    )
endif()

gtest_discover_tests(radarcore_tests)
