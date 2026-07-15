add_library(radarcore_scene STATIC
    geometry.cpp
    intersection.cpp
    raytracer.cpp
    dynamic_scene.cpp
    scene_to_targets.cpp
)
add_library(radarcore::scene ALIAS radarcore_scene)

target_include_directories(radarcore_scene PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(radarcore_scene PUBLIC
    radarcore::signal
)
target_compile_features(radarcore_scene PUBLIC cxx_std_20)
