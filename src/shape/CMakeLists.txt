# radarcore::shape — object shape extraction and tracking from point clouds
#
# Depends on: tracking (reuses the Kalman filter and Hungarian algorithm for
# shape tracking). Since tracking requires Eigen, this module requires Eigen too.
radarcore_require_eigen()

add_library(radarcore_shape STATIC
    euclidean_cluster.cpp
    l_shape_fit.cpp
    object_extractor.cpp
    object_extractor_3d.cpp
    shape_tracker.cpp
)
add_library(radarcore::shape ALIAS radarcore_shape)

target_include_directories(radarcore_shape PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(radarcore_shape PUBLIC
    radarcore::tracking
)
target_compile_features(radarcore_shape PUBLIC cxx_std_20)
