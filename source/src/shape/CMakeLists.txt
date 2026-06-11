# radarcore::shape — 点群からの物体形状抽出と追跡
#
# 依存: tracking(カルマンフィルタ・ハンガリアン法を形状追跡で再利用するため)。
# tracking が Eigen を必要とするので、本モジュールも Eigen を要求する。
radarcore_require_eigen()

add_library(radarcore_shape STATIC
    euclidean_cluster.cpp
    l_shape_fit.cpp
    object_extractor.cpp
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
