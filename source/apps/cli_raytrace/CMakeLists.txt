add_executable(radar_raytrace_cli main.cpp)
target_link_libraries(radar_raytrace_cli PRIVATE
    radarcore::scene
)
