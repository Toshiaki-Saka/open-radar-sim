add_executable(radar_angle_cli main.cpp)
target_link_libraries(radar_angle_cli PRIVATE
    radarcore::signal
    radarcore::processing
)
