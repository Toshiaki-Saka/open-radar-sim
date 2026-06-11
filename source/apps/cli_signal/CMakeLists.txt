add_executable(radar_signal_cli main.cpp)
target_link_libraries(radar_signal_cli PRIVATE
    radarcore::signal
)
