add_executable(radar_2dfft_cli main.cpp)
target_link_libraries(radar_2dfft_cli PRIVATE
    radarcore::signal
    radarcore::processing
)
