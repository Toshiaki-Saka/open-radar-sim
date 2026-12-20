add_executable(radar_imaging_cli main.cpp)
target_link_libraries(radar_imaging_cli PRIVATE
    radarcore::signal
    radarcore::processing
    radarcore::shape
)
