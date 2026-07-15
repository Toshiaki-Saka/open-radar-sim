add_executable(radar_pipeline_cli main.cpp)
target_link_libraries(radar_pipeline_cli PRIVATE
    radarcore::signal
    radarcore::processing
    radarcore::shape
)
