add_library(radar_c_api SHARED
    radar_c_api.cpp
)
add_library(radarcore::c_api ALIAS radar_c_api)

target_compile_definitions(radar_c_api PRIVATE RADAR_C_API_BUILD)

target_include_directories(radar_c_api PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(radar_c_api PRIVATE
    radarcore::signal
    radarcore::scene
)

set_target_properties(radar_c_api PROPERTIES
    OUTPUT_NAME    "radar_c_api"
    VERSION        ${PROJECT_VERSION}
    SOVERSION      ${PROJECT_VERSION_MAJOR}
    POSITION_INDEPENDENT_CODE ON
)
