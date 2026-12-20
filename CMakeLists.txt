cmake_minimum_required(VERSION 3.20)
project(open_radar_sim
    VERSION 0.4.0
    DESCRIPTION "Educational FMCW radar simulator: signal -> 2D/3D FFT -> tracking, with 2D ray-tracing scene generator"
    LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Project-wide settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The static libraries are linked into the shared C API, which needs
# position-independent code on Linux.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Place all binaries in a predictable location (helps Windows DLL discovery
# and the Python bindings finding the shared library).
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(RADARCORE_BUILD_TESTS    "Build unit tests"             ON)
option(RADARCORE_BUILD_APPS     "Build CLI applications"       ON)
option(RADARCORE_BUILD_C_API    "Build C ABI shared library"   ON)
option(RADARCORE_BUILD_PYTHON   "Build Python bindings (pybind11)" OFF)
option(RADARCORE_WARNINGS_AS_ERRORS "Treat warnings as errors" OFF)

# ---------------------------------------------------------------------------
# Compiler warnings
# ---------------------------------------------------------------------------
if(MSVC)
    add_compile_options(/W4 /utf-8 /permissive-)
    add_compile_definitions(_USE_MATH_DEFINES)
    if(RADARCORE_WARNINGS_AS_ERRORS)
        add_compile_options(/WX)
    endif()
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion)
    if(RADARCORE_WARNINGS_AS_ERRORS)
        add_compile_options(-Werror)
    endif()
endif()

# ---------------------------------------------------------------------------
# Dependencies (Eigen, GoogleTest etc.)
# ---------------------------------------------------------------------------
list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(Dependencies)

# ---------------------------------------------------------------------------
# Subdirectories
# ---------------------------------------------------------------------------
add_subdirectory(src)

if(RADARCORE_BUILD_C_API)
    add_subdirectory(bindings/c)
endif()

if(RADARCORE_BUILD_APPS)
    # Signal processing demo: received waveform -> IQ mixing -> FFT -> peak detection
    add_subdirectory(apps/cli_signal)
    # 2D FFT demo: IQ synthesis -> Range FFT -> Doppler FFT -> Range-Doppler map
    add_subdirectory(apps/cli_2dfft)
    # Angle estimation demo: estimate azimuth from the phase difference of a 1TX/2RX ULA
    add_subdirectory(apps/cli_angle)
    # Main pipeline demo: signal synthesis -> FFT -> CFAR -> point cloud -> clustering -> shape tracking
    add_subdirectory(apps/cli_pipeline)
    # 4D imaging radar demo: MIMO virtual array -> azimuth + elevation -> 3D boxes
    add_subdirectory(apps/cli_imaging)
    # Alternative analysis method: 2D ray tracing
    add_subdirectory(apps/cli_raytrace)
endif()

if(RADARCORE_BUILD_PYTHON)
    add_subdirectory(bindings/python)
endif()

if(RADARCORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------
message(STATUS "")
message(STATUS "==== open-radar-sim configuration ====")
message(STATUS "  Version:           ${PROJECT_VERSION}")
message(STATUS "  Build type:        ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ standard:      ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build tests:       ${RADARCORE_BUILD_TESTS}")
message(STATUS "  Build apps:        ${RADARCORE_BUILD_APPS}")
message(STATUS "  Build C API:       ${RADARCORE_BUILD_C_API}")
message(STATUS "  Build Python:      ${RADARCORE_BUILD_PYTHON}")
message(STATUS "======================================")
message(STATUS "")
