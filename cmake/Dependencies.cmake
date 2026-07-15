# =============================================================================
# Dependencies for open-radar-sim
# =============================================================================
include_guard(GLOBAL)

include(FetchContent)

# -----------------------------------------------------------------------------
# Eigen3 (only required once a sub-component opts in)
# -----------------------------------------------------------------------------
# Eigen is reserved for future modules (e.g. Capon/MUSIC angle estimators in
# v0.5). It is not required by the v0.1 components, so we only resolve it on
# demand to keep first-time builds fast and offline-friendly.
function(radarcore_require_eigen)
    if(TARGET Eigen3::Eigen)
        return()
    endif()
    find_package(Eigen3 3.4 QUIET CONFIG)
    if(Eigen3_FOUND)
        message(STATUS "Eigen3 found via find_package: ${Eigen3_VERSION}")
        return()
    endif()
    message(STATUS "Eigen3 not found; fetching via FetchContent")
    FetchContent_Declare(
        eigen
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG        3.4.0
        GIT_SHALLOW    TRUE
    )
    set(EIGEN_BUILD_DOC      OFF CACHE BOOL "" FORCE)
    set(EIGEN_BUILD_TESTING  OFF CACHE BOOL "" FORCE)
    set(BUILD_TESTING        OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(eigen)
    if(NOT TARGET Eigen3::Eigen)
        add_library(Eigen3::Eigen ALIAS eigen)
    endif()
endfunction()

# -----------------------------------------------------------------------------
# GoogleTest (only if tests are enabled)
# -----------------------------------------------------------------------------
if(RADARCORE_BUILD_TESTS)
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG        v1.14.0
        GIT_SHALLOW    TRUE
    )
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
    # Suppress strict-warning errors that originate inside GoogleTest itself.
    # Our project-level -Werror should never fail a build because of a
    # transitive dependency we don't own.
    foreach(_t IN ITEMS gtest gtest_main gmock gmock_main)
        if(TARGET ${_t})
            if(MSVC)
                target_compile_options(${_t} PRIVATE /W0)
            else()
                target_compile_options(${_t} PRIVATE -w)
            endif()
        endif()
    endforeach()
endif()

# -----------------------------------------------------------------------------
# pybind11 (only if Python bindings are enabled)
# -----------------------------------------------------------------------------
if(RADARCORE_BUILD_PYTHON)
    FetchContent_Declare(
        pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git
        GIT_TAG        v2.13.6
        GIT_SHALLOW    TRUE
    )
    FetchContent_MakeAvailable(pybind11)
endif()
