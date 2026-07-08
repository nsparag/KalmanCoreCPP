# ============================================================
# KalmanCoreCPP
# Top-Level CMake Configuration
# ============================================================

cmake_minimum_required(VERSION 3.16)

project(
    KalmanCoreCPP
    VERSION 0.1.0
    DESCRIPTION "A reusable modern C++ library for Kalman filtering"
    LANGUAGES CXX
)

# ------------------------------------------------------------
# C++ Standard
# ------------------------------------------------------------

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ------------------------------------------------------------
# Build Options
# ------------------------------------------------------------

option(BUILD_EXAMPLES "Build example applications" OFF)
option(BUILD_TESTS "Build unit tests" OFF)

# ------------------------------------------------------------
# External Dependencies
# ------------------------------------------------------------

find_package(Eigen3 REQUIRED)

# ------------------------------------------------------------
# Testing Support
# ------------------------------------------------------------


if(BUILD_TESTS)
    enable_testing()

    include(FetchContent)

    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG        v1.14.0
    )

    # Prevent GoogleTest from overriding parent project's compiler/linker
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

    FetchContent_MakeAvailable(googletest)
endif()

# ------------------------------------------------------------
# Project Modules
# ------------------------------------------------------------

add_subdirectory(common)
add_subdirectory(KF)