# ============================================================
# KalmanCoreCPP - common utilities
# ------------------------------------------------------------
# Independent library. No dependency on KF or EKF.
# Provides shared type definitions and utilities.
# ============================================================

add_library(kalmancore_common INTERFACE)

target_include_directories(kalmancore_common
    INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(kalmancore_common
    INTERFACE
        Eigen3::Eigen
)

add_library(KalmanCoreCPP::common ALIAS kalmancore_common)

# ------------------------------------------------------------
# Unit Tests
# ------------------------------------------------------------

if(BUILD_TESTS)
    add_subdirectory(tests)
endif()