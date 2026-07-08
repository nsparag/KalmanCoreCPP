# ============================================================
# KalmanCoreCPP - KF Module
# ------------------------------------------------------------
# Builds the Linear Kalman Filter as a static library.
# Depends on: kalmancore_common
# ============================================================

add_library(kalmancore_kf
    src/KalmanFilter.cpp
)

target_include_directories(kalmancore_kf
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(kalmancore_kf
    PUBLIC
        KalmanCoreCPP::common
)

target_compile_features(kalmancore_kf
    PUBLIC
        cxx_std_17
)

add_library(KalmanCoreCPP::KF ALIAS kalmancore_kf)

# ------------------------------------------------------------
# Examples
# ------------------------------------------------------------

if(BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# ------------------------------------------------------------
# Tests
# ------------------------------------------------------------

if(BUILD_TESTS)
    add_subdirectory(tests)
endif()