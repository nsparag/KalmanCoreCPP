# ============================================================
# KalmanCoreCPP - KF Examples
# ============================================================

add_executable(example_1d
    example_1d.cpp
)

target_link_libraries(example_1d
    PRIVATE
        KalmanCoreCPP::KF
)

target_compile_features(example_1d
    PRIVATE
        cxx_std_17
)

add_executable(example_2d
    example_2d.cpp
)

target_link_libraries(example_2d
    PRIVATE
        KalmanCoreCPP::KF
)

add_executable(example_3d
    example_3d.cpp
)

target_link_libraries(example_3d
    PRIVATE
        KalmanCoreCPP::KF
)

# ------------------------------------------------------------
# KITTI real-data case study
# ------------------------------------------------------------

add_subdirectory(kitti)
