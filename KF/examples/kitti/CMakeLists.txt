# ============================================================
# KalmanCoreCPP - KITTI tracking example
# ------------------------------------------------------------
# Real-data case study: vehicle tracking on the KITTI tracking
# benchmark using the linear Kalman Filter.
# ============================================================

# --- KITTI label reader (small static library) --------------
add_library(kitti_reader
    src/KittiLabelReader.cpp
)

target_include_directories(kitti_reader
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(kitti_reader
    PUBLIC
        cxx_std_17
)

add_library(KalmanCoreCPP::Kitti ALIAS kitti_reader)

# --- Tests for the reader -----------------------------------
if(BUILD_TESTS)
    add_subdirectory(tests)
endif()

# --- Temporary driver to survey tracks ----------------------
add_executable(kitti_summarize
    src/summarize_main.cpp
)

target_link_libraries(kitti_summarize
    PRIVATE
        KalmanCoreCPP::Kitti
)

# --- KITTI tracking example ---------------------------------
add_executable(kitti_tracking
    src/example_kitti_tracking.cpp
)

target_link_libraries(kitti_tracking
    PRIVATE
        KalmanCoreCPP::Kitti
        KalmanCoreCPP::KF
)

target_compile_features(kitti_tracking
    PRIVATE
        cxx_std_17
)