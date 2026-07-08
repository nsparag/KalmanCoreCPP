# ============================================================
# KalmanCoreCPP - KF Unit Tests
# ============================================================

add_executable(test_kalman_filter
    test_kalman_filter.cpp
)

target_link_libraries(test_kalman_filter
    PRIVATE
        KalmanCoreCPP::KF
        GTest::gtest_main
)

target_compile_features(test_kalman_filter
    PRIVATE
        cxx_std_17
)

include(GoogleTest)
gtest_discover_tests(test_kalman_filter)


add_executable(test_example_1d_scenario
    test_example_1d_scenario.cpp
)

target_link_libraries(test_example_1d_scenario
    PRIVATE
        KalmanCoreCPP::KF
        GTest::gtest_main
)

target_compile_features(test_example_1d_scenario
    PRIVATE
        cxx_std_17
)

gtest_discover_tests(test_example_1d_scenario)


add_executable(test_example_2d_scenario
    test_example_2d_scenario.cpp
)

target_link_libraries(test_example_2d_scenario
    PRIVATE
        KalmanCoreCPP::KF
        GTest::gtest_main
)

target_compile_features(test_example_2d_scenario
    PRIVATE
        cxx_std_17
)

gtest_discover_tests(test_example_2d_scenario)

add_executable(test_example_3d_scenario
    test_example_3d_scenario.cpp
)

target_link_libraries(test_example_3d_scenario
    PRIVATE
        KalmanCoreCPP::KF
        GTest::gtest_main
)

target_compile_features(test_example_3d_scenario
    PRIVATE
        cxx_std_17
)

gtest_discover_tests(test_example_3d_scenario)