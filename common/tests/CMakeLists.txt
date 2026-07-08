# ============================================================
# KalmanCoreCPP - common unit tests
# ============================================================

add_executable(test_types
    test_types.cpp
)

target_link_libraries(test_types
    PRIVATE
        KalmanCoreCPP::common
        GTest::gtest_main
)

target_compile_features(test_types
    PRIVATE
        cxx_std_17
)

include(GoogleTest)
gtest_discover_tests(test_types)