cmake_minimum_required(VERSION 3.20)
project(
    StateEstimation
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

include(CTest)

add_library(KalmanFilter SHARED src/KalmanFilter.cpp)
target_include_directories(KalmanFilter
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(KalmanFilter
    PUBLIC
        Eigen3::Eigen
)

add_library(ExtendedKalmanFilter SHARED src/ExtendedKalmanFilter.cpp)
target_include_directories(ExtendedKalmanFilter
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(ExtendedKalmanFilter
    PUBLIC
        Eigen3::Eigen
)

option(BUILD_TESTING "Enable testing and build tests" ON)

if(BUILD_TESTING)
    find_package(GTest REQUIRED)

    add_executable(KalmanFilterTests
        tests/TestKalmanFilter.cpp
    )

    target_link_libraries(KalmanFilterTests
        PRIVATE
            KalmanFilter
            GTest::gtest_main
    )

    add_executable(ExtendedKalmanFilterTests
        tests/TestExtendedKalmanFilter.cpp
    )

    target_link_libraries(ExtendedKalmanFilterTests
        PRIVATE
            ExtendedKalmanFilter
            GTest::gtest_main
    )

    include(GoogleTest)
    gtest_discover_tests(KalmanFilterTests)
    gtest_discover_tests(ExtendedKalmanFilterTests)
endif()