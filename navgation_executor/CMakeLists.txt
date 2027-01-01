cmake_minimum_required(VERSION 3.12)
project(navigation_executor LANGUAGES CXX)

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
add_library(navigation_executor
  src/navigation_executor.cpp
  src/tick.cpp
)
target_compile_features(navigation_executor PUBLIC cxx_std_17)
target_include_directories(navigation_executor PUBLIC include ../include)
target_link_libraries(navigation_executor PUBLIC Eigen3::Eigen Threads::Threads)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  include(CTest)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    add_executable(navigation_executor_test test/navigation_executor_test.cpp)
    target_link_libraries(navigation_executor_test PRIVATE navigation_executor GTest::Main)
    include(GoogleTest)
    gtest_discover_tests(navigation_executor_test)
  endif()
endif()
