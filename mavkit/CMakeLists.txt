cmake_minimum_required(VERSION 3.13)
project(mavkit LANGUAGES CXX)

find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS actionlib roscpp roslib mavros_msgs geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros)

if(NOT TARGET t_logger)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  add_subdirectory(../t_logger t_logger)
  install(TARGETS t_logger LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
endif()

add_library(mavkit
  src/callback.cpp
  src/control.cpp
  src/local_targets.cpp
  src/get.cpp
  src/maxt_mav_cb.cpp
  src/maxt_mav_con.cpp
  src/maxt_mav_request.cpp
  src/navigation_executor.cpp
  src/navigation.cpp
  src/package.cpp
  src/params.cpp
  src/pid.cpp
  src/reach_check.cpp
  src/set.cpp
  src/time.cpp
  src/transforms.cpp
  src/timer.cpp
)
add_library(mavkit::mavkit ALIAS mavkit)
target_compile_features(mavkit PUBLIC cxx_std_17)
target_include_directories(mavkit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${catkin_INCLUDE_DIRS}
)
target_link_libraries(mavkit PUBLIC
  t_logger Eigen3::Eigen ${catkin_LIBRARIES}
)
add_dependencies(mavkit ${catkin_EXPORTED_TARGETS})

# 任务接口使用宿主包生成的 Action 消息。
if(TARGET maxt_pkg_generate_messages_cpp)
  target_sources(mavkit PRIVATE src/guidance_client.cpp src/mission_topics.cpp src/planner_topics.cpp)
  add_dependencies(mavkit maxt_pkg_generate_messages_cpp)
endif()

install(TARGETS mavkit LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(DIRECTORY include/mavkit DESTINATION include)

if(CATKIN_ENABLE_TESTING AND TARGET gtest)
  add_executable(mavkit_navigation_test EXCLUDE_FROM_ALL test/navigation_executor.cpp)
  target_link_libraries(mavkit_navigation_test PRIVATE mavkit gtest)
  add_test(NAME mavkit_navigation COMMAND mavkit_navigation_test)
  add_executable(mavkit_local_targets_test EXCLUDE_FROM_ALL test/local_targets.cpp)
  target_link_libraries(mavkit_local_targets_test PRIVATE mavkit gtest)
  add_test(NAME mavkit_local_targets COMMAND mavkit_local_targets_test)
  if(TARGET tests)
    add_dependencies(tests mavkit_local_targets_test mavkit_navigation_test)
  endif()
endif()
