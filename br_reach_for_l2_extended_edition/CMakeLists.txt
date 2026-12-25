cmake_minimum_required(VERSION 3.8)
project(br_reach_for_l2_extended_edition)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# AK1台の昇降 + damiao1台の推進(1ユニット)をPS4で動かすノード
add_executable(reach_300mm_damiao_patched src/reach_300mm_damiao_patched.cpp)
target_compile_features(reach_300mm_damiao_patched PUBLIC cxx_std_17)
target_include_directories(reach_300mm_damiao_patched PRIVATE include)
ament_target_dependencies(reach_300mm_damiao_patched common rclcpp std_msgs sensor_msgs)

install(TARGETS reach_300mm_damiao_patched DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # 書式はチームのテンプレート(.clang-format、インデント4)に合わせているので、
  # ROS の既定の書式の検査(uncrustify・cpplint)は外す。著作権表記の検査も、方針が決まるまで外す。
  # (br_swervedrive_extended_edition と同じ)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_lift_tools test/test_lift_tools.cpp)
  target_include_directories(test_lift_tools PRIVATE include)
  ament_add_gtest(test_drive_tools test/test_drive_tools.cpp)
  target_include_directories(test_drive_tools PRIVATE include)
endif()

ament_package()
