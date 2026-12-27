cmake_minimum_required(VERSION 3.8)
project(br_reach_for_l2_complete_edition)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# 高さと角度・脚の順番・推進の判断などの計算(ROS に依存しない。gtest で確かめる)
add_library(reach_tools STATIC src/reach_tools.cpp)
target_include_directories(reach_tools PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(reach_tools PUBLIC cxx_std_17)

# 4ユニットを PS4 で動かすノード(本体 reach_300mm_complete_node.cpp + 部品 reach_action.cpp)
add_executable(reach_300mm_complete src/reach_300mm_complete_node.cpp src/reach_action.cpp)
target_compile_features(reach_300mm_complete PUBLIC cxx_std_17)
ament_target_dependencies(reach_300mm_complete "common" "rclcpp" "std_msgs" "sensor_msgs")
target_link_libraries(reach_300mm_complete reach_tools)

install(TARGETS reach_300mm_complete DESTINATION lib/${PROJECT_NAME})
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

  ament_add_gtest(test_reach_tools test/test_reach_tools.cpp)
  target_link_libraries(test_reach_tools reach_tools)
endif()

ament_package()
