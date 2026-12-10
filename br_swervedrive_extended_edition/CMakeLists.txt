cmake_minimum_required(VERSION 3.8)
project(br_swervedrive_extended_edition)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 逆運動学・逆転の判定などの計算(gtest で確かめる)。
# 逆運動学は br_swervedrive から写した zakinema(SwerveDrive_IK)と matrix を使う。
# matrix.h が rclcpp・geometry_msgs のヘッダを読むので、その依存も付ける(ROS が動いていなくても計算はできる)
add_library(infinite_tools STATIC src/infinite_tools.cpp src/zakinema.cpp src/matrix.cpp)
target_include_directories(infinite_tools PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(infinite_tools PUBLIC cxx_std_17)
ament_target_dependencies(infinite_tools "rclcpp" "geometry_msgs")

# 独ステ4輪を PS4 で動かすノード(本体 infinite_drive_node.cpp + 部品 infinite_action.cpp)
add_executable(infinite_drive src/infinite_drive_node.cpp src/infinite_action.cpp)
target_compile_features(infinite_drive PUBLIC cxx_std_17)
ament_target_dependencies(infinite_drive "rclcpp" "std_msgs" "sensor_msgs")
target_link_libraries(infinite_drive infinite_tools)

install(TARGETS infinite_drive DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # 書式はチームのテンプレート(.clang-format、インデント4)に合わせているので、
  # ROS の既定の書式の検査(uncrustify・cpplint)は外す。著作権表記の検査も、方針が決まるまで外す。
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_infinite_tools test/test_infinite_tools.cpp)
  target_link_libraries(test_infinite_tools infinite_tools)
endif()

ament_package()
