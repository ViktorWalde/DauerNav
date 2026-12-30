cmake_minimum_required(VERSION 3.22)
project(dauernav_vehicle VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(dauernav_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(DAUERNAV_VEHICLE_WARNINGS
  -Wall
  -Wextra
  -Wpedantic
  -Werror
)

add_library(dauernav_vehicle_lib
  src/kinematics_node.cpp
  src/odometry_converter.cpp
)

target_compile_features(dauernav_vehicle_lib PUBLIC cxx_std_20)
set_target_properties(dauernav_vehicle_lib PROPERTIES
  CXX_STANDARD 20
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(dauernav_vehicle_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(dauernav_vehicle_lib PUBLIC
  dauernav_core::dauernav_core
)

ament_target_dependencies(dauernav_vehicle_lib PUBLIC
  geometry_msgs
  nav_msgs
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
)

target_compile_options(dauernav_vehicle_lib PRIVATE ${DAUERNAV_VEHICLE_WARNINGS})

add_executable(kinematics_node
  src/main.cpp
)

target_link_libraries(kinematics_node PRIVATE
  dauernav_vehicle_lib
)

target_compile_options(kinematics_node PRIVATE ${DAUERNAV_VEHICLE_WARNINGS})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(lifecycle_msgs REQUIRED)

  ament_add_gtest(kinematics_node_tests
    test/kinematics_node_tests.cpp
    test/odometry_converter_tests.cpp
  )
  if(TARGET kinematics_node_tests)
    target_link_libraries(kinematics_node_tests
      dauernav_vehicle_lib
    )
    ament_target_dependencies(kinematics_node_tests
      lifecycle_msgs
    )
    target_compile_options(kinematics_node_tests PRIVATE ${DAUERNAV_VEHICLE_WARNINGS})
  endif()
endif()

install(TARGETS dauernav_vehicle_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS kinematics_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
