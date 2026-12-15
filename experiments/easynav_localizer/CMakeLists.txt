cmake_minimum_required(VERSION 3.16)
project(easynav_lidar_localization LANGUAGES C CXX)

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# The registration runs every scan: optimize it even without a build type, as
# lidar_localization_ros2 does.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_CXX_FLAGS "-O2 -g ${CMAKE_CXX_FLAGS}")
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_common REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_localizer REQUIRED)
find_package(easynav_sensors REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ndt_omp_ros2 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search registration)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(OpenMP)

# lidar_localization_core: the one lidar_localization_ros2 exports when it does
# (lidar_localization_ros2::lidar_localization_core), else compiled here from
# this repository's sources (an older lidar_localization_ros2 install).
find_package(lidar_localization_ros2 QUIET)
if(TARGET lidar_localization_ros2::lidar_localization_core)
  message(STATUS "easynav_lidar_localization: linking lidar_localization_ros2's exported core")
  add_library(lidarloc_easynav_core INTERFACE)
  target_link_libraries(lidarloc_easynav_core INTERFACE
    lidar_localization_ros2::lidar_localization_core)
else()
  message(STATUS "easynav_lidar_localization: compiling lidar_localization_core from sources")
  # The package directory resolved first, so that a workspace symlink to it works.
  get_filename_component(LIDARLOC_PACKAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
  get_filename_component(LIDARLOC_REPO_ROOT "${LIDARLOC_PACKAGE_DIR}/../.." ABSOLUTE)
  if(NOT EXISTS "${LIDARLOC_REPO_ROOT}/include/lidar_localization/core_c_api.h")
    message(FATAL_ERROR
      "lidar_localization_ros2 sources not found at ${LIDARLOC_REPO_ROOT}: build "
      "lidar_localization_ros2 first, or build this package from its place in the "
      "repository (experiments/easynav_localizer).")
  endif()
  set(LIDARLOC_CORE_SOURCES
    ${LIDARLOC_REPO_ROOT}/src/registration_engine.cpp
    ${LIDARLOC_REPO_ROOT}/src/scan_tracker.cpp
    ${LIDARLOC_REPO_ROOT}/src/local_reacquisition.cpp
    ${LIDARLOC_REPO_ROOT}/src/global_localization.cpp
    ${LIDARLOC_REPO_ROOT}/third_party/bbs3d/src/voxelmaps.cpp
    ${LIDARLOC_REPO_ROOT}/src/ndt_omp_instantiation.cpp
    ${LIDARLOC_REPO_ROOT}/src/core_c_api.cpp
  )
  set_source_files_properties(${LIDARLOC_REPO_ROOT}/third_party/bbs3d/src/voxelmaps.cpp
    PROPERTIES COMPILE_OPTIONS "-Wno-sign-compare")
  add_library(lidarloc_easynav_core STATIC ${LIDARLOC_CORE_SOURCES})
  set_target_properties(lidarloc_easynav_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(lidarloc_easynav_core PUBLIC
    ${LIDARLOC_REPO_ROOT}/include
    ${LIDARLOC_REPO_ROOT}/third_party/bbs3d/include
    ${PCL_INCLUDE_DIRS})
  if(TARGET ndt_omp_ros2::ndt_omp)
    target_link_libraries(lidarloc_easynav_core PUBLIC ndt_omp_ros2::ndt_omp)
  else()
    target_include_directories(lidarloc_easynav_core PUBLIC ${ndt_omp_ros2_INCLUDE_DIRS})
    target_link_libraries(lidarloc_easynav_core PUBLIC ${ndt_omp_ros2_LIBRARIES})
  endif()
  target_link_libraries(lidarloc_easynav_core PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen)
  if(OpenMP_CXX_FOUND)
    target_link_libraries(lidarloc_easynav_core PUBLIC OpenMP::OpenMP_CXX)
  endif()
endif()

add_library(${PROJECT_NAME} SHARED
  src/easynav_lidar_localization/LidarLocalizer.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  lidarloc_easynav_core
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_localizer::easynav_localizer
  easynav_sensors::easynav_sensors
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  tf2::tf2
  tf2_eigen::tf2_eigen
  tf2_ros::tf2_ros
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lidar_localizer test/test_lidar_localizer.cpp TIMEOUT 120)
  target_link_libraries(test_lidar_localizer ${PROJECT_NAME})
endif()

pluginlib_export_plugin_description_file(easynav_core easynav_lidar_localization_plugins.xml)

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})
ament_package()
