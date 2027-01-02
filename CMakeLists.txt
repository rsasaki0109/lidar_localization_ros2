cmake_minimum_required(VERSION 3.5)
project(lidar_localization_ros2 VERSION 1.16.1)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0074 NEW)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_CXX_FLAGS "-O2 -g ${CMAKE_CXX_FLAGS}")
endif()

# lidar_localization_core: the registration engine (registration_engine.hpp)
# and the C API over it (core_c_api.h), without ROS. The node links it; with
# LIDAR_LOCALIZATION_CORE_ONLY only it is built, for programs that localize
# without ROS 2 (docs/core.md): then only PCL, Eigen, OpenMP and the pclomp
# headers of ndt_omp_ros2 (NDT_OMP_ROS2_INCLUDE_DIR) are needed.
option(LIDAR_LOCALIZATION_CORE_ONLY "Build only lidar_localization_core, without ROS 2" OFF)
set(LIDAR_LOCALIZATION_CORE_SOURCES
  src/registration_engine.cpp
  src/scan_tracker.cpp
  src/local_reacquisition.cpp
  src/global_localization.cpp
  third_party/bbs3d/src/voxelmaps.cpp
  src/ndt_omp_instantiation.cpp
  src/core_c_api.cpp
)

# Defines lidar_localization_core; pclomp comes from the include directory or
# the link target given.
function(lidar_localization_add_core pclomp_include_dir pclomp_target)
  add_library(lidar_localization_core STATIC ${LIDAR_LOCALIZATION_CORE_SOURCES})
  set_target_properties(lidar_localization_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(lidar_localization_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bbs3d/include>"
    "$<INSTALL_INTERFACE:include>"
    ${PCL_INCLUDE_DIRS})
  # 3D-BBS's voxel maps (global_localization.hpp), kept unmodified: silence its
  # sign-compare warning.
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_source_files_properties(third_party/bbs3d/src/voxelmaps.cpp
      PROPERTIES COMPILE_OPTIONS "-Wno-sign-compare")
  endif()
  if(pclomp_include_dir)
    target_include_directories(lidar_localization_core PUBLIC "${pclomp_include_dir}")
  endif()
  if(pclomp_target)
    target_link_libraries(lidar_localization_core PUBLIC ${pclomp_target})
  endif()
  target_link_libraries(lidar_localization_core PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen)
  if(OpenMP_CXX_FOUND)
    target_link_libraries(lidar_localization_core PUBLIC OpenMP::OpenMP_CXX)
  endif()
  if(small_gicp_FOUND)
    target_compile_definitions(lidar_localization_core PUBLIC LIDAR_LOCALIZATION_HAVE_SMALL_GICP=1)
    target_link_libraries(lidar_localization_core PUBLIC small_gicp::small_gicp)
  endif()
endfunction()

# The C API from a C program (test/test_core_c_api.c), the map-distance
# prefilter (test/test_map_distance_filter.cpp), the exclusion of detected objects
# (test/test_dynamic_object_exclusion.cpp), the scan tracker
# (test/test_scan_tracker.cpp) and a map too sparse for NDT
# (test/test_sparse_map.cpp), in both builds.
function(lidar_localization_add_core_c_api_test)
  add_executable(test_core_c_api test/test_core_c_api.c)
  set_target_properties(test_core_c_api PROPERTIES LINKER_LANGUAGE CXX)
  target_link_libraries(test_core_c_api lidar_localization_core m)
  add_test(NAME core_c_api COMMAND test_core_c_api)
  set_tests_properties(core_c_api PROPERTIES TIMEOUT 60)
  add_executable(test_map_distance_filter test/test_map_distance_filter.cpp)
  target_link_libraries(test_map_distance_filter lidar_localization_core)
  add_test(NAME map_distance_filter COMMAND test_map_distance_filter)
  set_tests_properties(map_distance_filter PROPERTIES TIMEOUT 60)
  add_executable(test_ndt_neighbor_search test/test_ndt_neighbor_search.cpp)
  target_link_libraries(test_ndt_neighbor_search lidar_localization_core)
  add_test(NAME ndt_neighbor_search COMMAND test_ndt_neighbor_search)
  set_tests_properties(ndt_neighbor_search PROPERTIES TIMEOUT 60)
  add_executable(test_dynamic_object_exclusion test/test_dynamic_object_exclusion.cpp)
  target_link_libraries(test_dynamic_object_exclusion lidar_localization_core)
  add_test(NAME dynamic_object_exclusion COMMAND test_dynamic_object_exclusion)
  set_tests_properties(dynamic_object_exclusion PROPERTIES TIMEOUT 60)
  add_executable(test_scan_tracker test/test_scan_tracker.cpp)
  target_link_libraries(test_scan_tracker lidar_localization_core)
  add_test(NAME scan_tracker COMMAND test_scan_tracker)
  set_tests_properties(scan_tracker PROPERTIES TIMEOUT 60)
  add_executable(test_sparse_map test/test_sparse_map.cpp)
  target_link_libraries(test_sparse_map lidar_localization_core)
  add_test(NAME sparse_map COMMAND test_sparse_map)
  set_tests_properties(sparse_map PROPERTIES TIMEOUT 60)
endfunction()

# The core's headers (with 3D-BBS's, which global_localization.hpp includes) and
# 3D-BBS's MIT notice, in both builds.
# (install(FILES), not install(DIRECTORY): test_rviz_config reads the latter.)
function(lidar_localization_install_core_headers)
  file(GLOB LIDAR_LOCALIZATION_CORE_HEADERS
    ${CMAKE_CURRENT_SOURCE_DIR}/include/lidar_localization/*.hpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/lidar_localization/*.h)
  install(FILES ${LIDAR_LOCALIZATION_CORE_HEADERS} DESTINATION include/lidar_localization)
  install(FILES third_party/bbs3d/include/cpu_bbs3d/voxelmaps.hpp DESTINATION include/cpu_bbs3d)
  install(FILES third_party/bbs3d/include/discrete_transformation/discrete_transformation.hpp
    DESTINATION include/discrete_transformation)
  install(FILES third_party/bbs3d/LICENSE third_party/bbs3d/README.md
    DESTINATION share/lidar_localization_core/third_party/bbs3d)
endfunction()

# lidarloc_align_batch: many (scan, guess) alignments against one map through
# the C API, for scripts/check_map_for_localization.py (docs/map_check.md).
function(lidar_localization_add_align_batch)
  add_executable(lidarloc_align_batch src/lidarloc_align_batch.cpp)
  target_link_libraries(lidarloc_align_batch lidar_localization_core)
endfunction()

if(LIDAR_LOCALIZATION_CORE_ONLY)
  find_package(PCL REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(OpenMP)
  find_package(small_gicp QUIET CONFIG)
  find_path(NDT_OMP_ROS2_INCLUDE_DIR pclomp/ndt_omp.h
    HINTS "${NDT_OMP_ROS2_SOURCE_DIR}/include")
  if(NOT NDT_OMP_ROS2_INCLUDE_DIR)
    message(FATAL_ERROR
      "pclomp headers not found: set NDT_OMP_ROS2_SOURCE_DIR to an ndt_omp_ros2 checkout")
  endif()
  lidar_localization_add_core("${NDT_OMP_ROS2_INCLUDE_DIR}" "")
  install(TARGETS lidar_localization_core ARCHIVE DESTINATION lib)
  lidar_localization_add_align_batch()
  install(TARGETS lidarloc_align_batch RUNTIME DESTINATION bin)
  lidar_localization_install_core_headers()
  include(CTest)
  if(BUILD_TESTING)
    lidar_localization_add_core_c_api_test()
  endif()
  return()
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(ament_cmake REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs  REQUIRED)
find_package(tf2_sensor_msgs  REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ndt_omp_ros2 REQUIRED)
# Optional. The ROS vendor package (ros-<distro>-small-gicp-vendor) installs
# small_gicp under its own prefix and adds that prefix to CMAKE_PREFIX_PATH.
find_package(small_gicp_vendor QUIET)
find_package(small_gicp QUIET CONFIG)
# Detected objects to exclude from registration (dynamic_objects_topic); without
# vision_msgs the node builds and warns when the topic is set.
find_package(vision_msgs QUIET)
find_package(nav2_util QUIET)
find_package(bondcpp QUIET)
find_package(OpenMP)
# Optional: enables the compiled C++ BBS backend (bbs_cpp) for the global
# localization node. QUIET so a checkout without pybind11 still builds and the
# node falls back to the pure-Python search.
find_package(pybind11 QUIET)

if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()


if(TARGET ndt_omp_ros2::ndt_omp)
  lidar_localization_add_core("" ndt_omp_ros2::ndt_omp)
else()
  lidar_localization_add_core("${ndt_omp_ros2_INCLUDE_DIRS}" "${ndt_omp_ros2_LIBRARIES}")
endif()

add_library(lidar_localization_component SHARED
  src/component_lifecycle.cpp
  src/component_parameters.cpp
  src/component_subscribers.cpp
  src/component_scan_preparation.cpp
  src/component_alignment.cpp
  src/component_local_reacquisition.cpp
  src/component_prediction_state.cpp
  src/component_pose_backend.cpp
  src/component_pose_publisher.cpp
  src/component_reinit_recovery.cpp
  src/component_diagnostics.cpp
  src/component_health.cpp
  src/component_dynamic_objects.cpp
)
# The core first: its NDT_OMP and GICP_OMP instantiations (ndt_omp_instantiation.cpp)
# are linked before libndt_omp.
target_link_libraries(lidar_localization_component lidar_localization_core Eigen3::Eigen)

ament_target_dependencies(lidar_localization_component
  rclcpp
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  tf2_eigen
  diagnostic_msgs
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  pcl_conversions
  ndt_omp_ros2
)

if(small_gicp_FOUND)
  target_compile_definitions(lidar_localization_component PUBLIC LIDAR_LOCALIZATION_HAVE_SMALL_GICP=1)
  target_link_libraries(lidar_localization_component small_gicp::small_gicp)
  message(STATUS "small_gicp support enabled (SMALL_GICP, SMALL_VGICP)")
endif()

if(vision_msgs_FOUND)
  target_compile_definitions(lidar_localization_component PUBLIC LIDAR_LOCALIZATION_HAVE_VISION_MSGS=1)
  ament_target_dependencies(lidar_localization_component vision_msgs)
  message(STATUS "vision_msgs found: dynamic_objects_topic enabled")
else()
  message(WARNING "vision_msgs not found: dynamic_objects_topic is unavailable")
endif()

if(nav2_util_FOUND AND bondcpp_FOUND)
  target_compile_definitions(lidar_localization_component PUBLIC LIDAR_LOCALIZATION_HAVE_NAV2_BOND=1)
  ament_target_dependencies(lidar_localization_component nav2_util bondcpp)
  message(STATUS "Nav2 bond support enabled")
endif()



include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${lifecycle_msgs_INCLUDE_DIRS}
  ${rclcpp_lifecycle_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS})

add_executable(lidar_localization_node src/lidar_localization_node.cpp)
target_link_libraries(lidar_localization_node
  lidar_localization_component
  ${PCL_LIBRARIES}
  ${rclcpp_lifecycle_LIBRARIES}
  ${std_msgs_LIBRARIES}
)

add_executable(relocalization_ndt_score_jobs src/relocalization_ndt_score_jobs.cpp)
ament_target_dependencies(relocalization_ndt_score_jobs
  ndt_omp_ros2
)
target_link_libraries(relocalization_ndt_score_jobs
  -Wl,--start-group
  ${ndt_omp_ros2_LIBRARIES}
  ${PCL_LIBRARIES}
  -Wl,--end-group
)
add_executable(generate_occupancy_map_from_pcd src/generate_occupancy_map_from_pcd.cpp)
target_include_directories(generate_occupancy_map_from_pcd PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(generate_occupancy_map_from_pcd ${PCL_LIBRARIES})

link_directories(
  ${PCL_LIBRARY_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

ament_export_libraries(lidar_localization_component)

lidar_localization_add_align_batch()

install(TARGETS
  lidar_localization_node
  lidarloc_align_batch
  relocalization_ndt_score_jobs
  generate_occupancy_map_from_pcd
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  lidar_localization_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# lidar_localization_core for other packages (docs/core.md):
#   find_package(lidar_localization_ros2 REQUIRED)
#   target_link_libraries(my_target lidar_localization_ros2::lidar_localization_core)
install(TARGETS lidar_localization_core
  EXPORT export_lidar_localization_core
  ARCHIVE DESTINATION lib)
lidar_localization_install_core_headers()
ament_export_targets(export_lidar_localization_core)
ament_export_dependencies(ndt_omp_ros2 PCL Eigen3)
if(OpenMP_CXX_FOUND)
  ament_export_dependencies(OpenMP)
endif()
if(small_gicp_FOUND)
  # The vendor package puts small_gicp's prefix on CMAKE_PREFIX_PATH first.
  if(small_gicp_vendor_FOUND)
    ament_export_dependencies(small_gicp_vendor)
  endif()
  ament_export_dependencies(small_gicp)
endif()

# Keep the installed CLI surface grouped by purpose. The flat scripts directory
# and command names remain stable for ros2 run and downstream documentation.
set(LIDAR_LOCALIZATION_CONFIG_SCRIPTS
  scripts/check_lidar_localization_bringup.py
  scripts/check_mid360_legged_bringup.py
  scripts/create_lidar_localization_config.py
  scripts/localization_status_model.py
  scripts/localization_status_node.py
  scripts/quickstart.py
  scripts/quickstart_model.py
  scripts/send_nav2_goal.py
  scripts/startup_initialization_node.py
  scripts/watch_alignment.py
  scripts/watch_startup.py)

set(LIDAR_LOCALIZATION_DATA_SCRIPTS
  scripts/augment_pointcloud_intensity.py
  scripts/check_map_for_localization.py
  scripts/check_map_update.py
  scripts/run_koide_public_bag.py
  scripts/tum_trajectory_to_pose_reference_csv.py
  scripts/tum_trajectory_to_pose_reference_csv_for_rosbag2.py)

set(LIDAR_LOCALIZATION_ROS_ADAPTER_SCRIPTS
  scripts/start_lifecycle_node.py
  scripts/publish_cmd_vel_odom.py
  scripts/publish_identity_odom.py
  scripts/publish_odom_from_localization.py
  scripts/publish_odom_from_twist.py
  scripts/publish_pose_from_odom.py
  scripts/relay_localization_inputs_with_current_stamp.py
  scripts/record_hdl_localization_outputs.py)

set(LIDAR_LOCALIZATION_RECOVERY_SCRIPTS
  scripts/g2_candidate_registration_rank_policy.py
  scripts/global_localization_node.py
  scripts/global_localization_query.py
  scripts/inject_koide_kidnap_initialpose.py
  scripts/localization_safety_gate.py
  scripts/localization_safety_gate_policy.py
  scripts/make_bbs_relocalization_attempts.py
  scripts/make_route_grid_relocalization_attempts.py
  scripts/publish_relocalization_reset_commands.py
  scripts/reinitialization_supervisor_node.py
  scripts/reinitialization_supervisor_policy.py
  scripts/republish_initialpose_on_reinit.py)

install(PROGRAMS
  ${LIDAR_LOCALIZATION_CONFIG_SCRIPTS}
  ${LIDAR_LOCALIZATION_DATA_SCRIPTS}
  ${LIDAR_LOCALIZATION_ROS_ADAPTER_SCRIPTS}
  ${LIDAR_LOCALIZATION_RECOVERY_SCRIPTS}
  DESTINATION lib/${PROJECT_NAME})

# The dynamic-obstacle injector stays with the benchmark tools that drive it
# (run_benchmark.py --inject, its tests); installed for ros2 run and
# launch/dynamic_obstacles.launch.py. It imports only numpy and ROS.
install(PROGRAMS
  tools/benchmark/dynamic_obstacles.py
  DESTINATION lib/${PROJECT_NAME})

# The map-difference object detector (docs/perception.md): a node that publishes
# vision_msgs/Detection3DArray. It imports its helpers from dynamic_obstacles.py,
# installed beside it, and needs vision_msgs 4 (Humble, Jazzy) at run time only.
install(PROGRAMS
  tools/perception/map_diff_object_detector.py
  DESTINATION lib/${PROJECT_NAME})

# The map change detector (docs/perception.md, "Where the map no longer matches"):
# imports its map index from map_diff_object_detector.py, installed beside it.
install(PROGRAMS
  tools/perception/map_change_detector.py
  DESTINATION lib/${PROJECT_NAME})

# Shared pure-Python helper module imported by installed scripts and the
# runtime global-localization nodes from the same directory.
install(FILES
  scripts/argparse_compat.py
  scripts/bag_imu_units.py
  scripts/relocalization_attempt_common.py
  scripts/koide_public_bag.py
  scripts/replay_session.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES
  tools/readme_media/koide_outdoor_hard_02b_online.yaml
  tools/readme_media/koide_outdoor_hard_02b_online_rko.yaml
  tools/readme_media/koide_reliable_points_qos.yaml
  DESTINATION share/${PROJECT_NAME}/public_bag)

install(DIRECTORY
  scripts/lidar_localization_mid360
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

# Optional compiled BBS backend. Installed next to the Python scripts in
# lib/${PROJECT_NAME} so global_localization_node.py (which sys.path.inserts its
# own directory) can `import bbs_cpp`. Off the critical path: when pybind11 is
# absent the module simply is not built and the node uses the Python search.
# pybind11's new-tools pybind11_add_module() needs FindPython's
# python3_add_library, which is only defined when the Development.Module
# component is found (the top-level find_package above asks for Interpreter only).
# CMake before 3.18 (3.16 on Foxy) has no Development.Module component; the
# pybind11 2.5 there uses its classic tools, which only need the headers.
if(CMAKE_VERSION VERSION_LESS 3.18)
  find_package(Python3 QUIET COMPONENTS Interpreter Development)
  set(lidar_localization_python_dev_FOUND ${Python3_Development_FOUND})
else()
  find_package(Python3 QUIET COMPONENTS Interpreter Development.Module)
  set(lidar_localization_python_dev_FOUND ${Python3_Development.Module_FOUND})
endif()
if(pybind11_FOUND AND lidar_localization_python_dev_FOUND)
  pybind11_add_module(bbs_cpp src/bbs_pybind.cpp)
  target_include_directories(bbs_cpp PRIVATE include)
  target_compile_features(bbs_cpp PRIVATE cxx_std_17)
  # On ARM the compiler fuses a multiply and an add into one rounding, which moves a
  # point on a cell border to the next cell, away from what the Python search counts.
  target_compile_options(bbs_cpp PRIVATE -ffp-contract=off)
  install(TARGETS bbs_cpp
    LIBRARY DESTINATION lib/${PROJECT_NAME})
  set(BBS_CPP_BACKEND_BUILT TRUE)
  message(STATUS "lidar_localization: building optional bbs_cpp pybind11 backend")

  pybind11_add_module(g2_ndt_score src/g2_ndt_score_pybind.cpp)
  target_compile_features(g2_ndt_score PRIVATE cxx_std_17)
  # ndt_omp_ros2 switched from ament_export_include_directories to exported
  # targets (buildfarm-ready humble HEAD), so ndt_omp_ros2_INCLUDE_DIRS is no
  # longer populated. Link the exported ndt_omp target when available so the
  # pclomp headers propagate under both export styles. pybind11_add_module uses
  # the keyword target_link_libraries signature, so ament_target_dependencies
  # (plain signature) must not be used here.
  if(TARGET ndt_omp_ros2::ndt_omp)
    target_link_libraries(g2_ndt_score PRIVATE ndt_omp_ros2::ndt_omp ${PCL_LIBRARIES})
  else()
    target_include_directories(g2_ndt_score PRIVATE
      include
      ${PCL_INCLUDE_DIRS}
      ${ndt_omp_ros2_INCLUDE_DIRS})
    target_link_libraries(g2_ndt_score PRIVATE
      ${ndt_omp_ros2_LIBRARIES}
      ${PCL_LIBRARIES})
  endif()
  install(TARGETS g2_ndt_score
    LIBRARY DESTINATION lib/${PROJECT_NAME})
  set(G2_NDT_SCORE_BUILT TRUE)
  message(STATUS "lidar_localization: building optional g2_ndt_score pybind11 backend")

  # Optional G2 engine global_search_engine=bbs3d: a 3D branch-and-bound over the
  # voxel maps of 3D-BBS (MIT, vendored in third_party/bbs3d). Needs nothing
  # beyond PCL, Eigen and the Boost hash headers PCL already brings; OpenMP is used
  # when found. Built whenever pybind11 is; without it the node logs an error and
  # answers with the 2D search.
  include(CheckIncludeFileCXX)
  set(CMAKE_REQUIRED_INCLUDES ${PCL_INCLUDE_DIRS})
  check_include_file_cxx("boost/functional/hash/hash.hpp" LIDAR_LOCALIZATION_HAVE_BOOST_HASH)
  unset(CMAKE_REQUIRED_INCLUDES)
  if(LIDAR_LOCALIZATION_HAVE_BOOST_HASH)
    add_library(bbs3d_voxelmaps STATIC third_party/bbs3d/src/voxelmaps.cpp)
    set_target_properties(bbs3d_voxelmaps PROPERTIES POSITION_INDEPENDENT_CODE ON)
    # Upstream code, kept unmodified: silence its sign-compare warning.
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(bbs3d_voxelmaps PRIVATE -Wno-sign-compare)
    endif()
    target_include_directories(bbs3d_voxelmaps PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bbs3d/include>
      ${PCL_INCLUDE_DIRS})
    target_link_libraries(bbs3d_voxelmaps PUBLIC Eigen3::Eigen)
    pybind11_add_module(bbs3d_cpp src/bbs3d_pybind.cpp)
    target_compile_features(bbs3d_cpp PRIVATE cxx_std_17)
    target_include_directories(bbs3d_cpp PRIVATE include ${PCL_INCLUDE_DIRS})
    target_link_libraries(bbs3d_cpp PRIVATE bbs3d_voxelmaps ${PCL_LIBRARIES})
    if(OpenMP_CXX_FOUND)
      target_link_libraries(bbs3d_cpp PRIVATE OpenMP::OpenMP_CXX)
    endif()
    install(TARGETS bbs3d_cpp
      LIBRARY DESTINATION lib/${PROJECT_NAME})
    # The module carries 3D-BBS code: ship its MIT notice with it.
    install(FILES third_party/bbs3d/LICENSE third_party/bbs3d/README.md
      DESTINATION "share/${PROJECT_NAME}/third_party/bbs3d")
    set(BBS3D_CPP_BUILT TRUE)
    message(STATUS "lidar_localization: building optional bbs3d_cpp (G2 engine bbs3d)")
  else()
    message(STATUS "lidar_localization: Boost hash headers not found; bbs3d_cpp (G2 engine bbs3d) disabled")
  endif()
else()
  message(STATUS "lidar_localization: pybind11/Python3 Development.Module not found; bbs_cpp backend disabled (Python fallback)")
endif()

install(DIRECTORY
  launch
  docs
  experiments
  param
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(Threads REQUIRED)
  link_libraries(Eigen3::Eigen)
  add_executable(test_glim_prior_map_factor_policy
    test/test_glim_prior_map_factor_policy.cpp)
  target_include_directories(test_glim_prior_map_factor_policy PRIVATE
    experiments/glim_prior_map_localizer/include)
  add_test(
    NAME glim_prior_map_factor_policy
    COMMAND test_glim_prior_map_factor_policy
  )

  add_executable(test_glim_map_odom_policy
    test/test_glim_map_odom_policy.cpp)
  target_include_directories(test_glim_map_odom_policy PRIVATE
    experiments/glim_prior_map_localizer/include)
  add_test(
    NAME glim_map_odom_policy
    COMMAND test_glim_map_odom_policy
  )

  add_executable(test_glim_prior_map_ply_loader
    test/test_glim_prior_map_ply_loader.cpp)
  target_include_directories(test_glim_prior_map_ply_loader PRIVATE
    experiments/glim_prior_map_localizer/include)
  add_test(
    NAME glim_prior_map_ply_loader
    COMMAND test_glim_prior_map_ply_loader
  )

  add_executable(test_registration_seed_policy
    test/test_registration_seed_policy.cpp)
  target_include_directories(test_registration_seed_policy PRIVATE
    include)
  add_test(
    NAME registration_seed_policy
    COMMAND test_registration_seed_policy
  )

  add_executable(test_registration_cloud_keep_alive_policy
    test/test_registration_cloud_keep_alive_policy.cpp)
  target_include_directories(test_registration_cloud_keep_alive_policy PRIVATE
    include)
  add_test(
    NAME registration_cloud_keep_alive_policy
    COMMAND test_registration_cloud_keep_alive_policy
  )

  add_executable(test_runtime_health_monitor
    test/test_runtime_health_monitor.cpp)
  target_include_directories(test_runtime_health_monitor PRIVATE
    include)
  add_test(
    NAME runtime_health_monitor
    COMMAND test_runtime_health_monitor
  )

  add_executable(test_scan_admission_policy
    test/test_scan_admission_policy.cpp)
  target_include_directories(test_scan_admission_policy PRIVATE
    include)
  add_test(
    NAME scan_admission_policy
    COMMAND test_scan_admission_policy
  )

  add_executable(test_odom_integration_policy
    test/test_odom_integration_policy.cpp)
  target_include_directories(test_odom_integration_policy PRIVATE
    include ${EIGEN3_INCLUDE_DIRS})
  ament_target_dependencies(test_odom_integration_policy
    geometry_msgs)
  add_test(
    NAME odom_integration_policy
    COMMAND test_odom_integration_policy
  )

  add_executable(test_initial_pose_admission_policy
    test/test_initial_pose_admission_policy.cpp)
  target_include_directories(test_initial_pose_admission_policy PRIVATE
    include)
  ament_target_dependencies(test_initial_pose_admission_policy
    geometry_msgs)
  add_test(
    NAME initial_pose_admission_policy
    COMMAND test_initial_pose_admission_policy
  )

  add_executable(test_ndt_initializer_policy
    test/test_ndt_initializer_policy.cpp)
  target_include_directories(test_ndt_initializer_policy PRIVATE
    include)
  add_test(
    NAME ndt_initializer_policy
    COMMAND test_ndt_initializer_policy
  )

  add_executable(test_registration_backend_policy
    test/test_registration_backend_policy.cpp)
  target_include_directories(test_registration_backend_policy PRIVATE
    include)
  add_test(
    NAME registration_backend_policy
    COMMAND test_registration_backend_policy
  )

  add_executable(test_registration_localizability_policy
    test/test_registration_localizability_policy.cpp)
  target_include_directories(test_registration_localizability_policy PRIVATE
    include)
  add_test(
    NAME registration_localizability_policy
    COMMAND test_registration_localizability_policy
  )

  add_executable(test_alignment_diagnostics_policy
    test/test_alignment_diagnostics_policy.cpp)
  target_include_directories(test_alignment_diagnostics_policy PRIVATE
    include)
  add_test(
    NAME alignment_diagnostics_policy
    COMMAND test_alignment_diagnostics_policy
  )

  add_executable(test_alignment_failure_taxonomy
    test/test_alignment_failure_taxonomy.cpp)
  target_include_directories(test_alignment_failure_taxonomy PRIVATE
    include)
  add_test(
    NAME alignment_failure_taxonomy
    COMMAND test_alignment_failure_taxonomy
  )

  add_executable(test_alignment_diagnostic_ros_adapter
    test/test_alignment_diagnostic_ros_adapter.cpp)
  target_include_directories(test_alignment_diagnostic_ros_adapter PRIVATE
    include)
  ament_target_dependencies(test_alignment_diagnostic_ros_adapter
    diagnostic_msgs)
  add_test(
    NAME alignment_diagnostic_ros_adapter
    COMMAND test_alignment_diagnostic_ros_adapter
  )

  add_executable(test_alignment_status_policy
    test/test_alignment_status_policy.cpp)
  target_include_directories(test_alignment_status_policy PRIVATE
    include)
  add_test(
    NAME alignment_status_policy
    COMMAND test_alignment_status_policy
  )

  add_executable(test_alignment_attempt_policy
    test/test_alignment_attempt_policy.cpp)
  target_include_directories(test_alignment_attempt_policy PRIVATE
    include)
  target_link_libraries(test_alignment_attempt_policy
    Eigen3::Eigen)
  add_test(
    NAME alignment_attempt_policy
    COMMAND test_alignment_attempt_policy
  )

  add_executable(test_alignment_retry_policy
    test/test_alignment_retry_policy.cpp)
  target_include_directories(test_alignment_retry_policy PRIVATE
    include)
  add_test(
    NAME alignment_retry_policy
    COMMAND test_alignment_retry_policy
  )

  add_executable(test_alignment_pipeline_policy
    test/test_alignment_pipeline_policy.cpp)
  target_include_directories(test_alignment_pipeline_policy PRIVATE
    include)
  target_link_libraries(test_alignment_pipeline_policy
    Eigen3::Eigen)
  add_test(
    NAME alignment_pipeline_policy
    COMMAND test_alignment_pipeline_policy
  )

  add_executable(test_registration_observation_policy
    test/test_registration_observation_policy.cpp)
  target_include_directories(test_registration_observation_policy PRIVATE
    include)
  target_link_libraries(test_registration_observation_policy
    Eigen3::Eigen)
  add_test(
    NAME registration_observation_policy
    COMMAND test_registration_observation_policy
  )

  add_executable(test_pose_backend_selection_policy
    test/test_pose_backend_selection_policy.cpp)
  target_include_directories(test_pose_backend_selection_policy PRIVATE
    include)
  add_test(
    NAME pose_backend_selection_policy
    COMMAND test_pose_backend_selection_policy
  )

  add_executable(test_pose_backend_result_policy
    test/test_pose_backend_result_policy.cpp)
  target_include_directories(test_pose_backend_result_policy PRIVATE
    include)
  target_link_libraries(test_pose_backend_result_policy
    Eigen3::Eigen)
  add_test(
    NAME pose_backend_result_policy
    COMMAND test_pose_backend_result_policy
  )

  add_executable(test_imu_preintegration_guard_policy
    test/test_imu_preintegration_guard_policy.cpp)
  target_include_directories(test_imu_preintegration_guard_policy PRIVATE
    include)
  add_test(
    NAME imu_preintegration_guard_policy
    COMMAND test_imu_preintegration_guard_policy
  )

  add_executable(test_imu_preintegration_diagnostics_policy
    test/test_imu_preintegration_diagnostics_policy.cpp)
  target_include_directories(test_imu_preintegration_diagnostics_policy PRIVATE
    include)
  add_test(
    NAME imu_preintegration_diagnostics_policy
    COMMAND test_imu_preintegration_diagnostics_policy
  )

  add_executable(test_imu_seed_consistency_policy
    test/test_imu_seed_consistency_policy.cpp)
  target_include_directories(test_imu_seed_consistency_policy PRIVATE
    include)
  add_test(
    NAME imu_seed_consistency_policy
    COMMAND test_imu_seed_consistency_policy
  )

  add_executable(test_imu_queue_policy
    test/test_imu_queue_policy.cpp)
  target_include_directories(test_imu_queue_policy PRIVATE
    include ${EIGEN3_INCLUDE_DIRS})
  target_link_libraries(test_imu_queue_policy
    Eigen3::Eigen)
  add_test(
    NAME imu_queue_policy
    COMMAND test_imu_queue_policy
  )

  add_executable(test_imu_initialization_policy
    test/test_imu_initialization_policy.cpp)
  target_include_directories(test_imu_initialization_policy PRIVATE
    include ${EIGEN3_INCLUDE_DIRS})
  target_link_libraries(test_imu_initialization_policy
    Eigen3::Eigen)
  add_test(
    NAME imu_initialization_policy
    COMMAND test_imu_initialization_policy
  )

  add_executable(test_deskew_readiness_policy
    test/test_deskew_readiness_policy.cpp)
  target_include_directories(test_deskew_readiness_policy PRIVATE
    include)
  add_test(
    NAME deskew_readiness_policy
    COMMAND test_deskew_readiness_policy
  )

  add_executable(test_continuous_time_deskew_policy
    test/test_continuous_time_deskew_policy.cpp)
  target_include_directories(test_continuous_time_deskew_policy PRIVATE
    include ${EIGEN3_INCLUDE_DIRS})
  target_link_libraries(test_continuous_time_deskew_policy
    Eigen3::Eigen)
  add_test(
    NAME continuous_time_deskew_policy
    COMMAND test_continuous_time_deskew_policy
  )

  add_executable(test_imu_pose_history_deskew
    test/test_imu_pose_history_deskew.cpp)
  target_include_directories(test_imu_pose_history_deskew PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_imu_pose_history_deskew
    ${PCL_LIBRARIES})
  add_test(
    NAME imu_pose_history_deskew
    COMMAND test_imu_pose_history_deskew
  )

  add_executable(test_localizability_policy
    test/test_localizability_policy.cpp)
  target_include_directories(test_localizability_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_localizability_policy
    ${PCL_LIBRARIES})
  add_test(
    NAME localizability_policy
    COMMAND test_localizability_policy
  )

  add_executable(test_imu_preintegration
    test/test_imu_preintegration.cpp)
  # Unlike the guard-policy header, imu_preintegration.hpp pulls in Eigen (via
  # so3_utils.hpp), so the Eigen include path must be explicit here -- it reaches
  # the global include path only indirectly via PCL on some distros (Jazzy) and
  # not others (Humble).
  target_include_directories(test_imu_preintegration PRIVATE
    include ${EIGEN3_INCLUDE_DIRS})
  add_test(
    NAME imu_preintegration
    COMMAND test_imu_preintegration
  )


  add_executable(test_twist_gtsam_smoother
    test/test_twist_gtsam_smoother.cpp)
  target_include_directories(test_twist_gtsam_smoother PRIVATE
    include ${EIGEN3_INCLUDE_DIRS})
  add_test(
    NAME twist_gtsam_smoother
    COMMAND test_twist_gtsam_smoother
  )

  add_executable(test_bbs_branch_and_bound
    test/test_bbs_branch_and_bound.cpp)
  # The test includes bbs_golden_fixtures.inc from the test/ directory.
  target_include_directories(test_bbs_branch_and_bound PRIVATE
    include test)
  add_test(
    NAME bbs_branch_and_bound
    COMMAND test_bbs_branch_and_bound
  )

  if(BBS3D_CPP_BUILT)
    add_executable(test_bbs3d_topk_search test/test_bbs3d_topk_search.cpp)
    target_include_directories(test_bbs3d_topk_search PRIVATE include)
    target_link_libraries(test_bbs3d_topk_search bbs3d_voxelmaps)
    if(OpenMP_CXX_FOUND)
      target_link_libraries(test_bbs3d_topk_search OpenMP::OpenMP_CXX)
    endif()
    add_test(NAME bbs3d_topk_search COMMAND test_bbs3d_topk_search)
    set_tests_properties(bbs3d_topk_search PROPERTIES TIMEOUT 120)
  endif()

  add_executable(test_initial_pose_bridge_reset test/test_initial_pose_bridge_reset.cpp)
  target_link_libraries(test_initial_pose_bridge_reset
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME initial_pose_bridge_reset COMMAND test_initial_pose_bridge_reset)
  set_tests_properties(initial_pose_bridge_reset PROPERTIES TIMEOUT 30)

  add_executable(test_deactivated_node_quiet test/test_deactivated_node_quiet.cpp)
  target_link_libraries(test_deactivated_node_quiet
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME deactivated_node_quiet COMMAND test_deactivated_node_quiet)
  set_tests_properties(deactivated_node_quiet PROPERTIES TIMEOUT 30)

  add_executable(test_health_timer_shutdown test/test_health_timer_shutdown.cpp)
  target_link_libraries(test_health_timer_shutdown
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME health_timer_shutdown COMMAND test_health_timer_shutdown)
  set_tests_properties(health_timer_shutdown PROPERTIES TIMEOUT 60)

  add_executable(test_crop_failure_guard_request test/test_crop_failure_guard_request.cpp)
  target_link_libraries(test_crop_failure_guard_request
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME crop_failure_guard_request COMMAND test_crop_failure_guard_request)
  set_tests_properties(crop_failure_guard_request PROPERTIES TIMEOUT 60)

  add_executable(test_map_odom_tf_timer_only test/test_map_odom_tf_timer_only.cpp)
  target_link_libraries(test_map_odom_tf_timer_only
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME map_odom_tf_timer_only COMMAND test_map_odom_tf_timer_only)
  set_tests_properties(map_odom_tf_timer_only PROPERTIES TIMEOUT 60)

  add_executable(test_localization_followup_integration test/test_localization_followup_integration.cpp)
  target_link_libraries(test_localization_followup_integration
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME localization_followup_integration COMMAND test_localization_followup_integration)
  set_tests_properties(localization_followup_integration PROPERTIES TIMEOUT 30)

  add_executable(test_twist_subscription_lifecycle test/test_twist_subscription_lifecycle.cpp)
  target_link_libraries(test_twist_subscription_lifecycle
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME twist_subscription_lifecycle COMMAND test_twist_subscription_lifecycle)
  set_tests_properties(twist_subscription_lifecycle PROPERTIES TIMEOUT 30)

  add_executable(test_empty_map_topic test/test_empty_map_topic.cpp)
  target_link_libraries(test_empty_map_topic
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME empty_map_topic COMMAND test_empty_map_topic)
  set_tests_properties(empty_map_topic PROPERTIES TIMEOUT 60)

  add_executable(test_imu_callback_group test/test_imu_callback_group.cpp)
  target_link_libraries(test_imu_callback_group
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME imu_callback_group COMMAND test_imu_callback_group)
  set_tests_properties(imu_callback_group PROPERTIES TIMEOUT 30)

  add_executable(test_transform_listener_teardown test/test_transform_listener_teardown.cpp)
  target_link_libraries(test_transform_listener_teardown lidar_localization_component)
  add_test(NAME transform_listener_teardown COMMAND test_transform_listener_teardown)
  set_tests_properties(transform_listener_teardown PROPERTIES TIMEOUT 30)

  add_executable(test_removed_parameters test/test_removed_parameters.cpp)
  target_link_libraries(test_removed_parameters
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME removed_parameters COMMAND test_removed_parameters)
  set_tests_properties(removed_parameters PROPERTIES TIMEOUT 30)

  add_executable(test_configure_failure test/test_configure_failure.cpp)
  target_link_libraries(test_configure_failure
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME configure_failure COMMAND test_configure_failure)
  set_tests_properties(configure_failure PROPERTIES TIMEOUT 30)

  lidar_localization_add_core_c_api_test()

  # The whole map check (scripts/check_map_for_localization.py) on a synthetic
  # room and corridor, through the lidarloc_align_batch just built.
  add_test(NAME check_map_for_localization
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_check_map_for_localization.py)
  set_tests_properties(check_map_for_localization PROPERTIES TIMEOUT 300
    ENVIRONMENT "LIDARLOC_ALIGN_BATCH=$<TARGET_FILE:lidarloc_align_batch>")
  # Comparing the map check before and after a lidar_slam store update.
  add_test(NAME check_map_update
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_check_map_update.py)
  set_tests_properties(check_map_update PROPERTIES TIMEOUT 60)

  add_executable(test_local_map_async_rebuild test/test_local_map_async_rebuild.cpp)
  target_link_libraries(test_local_map_async_rebuild lidar_localization_core)
  add_test(NAME local_map_async_rebuild COMMAND test_local_map_async_rebuild)
  set_tests_properties(local_map_async_rebuild PROPERTIES TIMEOUT 120)

  add_executable(test_map_from_topic test/test_map_from_topic.cpp)
  target_link_libraries(test_map_from_topic lidar_localization_core)
  add_test(NAME map_from_topic COMMAND test_map_from_topic)
  set_tests_properties(map_from_topic PROPERTIES TIMEOUT 120)

  add_executable(test_registration_target_search_tree
    test/test_registration_target_search_tree.cpp)
  target_link_libraries(test_registration_target_search_tree
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME registration_target_search_tree COMMAND test_registration_target_search_tree)
  set_tests_properties(registration_target_search_tree PROPERTIES TIMEOUT 60)

  add_executable(test_compact_kdtree test/test_compact_kdtree.cpp)
  target_include_directories(test_compact_kdtree PRIVATE include)
  target_link_libraries(test_compact_kdtree ${PCL_LIBRARIES})
  add_test(NAME compact_kdtree COMMAND test_compact_kdtree)
  set_tests_properties(compact_kdtree PROPERTIES TIMEOUT 60)

  add_executable(test_registration_fitness test/test_registration_fitness.cpp)
  target_link_libraries(test_registration_fitness
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME registration_fitness COMMAND test_registration_fitness)
  set_tests_properties(registration_fitness PROPERTIES TIMEOUT 60)

  add_executable(test_causal_twist_history test/test_causal_twist_history.cpp)
  target_include_directories(test_causal_twist_history PRIVATE include)
  target_link_libraries(test_causal_twist_history Eigen3::Eigen)
  add_test(NAME causal_twist_history COMMAND test_causal_twist_history)

  add_executable(test_degeneracy_remapping_policy test/test_degeneracy_remapping_policy.cpp)
  target_include_directories(test_degeneracy_remapping_policy PRIVATE include)
  target_link_libraries(test_degeneracy_remapping_policy Eigen3::Eigen)
  add_test(NAME degeneracy_remapping_policy COMMAND test_degeneracy_remapping_policy)

  add_executable(test_local_reacquisition_policy test/test_local_reacquisition_policy.cpp)
  target_include_directories(test_local_reacquisition_policy PRIVATE include)
  add_test(NAME local_reacquisition_policy COMMAND test_local_reacquisition_policy)

  add_executable(test_stale_reset_replay_policy test/test_stale_reset_replay_policy.cpp)
  target_include_directories(test_stale_reset_replay_policy PRIVATE include)
  add_test(NAME stale_reset_replay_policy COMMAND test_stale_reset_replay_policy)

  add_executable(test_occupancy_map_generation test/test_occupancy_map_generation.cpp)
  target_include_directories(test_occupancy_map_generation PRIVATE include)
  add_test(NAME occupancy_map_generation COMMAND test_occupancy_map_generation)
  # An unknown option is refused; every documented one gets as far as reading the map.
  add_test(NAME occupancy_map_unknown_option
    COMMAND generate_occupancy_map_from_pcd --pcd missing.pcd --output-dir . --inflate-radius 0.2)
  set_tests_properties(occupancy_map_unknown_option PROPERTIES
    PASS_REGULAR_EXPRESSION "unexpected argument: --inflate-radius\n")
  add_test(NAME occupancy_map_known_options
    COMMAND generate_occupancy_map_from_pcd --pcd missing.pcd --output-dir . --map-name m
      --resolution 0.2 --obstacle-height-m 0.4 --max-obstacle-height-m 2 --min-points-per-cell 2
      --inflate-radius-m 0.6 --padding-m 5 --reference-csv r.csv --route-padding-m 20
      --ground-band-m 1 --x-min 0 --x-max 1 --y-min 0 --y-max 1)
  set_tests_properties(occupancy_map_known_options PROPERTIES
    PASS_REGULAR_EXPRESSION "cannot read point cloud: missing.pcd")

  add_executable(test_motion_duration_pair test/test_motion_duration_pair.cpp)
  target_link_libraries(test_motion_duration_pair
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME motion_duration_pair COMMAND test_motion_duration_pair)
  set_tests_properties(motion_duration_pair PROPERTIES TIMEOUT 30)

  add_executable(test_gyro_pose_history_deskew test/test_gyro_pose_history_deskew.cpp)
  target_link_libraries(test_gyro_pose_history_deskew
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME gyro_pose_history_deskew COMMAND test_gyro_pose_history_deskew)
  set_tests_properties(gyro_pose_history_deskew PROPERTIES TIMEOUT 30)

  add_executable(test_deskew_motion_interval test/test_deskew_motion_interval.cpp)
  target_link_libraries(test_deskew_motion_interval
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME deskew_motion_interval COMMAND test_deskew_motion_interval)
  set_tests_properties(deskew_motion_interval PROPERTIES TIMEOUT 30)

  add_executable(test_previous_delta_after_reset test/test_previous_delta_after_reset.cpp)
  target_link_libraries(test_previous_delta_after_reset
    lidar_localization_component ${PCL_LIBRARIES} ${rclcpp_lifecycle_LIBRARIES})
  add_test(NAME previous_delta_after_reset COMMAND test_previous_delta_after_reset)
  set_tests_properties(previous_delta_after_reset PROPERTIES TIMEOUT 30)

  add_executable(test_prediction_state_policy
    test/test_prediction_state_policy.cpp)
  target_include_directories(test_prediction_state_policy PRIVATE
    include)
  target_link_libraries(test_prediction_state_policy
    Eigen3::Eigen)
  add_test(
    NAME prediction_state_policy
    COMMAND test_prediction_state_policy
  )

  add_executable(test_callback_state_coordinator
    test/test_callback_state_coordinator.cpp)
  target_include_directories(test_callback_state_coordinator PRIVATE
    include)
  target_link_libraries(test_callback_state_coordinator
    Threads::Threads)
  add_test(
    NAME callback_state_coordinator
    COMMAND test_callback_state_coordinator
  )


  add_executable(test_pose_publish_policy
    test/test_pose_publish_policy.cpp)
  target_include_directories(test_pose_publish_policy PRIVATE
    include)
  ament_target_dependencies(test_pose_publish_policy
    geometry_msgs
    nav_msgs
    tf2_geometry_msgs)
  target_link_libraries(test_pose_publish_policy
    Eigen3::Eigen)
  add_test(
    NAME pose_publish_policy
    COMMAND test_pose_publish_policy
  )

  add_executable(test_pose_covariance_policy
    test/test_pose_covariance_policy.cpp)
  target_include_directories(test_pose_covariance_policy PRIVATE
    include)
  target_link_libraries(test_pose_covariance_policy
    Eigen3::Eigen)
  add_test(
    NAME pose_covariance_policy
    COMMAND test_pose_covariance_policy
  )

  add_executable(test_reinitialization_latch_policy
    test/test_reinitialization_latch_policy.cpp)
  target_include_directories(test_reinitialization_latch_policy PRIVATE
    include)
  add_test(
    NAME reinitialization_latch_policy
    COMMAND test_reinitialization_latch_policy
  )

  add_executable(test_reinitialization_request_output_policy
    test/test_reinitialization_request_output_policy.cpp)
  target_include_directories(test_reinitialization_request_output_policy PRIVATE
    include)
  add_test(
    NAME reinitialization_request_output_policy
    COMMAND test_reinitialization_request_output_policy
  )

  add_executable(test_recovery_supervisor_state_policy
    test/test_recovery_supervisor_state_policy.cpp)
  target_include_directories(test_recovery_supervisor_state_policy PRIVATE
    include)
  add_test(
    NAME recovery_supervisor_state_policy
    COMMAND test_recovery_supervisor_state_policy
  )

  add_executable(test_parameter_validation_policy
    test/test_parameter_validation_policy.cpp)
  target_include_directories(test_parameter_validation_policy PRIVATE
    include)
  add_test(
    NAME parameter_validation_policy
    COMMAND test_parameter_validation_policy
  )

  add_executable(test_point_cloud_conversion
    test/test_point_cloud_conversion.cpp)
  target_include_directories(test_point_cloud_conversion PRIVATE
    include
    ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(test_point_cloud_conversion
    pcl_conversions
    sensor_msgs)
  target_link_libraries(test_point_cloud_conversion
    ${PCL_LIBRARIES})
  add_test(
    NAME point_cloud_conversion
    COMMAND test_point_cloud_conversion
  )

  add_executable(test_local_map_target_policy
    test/test_local_map_target_policy.cpp)
  target_include_directories(test_local_map_target_policy PRIVATE
    include
    ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_local_map_target_policy
    ${PCL_LIBRARIES})
  add_test(
    NAME local_map_target_policy
    COMMAND test_local_map_target_policy
  )

  add_executable(test_map_initialization_policy
    test/test_map_initialization_policy.cpp)
  target_include_directories(test_map_initialization_policy PRIVATE
    include
    ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(test_map_initialization_policy
    pcl_conversions
    sensor_msgs)
  target_link_libraries(test_map_initialization_policy
    ${PCL_LIBRARIES})
  add_test(
    NAME map_initialization_policy
    COMMAND test_map_initialization_policy
  )

  add_executable(test_measurement_gate_policy
    test/test_measurement_gate_policy.cpp)
  target_include_directories(test_measurement_gate_policy PRIVATE
    include)
  add_test(
    NAME measurement_gate_policy
    COMMAND test_measurement_gate_policy
  )

  add_executable(test_localization_update_policy
    test/test_localization_update_policy.cpp)
  target_include_directories(test_localization_update_policy PRIVATE
    include)
  add_test(
    NAME localization_update_policy
    COMMAND test_localization_update_policy
  )

  add_executable(test_scan_preprocessing_policy
    test/test_scan_preprocessing_policy.cpp)
  target_include_directories(test_scan_preprocessing_policy PRIVATE
    include)
  add_test(
    NAME scan_preprocessing_policy
    COMMAND test_scan_preprocessing_policy
  )

  add_executable(test_recovery_supervisor
    test/test_recovery_supervisor.cpp)
  target_include_directories(test_recovery_supervisor PRIVATE
    include)
  add_test(
    NAME recovery_supervisor
    COMMAND test_recovery_supervisor
  )
  add_test(
    NAME mid360_bringup_model
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_mid360_bringup_model.py
  )
  add_test(
    NAME create_lidar_localization_config
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_create_lidar_localization_config.py
  )
  add_test(
    NAME quickstart_model
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_quickstart_model.py
  )
  add_test(
    NAME quickstart_cli
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_quickstart_cli.py
  )
  add_test(
    NAME koide_public_bag
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_koide_public_bag.py
  )
  add_test(
    NAME benchmark_eval
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_eval.py
  )
  add_test(
    NAME run_benchmark
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_run_benchmark.py
  )
  add_test(
    NAME bag_imu_units
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_bag_imu_units.py
  )
  add_test(
    NAME odom_fault
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_odom_fault.py
  )
  add_test(
    NAME tum_trajectory_to_pose_reference_csv
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_tum_trajectory_to_pose_reference_csv.py
  )
  add_test(
    NAME quickstart_ros_integration
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_quickstart_ros_integration.py
  )
  add_test(
    NAME imu_runtime_validation_model
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_runtime_validation_model.py
  )
  add_test(
    NAME launch_argument_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch_argument_contract.py
  )
  add_test(
    NAME cli_command_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_cli_command_contract.py
  )
  add_test(
    NAME package_install_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_package_install_contract.py
  )
  add_test(
    NAME bootstrap_colcon_workspace_shell
    COMMAND bash -n ${CMAKE_CURRENT_SOURCE_DIR}/scripts/bootstrap_colcon_workspace.sh
  )
  add_test(
    NAME setup_local_env
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_setup_local_env.py
  )
  add_test(
    NAME global_localization_query
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_global_localization_query.py
  )
  add_test(
    NAME global_localization_bbs3d
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_global_localization_bbs3d.py
  )
  add_test(
    NAME rviz_config
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_rviz_config.py
  )
  set_tests_properties(rviz_config PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(
    NAME watch_alignment
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_watch_alignment.py
  )
  set_tests_properties(watch_alignment PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(
    NAME watch_startup
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_watch_startup.py
  )
  set_tests_properties(watch_startup PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(
    NAME g2_candidate_registration_rank_policy
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_g2_candidate_registration_rank_policy.py
  )
  # Parity check for the optional C++ backend: compares bbs_cpp against the
  # Python reference when the compiled module is importable, and skips cleanly
  # (exit 0) otherwise, so it is green whether or not pybind11 was found.
  # The standalone C++ tests use assert(). Release builds define NDEBUG;
  # undefine it for test executables only so checks (and setup inside asserts)
  # execute in the same optimized builds used for runtime validation.
  get_property(local_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
  foreach(local_target IN LISTS local_targets)
    if(local_target MATCHES "^test_")
      target_compile_options(${local_target} PRIVATE -UNDEBUG)
    endif()
  endforeach()
endif()

ament_package()
