cmake_minimum_required(VERSION 3.28)
project(multi_robot_lidar_registration)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# Find libraries outside the default search path (e.g. a GTSAM built from
# source) at run time without LD_LIBRARY_PATH. RPATH instead of RUNPATH, so
# that it also applies to the libraries GTSAM itself depends on.
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
add_link_options(-Wl,--disable-new-dtags)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(yaml-cpp REQUIRED)
find_package(TBB REQUIRED)
find_package(GTSAM REQUIRED)
# The viewer with the accept/reject buttons is built if Iridescence is installed.
find_package(Iridescence QUIET)

# ---------- Fetched dependencies ----------
# KISS-Matcher: fork with fixes that the registration relies on (noise bounds
# that follow the configuration, deterministic results). small_gicp is header-only.
include(FetchContent)
set(FETCHCONTENT_QUIET OFF)
FetchContent_Declare(kiss_matcher
  GIT_REPOSITORY https://github.com/tu-darmstadt-ros-pkg/KISS-Matcher.git
  GIT_TAG e2ed9d877e55efcaae0012ff6c03eb9a80a64beb
  SOURCE_SUBDIR cpp/kiss_matcher
  EXCLUDE_FROM_ALL
)
FetchContent_Declare(small_gicp
  GIT_REPOSITORY https://github.com/koide3/small_gicp.git
  GIT_TAG fa0cfc983417c044b6036f71dfa448038bb9c820
  SOURCE_SUBDIR do_not_build  # only the headers are used
)
set(USE_SYSTEM_TBB ON)  # the same TBB as this package, not a second copy
set(BUILD_SHARED_LIBS_SAVED "${BUILD_SHARED_LIBS}")
set(BUILD_SHARED_LIBS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
FetchContent_MakeAvailable(kiss_matcher small_gicp)
set(BUILD_SHARED_LIBS "${BUILD_SHARED_LIBS_SAVED}")

# ---------- Core library (no ROS) ----------
add_library(${PROJECT_NAME}_core STATIC
  src/core/cloud_utils.cpp
  src/core/pairwise_matcher.cpp
  src/core/plausibility_checks.cpp
  src/core/pose_graph.cpp
  src/core/team_registration.cpp
  src/io/config.cpp
)
target_include_directories(${PROJECT_NAME}_core
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include ${PCL_INCLUDE_DIRS}
)
target_include_directories(${PROJECT_NAME}_core SYSTEM
  PRIVATE ${small_gicp_SOURCE_DIR}/include
)
target_link_libraries(${PROJECT_NAME}_core
  PUBLIC Eigen3::Eigen ${PCL_LIBRARIES}
  PRIVATE kiss_matcher::kiss_matcher_core gtsam TBB::tbb yaml-cpp
)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra)

# ---------- ROS node ----------
add_executable(registration_node
  src/ros/registration_node.cpp
  src/ros/scan_collector.cpp
)
target_link_libraries(registration_node ${PROJECT_NAME}_core)
ament_target_dependencies(registration_node
  rclcpp sensor_msgs geometry_msgs tf2_ros pcl_conversions
)
target_compile_options(registration_node PRIVATE -Wall -Wextra)
if(Iridescence_FOUND)
  target_sources(registration_node PRIVATE src/ros/result_viewer.cpp)
  target_link_libraries(registration_node Iridescence::Iridescence)
  target_compile_definitions(registration_node PRIVATE MRLR_WITH_VIEWER)
else()
  message(WARNING "Iridescence not found: building without the result viewer (gui:=false only)")
endif()

install(TARGETS registration_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
