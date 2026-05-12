cmake_minimum_required(VERSION 3.5)
project(liwo_sam)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)

# Workaround: ROS Noetic tf2_kdl hardcodes orocos-kdl to /usr/local/lib

# ======================================================================
# Find ROS packages (catkin)
# ======================================================================
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  message_generation
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  tf2_eigen
  pcl_conversions
  pcl_msgs
)

# ======================================================================
# Find system packages
# ======================================================================
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

# ======================================================================
# Custom messages and services
# ======================================================================
add_message_files(
  FILES
  CloudInfo.msg
)

add_service_files(
  FILES
  SaveMap.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  sensor_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    roscpp
    std_msgs
    sensor_msgs
    geometry_msgs
    nav_msgs
    visualization_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    tf2_sensor_msgs
    tf2_eigen
    message_runtime
    pcl_conversions
    pcl_msgs
  DEPENDS
    OpenCV
    PCL
    GTSAM
    Ceres
    Eigen3
)

# ======================================================================
# Include directories
# ======================================================================
include_directories(
  include/liwo_sam
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
  ${CERES_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  /tmp/gtsam/build
)

# Fix orocos-kdl library path (PCL references /usr/local/lib, but lib is in /usr/lib)
link_directories(/usr/lib/x86_64-linux-gnu)

# ======================================================================
# Build executables
# ======================================================================

# --- featureExtraction ---
add_executable(${PROJECT_NAME}_featureExtraction src/featureExtraction.cpp)
target_link_libraries(${PROJECT_NAME}_featureExtraction
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
)
add_dependencies(${PROJECT_NAME}_featureExtraction ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# --- imageProjection ---
add_executable(${PROJECT_NAME}_imageProjection src/imageProjection.cpp)
target_link_libraries(${PROJECT_NAME}_imageProjection
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
)
add_dependencies(${PROJECT_NAME}_imageProjection ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# --- imuPreintegration ---
add_executable(${PROJECT_NAME}_imuPreintegration src/imuPreintegration.cpp)
target_link_libraries(${PROJECT_NAME}_imuPreintegration
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  /tmp/gtsam/build/gtsam/libgtsam.so
  ${CERES_LIBRARIES}
  glog gflags
)
add_dependencies(${PROJECT_NAME}_imuPreintegration ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# --- mapOptimization ---
add_executable(${PROJECT_NAME}_mapOptimization src/mapOptmization.cpp)
target_link_libraries(${PROJECT_NAME}_mapOptimization
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  /tmp/gtsam/build/gtsam/libgtsam.so
  ${CERES_LIBRARIES}
  glog gflags
)
add_dependencies(${PROJECT_NAME}_mapOptimization ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# OpenMP support
if (OpenMP_CXX_FOUND)
  target_link_libraries(${PROJECT_NAME}_mapOptimization OpenMP::OpenMP_CXX)
  target_link_libraries(${PROJECT_NAME}_imageProjection OpenMP::OpenMP_CXX)
  target_compile_options(${PROJECT_NAME}_mapOptimization PRIVATE ${OpenMP_CXX_FLAGS})
  target_compile_options(${PROJECT_NAME}_imageProjection PRIVATE ${OpenMP_CXX_FLAGS})
endif()

# ======================================================================
# Install
# ======================================================================
install(TARGETS
  ${PROJECT_NAME}_imageProjection
  ${PROJECT_NAME}_imuPreintegration
  ${PROJECT_NAME}_featureExtraction
  ${PROJECT_NAME}_mapOptimization
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

install(DIRECTORY include/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)