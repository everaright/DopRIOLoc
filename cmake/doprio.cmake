cmake_minimum_required(VERSION 3.10.0)

# Find ROS build system
option(ENABLE_ROS "Enable or disable building with ROS (if it is found)" ON)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES doprio_lib
  CATKIN_DEPENDS pcl_ros pcl_conversions roscpp sensor_msgs nav_msgs rosbag roslib tf
  DEPENDS OpenCV
)

include_directories(include)
include_directories(
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  ${Eigen_INCLUDE_DIRS}
  ${Sophus_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/devel/include
)

list(APPEND library_source_files
    src/estimate_vel.cpp
    src/fast_pdndt.cpp
    src/eskf_rise.cpp
    src/rise_preprocess.cpp
    src/radarpcl_view.cpp
)


list(APPEND thirdparty_libraries
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}
    ${Boost_LIBRARIES}
    ${PCL_LIBRARIES}
)

message(STATUS "PCL_LIBRARIES: ${PCL_LIBRARIES}")

# The available fmt libraries are static and not built with -fPIC.
# Keep the estimator as a static library so both ROS executables can link
# without modifying system fmt or rebuilding third-party libraries.
add_library(doprio_lib STATIC ${library_source_files})
target_link_libraries(doprio_lib ${thirdparty_libraries} fmt::fmt OpenMP::OpenMP_CXX)
target_include_directories(doprio_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include/)
install(TARGETS doprio_lib
        ARCHIVE         DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY         DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME         DESTINATION ${CMAKE_INSTALL_BINDIR}
        PUBLIC_HEADER   DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

#node
add_executable(get_gt_from_coloradar apps/get_gt_from_coloradar.cpp)
target_link_libraries(get_gt_from_coloradar doprio_lib ${thirdparty_libraries})

add_executable(rise_for_serial apps/rise_for_serial.cpp)
target_link_libraries(rise_for_serial doprio_lib ${thirdparty_libraries} tbb)

# Live ROS front end; the existing offline rise_for_serial executable remains.
add_executable(rise_online apps/rise_online.cpp)
target_link_libraries(rise_online doprio_lib ${thirdparty_libraries} tbb)


# Install the online frontend executable and the single unified stack launch.
install(TARGETS get_gt_from_coloradar rise_for_serial rise_online
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Prior-map publisher script (relocalization map-reading interface).
# catkin_install_python (not install(PROGRAMS)) so the script is also placed in
# the devel space and can be found by roslaunch/rosrun before `make install`.
catkin_install_python(PROGRAMS scripts/prior_map_publisher.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
        USE_SOURCE_PERMISSIONS)
install(DIRECTORY rviz/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
        USE_SOURCE_PERMISSIONS)
install(DIRECTORY config/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
        USE_SOURCE_PERMISSIONS
        FILES_MATCHING
        PATTERN "archive" EXCLUDE
        PATTERN "*.yaml")
