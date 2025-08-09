cmake_minimum_required(VERSION 3.0.2)
project(gmsl_camera_lidar_capture)

# 设置C++标准
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Boost REQUIRED COMPONENTS filesystem system)
# 查找依赖包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_conversions
  pcl_ros
)

find_package(OpenCV REQUIRED)
find_package(PCL 1.8 REQUIRED)

set(MVGMSL_INCLUDE_DIR /opt/miivii/include)
set(MVGMSL_LIBRARY /opt/miivii/lib/libmvgmslcamera.so)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${MVGMSL_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
)

# 添加可执行文件
add_executable(cameras_sdk_demo 
  src/cameras_sdk_demo.cpp
)

# 链接库
target_link_libraries(cameras_sdk_demo 
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${MVGMSL_LIBRARY}
  ${Boost_LIBRARIES}
  ${PCL_LIBRARIES}
)

# 安装目标
install(TARGETS cameras_sdk_demo 
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)