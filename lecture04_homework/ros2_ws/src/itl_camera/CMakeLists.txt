cmake_minimum_required(VERSION 3.16)
project(itl_camera CXX)

# C++17：结构化绑定、std::filesystem 都要它。
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 默认 Release：colcon build 不传 --cmake-args 时 CMAKE_BUILD_TYPE 为空，
# 空值等价于 -O0。相机节点每帧要做一次 3.7 MB 的全图遍历（判全黑帧），
# 不做优化会白白吃掉时间片。与 itl_armor 保持一致。
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型" FORCE)
  message(STATUS "itl_camera: 未指定 CMAKE_BUILD_TYPE，默认使用 Release")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# ---------------------------------------------------------------------------
# 厂商 SDK 探测
# 作业要求同时兼容海康与迈德威视，但两条 SDK 都不是系统自带的。
# 这里「找到就编，找不到就跳过」，没装 SDK 的机器仍然能构建（只少一个后端），
# 靠 ITL_WITH_HIK / ITL_WITH_MINDVISION 两个宏告诉源码哪些分支存在。
# ---------------------------------------------------------------------------
find_path(HIK_INCLUDE_DIR
  NAMES MvCameraControl.h
  PATHS /opt/MVS/include $ENV{MVS_ROOT}/include /usr/local/include)
find_library(HIK_LIBRARY
  NAMES MvCameraControl
  PATHS /opt/MVS/lib/64 /opt/MVS/lib/32 $ENV{MVS_ROOT}/lib/64 $ENV{MVS_ROOT}/lib
  /usr/local/lib /usr/lib)

find_path(MINDVISION_INCLUDE_DIR
  NAMES CameraApi.h
  PATHS /opt/MindVision/include /opt/MindVision/inc $ENV{MVSDK_ROOT}/include
  $ENV{MVSDK_ROOT}/inc /usr/local/include /usr/include)
find_library(MINDVISION_LIBRARY
  NAMES MVSDK libMVSDK
  PATHS /opt/MindVision/lib $ENV{MVSDK_ROOT}/lib /usr/local/lib /usr/lib)

add_library(itl_camera_sources STATIC
  src/camera_source.cpp
  src/hik_camera.cpp
  src/mindvision_camera.cpp
  src/mock_camera.cpp)

target_include_directories(itl_camera_sources PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(itl_camera_sources ${OpenCV_LIBS})

if(HIK_INCLUDE_DIR AND HIK_LIBRARY)
  message(STATUS "itl_camera: 找到海康 MVS SDK：${HIK_LIBRARY}")
  target_include_directories(itl_camera_sources PRIVATE ${HIK_INCLUDE_DIR})
  target_link_libraries(itl_camera_sources ${HIK_LIBRARY})
  target_compile_definitions(itl_camera_sources PRIVATE ITL_WITH_HIK=1)
else()
  message(STATUS "itl_camera: 未找到海康 MVS SDK，跳过海康后端")
endif()

if(MINDVISION_INCLUDE_DIR AND MINDVISION_LIBRARY)
  message(STATUS "itl_camera: 找到迈德威视 MVSDK：${MINDVISION_LIBRARY}")
  target_include_directories(itl_camera_sources PRIVATE ${MINDVISION_INCLUDE_DIR})
  target_link_libraries(itl_camera_sources ${MINDVISION_LIBRARY})
  target_compile_definitions(itl_camera_sources PRIVATE ITL_WITH_MINDVISION=1)
else()
  message(STATUS "itl_camera: 未找到迈德威视 MVSDK，跳过迈德威视后端")
endif()

add_executable(camera_node src/camera_node.cpp)
# 注意：ament_target_dependencies 内部用的是无关键字写法的 target_link_libraries，
# 同一个目标上不能再用带 PRIVATE 的写法混着写（第二讲踩过这个坑）。
ament_target_dependencies(camera_node rclcpp sensor_msgs)
target_link_libraries(camera_node itl_camera_sources ${OpenCV_LIBS})

# 厂商 SDK 装在 /opt 下（不在系统默认搜索路径里）。把链接时的绝对路径写进可执行文件的
# RPATH，运行时就不用再手动 export LD_LIBRARY_PATH —— 少了这一步，现场最常见的报错是
# 「error while loading shared libraries: libMvCameraControl.so: cannot open shared object file」。
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

install(TARGETS camera_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
