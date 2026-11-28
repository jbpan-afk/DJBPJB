cmake_minimum_required(VERSION 3.16)
project(itl_armor CXX)

# C++17：std::filesystem、结构化绑定、if constexpr 都要它。
# 第二讲踩过的坑：必须在 add_library / add_executable 之前设置，否则对已创建的目标不生效。
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 默认 Release。
# 【为什么必须显式设】colcon build 不传 --cmake-args 时 CMAKE_BUILD_TYPE 是空的，
# 而空值意味着编译器**完全不做优化**（相当于 -O0）。
# 实测同一段代码：默认构建 6.06 ms / Release 构建 4.01 ms，差 50%。
# 图像处理是密集的循环（阈值、腐蚀、轮廓），-O0 下慢一倍是正常的。
# 所以「性能数据」这件事必须和构型绑在一起说，否则报出来的数字没有意义。
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型" FORCE)
  message(STATUS "itl_armor: 未指定 CMAKE_BUILD_TYPE，默认使用 Release")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
# 本工程自己定义的对外接口包（四角点 / 颜色 / 置信度）。
# 它是 REQUIRED 而不是 QUIET：这个包是「检测节点的输出」，没有它节点就交不出作业要求的
# 结构体；让它在这里直接报错，比编出一个「少一个话题」的二进制更容易发现。
find_package(itl_armor_msgs REQUIRED)
# vision_msgs 是可选的：一些最小化的 ROS 安装里没有它（要额外 apt install
# ros-humble-vision-msgs）。没有它时仍然编译、仍然发布标注图与数字图，
# 只是不发布 Detection2DArray —— 宁可少一个输出，也不让整个包编译不过。
find_package(vision_msgs QUIET)
# imgcodecs 用来读写 PNG（留样与调试图），imgproc 用来做阈值/轮廓/透视，highgui 只在
# test_detector 的 --show 里用（需要图形界面，无头环境自动跳过）。
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(OpenCV QUIET COMPONENTS highgui)

# ---------------------------------------------------------------------------
# 纯算法库：不链接 rclcpp，不 include 任何 ROS 头文件。
# 这样 test_detector 可以脱离 ROS 单独编译、单独跑（第二讲「算法和通信分开」）。
# ---------------------------------------------------------------------------
add_library(itl_armor_lib STATIC
  src/color_gain.cpp
  src/brightness.cpp
  src/light_bar.cpp
  src/armor.cpp
  src/observation.cpp
  src/detector.cpp)

target_include_directories(itl_armor_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(itl_armor_lib ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# 命令行测试程序：喂一张图或一个目录，打印/保存检测结果。调参用它，不用起 ros2。
# ---------------------------------------------------------------------------
add_executable(test_detector test/test_detector.cpp)
target_link_libraries(test_detector itl_armor_lib ${OpenCV_LIBS})
if(OpenCV_highgui_FOUND)
  target_compile_definitions(test_detector PRIVATE ITL_HAVE_HIGHGUI=1)
endif()

# ---------------------------------------------------------------------------
# 测试素材合成器：按参数生成「已知答案」的装甲板场景（带 .txt 真值）与数字贴纸。
# 有了真值，test_detector --expect 才能自动化判定漏检/误检，而不用人一张张数。
# 它不依赖检测库（只画图），所以单独链接 OpenCV 就够。
# ---------------------------------------------------------------------------
add_executable(make_armor_targets test/make_armor_targets.cpp)
target_link_libraries(make_armor_targets ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# ROS 2 节点：订阅相机的 sensor_msgs/Image，只在 ROS 层做「消息 ↔ cv::Mat」，
# 算法一行都不在这里写。
# ---------------------------------------------------------------------------
add_executable(armor_detector_node src/armor_detector_node.cpp)
ament_target_dependencies(armor_detector_node rclcpp sensor_msgs itl_armor_msgs)
if(vision_msgs_FOUND)
  message(STATUS "itl_armor: 找到 vision_msgs，发布 Detection2DArray")
  ament_target_dependencies(armor_detector_node vision_msgs)
  target_compile_definitions(armor_detector_node PRIVATE ITL_WITH_VISION_MSGS=1)
else()
  message(WARNING "itl_armor: 未找到 vision_msgs（sudo apt install ros-humble-vision-msgs），"
    "只发布图像，不发布 Detection2DArray")
endif()
# 注意：ament_target_dependencies 内部用的是无关键字写法的 target_link_libraries，
# 同一目标上不能再用带 PRIVATE 的写法（第二讲踩过）。
target_link_libraries(armor_detector_node itl_armor_lib ${OpenCV_LIBS})

install(TARGETS armor_detector_node test_detector make_armor_targets
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
