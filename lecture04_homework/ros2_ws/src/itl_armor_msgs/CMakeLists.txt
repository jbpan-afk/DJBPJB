cmake_minimum_required(VERSION 3.16)
project(itl_armor_msgs)

# 只做一件事：把 msg/ 下的接口定义生成 C++ 类型。
# 为什么要单独一个包而不是塞进 itl_armor：
#   ROS 2 的接口生成必须在**编译代码之前**完成（rosidl 会生成头文件），
#   而 itl_armor 里的算法库是纯 C++ 目标。混在一个包里，算法库就得依赖生成步骤，
#   test_detector 也就不能脱离 ROS 单独编译了 —— 那会毁掉「算法和通信分开」这条线。
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Armor.msg"
  "msg/ArmorArray.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
