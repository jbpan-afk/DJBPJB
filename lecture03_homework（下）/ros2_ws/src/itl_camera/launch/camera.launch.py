"""启动相机节点的快捷方式。

用法：
  ros2 launch itl_camera camera.launch.py                        # 自动找相机
  ros2 launch itl_camera camera.launch.py source:=mock           # 无相机时验证链路
  ros2 launch itl_camera camera.launch.py source:=hik exposure_us:=8000 save_frame:=/tmp/f.png

没有用 YAML 参数文件，是因为要把「命令行覆盖」这件事写得直观：
每个 LaunchConfiguration 都对应节点的一个 ROS 参数，名字保持一致。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 这些默认值与节点里的 declare_parameter 默认值一致，改一处要同步改另一处
    args = [
        DeclareLaunchArgument("source", default_value="auto",
                              description="auto / hik / mindvision / mock"),
        DeclareLaunchArgument("topic", default_value="/itl/camera/image_raw"),
        DeclareLaunchArgument("frame_id", default_value="camera_optical_frame"),
        DeclareLaunchArgument("encoding", default_value="bgr8", description="bgr8 / mono8"),
        DeclareLaunchArgument("fps", default_value="30.0"),
        DeclareLaunchArgument("exposure_us", default_value="-1",
                              description="曝光时间（微秒），-1 表示不改相机设置"),
        DeclareLaunchArgument("gain_db", default_value="-1.0"),
        DeclareLaunchArgument("serial", default_value="", description="多机同型号时指定序列号"),
        DeclareLaunchArgument("save_frame", default_value="",
                              description="留样 PNG 路径，空表示不保存"),
        DeclareLaunchArgument("replay_dir", default_value="",
                              description="仅 mock：按文件名顺序回放该目录的图片"),
    ]

    node = Node(
        package="itl_camera",
        executable="camera_node",
        name="camera_node",
        output="screen",
        parameters=[{
            "source": LaunchConfiguration("source"),
            "topic": LaunchConfiguration("topic"),
            "frame_id": LaunchConfiguration("frame_id"),
            "encoding": LaunchConfiguration("encoding"),
            # ParameterValue 显式声明类型：不加它，命令行给进来的是字符串 "30.0"，
            # 而节点声明的是 double，类型不匹配会直接抛 ParameterTypeException。
            "fps": ParameterValue(LaunchConfiguration("fps"), value_type=float),
            "exposure_us": ParameterValue(LaunchConfiguration("exposure_us"), value_type=int),
            "gain_db": ParameterValue(LaunchConfiguration("gain_db"), value_type=float),
            "serial": LaunchConfiguration("serial"),
            "save_frame": LaunchConfiguration("save_frame"),
            "replay_dir": LaunchConfiguration("replay_dir"),
        }],
    )

    return LaunchDescription(args + [node])
