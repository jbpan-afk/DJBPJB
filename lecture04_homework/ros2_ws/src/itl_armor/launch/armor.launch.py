"""装甲板检测的启动文件：一条命令把相机节点和检测节点一起拉起来。

用法：
  ros2 launch itl_armor armor.launch.py                              # 自动找相机
  ros2 launch itl_armor armor.launch.py source:=mock                 # 无相机时用合成装甲板
  ros2 launch itl_armor armor.launch.py source:=hik enemy_color:=blue
  ros2 launch itl_armor armor.launch.py armor_only:=true             # 相机已在别处跑着

为什么在这里同时起两个节点：检测节点订阅的是「原始图」，相机节点必须先活着；
分成两条命令手敲时最容易忘的就是顺序和 source（第二讲第五节第 7 条）。

两个节点之间只靠话题名耦合，所以这个 launch 文件不做任何「等相机就绪」的同步：
检测节点先起来也没关系，它订阅上了之后第一帧就会处理，前面丢的帧本来也没人要。

【为什么这里要设置 FASTRTPS_DEFAULT_PROFILES_FILE】
1280x960x3 的 bgr8 图像一条消息 3.7 MB，Humble 默认的 FastDDS 只走 UDP，
一个样本要拆成几千个分片。实测后果非常迷惑人：相机端日志稳定「30.0 fps」，
订阅端却只有 6～8 fps，而回调内部只花 6 ms —— 数据在传输层就被丢了，
代码里怎么优化都没用。开启共享内存（SHM）传输后，同一场景下实测 30.0 fps 满帧、
一帧不丢、传输延迟 2.9 ms（峰值 4.9 ms）。配置见 itl_camera/config/fastdds_shm.xml。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 共享内存配置档。用 shm:=false 可以退回到纯 UDP（对比实验用）。
    shm_profile = os.path.join(
        get_package_share_directory("itl_camera"), "config", "fastdds_shm.xml")

    args = [
        # ---- 相机 ----
        DeclareLaunchArgument("armor_only", default_value="false",
                              description="true = 不起相机节点（相机已经由别的终端起了）"),
        DeclareLaunchArgument("source", default_value="auto",
                              description="auto / hik / mindvision / mock"),
        DeclareLaunchArgument("replay_dir", default_value="",
                              description="source:=mock 时回放的图片目录（空 = 用合成图）"),
        DeclareLaunchArgument("exposure_us", default_value="-1",
                              description="曝光时间（微秒）；识别灯条通常要把曝光压到 2000～8000"),
        DeclareLaunchArgument("fps", default_value="30.0"),
        # ---- 检测 ----
        DeclareLaunchArgument("enemy_color", default_value="red",
                              description="要打的敌方灯条颜色：red / blue"),
        # 这个默认值必须和 DetectorParams::large_armor_spacing_ratio 保持一致。
        # 它是「间距 / 灯条长度」的分界，而灯条长度改用灰度半高点重测之后比值整体上移了
        # 约 8%，分界从 2.58 重标定为 3.14。两处默认值一旦不同步，就会出现
        # 「直接 run 节点是对的、用 launch 起是错的」这种最难查的差异。
        DeclareLaunchArgument("large_armor_spacing_ratio", default_value="3.14",
                              description="大/小装甲板分界（间距 / 灯条长度），要在自己的相机上量一次"),
        DeclareLaunchArgument("binary_threshold", default_value="0",
                              description="0 = 自适应阈值；>0 = 固定阈值"),
        DeclareLaunchArgument("image_depth", default_value="1",
                              description="订阅队列深度。图像只要最新帧，1 即可；调大只会在慢下来时堆积旧画面"),
        # ---- 传输 ----
        DeclareLaunchArgument("shm", default_value="true",
                              description="true = 启用 FastDDS 共享内存传输（大图像必须开，否则只有 6～8 fps）"),
    ]

    # 两个节点都要设，因为 FASTRTPS_DEFAULT_PROFILES_FILE 是每个进程各自读的。
    # 用 SetEnvironmentVariable 而不是 os.environ：这样 launch 文件和外部环境互不污染。
    set_shm = SetEnvironmentVariable(
        name="FASTRTPS_DEFAULT_PROFILES_FILE",
        value=shm_profile,
        condition=IfCondition(LaunchConfiguration("shm")),
    )


    camera = Node(
        package="itl_camera",
        executable="camera_node",
        name="camera_node",
        output="screen",
        parameters=[{
            "source": LaunchConfiguration("source"),
            "encoding": "bgr8",            # 检测节点只吃 bgr8
            "replay_dir": LaunchConfiguration("replay_dir"),
            "exposure_us": ParameterValue(LaunchConfiguration("exposure_us"), value_type=int),
            "fps": ParameterValue(LaunchConfiguration("fps"), value_type=float),
        }],
        condition=UnlessCondition(LaunchConfiguration("armor_only")),
    )

    detector = Node(
        package="itl_armor",
        executable="armor_detector_node",
        name="armor_detector",
        output="screen",
        parameters=[{
            "enemy_color": LaunchConfiguration("enemy_color"),
            "large_armor_spacing_ratio": ParameterValue(
                LaunchConfiguration("large_armor_spacing_ratio"), value_type=float),
            "binary_threshold": ParameterValue(
                LaunchConfiguration("binary_threshold"), value_type=int),
            "image_depth": ParameterValue(
                LaunchConfiguration("image_depth"), value_type=int),
        }],
        condition=IfCondition("true"),     # 检测节点总是要起
    )

    return LaunchDescription(args + [set_shm, camera, detector])
