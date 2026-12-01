"""装甲板检测的启动文件：一条命令把相机节点和检测节点一起拉起来。

用法：
  ros2 launch itl_armor armor.launch.py                              # 自动找相机
  ros2 launch itl_armor armor.launch.py source:=mock                 # 无相机时用合成装甲板
  ros2 launch itl_armor armor.launch.py source:=mock replay_dir:=... # 回放一个图片目录
  ros2 launch itl_armor armor.launch.py armor_only:=true             # 相机已在别处跑着
  ros2 launch itl_armor armor.launch.py params:=/path/to/armor.yaml  # 换一份参数

【为什么检测节点这边只传一个 params 文件，不再一条条列参数】
讲义 6.1 要求「离线程序与 ROS 节点共用同一份库和同一套参数，结果必须能复现」。
上一版 launch 里写死了 large_armor_spacing_ratio、enemy_color 几个值，结果出现了最难查
的一类差异：直接 `ros2 run` 加载 yaml 是对的、`ros2 launch` 起是错的 —— 同一个算法在
两条启动路径上行为不同，任何「复现」都无从谈起。现在两条路径都只认
config/armor.yaml 这一个来源，launch 只管「把两个节点拉起来」。

【为什么这里同时起两个节点】
检测节点订阅的是原始图，相机节点必须先活着；分成两条命令手敲时最容易忘的就是顺序
和 source（第二讲第五节第 7 条）。两个节点之间只靠话题名耦合，所以本文件不做任何
「等相机就绪」的同步：检测节点先起来也没关系，它订阅上了之后第一帧就会处理。

【为什么这里要设置 FASTRTPS_DEFAULT_PROFILES_FILE】
1280x960x3 的 bgr8 图像一条消息 3.7 MB，Humble 默认的 FastDDS 只走 UDP，一个样本要
拆成几千个分片。实测后果非常迷惑人：相机端日志稳定 30.0 fps，订阅端却只有 6～8 fps，
而回调内部只花 6 ms —— 数据在传输层就被丢了，代码里怎么优化都没用。开启共享内存
（SHM）传输后，同一场景下实测 30.0 fps 满帧、一帧不丢、传输延迟 2.9 ms（峰值 4.9 ms）。
配置见 itl_camera/config/fastdds_shm.xml。用 shm:=false 可以退回纯 UDP 做对比实验。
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
    armor_share = get_package_share_directory("itl_armor")
    # 默认参数文件就是安装到 share 里的那一份 —— 与 armor_offline --params 读的是同一个文件。
    default_params = os.path.join(armor_share, "config", "armor.yaml")

    # 共享内存配置档（传输层，不是算法参数）。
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
        DeclareLaunchArgument("params", default_value=default_params,
                              description="检测参数文件（与 armor_offline --params 同一份）"),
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
            "encoding": "bgr8",            # 检测节点只吃 bgr8（RGB 字节序被标成 bgr8 会红蓝颠倒）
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
        # 注意这里没有 parameters=[{...}] 的内联字典：所有检测参数都在 yaml 里。
        # 内联字典会盖掉 yaml 里的同名键，等于又造出「两条启动路径两套参数」。
        parameters=[LaunchConfiguration("params")],
        condition=IfCondition("true"),     # 检测节点总是要起
    )

    return LaunchDescription(args + [set_shm, camera, detector])
