from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    namespace = LaunchConfiguration("namespace")
    use_rviz = LaunchConfiguration("rviz")
    point_lio_cfg_dir = LaunchConfiguration("point_lio_cfg_dir")
    start_rslidar = LaunchConfiguration("start_rslidar")
    rslidar_launch_file = LaunchConfiguration("rslidar_launch_file")
    driver_start_delay_sec = LaunchConfiguration("driver_start_delay_sec")

    point_lio_dir = get_package_share_directory("point_lio")

    declare_namespace = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Namespace for the node",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="True", description="Flag to launch RViz."
    )
    declare_point_lio_cfg_dir = DeclareLaunchArgument(
        "point_lio_cfg_dir",
        default_value=PathJoinSubstitution([point_lio_dir, "config", "mid360.yaml"]),
        description="Path to the Point-LIO config file",
    )
    declare_start_rslidar = DeclareLaunchArgument(
        "start_rslidar",
        default_value="True",
        description="Whether to launch rslidar_sdk driver before Point-LIO",
    )
    declare_rslidar_launch_file = DeclareLaunchArgument(
        "rslidar_launch_file",
        default_value="start.py",
        description="Launch file under rslidar_sdk/launch",
    )
    declare_driver_start_delay_sec = DeclareLaunchArgument(
        "driver_start_delay_sec",
        default_value="2.0",
        description="Delay seconds before starting Point-LIO after driver launch",
    )

    start_rslidar_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("rslidar_sdk"), "launch", rslidar_launch_file]
                )
            ]
        ),
        condition=IfCondition(start_rslidar),
    )

    start_point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        namespace=namespace,
        parameters=[point_lio_cfg_dir],
        remappings=remappings,
        output="screen",
    )

    start_rviz_node = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        name="rviz",
        remappings=remappings,
        arguments=[
            "-d",
            PathJoinSubstitution([point_lio_dir, "rviz_cfg", "loam_livox"]),
            ".rviz",
        ],
    )

    delayed_point_lio_and_rviz = TimerAction(
        period=driver_start_delay_sec,
        actions=[start_point_lio_node, start_rviz_node],
    )

    ld = LaunchDescription()
    ld.add_action(declare_namespace)
    ld.add_action(declare_rviz)
    ld.add_action(declare_point_lio_cfg_dir)
    ld.add_action(declare_start_rslidar)
    ld.add_action(declare_rslidar_launch_file)
    ld.add_action(declare_driver_start_delay_sec)
    ld.add_action(start_rslidar_driver)
    ld.add_action(delayed_point_lio_and_rviz)

    return ld
