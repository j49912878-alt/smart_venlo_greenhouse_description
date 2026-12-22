from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("smart_venlo_greenhouse_description")
    urdf_file = PathJoinSubstitution([pkg_share, "urdf", "smart_venlo_greenhouse.urdf.xacro"])
    rviz_file = PathJoinSubstitution([pkg_share, "rviz", "greenhouse.rviz"])

    use_gui_arg = DeclareLaunchArgument("use_gui", default_value="true", description="Start joint_state_publisher_gui")

    robot_description = {
        "robot_description": Command(["xacro ", urdf_file, " use_gazebo:=false"])
    }

    return LaunchDescription([
        use_gui_arg,
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_file],
        ),
    ])
