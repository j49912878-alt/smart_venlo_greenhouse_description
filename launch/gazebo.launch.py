from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("smart_venlo_greenhouse_description")
    urdf_file = PathJoinSubstitution([pkg_share, "urdf", "smart_venlo_greenhouse.urdf.xacro"])

    robot_description = {
        "robot_description": Command(["xacro ", urdf_file, " use_gazebo:=true"])
    }

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "smart_venlo_greenhouse", "-z", "0.15"],
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    climate_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["climate_actuators_controller"],
        output="screen",
    )

    gantry_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gantry_controller"],
        output="screen",
    )

    fans_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["exhaust_fans_controller"],
        output="screen",
    )

    return LaunchDescription([
        gz_sim,
        rsp,
        spawn,
        RegisterEventHandler(
            OnProcessExit(target_action=spawn, on_exit=[jsb_spawner, climate_spawner, gantry_spawner, fans_spawner])
        ),
    ])
