

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, PathJoinSubstitution


def generate_launch_description():

    # URDF via xacro 
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("ur5e_description"), "urdf", "ur.urdf.xacro"]
    )
    robot_description = Command(["xacro ", xacro_file, " name:=ur5e"])

    # RViz config
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("ur5e_description"), "rviz", "view_robot.rviz"]
    )

    # Nodes
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        output="screen",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        output="log",
    )

    return LaunchDescription([robot_state_publisher, rviz2])
