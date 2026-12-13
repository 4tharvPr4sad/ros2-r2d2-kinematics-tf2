import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg_share = get_package_share_directory('r2d2_description')
    display_launch = os.path.join(desc_pkg_share, 'launch', 'display.launch.py')

    # Reuse robot_state_publisher + RViz2 from r2d2_description, but disable GUI sliders
    include_display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(display_launch),
        launch_arguments={'use_gui': 'false'}.items()
    )

    kinematics_node = Node(
        package='r2d2_kinematics',
        executable='kinematics_node',
        name='r2d2_kinematics_node',
        output='screen'
    )

    return LaunchDescription([
        include_display,
        kinematics_node
    ])
