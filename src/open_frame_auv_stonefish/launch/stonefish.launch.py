import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('open_frame_auv_stonefish')
    scenario_path = os.path.join(pkg_share, 'scenarios', 'ocean_world.scn')
    data_path = os.path.join(pkg_share, 'data') + '/'

    rate = LaunchConfiguration('rate', default='100.0')
    res_x = LaunchConfiguration('window_res_x', default='1280')
    res_y = LaunchConfiguration('window_res_y', default='720')
    quality = LaunchConfiguration('rendering_quality', default='medium')

    # Ensure libStonefish.so in ~/.local/lib and stonefish_ros2 libs are discoverable
    local_lib = os.path.expanduser('~/.local/lib')
    try:
        sf_pkg_share = get_package_share_directory('stonefish_ros2')
        sf_lib = os.path.normpath(os.path.join(sf_pkg_share, '..', '..', 'lib'))
    except Exception:
        sf_lib = ''

    paths = [p for p in [local_lib, sf_lib] if p and os.path.exists(p)]
    curr_ld = os.environ.get('LD_LIBRARY_PATH', '')
    if curr_ld:
        paths.append(curr_ld)
    new_ld = ':'.join(paths)

    return LaunchDescription([
        SetEnvironmentVariable('LD_LIBRARY_PATH', new_ld),

        DeclareLaunchArgument('rate', default_value='100.0', description='Simulation rate (Hz)'),
        DeclareLaunchArgument('window_res_x', default_value='1280', description='Window width'),
        DeclareLaunchArgument('window_res_y', default_value='720', description='Window height'),
        DeclareLaunchArgument('rendering_quality', default_value='medium', description='Rendering quality (low, medium, high)'),

        # Stonefish Simulator with Real Water Ocean & Wave Shaders
        Node(
            package='stonefish_ros2',
            executable='stonefish_simulator',
            arguments=[
                data_path,
                scenario_path,
                rate,
                res_x,
                res_y,
                quality
            ],
            output='screen'
        ),

        # /cmd_vel (Twist) -> 6-Thruster Setpoints
        Node(
            package='open_frame_auv_stonefish',
            executable='thrust_allocator_stonefish.py',
            name='thrust_allocator_stonefish',
            output='screen'
        )
    ])
