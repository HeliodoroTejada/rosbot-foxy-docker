import os
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def launch_slam(context):
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    rewrites = {'use_sim_time': use_sim_time}
    if LaunchConfiguration('referencia_odom').perform(context) == 'true':
        if use_sim_time.perform(context) != 'true':
            raise ValueError('La referencia de odometría requiere Gazebo y su reloj.')
        rewrites.update(use_scan_matching='false', do_loop_closing='false')

    # In Foxy, a node-specific YAML key can win over a later /** dictionary.
    # Rewrite the node-specific key so hardware and simulation select one clock.
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites=rewrites,
        convert_types=True)

    return [launch_ros.actions.Node(
        parameters=[configured_params, {'use_sim_time': use_sim_time}],
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )]


def generate_launch_description():
    rosbot_description = get_package_share_directory('rosbot_description')
    return LaunchDescription([
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='true',
            description='Use simulation clock; set false for a physical robot'
        ),
        DeclareLaunchArgument(
            name='params_file',
            default_value=os.path.join(rosbot_description, 'config',
                                       'slam_toolbox_sim.yaml'),
            description='Full path to the SLAM parameters file'
        ),
        DeclareLaunchArgument(
            'referencia_odom', default_value='false', choices=['true', 'false'],
            description='Project scans using the exact odometry provided by Gazebo'),
        OpaqueFunction(function=launch_slam),
    ])

if __name__ == '__main__':
    generate_launch_description()
