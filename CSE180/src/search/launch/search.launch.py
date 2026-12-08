"""Start the warehouse people search: the discover detector and the search node.

Needs the simulation already running:
    ros2 launch gazeboenvs tb4_warehouse.launch.py
Then:
    ros2 launch search search.launch.py
    ros2 launch search search.launch.py run_search:=false   # detector only, e.g. for teleop tests

Both nodes run with use_sim_time. No node is given a name here on purpose: the
search process also contains the course Navigator node, and a launch-file
name would be applied as a __node remap to every node in that process. Without
a name, the parameters are written for '/**', so the Navigator gets
use_sim_time as well.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Detector settings passed through to discover (defaults match the node's).
    detector_args = [
        ('conf_threshold', '0.5', 'minimum person score kept by the detector'),
        ('max_rate_hz', '5.0', 'maximum detection rate, in frames per second of image time'),
        ('num_threads', '2', 'ONNX Runtime intra-op threads'),
        ('publish_debug_image', 'true', 'publish /detections/image with the boxes drawn'),
    ]
    types = {'conf_threshold': float, 'max_rate_hz': float, 'num_threads': int,
             'publish_debug_image': bool}

    declared = [DeclareLaunchArgument(name, default_value=default, description=desc)
                for name, default, desc in detector_args]
    declared.append(DeclareLaunchArgument(
        'run_search', default_value='true',
        description='also start the search node (false: detector only)'))

    discover = Node(
        package='search',
        executable='discover',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': True,
            **{name: ParameterValue(LaunchConfiguration(name), value_type=types[name])
               for name, _, _ in detector_args},
        }],
    )

    search = Node(
        package='search',
        executable='search',
        output='screen',
        emulate_tty=True,
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('run_search')),
    )

    return LaunchDescription(declared + [discover, search])
