"""Launch the read-only MCB truth evaluator; it does not spawn scene entities."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            'output_csv',
            default_value='datasets/mcb_obb_synth_v1/evaluation/v2_vs_truth.csv',
        ),
        DeclareLaunchArgument('maximum_stamp_delta_sec', default_value='0.5'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
    ]
    node = Node(
        package='vision', executable='mcb_synthetic_truth_evaluator',
        name='mcb_synthetic_truth_evaluator', output='screen',
        parameters=[{
            'output_csv': LaunchConfiguration('output_csv'),
            'maximum_stamp_delta_sec': ParameterValue(
                LaunchConfiguration('maximum_stamp_delta_sec'), value_type=float
            ),
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
    )
    return LaunchDescription(arguments + [node])
