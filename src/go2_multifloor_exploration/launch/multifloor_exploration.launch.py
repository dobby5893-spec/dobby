import os
from fastlio_nav_bridge.checkpoint_store import restore_floor_state
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time')
    package_share = get_package_share_directory('go2_multifloor_exploration')
    params = os.path.join(package_share, 'config', 'multifloor.yaml')

    resume_path = LaunchConfiguration('resume_state').perform(context)
    exploring = LaunchConfiguration('exploration_enabled').perform(context).lower() == 'true'
    require_ready = LaunchConfiguration('require_startup_ready').perform(context).lower() == 'true'
    manager_resume = {}
    slice_resume = {}
    if resume_path:
        state = restore_floor_state(resume_path)
        manager_resume = dict(resume_enabled=True, resume_task_id=str(state.get('task_id', '')), resume_floor_z=float(state['active_floor_z']),
                              resume_visited_floors=[float(x) for x in state['visited_floors']],
                              resume_stair_history=ParameterValue(
                                  str(state.get('stair_history', '')), value_type=str),
                              resume_phase=int(state['phase']),
                              resume_has_residuals=bool(state.get('has_residuals', False)))
        slice_resume = dict(initial_floor_z=float(state['active_floor_z']))
    return [
        Node(
            package='go2_multifloor_exploration',
            executable='floor_slice_node',
            name='floor_slice_node',
            parameters=[params, {'use_sim_time': use_sim_time, 'managed_floor_sessions': exploring}, slice_resume],
            output='screen',
        ),
        Node(
            package='go2_multifloor_exploration',
            executable='multifloor_manager',
            name='multifloor_manager',
            parameters=[params, {'use_sim_time': use_sim_time, 'require_startup_ready': require_ready,
                                 'exploration_enabled': exploring,
                                 'floor_termination_dir': ParameterValue(LaunchConfiguration('floor_termination_dir'),value_type=str),
                                 'floor_termination_resume_dir': str(Path(resume_path).parent) if resume_path else ''},
                        manager_resume],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('exploration_enabled', default_value='true'),
        DeclareLaunchArgument('require_startup_ready', default_value='false'),
        DeclareLaunchArgument('resume_state', default_value=''),
        DeclareLaunchArgument('floor_termination_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
