"""Single ROS2 process tree; critical exits stop control, optional model exits degrade."""
import os
import json
import math
import yaml
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,IncludeLaunchDescription,RegisterEventHandler,EmitEvent,LogInfo,ExecuteProcess
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    root=Path(LaunchConfiguration('project_root').perform(context)).resolve()
    session = os.environ.get('TRACER_LIVE_SESSION_DIR')
    generated = Path(session) if session else root/'generated'
    if not (generated/'nav2.yaml').is_file():raise RuntimeError('Run start_ros2.sh to generate configuration first')
    env={'TRACER_PROJECT_ROOT':str(root)}
    backend=LaunchConfiguration('start_backend').perform(context).lower()=='true'
    navigation=LaunchConfiguration('navigation').perform(context).lower()=='true'
    drive=LaunchConfiguration('enable_drive').perform(context).lower()=='true'
    task2=LaunchConfiguration('task2').perform(context).lower()=='true'
    if drive and not navigation:raise RuntimeError('enable_drive requires navigation')
    if task2 and not navigation:raise RuntimeError('task2 requires navigation')
    nodes=[Node(package='tracer_bringup',executable='mapping_backend',parameters=[{'start_backend':backend}],additional_env=env,output='screen'),
           Node(package='tracer_bringup',executable='lio_bridge',additional_env=env,output='screen'),
           Node(package='tracer_bringup',executable='model_adapter',additional_env=env,output='screen'),
           Node(package='tracer_bringup',executable='model_recorder',parameters=[{'output_dir':LaunchConfiguration('output_dir').perform(context),'save_interval_s':10.}],additional_env=env,output='screen')]
    # Mapping/odometry are critical. Model export/display are optional and may
    # fail without taking control of an otherwise healthy navigation task.
    actions=[RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='Critical mapping/odometry component exited'))])) for node in nodes[:2]]
    actions += [RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[LogInfo(msg='Optional model component exited; navigation retains live safety checks')])) for node in nodes[2:]]
    actions+=nodes
    if navigation:
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/'navigation.launch.py')),
                      launch_arguments={'enable_drive':str(drive).lower(),'bridge':'false'}.items()))
    if task2:
        source=json.loads((generated/'map_source.json').read_text())
        robot_config=yaml.safe_load((root/'robot.yaml').read_text())
        task_config=robot_config.get('task2',{})
        dimensions=robot_config['robot']
        margin=max(.10,float(robot_config['realtime_navigation']['footprint_margin_m']))
        radius=math.hypot(dimensions['length_m']/2+margin,dimensions['width_m']/2+margin)
        locations='' if session else os.environ.get('TRACER_DESTINATIONS','')
        server=Node(package='tracer_bringup',executable='nav2_adapter',namespace='classroom',
            parameters=[{'enable_execution':drive,'reference_map_sha256':source['sha256'],
                'destinations_file':locations,'mission_timeout_sec':float(task_config.get('mission_timeout_s',180.)),
                'stop_timeout_sec':float(task_config.get('stop_timeout_s',5.)),
                'ready_timeout_sec':float(task_config.get('readiness_timeout_s',8.)),
                'explore_unknown':bool(session and os.environ.get('TRACER_LIVE_FRONTIERS')=='true'),
                'explore_footprint_radius_m':radius,
                'report_directory':str(root/'results/task2_runs')}],output='screen')
        gateway=Node(package='tracer_bringup',executable='coordinate_gateway',additional_env=env,output='screen',
                     parameters=[{'preview_planning':bool(session and not drive)}])
        actions += [RegisterEventHandler(OnProcessExit(target_action=server,
            on_exit=[EmitEvent(event=Shutdown(reason='Task-2 navigation server exited'))])),server,gateway]
        if LaunchConfiguration('task2_web').perform(context).lower()=='true':
            command=['bash',str(root.parent/'realtime_mapping_usage/start_fixed_map_path_preview.sh')]
            if drive:command.append('--enable-navigation')
            actions.append(ExecuteProcess(cmd=command,additional_env=env,output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('project_root',default_value=os.environ.get('TRACER_PROJECT_ROOT','')),
        DeclareLaunchArgument('start_backend',default_value='true'),
        DeclareLaunchArgument('navigation',default_value='true'),
        DeclareLaunchArgument('enable_drive',default_value='false'),
        DeclareLaunchArgument('task2',default_value='false'),
        DeclareLaunchArgument('task2_web',default_value='true'),
        DeclareLaunchArgument('output_dir',default_value=''),OpaqueFunction(function=start)])
