"""Bring up Estun SLAM and navigation in a new map session."""
import ipaddress
from pathlib import Path
import sys
import tempfile
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


ROOT = Path(__file__).resolve().parents[1]
NS = "eston"
FRONT = "/eston/laser_front/scan"
REAR = "/eston/laser_rear/scan"


def nav_parameters(*, optimistic=False):
    defaults = Path(get_package_share_directory("nav2_bringup"), "params", "nav2_params.yaml")
    base = yaml.safe_load(defaults.read_text())
    params = {"/eston/" + name: base[name] for name in ("controller_server", "planner_server", "bt_navigator")}
    planner = params["/eston/planner_server"]["ros__parameters"]
    planner["GridBased"].update(allow_unknown=optimistic, tolerance=.05, use_astar=True)
    control = params["/eston/controller_server"]["ros__parameters"]
    control.update(controller_frequency=15., odom_topic="/eston/odom", failure_tolerance=2. if optimistic else .3)
    control["progress_checker"].update(required_movement_radius=.035, movement_time_allowance=10.)
    control["general_goal_checker"].update(xy_goal_tolerance=.06, yaw_goal_tolerance=.10)
    control["FollowPath"] = dict(
        plugin="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        desired_linear_vel=.05, lookahead_dist=.30, use_velocity_scaled_lookahead_dist=False,
        transform_tolerance=.2, rotate_to_heading_angular_vel=.13, max_angular_accel=.25,
        rotate_to_heading_min_angle=.35, use_rotate_to_heading=True, allow_reversing=False,
        use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=2.,
        min_approach_linear_velocity=.025, approach_velocity_scaling_dist=.25,
        regulated_linear_scaling_min_speed=.025, use_cost_regulated_linear_velocity_scaling=False,
        use_interpolation=True)
    navigator = params["/eston/bt_navigator"]["ros__parameters"]
    navigator.update(global_frame="eston_map", robot_base_frame="eston_base", odom_topic="/eston/odom",
                     default_nav_to_pose_bt_xml=str(ROOT / "nav2" / ("rolling_goal.xml" if optimistic else "short_goal.xml")),
                     default_nav_through_poses_bt_xml=str(ROOT / "nav2" / "single_goal_only.xml"))
    footprint = [[.405, .2725], [.405, -.2725], [-.405, -.2725], [-.405, .2725]]
    for name, frame in (("local_costmap", "eston_odom"), ("global_costmap", "eston_map")):
        obstacles = dict(plugin="nav2_costmap_2d::ObstacleLayer", observation_sources="front rear",
                         footprint_clearing_enabled=True)
        for key, topic in (("front", FRONT), ("rear", REAR)):
            obstacles[key] = dict(topic=topic, data_type="LaserScan", marking=True, clearing=True,
                                  obstacle_max_range=4., raytrace_max_range=5., expected_update_rate=.30)
        costmap = dict(global_frame=frame, robot_base_frame="eston_base", footprint=str(footprint),
                       footprint_padding=.05, resolution=.05, update_frequency=8., publish_frequency=2.,
                       transform_tolerance=.2, track_unknown_space=True, always_send_full_costmap=True,
                       plugins=["live_map", "inflation_layer"],
                       live_map=dict(plugin="nav2_costmap_2d::StaticLayer", map_topic="/map",
                                     map_subscribe_transient_local=True, subscribe_to_updates=False),
                       inflation_layer=dict(plugin="nav2_costmap_2d::InflationLayer",
                                            inflation_radius=.50, cost_scaling_factor=4.))
        if name == "local_costmap":
            costmap.update(rolling_window=True, width=4, height=4)
            if not optimistic:
                costmap["obstacles"] = obstacles
                costmap["plugins"].insert(1, "obstacles")
        if optimistic:
            costmap["live_map"]["map_topic"] = "/eston/map"
            if name == "global_costmap":
                costmap["track_unknown_space"] = False
        params[f"/eston/{name}/{name}"] = {"ros__parameters": costmap}
    params["/eston/collision_monitor"] = {"ros__parameters": dict(
        base_frame_id="eston_base", odom_frame_id="eston_odom", cmd_vel_in_topic="/eston/cmd_vel_nav",
        cmd_vel_out_topic=("/eston/cmd_vel_obstacle_checked" if optimistic else "/eston/cmd_vel_collision_checked"),
        transform_tolerance=.15, source_timeout=.25,
        base_shift_correction=False, stop_pub_timeout=2., polygons=["near_stop"],
        near_stop=dict(type="polygon", action_type="stop", max_points=0, visualize=True,
                       polygon_pub_topic="near_stop_zone",
                       points=[.60, .39, .60, -.39, -.60, -.39, -.60, .39]),
        observation_sources=["front", "rear"],
        front=dict(type="scan", topic=FRONT, enabled=True), rear=dict(type="scan", topic=REAR, enabled=True))}
    if optimistic:
        params["/eston/behavior_server"] = {"ros__parameters": dict(
            global_frame="eston_odom", robot_base_frame="eston_base", transform_tolerance=.2,
            cycle_frequency=10., behavior_plugins=["wait"], wait={"plugin": "nav2_behaviors/Wait"},
            costmap_topic="local_costmap/costmap_raw", footprint_topic="local_costmap/published_footprint")}
    return params


def nodes(context):
    host = LaunchConfiguration("host").perform(context)
    bind = LaunchConfiguration("bind").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    sim = LaunchConfiguration("test_clock").perform(context)
    if sim not in ("true", "false") or (sim == "true" and mode != "offline"):
        raise ValueError("test_clock is only available in offline mode")
    simulated = sim == "true"
    clock_args = ["-p", "use_sim_time:=true"] if simulated else []
    reports = LaunchConfiguration("reports").perform(context)
    timeout = float(LaunchConfiguration("mission_timeout").perform(context))
    explore_arg = LaunchConfiguration("explore_unknown").perform(context)
    if not 5. <= timeout <= 3600. or explore_arg not in ("true", "false"):
        raise ValueError("invalid mission timeout or exploration flag")
    optimistic_arg = LaunchConfiguration("optimistic_planning").perform(context)
    if optimistic_arg not in ("true", "false"):
        raise ValueError("invalid optimistic planning flag")
    exploring = explore_arg == "true"
    optimistic = optimistic_arg == "true"
    if exploring and optimistic:
        raise ValueError("select one unknown-space planning mode")
    if mode not in ("offline", "preview", "execute") or bool(host) != (mode != "offline"):
        raise ValueError("offline requires no host, preview and execute require an SRC host")
    if mode == "execute" and (LaunchConfiguration("footprint_confirmed").perform(context) != "true"
                              or not reports):
        raise ValueError("execute requires a confirmed footprint and a report directory")
    if host:
        ipaddress.IPv4Address(host)
    if bind:
        ipaddress.IPv4Address(bind)
    specs = (("nav2_controller", "controller_server"), ("nav2_planner", "planner_server"),
             ("nav2_bt_navigator", "bt_navigator"), ("nav2_collision_monitor", "collision_monitor"))
    if optimistic:
        specs = specs[:2] + (("nav2_behaviors", "behavior_server"),) + specs[2:]
    with tempfile.NamedTemporaryFile(mode="w", prefix="eston-nav2-", suffix=".yaml", delete=False) as file:
        config = nav_parameters(optimistic=optimistic)
        if simulated:
            for component in config.values():
                component["ros__parameters"]["use_sim_time"] = True
        yaml.safe_dump(config, file)
        params_path = Path(file.name)
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda *_: params_path.unlink(missing_ok=True))])),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node",
             name="slam_toolbox", parameters=[str(ROOT / "slam.yaml"),
             {"use_sim_time": simulated, "map_update_interval": .30 if (exploring or optimistic) else 1.0,
              "minimum_travel_distance": .05 if optimistic else .15,
              "minimum_travel_heading": .08 if optimistic else .15}], output="screen"),
        ExecuteProcess(cmd=[sys.executable, "-m", "eston_robot.nav_health", "--ros-args", *clock_args,
                            "-p", f"explore_unknown:={explore_arg}",
                            "-p", f"optimistic_planning:={optimistic_arg}"], cwd=str(ROOT), output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", namespace=NS,
             name="navigation_lifecycle", parameters=[dict(autostart=True, use_sim_time=simulated, node_names=[n for _, n in specs])],
             output="screen"),
    ]
    if simulated:
        actions.append(ExecuteProcess(cmd=[sys.executable, str(ROOT/"tests"/"sim_clock.py")],
                                      cwd=str(ROOT), output="screen"))
    if optimistic:
        actions.append(ExecuteProcess(cmd=[sys.executable, "-m", "eston_robot.rolling_guard",
                                           "--ros-args", *clock_args],
                                      cwd=str(ROOT), output="screen"))
    for package, name in specs:
        remaps = [("cmd_vel", "cmd_vel_nav")] if name == "controller_server" else []
        actions.append(Node(package=package, executable=name, name=name, namespace=NS,
                            parameters=[str(params_path)], remappings=remaps, output="screen"))
    if host:
        address = ["--host", host] + (["--bind", bind] if bind else [])
        actions += [
            ExecuteProcess(cmd=[sys.executable, "-m", "eston_robot.slam_bridge", *address],
                           cwd=str(ROOT), output="screen"),
            ExecuteProcess(cmd=[sys.executable, "-m", "eston_robot.drive_bridge", *address,
                                *(["--enable-motion"] if mode == "execute" else []),
                                "--ros-args", "-r", "__ns:=/eston"], cwd=str(ROOT), output="screen"),
        ]
    if mode != "offline":
        actions.append(Node(package="tracer_bringup", executable="nav2_adapter", namespace="classroom",
                            parameters=[dict(backend_namespace="/eston", map_frame="eston_map",
                                             base_frame="eston_base", enable_execution=mode == "execute",
                                             reference_map_sha256=uuid.uuid4().hex * 2,
                                             report_directory=reports, mission_timeout_sec=timeout,
                                             explore_unknown=exploring, explore_footprint_radius_m=.58)],
                            output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="offline"),
        DeclareLaunchArgument("test_clock", default_value="false"),
        DeclareLaunchArgument("host", default_value=""),
        DeclareLaunchArgument("bind", default_value=""),
        DeclareLaunchArgument("reports", default_value=""),
        DeclareLaunchArgument("mission_timeout", default_value="35"),
        DeclareLaunchArgument("explore_unknown", default_value="false"),
        DeclareLaunchArgument("optimistic_planning", default_value="false"),
        DeclareLaunchArgument("footprint_confirmed", default_value="false"),
        OpaqueFunction(function=nodes),
    ])
