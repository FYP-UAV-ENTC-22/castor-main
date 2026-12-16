"""System component: the supervisor (YASMIN + behaviour trees), the mission node, the RAPTOR figure-8
switch (raptor8), the app's flight tests (flight_test, temporary: feat/flight-tests) and optional recording.

  record:=true            record this robot's topics to MCAP under /var/log/castor/bags
  takeoff_height:=2.0     mission node: metres above home before handing over to RAPTOR
  use_sim_time:=false     mission node: time its states on the simulator's /clock (stack_sim)
  ft_height:=5.0          flight test 1: metres above the take-off point
  ft_level:=5.0           flight test 2: metres above the team's ground level (it forms ft_extra higher)
  ft_extra:=1.0
  ft_soft_landing:=true   flight tests: touch down in Offboard at ft_v_touchdown m/s (false: PX4 Land from 0.3 m)
  ft_v_touchdown:=0.2

The mission node is the temporary take-off / MARL / hold / land state machine. It
commands nothing unless the ground station sends /team/command "takeoff", and its
commands reach PX4 only if the vehicle component forwards them (enable_commands).
"""

import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from castor_common.launch_helpers import RESPAWN_DELAY_S, component_group, robot


def generate_launch_description():
    cfg = robot()
    supervisor = Node(
        package="castor_supervisor",
        executable="supervisor",
        name="supervisor",
        parameters=[{
            "robot_id": cfg.robot_id,
            "robot_namespace": cfg.namespace,
            "fc_enabled": cfg.fc.enabled,
            "required_components": ["vehicle", "localization", "planning"],
            "update_gate_path": LaunchConfiguration("update_gate_path"),
            "mission_tree": PathJoinSubstitution([FindPackageShare("castor_supervisor"), "trees", "mission.xml"]),
        }],
        output="screen",
        respawn=True,
        respawn_delay=RESPAWN_DELAY_S,
    )

    mission = Node(
        package="castor_supervisor",
        executable="mission",
        name="mission",
        parameters=[{
            "robot_id": cfg.robot_id,
            "robot_namespace": cfg.namespace,
            "team_size": cfg.team_size,
            "team_index": cfg.team_index,
            "takeoff_height": LaunchConfiguration("takeoff_height"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }],
        output="screen",
        respawn=True,
        respawn_delay=RESPAWN_DELAY_S,
    )

    raptor8 = Node(
        package="castor_supervisor",
        executable="raptor8",
        name="raptor8",
        parameters=[{
            "robot_id": cfg.robot_id,
            "robot_namespace": cfg.namespace,
            "control_enabled": cfg.fc.control,
        }],
        output="screen",
        respawn=True,
        respawn_delay=RESPAWN_DELAY_S,
    )

    # TEMPORARY (feat/flight-tests): the app's team flight tests. Idle until the app starts one.
    flight_test = Node(
        package="castor_supervisor",
        executable="flight_test",
        name="flight_test",
        parameters=[{
            "robot_id": cfg.robot_id,
            "robot_namespace": cfg.namespace,
            "team_index": cfg.team_index,
            "control_enabled": cfg.fc.control,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "test1_height": ParameterValue(LaunchConfiguration("ft_height"), value_type=float),
            "test2_level": ParameterValue(LaunchConfiguration("ft_level"), value_type=float),
            "test2_extra": ParameterValue(LaunchConfiguration("ft_extra"), value_type=float),
            "soft_landing": ParameterValue(LaunchConfiguration("ft_soft_landing"), value_type=bool),
            "v_touchdown": ParameterValue(LaunchConfiguration("ft_v_touchdown"), value_type=float),
        }],
        output="screen",
        respawn=True,
        respawn_delay=RESPAWN_DELAY_S,
    )

    bag_dir = os.path.join("/var/log/castor/bags", f"{cfg.namespace}_{datetime.now():%Y%m%d_%H%M%S}")
    recorder = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("record")),
        cmd=["ros2", "bag", "record", "--storage", "mcap", "--output", bag_dir,
             "--regex", f"^/{cfg.namespace}/.*|^/team/.*"],
        name="recorder",
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("update_gate_path", default_value="/run/castor/update_gate"),
        DeclareLaunchArgument("takeoff_height", default_value="4.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("ft_height", default_value="5.0"),
        DeclareLaunchArgument("ft_level", default_value="5.0"),
        DeclareLaunchArgument("ft_extra", default_value="1.0"),
        DeclareLaunchArgument("ft_soft_landing", default_value="true"),
        DeclareLaunchArgument("ft_v_touchdown", default_value="0.2"),
        component_group("system", [supervisor, mission, raptor8, flight_test, recorder]),
    ])
