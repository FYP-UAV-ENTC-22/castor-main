"""Planning component: the onboard flycrane policy runner.

The team slot (and so the one-hot agent id) comes from robot.yaml's
team.size / team.index. The policy comes from this host's setup
(setups/README.md): /var/lib/castor/setup when it holds a setup.yaml
(mounted, see docker/docker-compose.prod.yml; stack_sim mounts the chosen
setup there), else /opt/castor/setup, the volume the setup service fills from
the castor-setup image.
`policy:=<id>` flies another policy of that setup, `policy:=<dir>` a package
directory; empty = the setup's policies/ACTIVE. The policy's model.yaml sets
the runner's slot file, rate, observation width and flight settings, and the
setup's `runner:` settings go on top. `model_path:=<file>.onnx` flies a bare
model with the runner's built-in defaults instead. Without any policy the
runner still starts and reports model_loaded=false on <ns>/planning/status.

It flies only when the system layer enables it on <ns>/planning/command, and
then publishes <ns>/vehicle/setpoint. Its own state is PX4's estimate in the
world frame, from the localization component (<ns>/localization/odom and
map_to_odom); own_state:=sim takes the simulator's ground truth instead
(own_state_prefix, stack_sim only). The payload pose comes from
payload_state_prefix: in stack_sim the simulator's model of the payload's
estimate over Wi-Fi.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from castor_common import models, setups
from castor_common.launch_helpers import RESPAWN_DELAY_S, component_group, robot


def runner(context):
    cfg = robot()
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    params = {
        "team_size": cfg.team_size,
        "team_index": cfg.team_index,
        "robot_namespace": cfg.namespace,
        "own_state_source": arg("own_state"),
        "own_state_prefix": arg("own_state_prefix"),
        "payload_state_prefix": arg("payload_state_prefix"),
        "sched_fifo_priority": int(arg("sched_fifo_priority")),
        "run_inference_every_step": arg("run_inference_every_step").lower() == "true",
        "step_trigger": arg("step_trigger"),
        "use_sim_time": arg("use_sim_time").lower() == "true",
    }
    actions = []
    bare = arg("model_path")
    policy = arg("policy")
    if bare:
        params["model_path"] = bare
        actions.append(LogInfo(msg=f"planning: bare model {bare}, runner defaults"))
    elif policy and os.path.isabs(policy):
        try:
            model = models.load(policy)
            params.update(model.runner_parameters(cfg.team_size, cfg.team_index))
            actions.append(LogInfo(msg=f"planning: policy package {model.path}, slot {cfg.team_index}"))
        except models.ModelError as e:
            params["model_path"] = ""
            actions.append(LogInfo(msg=f"planning: NO POLICY: {e}"))
    else:
        try:
            setup = setups.find()
            params.update(setup.runner_parameters(cfg.team_size, cfg.team_index, policy or None))
            ids = setup.data["team"]["ids"]
            note = "" if cfg.robot_id in ids else f" (WARNING: robot id {cfg.robot_id} is not in the setup's ids {ids})"
            actions.append(LogInfo(msg=f"planning: setup {setup.name} at {setup.path}, policy {params['model_id']}, "
                                       f"slot {cfg.team_index}{note}"))
        except (setups.SetupError, models.ModelError) as e:
            params["model_path"] = ""
            actions.append(LogInfo(msg=f"planning: NO POLICY: {e}"))
    if arg("rate_hz"):
        params["rate_hz"] = float(arg("rate_hz"))
    actions.append(Node(
        package="castor_policy",
        executable="policy_runner",
        name="policy_runner",
        parameters=[params],
        output="screen",
        respawn=True,
        respawn_delay=RESPAWN_DELAY_S,
    ))
    return actions


def generate_launch_description():
    cfg = robot()
    return LaunchDescription([
        DeclareLaunchArgument("policy", default_value="", description="a policy id of this host's setup, or a package "
                              "directory; empty = the setup's policies/ACTIVE"),
        DeclareLaunchArgument("model_path", default_value="", description="a bare .onnx instead of a package"),
        DeclareLaunchArgument("rate_hz", default_value="", description="override the model's training rate"),
        DeclareLaunchArgument("own_state", default_value="localization",
                              description="this drone's state: localization (PX4's estimate in the world frame) or "
                              "sim (the simulator's ground truth, stack_sim only)"),
        DeclareLaunchArgument("own_state_prefix", default_value=f"/sim/{cfg.namespace}/state",
                              description="with own_state:=sim: world-frame pose, twist (body rates), twist_inertial"),
        DeclareLaunchArgument("payload_state_prefix", default_value="/sim/payload/state",
                              description="world-frame payload pose"),
        DeclareLaunchArgument("sched_fifo_priority", default_value="0",
                              description="SCHED_FIFO priority for the control loop; 0 = normal scheduling"),
        DeclareLaunchArgument("run_inference_every_step", default_value="false",
                              description="run the model every step on a zero observation (timing)"),
        DeclareLaunchArgument("step_trigger", default_value="timer",
                              description="timer (wall clock, a Pi) or payload (one step per payload sample, stack_sim)"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="the simulator's /clock (stack_sim)"),
        component_group("planning", [OpaqueFunction(function=runner)]),
    ])
