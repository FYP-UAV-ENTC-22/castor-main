# planning

The multi-agent flycrane policy: where it is trained, and the onboard node that
runs it on each drone's Raspberry Pi.

| Path | What it is |
|---|---|
| [`MARL_cooperative_aerial_manipulation_ext/`](MARL_cooperative_aerial_manipulation_ext/) | Fork. The Isaac Lab flycrane tasks and the MAPPO/IPPO training scripts. |
| [`skrl/`](skrl/) | Fork. The RL algorithms, installed editable into the `castor` env. |

Training needs Isaac Sim and an NVIDIA GPU, so it never runs on a Pi; it uses
Isaac Lab from [`../simulation/IsaacLab`](../simulation/IsaacLab). The Pi image
for this component contains only the onboard policy runtime, never the training
stack.

RAPTOR, the inner-loop policy on the flight controller, lives in PX4:
[`../vehicle/PX4-Autopilot/src/modules/mc_raptor`](../vehicle/PX4-Autopilot/src/modules/mc_raptor).

## Onboard runner (`castor_policy`)

`policy_runner` runs the raptor_v1.1 flycrane policy: each step it builds the
training env's observation (payload pose, its one-hot, own pose and velocities,
goal error; three frames), runs the ONNX model and turns the 3-D output into a
position increment, exactly as the env does (`setpoint_step_scale`,
`setpoint_leash`, target yaw = the drone's yaw when the policy starts). The
setpoint goes to `<ns>/vehicle/setpoint` in the vehicle's own odometry frame, and
the vehicle component hands it to RAPTOR on the FC.

It flies the mode the system layer asks for on `<ns>/planning/command`, while
every input that mode needs is fresh: `steady` holds a fixed setpoint, `lift`
climbs until the payload hangs at the model's lift height, `policy` runs the
MARL policy; `off` (or a stale command) publishes nothing and RAPTOR holds
position. In every mode it reports the hand-over check (own cable taut, payload
clear of the ground) from the model's rig geometry.
Its own state is PX4's estimate in the world frame, from the localization
component (`<ns>/localization/odom`), and it turns its world-frame setpoints back
into PX4's frame with `<ns>/localization/map_to_odom`; without them it does not
fly. The payload pose comes from `payload_state_prefix`: in stack_sim the
simulator's model of the payload's estimate over Wi-Fi. `own_state:=sim` takes
the simulator's ground truth for the drone instead (stack_sim only).
`<ns>/planning/status` reports whether it is active, why not, and the goal errors.

The policy is a package of the active setup in [`setups/`](../../setups) at the
repo root, delivered by the castor-setup image at `/opt/castor/setup` (not in
the planning image) and overridable by mounting a setup at `/var/lib/castor/setup`; its manifest sets the runner's
parameters, and the setup's `runner:` settings go on top. See
[`setups/README.md`](../../setups/README.md). Besides what training did, the
manifest says how to fly the policy on this airframe (`flight.hpp`): the point
on the drone the policy calls its position (its setpoint is moved back to the
body origin for RAPTOR), the step scale, an optional speed cap, a low-pass on
the velocity feedforward, the goal box (the payload positions training covered),
and the task's drone speed limits: the setpoint's step shrinks above the soft limit
and stops at the hard one, where training would have ended the episode.

### Long goals: legs in a moving frame

Training starts and ends every episode inside the goal box, in a frame fixed to
the env. A goal of any distance is therefore flown as straight legs
(`legs.hpp`), each spanning at most `leg_box_fraction` of the box on every axis
(default 0.5), and each leg in its own frame: the world shifted so the leg's
midpoint sits at the box centre. When the payload is within the goal tolerance of
a leg's end (`goal_position_tolerance` / `goal_orientation_tolerance`, the env's
goal_achieved), the next leg and its frame are taken; every leg asks for the
goal's orientation. Only the policy's observation is in the leg frame, its three
history frames all rendered in the current one; setpoints, odometry, commands and
status stay in the world frame, and `goal_reached` is about the commanded goal.
The goal is held at or above the box floor. Leg starts and arrivals are logged.
`leg_box_fraction: 0` flies in the world frame with the goal clamped into the box,
as before.
