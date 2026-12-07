# robot.yaml

`/etc/castor/robot.yaml` is the only per-robot file. Every CASTOR container mounts
it read-only, so changing it and restarting the stack (`sudo systemctl restart
castor-stack` on a Pi) moves every node to the new namespace, changes the policy's
one-hot slot, and switches device paths. [robot.example.yaml](robot.example.yaml)
documents every key; `castor_common` (`robot_config.py`) parses it.

On a Pi the dashboard writes it when it sets the Pi up
([castor-dashboard](https://github.com/FYP-UAV-ENTC-22/castor-dashboard), Fleet
page); setting up Pis, releases and updates are described there. A laptop running
the stack next to the simulator uses [docker/robot.laptop.yaml](../../../docker/robot.laptop.yaml).

Unknown keys and bad values stop the containers at start with a message naming
each problem. Check a file without starting anything:

```bash
docker run --rm -v /etc/castor/robot.yaml:/etc/castor/robot.yaml:ro \
    ghcr.io/fyp-uav-entc-22/castor-system:main castor-config check
```

`robot.id` should equal the flight controller's `MAV_SYS_ID`, and `team.size`
must equal the number of agents the deployed policy was trained for. The
planning container reports a model whose input width doesn't fit.

## Which Pis

Any Raspberry Pi 4 or 5 running a **64-bit** OS: Ubuntu 24.04 arm64, or
Raspberry Pi OS (Bookworm) 64-bit. Both run the same `linux/arm64` images.
What differs per model lives in robot.yaml, never in the images:

| | Pi 5 | Pi 4 |
|---|---|---|
| FC UART on GPIO 14/15 | `/dev/ttyAMA0` after adding `dtoverlay=uart0-pi5` to `/boot/firmware/config.txt` | `/dev/ttyAMA0` with `dtoverlay=disable-bt` (otherwise the mini UART, `/dev/ttyS0`) |
| `robot.hardware` | `rpi5` | `rpi4` |

## Between drones and the ground station

Inside a host, containers talk Fast DDS over localhost only. Between hosts,
each host's zenoh bridge carries only what its allow-lists name, chosen by
`zenoh.role`:

| role | sends | receives |
|---|---|---|
| `drone` | its own `/<ns>/*/heartbeat`, `/<ns>/vehicle/{odom,state}` (odom rate-limited), `/<ns>/system/{state,mission}`, `/<ns>/planning/status`, `/<ns>/localization/payload_link` | `/team/*`, `/payload/vehicle/{odom,state}`, the other drones' `system/mission` |
| `ground_station` | `/team/*` | the same topics from every drone |

The payload has no Raspberry Pi, no robot.yaml and no bridge. Its ESP32
([castor-payload](../../../castor-payload)) is the Wi-Fi access point all hosts join and a
zenoh-pico client of every drone's bridge (UDP 7447): it publishes
`/payload/vehicle/odom` to each drone directly, reads each drone's `payload_link`, and
reports to the dashboard over LoRa.

Raw PX4 topics (`/fmu/*`) and all services and actions stay on the drone.
Bridges on one network find each other by multicast and connect (zenoh routers
don't connect to what they discover by default; the rendered config turns that
on). List peers in `zenoh.connect` when multicast is blocked. To widen what
crosses, edit `components/common/castor_common/castor_common/bridge_config.py`.

Test a drone against this laptop as the ground station (all checks, including
restarts):

```bash
docker/tests/zenoh_bridge_test.sh --remote drone1@<pi> [--multicast]
docker/tests/zenoh_bridge_test.sh --local     # both ends on one machine
```

## Flight controller settings (not applied by anything here)

For the uXRCE-DDS link the FC needs, on the port wired to the Pi (example
TELEM2): `UXRCE_DDS_CFG` = that port, its `SER_TELx_BAUD` = `fc.baud` in
robot.yaml (921600), and `UXRCE_DDS_DOM_ID` = 20. Leave `UXRCE_DDS_PTCFG` at 0
(default participant) or set 2 (`px4_participant`): both come from
[docker/fastdds_localhost.xml](../../../docker/fastdds_localhost.xml) and keep PX4's
topics on the Pi. Changing FC parameters is a deliberate manual step. Nothing
in this repository writes to the flight controller.

The vehicle container forwards setpoints and commands (arm, take-off, mode
changes) to PX4 only when robot.yaml has `fc.control: true` (or it is launched
with `enable_setpoint_output:=true` / `enable_commands:=true`). With it off,
nothing on the Pi can fly the drone.

For the RAPTOR figure-8 switch in the app (system/raptor8), the FC also needs
`MC_RAPTOR_ENABLE` 1, `MC_RAPTOR_OFFB` 1 (RAPTOR replaces Offboard and follows
`trajectory_setpoint`) and `MC_RAPTOR_INTREF` 0.

## Safety

No flight-ready aircraft exists yet. Anything that arms a vehicle or spins
motors is props-off until a written bench procedure exists for the Pixhawk 6C
mini.
