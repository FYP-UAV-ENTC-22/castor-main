# vehicle

Flight controller interfacing and manual drone control. Runs on
every drone's Raspberry Pi.

| Path | What it is |
|---|---|
| [`PX4-Autopilot/`](PX4-Autopilot/) | Fork. Flight firmware, including the RAPTOR neural-policy module (`src/modules/mc_raptor`). Its `msg/` definitions are what the companion's `px4_msgs` is generated from. |
| [`tools/`](tools/) | `mavlink_sniff.py` (receive-only MAVLink inspector) and `raptor_goto.py` (streams position targets to RAPTOR; never arms). |
