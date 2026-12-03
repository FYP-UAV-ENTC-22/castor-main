# How the payload's pose reaches this drone, on <ns>/localization/payload_link (1 Hz).
# The payload's ESP32 reads it from every drone and sends it to the ground over LoRa, so the
# app's control panel shows each drone's link. Fixed size (no strings) so the ESP can read
# the CDR directly.

builtin_interfaces/Time stamp
uint32 robot_id
float32 rate_hz          # poses received over the last second
float32 since_last_ms    # time since the newest pose arrived, -1 if none yet
float32 max_gap_ms       # longest time between two poses over the last second, -1 if under two
float32 stamp_age_ms     # newest pose: arrival minus its header.stamp. Its delay, but only when this
                         # host's clock follows the payload ESP's (SNTP); -1 if none yet
uint64 received          # poses received since start
# Delay of the poses received over the last second (arrival minus header.stamp), -1 if none.
# Valid when this host's clock follows the payload ESP's (SNTP). Added after the fields above
# so a reader of the older message still finds those at the same offsets.
float32 delay_p50_ms
float32 delay_p99_ms
float32 delay_max_ms
