# v3.5.3.2 changes

- New server-only heading trim input, apply button, raw vs corrected display.
- Central correction mapping for all server heading consumers: Manual, WP, map, telemetry.
- 0.001-degree signed offset and ±180-degree validation; offset resets on restart.
- Active WP: sends neutral and re-aligns to current waypoint; no stale heading alignment timer.
- Raw B1/B2 packets, 10Hz telemetry log and client/HYPACK NMEA remain unchanged.
- Fixed maximum GUI height to display lower panels at 1920x1080.
- Added independent unit, GUI, WP state-realignment regression tests.
