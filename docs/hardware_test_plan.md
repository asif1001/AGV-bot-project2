# Hardware test plan (one device at a time)

Goal: prove each physical interface independently before adapting linorobot2
bringup, odometry, SLAM, or Nav2.

Reference: `hardware_rebuild_reference.json`

## Rules

- Never command motors until Test 4 safety checklist is signed.
- Raise drive wheels before any ODrive velocity command.
- Keep a physical motor-power disconnect available.
- Do not start SLAM or Nav2 until Tests 1–5 pass.
- Mark each test PASS / FAIL / BLOCKED with evidence (commands + output).

## Test order

| ID | Subsystem | Motion? | Pass criteria |
|----|-----------|---------|---------------|
| HW-01 | Raspberry Pi USB/serial inventory | No | Stable device paths identified; dialout permissions OK |
| HW-02 | YDLidar `/scan` | No | Fresh LaserScan, correct frame, measured rate |
| HW-03 | ESP32 compass serial | No | Heading messages with freshness; display-only |
| HW-04 | ODrive telemetry | No (zero only) | Serial, voltage, states, encoders readable; input_vel=0 |
| HW-05 | ODrive low-speed wheel direction | Yes (lifted) | Left/right signs match reference; zero stops |
| HW-06 | Camera MJPEG | No | Stream opens; camera failure does not affect motors |
| HW-07 | ODrive bridge `/odom` (no motion) | No | `/odom` + TF from encoders; motors stay 0 |
| HW-08 | linorobot2 description/TF stub | No | URDF/TF matches measured geometry placeholders |

## linorobot2 adaptation note

Stock linorobot2 expects micro-ROS firmware for odometry and `/cmd_vel`.
This robot uses ODrive from the Raspberry Pi. After HW-01…HW-05 pass, we
will add a single ODrive bridge that publishes `/odom` and consumes `/cmd_vel`
instead of flashing the stock Teensy firmware.
