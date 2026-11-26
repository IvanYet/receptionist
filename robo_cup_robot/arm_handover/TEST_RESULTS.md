# One-Shot Startup J3 Test Results

**16/16 simulated tests passed.** Ran on 2026-11-23 with Python unit-test stubs, no ROS middleware or ESP32 connected.

Command:

```bash
PYTHONPATH=ros2_ws/src/receptionist_arm python3 -m unittest discover -s ros2_ws/src/receptionist_arm/test -v
```

Included tests: initial J3 -> automatic R -> fresh J0 -> X -> H; full simulated J3 -> pointing_done; second J3 -> FAIL with no second R; reset and stop ack timeouts, J3 during homing -> FAIL, normal J0 -> X -> H, valid J2 skipping homing, and base travel wait.

**Not hardware validated.** No mechanical, electrical or real ROS 2 tests were performed in this container.
