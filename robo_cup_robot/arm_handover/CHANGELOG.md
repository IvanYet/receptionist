# Changes — One-Shot Startup J3 Edition

From `WeiHeng_Receptionist_Arm_Independent_StartupRecovery_2026-11-23`:

- Removed per-fault operator authorization topic and three-reset loop.
- Added a **single automatic R when startup J3 is first observed before this node has homed/moved** and fresh safety/source is verified; no manual reset needed in this case.
- Requires I fault cleared and fresh J0 before normal startup X → H.
- Any repeated J3 after a reset, or during homing/movement, ends in FAILED with no second R.
- Retained independent ESP32 serial ROS 2 ownership, fresh J2 target checking, pointing topics, safety freshness, commissioning approval and non-latching X awareness.
- Replaced recovery tests and updated README/Codex docs. No ESP32 firmware modifications.
