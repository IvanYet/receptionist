# Source cross-check and exact limitations

Project conversations requested: `Branch · Arm ROS2 Integration Plan`, `Branch · Branch · Arm ROS2 Integration Plan`, `Branch · Branch · Branch · Arm ROS2 Integration Plan` (through 23 Nov 2026).

The handover is grounded in available records and exact inspected uploaded firmware (`Arm_v3_CAN_RC_ROS_Diagnostic.ino`) plus project memory (`WeiHeng_C21N_PROJECT_MEMORY_2026-11-22(1).md`) and retrieved C20K serial bridge text. The entire uninterrupted source transcript of all three branches and the **current on-laptop ACTIVE_C21N V7 patched source were not available as extractable files to this package builder**. No fabricated claim of reading every character of the full transcripts, inspecting currently flashed binary, or executing on the real arm.

Verified recorded protocol and constraints: 115200, `H`, `A n radians`, `?`, `J <state> q0..q4 g`, `I control Serial`; one serial owner; RC priority over serial; homing order 1,3,4,2,0; hard joint limits; C21N READY order and values. Historical C21READY was used, but shield-clearance sweep has not been exhaustively certified. Prior C20C2 base shield collision was real. The user proposed `A3≈-0.5` to make the arm point forward; **that orientation and path are not proven**.

Deliberate architectural decision: package is standalone single serial owner for receptionist mode, not an overwrite of C21N bridge. Friend's Codex must integrate publishers and subscriber with existing receptionist flow. If running pickup and receptionist in one long-running ROS stack, the right integration is to put the motion gateway *inside* the one existing C21N bridge rather than run two bridges. No camera required here. The package intentionally uses sequential firmware `A` commands with feedback rather than MoveIt/controller playback, and does not claim collision-free online planning.

Hardware-in-the-loop compilation and test were NOT available in this environment. Python syntax/unit tests and ROS simulation logic are supplied; the recipient must run ROS 2 Humble tests and physical commissioning before enabling live motion.
