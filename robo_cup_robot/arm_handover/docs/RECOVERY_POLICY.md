# Startup recovery policy — one automatic initial J3 only

- The independent receptionist Arm serial owner may see a latched ESP32 `J3` during startup. If this is the **first fault episode** before this node commands homing or arm motion, it can send ONE automatic `R` after fresh external safety/empty-gripper/base-stopped/Serial-authority signals. No operator reset pulse is required.
- Reset command consumes the one-shot budget *before* I/O. After `I fault cleared` + a newly reported `J0`, the controller issues normal `X → H` startup with acknowledgement checks.
- A `J3` during the new homing/movement, an unacknowledged reset, a repeated `F` after reset acknowledgment, or any post-homing fault latches FAILED and forbids additional `R`. Repeated J3 telemetry while still in the same pre-reset incident does NOT count as a second episode.
- The node will NOT automatically rehome after a successful homing or bypass external emergency-stop/clearance. A stale/missing supervisor input blocks first R/H; the system does not guess physical safety.
- `R` only clears firmware fault flags; it does not remove a mechanical jam, inaccurate AS5600 calibration, unsafe joint angle or blocked gripper. `X` is a deceleration stop, not a physical E-stop. Do not use in an occupied environment until mechanical envelope and E-stop are validated.
