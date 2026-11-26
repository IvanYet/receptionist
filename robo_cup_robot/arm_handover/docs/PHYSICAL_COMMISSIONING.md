# Updated note (23 Nov 2026)

Startup now sends automatic **X** from J0 before **H**, requiring an acknowledgement and fresh J0. After J3, **R requires individual post-fault operator authorization**; three attempts is a maximum, not three blind retries. See `RECOVERY_POLICY.md`. Do not pre-mark the pointing path as physically verified.

# Physical motion commissioning / release gates

**THIS HANDOVER'S FULL HOME→READY→POINT SEQUENCE HAS NOT BEEN VERIFIED ON A REAL ROBOT.** It is built from historical C21N READY and an inferred new pointing pose. The values are within numerical firmware limits but there is **no certification of swept collision clearance**. C20C2 previously contacted a base plate/front shield when offline planning missed geometry. The arm can harm people or damage itself if homed or swung while obstructed.

## Before changing `approved=false`

1. Identify the correct ESP32 Arm hardware build and current flashed firmware (`?`, `E`, J0/1/2/3); confirm CAN and switches, RC CH3 off, physical motor E-stop. **Never** open another serial monitor while live coordinator owns the port.
2. Homing must be safe from actual startup posture, with gripper empty and a clear area. A self-home while gripping a bag is prohibited. Check physical switch and stepper/encoder fault behavior and that the node blocks `R` resets.
3. Verify the HOME→READY order on the *actual* build: A0=1.06, A1=-0.35, A2=0.90, A3=-1.50, A4=-0.20, one joint at a time, with full swept clearance past shield/cables and humans. An earlier completed READY operation does not certify the path after mounting changes.
4. Verify NEW READY→POINT transitions A3→-0.50 and A1→-0.40 with a spotter and E-stop; inspect **entire swept path**, not just endpoints. Avoid testing with guests nearby. Do not substitute joint-limit check for collision validation.
5. Confirm the final arm actually points toward the *front of the robot* and designated seat once the base faces it. No camera is used and the joint angle `-0.50` was only an estimate. Tune target after supervised physical tests if necessary.
6. Test nav publishers: safety_clear, base_stationary and gripper_empty are truthfully backed by actual state. Base_stationary must turn false during motion, true only after fully stopped. Verify `seat_facing_ready` arrives only after confirmed seat orientation. Test false/stale input during movements and ensure stop/fault handling works.
7. Confirm the one-serial-owner rule: choose this standalone mode OR integrate its state machine into `ACTIVE_C21N/arm_serial_ros_c20k.py`, not both. Recheck no `ros2_control`/old firmware bridge opens the port concurrently.
8. Re-run unit tests + dry-run and record actual supervised test logs. Then create a receipt with `python3 scripts/approval_template.py`, fill true flags **only after tests**, reviewer and specific hardware version. The hash binds the exact plan; editing the plan invalidates the receipt. A receipt is operator attestation, not automatic sensor proof.

Do not set `approved=true`, `physical_clearance_verified=true`, `e_stop_tested=true`, `homing_clearance_verified=true`, `empty_gripper_verified=true` without actual tests. The live runner refuses missing receipt and stops issuing motion on any fault; `X` is software deceleration only, not a power-level E-stop.

## Evidence grounding

- History: C21N single USB-serial owner, J2 encoder feedback; `H` home command, `A <joint> <rad>`, `?` status, C21READY known order.
- Numerical firmware limits: A0 [0.02,2.65], A1 [-1.60,0.30], A2 [-1.23,1.60], A3 [-1.54,1.26], A4 [-1.55,3.14] radians.
- HOME switch reference posture approximate `[0.0491,0.3000,-1.2000,1.2595,-1.5160]` rad (NOT a safe general start pose).
- C21N known READY `[1.06,-0.35,0.90,-1.50,-0.20]` rad, recorded home-to-ready order A0,A1,A2,A3,A4.
- User proposed pointing A3 approximately -0.5 to look forward; proposed final pose `[1.06,-0.40,0.90,-0.50,-0.20]` rad. No measured proof of physical clearance or forward direction.
- Latest pickup's V7 lifted hold A2=+0.4, A1=+0.2, A3=-1.5 is a separate offline-only trial and MUST NOT be reused for receptionist gesture.
