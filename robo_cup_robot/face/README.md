# Wei Heng RoboCup Yellow Face — V3.2 Fast Shutdown

**Status:** Updated from the user's working V3.1 auto-fullscreen setup. Preserves all GIF bytes, saved-screen calibration, ROS 2 interfaces and competition event semantics. Fixes the terminal Ctrl+C responsiveness problem by using `exec` in the launcher and a signal-to-Tk shutdown handler.

**Environment:** Ubuntu 22.04 desktop + ROS 2 Humble, with a separate mini HDMI touchscreen in **Join Displays** mode. ROS domain typically `37`; do **not** override an existing onboard robot domain without checking.

## 1. What changed from V3.1

- `scripts/start_face.sh`, `preview_face.sh`, `calibrate_screen.sh`: `exec` Python to ensure terminal Ctrl+C reaches Python directly.
- `weiheng_face_bridge/fast_shutdown.py`: new SIGINT/SIGTERM handling using a safe signal flag, Unix Tk wakeup pipe (where available), and a 40 ms GUI poll fallback. All Tk operations remain on the main GUI thread.
- `tk_renderer.py`: idempotent `request_close()` for Ctrl+C, `q`, and window close; avoids re-scheduling timers after closing.
- `face_node.py`: wraps the Tk event loop with the shutdown handler and prints ROS node cleanup progress.
- Added `tests/test_fast_shutdown.py`; fixed manifest and package version bookkeeping.
- **No changes** to the `state_machine.py` or `protocol.py`, animations, expression topics, tasks, or their publisher requirements.

Possible causes of previous slowness include Tk's C event loop and the extra waiting shell layer. These are plausible from V3.1 source, not a measured diagnosis of your laptop.

## 2. Download, unzip, verify location

Download `WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN.zip` into `~/Downloads`.

```bash
cd ~/Downloads
sudo apt-get install -y unzip python3-tk python3-pil
unzip -o WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN.zip -d ~/Downloads
cd ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN
pwd
ls assets scripts weiheng_face_bridge
```

**You do not need to run `bash scripts/calibrate_screen.sh` again** if the V3.1 face already opens on the correct mini display for the *same Linux login user and monitor arrangement*. Calibration is stored in:

`~/.config/weiheng_yellow_face/screen_position.json`

This is outside the ZIP and is reused automatically. Calibrate separately on the **onboard** laptop; its display layout is different.

## 3. Quick preview without ROS 2 (optional)

```bash
cd ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN
bash scripts/preview_face.sh
```

By default, saved calibration should make it open fullscreen on the mini panel. If no calibration is found, drag the window onto the mini screen, click it and press **F11** to save that position. `Esc` leaves fullscreen; `q` closes the window. Press Ctrl+C in the launching terminal to exit. In the **preview only**, `1` = smile, `2` = normal/loading, `3` = sleep.

To redo calibration only if placement is wrong:

```bash
bash scripts/calibrate_screen.sh --reset-position
```

Then drag to mini screen and press F11. Ubuntu Settings → Displays must use **Join Displays**. The laptop should remain the primary display.

## 4. Run real ROS 2 display — exact commands

**Terminal 1 (leave running):**

```bash
cd ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
bash scripts/start_face.sh
```

Expected logs include `[face] Entry point started.`, the ROS topic names, `Expression: sleep`, GUI window logs, then an automatic fullscreen request based on the saved calibration. **The mini screen initially sleeps.** If you want to inspect a window before fullscreen, use `bash scripts/start_face.sh --windowed`.

**Terminal 2 (manual message tests):**

```bash
cd ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
bash scripts/publish_face.sh event start:receptionist  # Smile
bash scripts/publish_face.sh expr normal               # Loading
bash scripts/publish_face.sh expr smile                # Smile
bash scripts/publish_face.sh event complete:receptionist # Sleep
bash scripts/publish_face.sh event start:help_me_carry  # Smile
bash scripts/publish_face.sh event complete:help_me_carry # Sleep
bash scripts/publish_face.sh event start:restaurant     # Smile
bash scripts/publish_face.sh expr normal               # Loading during recording + STT
bash scripts/publish_face.sh expr smile                # Smile
bash scripts/publish_face.sh event complete:restaurant # Sleep
```

Run these one at a time, observing the mini screen before the next command, or use:

```bash
bash scripts/test_lifecycle.sh
```

Useful validation:

```bash
ros2 node list
ros2 topic info /robot/face/expression -v
ros2 topic info /robot/face/task_event -v
```

## 5. Close immediately (Ctrl+C fix)

From **Terminal 1**, press **Ctrl+C once**. The process should close the fullscreen face and return to the shell promptly, printing:

```
[face] Closing face window (SIGINT / terminal Ctrl+C or stop)...
[face] Cleaning up ROS 2 face node...
[face] Face stopped; terminal returned to normal.
```

You may also click the face window and press **q** (or click X when windowed). On your machine, if closing is still slow, the *last printed log line* pinpoints whether Tk closed and ROS cleanup is the remaining delay. Avoid force-killing your existing competition nodes; this is a dedicated face process.

## 6. ROS 2 subscriber contract — unchanged

The **face bridge already subscribes** to both topics. Competition nodes or coordinator need **minimal publishers only**; there is no reason to add another face subscriber in every task.

- `/robot/face/expression` (`std_msgs/msg/String`): `smile`, `normal`, `sleep`, or `idle` (alias of sleep).
- `/robot/face/task_event` (`std_msgs/msg/String`): `start:<task>`, `complete:<task>`, `abort:<task>`, `cancel:<task>`, `fail:<task>`.
- `<task>` is exactly `receptionist`, `help_me_carry`, or `restaurant`.
- At launch: sleep. `start` → smile; `complete`/`abort`/`cancel`/`fail` of active task → sleep. A stale smile/loading command cannot wake the face after completion. Completion for a different task is ignored. **Task code must publish these lifecycle events** at real task boundaries; the face node cannot infer completion.

**Receptionist:** keep smiling when asking/listening to name or favourite drink; after audio capture ends and STT begins → `normal`; after final STT or STT error → `smile`; after entire task's final TTS/actions → `complete:receptionist` → `sleep`.

**Help Me Carry:** `start:help_me_carry` → `smile` throughout; after the actual completed task → `complete:help_me_carry` → `sleep`.

**Restaurant:** `start:restaurant` → smile; immediately before recording starts → `normal` for listening + STT; after final transcript or STT error → smile; after entire Restaurant task and last speech/action → `complete:restaurant` → sleep. *Do not* end the entire task after each customer.

Do **not** add sleep delays to fake processing. Respect existing asynchronous speech completion and cleanup. Keep existing navigation/vision/arm/timing untouched.

## 7. Give this to Claude for additive-only integration

Supply the **V3.2 ZIP** and `CLAUDE_HANDOFF_V5_STRICT_FOR_V3_2.md` (also inside `docs/`). The document is authoritative for preserving existing task code and defining which publishers to add. The unchanged face node should launch **once**. Claude must not refactor other code and must report a file-by-file diff.

For an installed ROS package (after testing and choosing the correct existing workspace), an example standalone build is:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/robocup_face_ws/src
cp -r ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN ~/robocup_face_ws/src/
cd ~/robocup_face_ws
colcon build --symlink-install --packages-select weiheng_face_bridge
source install/setup.bash
export ROS_DOMAIN_ID=37
ros2 launch weiheng_face_bridge face_display.launch.py backend:=tk
```

The `~/robocup_face_ws` above is only an example workspace. Claude must detect the *real existing workspace* and add the face package without disrupting other packages, controllers, launch actions, environment or dependencies. GUI launches must run in the logged-in graphical desktop session (DISPLAY / session environment), not headless.

## 8. Troubleshooting and tests

```bash
cd ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN
bash scripts/diagnose.sh
bash scripts/list_displays.sh
/usr/bin/python3 -m unittest discover -s tests -v
```

For offline shutdown tests requiring a virtual GUI (on a Linux PC with Xvfb):

```bash
sudo apt-get install -y xvfb
xvfb-run -a /usr/bin/python3 -m unittest discover -s tests -v
```

The test suite uses Pillow (`python3-pil`) for GIF verification. This README distinguishes tests executed in the authoring container from the still-needed test on the physical Ubuntu 22.04 and ROS 2 Humble laptop. Do not use `sudo apt autoremove` casually on the robot; it previously listed many ROS Humble packages as removable.

## 9. Verification scope

- Offline code checks and all state-machine tests passed.
- Graphical standalone `SIGINT` and fake-ROS `SIGINT` were tested under Xvfb, including the saved-position auto-fullscreen attempt; terminal exited quickly.
- The original smile/normal/sleep GIF files match V3.1 SHA-256 bytes exactly.
- **Not yet tested here:** real ROS 2 DDS shutdown latency on your Ubuntu laptop, Wayland fullscreen, physical screen; those must be confirmed in situ.
