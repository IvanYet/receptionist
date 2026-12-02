# CLAUDE HANDOFF V5 — V3.2 Fast Shutdown (STRICT ADDITIVE-ONLY)

**AUTHORITY:** Use this document **and** the attached `WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN.zip`. Supersedes the previous V2/V3/V4 handoff documents. The supplied face package (V3.2) is the **already tested working mini-display system**, including position calibration, automatic fullscreen, responsive Ctrl+C and ROS 2 subscriber. **Do not revert to an older ZIP.**

## 0. MANDATORY CODE-PRESERVATION RULE (highest priority)

This is an **ADDITIVE-ONLY integration** of a self-contained animated face display into an **already working** RoboCup ROS 2 Humble robot with three tasks: Receptionist, Help Me Carry and Restaurant.

### DO NOT edit existing functional behaviour

Do **not** modify, refactor, optimize, simplify, reorder, delete, rename, replace, or rewrite ANY existing competition logic, even to fix unrelated bugs. Explicitly protected areas:

- Navigation paths, waypoints, planners, maps, localization, TF, docking or motor drive
- Camera nodes, depth, object/person/bag detection, gesture recognition, ReID or tracking
- Mechanical arm, stepper/serial drivers, gripper and motion-planning execution
- Speech-to-text (STT/ASR), transcription settings, microphone/audio pipeline, text-to-speech (TTS), conversational wording or retries
- Task state machines, flow control, task order, exception handlers, timing, timeouts, competition-specific parameters
- Existing ROS 2 topics, action/service interfaces, launch arguments, nodes, names, dependencies, environment and configuration
- Existing GUI/monitor arrangement, beyond independently starting the provided face process

### Only allowed additions

1. Add `std_msgs/msg/String` imports (only where absent) and **one or two face publisher objects** to existing ROS nodes that have verified existing task-event boundaries; reuse a task coordinator when appropriate. **Do not create a new task node or subscriber just for publishing.**
2. Add minimal `publish()` calls at genuine existing task-start, start/end STT/recording boundaries, genuine final task completion, and genuine abort/cancel/failure *after* existing cleanup.
3. Copy the **self-contained provided** `weiheng_face_bridge` package and GIF assets unchanged into the current ROS 2 workspace. It already contains its own subscribers.
4. Register **exactly one** face bridge in the existing startup/launch chain as an additive launch action, without changing or disabling any other launches.
5. Add only indispensable dependencies for the new face node; avoid global upgrades, removals and `apt autoremove`.
6. Add optional narrow comments/logs explaining the new publisher calls, without modifying the original task algorithm.

**No other edits are authorized.** If an integration point or final action completion boundary is ambiguous or requires restructuring, **STOP and describe precisely what additional change would be needed; request explicit approval before changing it.** Never silently fix or refactor existing code. Preserve original code and make a backup or git commit/diff before touching files.

## 1. What the provided V3.2 package already does

- Displays original bundled GIFs unchanged: `smile.gif` (natural smile), `normal.gif` (loading), `sleep.gif` (sleep/ZZZ).
- Launches default `sleep` face; `start` event wakes to `smile`.
- On matching `complete`/`abort`/`cancel`/`fail` event returns to `sleep`.
- Discards late `smile`/`normal` expressions after completion until next task starts.
- Runs Tk on the mini HDMI display and **restores locally calibrated position to auto-fullscreen**; this is based on `~/.config/weiheng_yellow_face/screen_position.json` for the *logged-in onboard Linux user*. Screen calibration must be done **separately on the onboard laptop**; the desktop calibration does not transfer automatically.
- Has an explicit SIGINT/SIGTERM handler and `exec` launcher for responsive Ctrl+C while closing the face process. Only the face process is affected.
- Provides a ROS 2 Python subscriber and ROS launch file. **Do not add duplicate subscribers to the three tasks.**

**Never change the provided GUI, ROS topic protocol, or GIF artwork without asking.**

## 2. Exact topic contract (preserve verbatim)

Both topics use **`std_msgs/msg/String`** with queue depth 10.

| Topic | Payload | Exact effect |
|---|---|---|
| `/robot/face/task_event` | `start:receptionist` | smile, set active task |
| | `complete:receptionist` | sleep after final real task action |
| | `start:help_me_carry` | smile, set active task |
| | `complete:help_me_carry` | sleep after final real task action |
| | `start:restaurant` | smile, set active task |
| | `complete:restaurant` | sleep after final real task action |
| | `abort:<task>` | sleep **after** existing cleanup |
| | `cancel:<task>` | sleep **after** existing cleanup |
| | `fail:<task>` | sleep **after** existing cleanup |
| `/robot/face/expression` | `smile` | show smile GIF |
| | `normal` | show animated neutral/loading GIF |
| | `sleep` or `idle` | show sleeping GIF |

Allowed task names are exactly `receptionist`, `help_me_carry`, `restaurant`. Do not introduce aliases, rename topics, or create extra topic types.

## 3. Required expression transitions and timing

### Receptionist

- On genuine task entry: `start:receptionist` → smile.
- **Keep smiling** while asking for and recording the guest's name or favourite drink.
- **After each guest audio capture ends**, immediately before STT processing: publish `normal` → loading.
- **When final transcript is available**, or when STT errors/times out: publish `smile` *before* confirming/retrying. The same applies independently to name and drink answers.
- **After the whole task's final TTS/audio playback, movements, and actions actually finish**: publish `complete:receptionist` → sleep. Do not publish completion when a final message is merely queued.
- Only on genuine abort/cancel/failure of task, after safe cleanup: matching terminal event. Recoverable transcript retry is NOT a task failure.

### Help Me Carry

- On real task entry: `start:help_me_carry` → smile.
- **Smile continuously** throughout following, detection, pointing, picking, carrying, delivery and speech. No loading transition.
- After all final real task actions and TTS finish: `complete:help_me_carry` → sleep. On genuine abort/cancel/failure, terminal event after cleanup.

### Restaurant

- On genuine task entry: `start:restaurant` → smile.
- **Immediately before mic listening/recording starts**: publish `normal` → loading during recording AND transcription.
- On final transcript, STT error or timeout: publish `smile` → smile before order confirmation/retry.
- Repeat only at existing per-customer or per-order boundaries. **Do not** emit task completion after each order; only after the entire Restaurant task is done, including final TTS/actions: `complete:restaurant` → sleep.
- Abort/cancel/fail events only for genuine task termination after cleanup.

**Never introduce arbitrary delays or block asynchronous actions merely for visual effects.** The face is telemetry/UI only; task action success and flow must never depend on face acknowledgments.

## 4. Minimal Python publisher example (illustrative — adapt to existing classes)

```python
from std_msgs.msg import String  # only if absent

# In the existing rclpy Node.__init__ — each publisher constructed ONCE:
self.face_expression_pub = self.create_publisher(String, '/robot/face/expression', 10)
self.face_task_event_pub = self.create_publisher(String, '/robot/face/task_event', 10)

# Only at verified, existing points; no new sleeps/retries/state machine:
self.face_task_event_pub.publish(String(data='start:receptionist'))
self.face_expression_pub.publish(String(data='normal'))
self.face_expression_pub.publish(String(data='smile'))
self.face_task_event_pub.publish(String(data='complete:receptionist'))
```

If the implementation is C++, use an equivalent publisher with `std_msgs::msg::String`. If task execution is orchestrated by a central coordinator, prefer putting lifecycle publishers there to avoid duplicate/conflicting task starts and finishes. **Do not add any new ROS subscribers to existing competition tasks** solely for this feature; the face package is already the subscriber.

ROS 2 traffic is asynchronous; for very short tasks or startup race, do not modify task flow or add arbitrary task delays. Instead, explain the delivery issue and propose a minimal GUI-side QoS/startup solution for approval.

## 5. Launch and monitor integration — protect laptop usability

1. Identify the existing onboard ROS 2 Humble workspace and launch coordinator; **do not assume a workspace path**.
2. Copy package and register exactly one `weiheng_face_bridge` face node using its supplied `launch/face_display.launch.py` or an equivalent additive launch action; preserve all other nodes.
3. Ensure the face GUI starts **within the logged-in desktop graphical session** and inherits the correct `DISPLAY`, `XAUTHORITY`/Wayland environment, RMW implementation and ROS domain. Do not make it headless or alter the entire desktop session.
4. Keep the laptop and any external monitor usable in Ubuntu **Join Displays**. On the onboard machine only, calibrate once with `bash scripts/calibrate_screen.sh` → drag face to mini screen → F11. Later launches auto-fullscreen on that screen with no title bar. Do not switch to the legacy SDL display-index path without reason.
5. Maintain same `ROS_DOMAIN_ID` used by all the robot task publishers (previous development setup used `37`; check the existing environment). Do not force a new value globally.
6. Keep the face node alive across all three tasks. Do **not** restart it for each expression change or each task.

Current local CLI on a development laptop (after extracting ZIP):

```bash
cd ~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
bash scripts/start_face.sh
```

Standalone ROS test publish calls:

```bash
bash scripts/publish_face.sh event start:receptionist
bash scripts/publish_face.sh expr normal
bash scripts/publish_face.sh expr smile
bash scripts/publish_face.sh event complete:receptionist
```

## 6. Deliverables and acceptance criteria for Claude

**Before edits:** examine original task source; list each intended *existing* callback/entry/completion location. Preserve originals. Then make only additions above.

**After edits**, deliver:

1. A file-by-file inventory (new files vs old files modified), identifying the exact reason for every change.
2. A **unified diff** showing every insertion in existing task/launch files, with no unrelated changes. Any removed/replaced existing line is unauthorized unless user explicitly approved it.
3. Onboard workspace-specific `colcon build`, `source`, startup and test commands using **verified paths**, not guesses.
4. Proof of **one** face node subscriber, ROS topics visible, and the onboard mini screen fullscreen without taking over the normal laptop desktop.
5. Event traces for all three tasks and final-completion/abort paths; show no early task completion and no extra publishes during other tasks.
6. Confirmation that the face GUI promptly terminates on Ctrl+C and normal task operations remain unaffected; clearly distinguish tests performed from tests still needed.
7. Explicit confirmation that existing navigation, perception, arm, voice, task parameters, task flow, safety, and unrelated launch code have not changed.

If the current code doesn't expose a reliable callback to know a task has finished, **do not invent one by rewriting the task**. Report exact location and ask for authorization. If existing ROS code isn't a Node where the needed publisher can be placed without changing control flow, explain and ask before adding orchestration.

## 7. Verification status and limits

- The face V3.2 GUI and original GIFs were checked in a container virtual Linux X display.
- Ctrl+C immediate exit was tested on preview and a **fake ROS API** harness, not live ROS Humble/DDS. The user's V3.1 had already confirmed physical mini-screen fullscreen functionality, and the saved position feature has been preserved.
- The **three original GIF files are unchanged byte-for-byte** from V3.1.
- The face package is ready as a standalone template; the three robot task publishers and real task-completion signals still need to be integrated by Claude on the existing onboard robot repository.

**Priority reminder:** Do not change any existing functional code except the smallest additive publisher calls and the single face launch registration. If a broader change seems necessary, stop and request explicit approval.
