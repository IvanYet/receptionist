# Independent USB serial architecture

```text
Your friend's receptionist navigation / speech / base software
        |  std_msgs/Bool on five subscribed safety/task topics
        v
Wei Heng receptionist_arm ROS 2 Humble controller (independent node)
   USB exclusive pyserial @115200 <------> ARM ESP32-S3 only
   Sends ?, X, H, A automatically on normal startup/mission
   Accepts *single-shot guarded startup* R only after J3 hold and inspection
   Publishes raw serial J/I/F, valid JointState, status, moving, pointing_done and recovery_required
        |
        +--> receptionist continues speech only when pointing_done is true
```

The node does not launch or import C21N; there is no second serial owner as long as your friend's system never separately opens the Arm ESP32 USB device. Base/Master hardware links may operate normally on their own devices. Multiple consumers should subscribe to `/receptionist_arm/raw_serial` instead of opening the Arm USB directly.

Live domain 0; dry-run domain 59. ESP32 command priority still applies: RC (CH3) > ROS `N` > manual serial `A/H`; the node verifies `I control Serial` regularly rather than assuming its writes are accepted. Homing/pointing and physics are independent of arm camera and MoveIt.

The only new recovery topic is `/receptionist_arm/no longer used (one-shot initial J3 auto recovery)`: a freshly published `false` then `true` from a human after examining a *new* J3 fault. An always-true publisher must not be used. An R ack requires `I fault cleared` and a J0 frame with a later timestamp before the controller can return to ordinary X→H startup.
