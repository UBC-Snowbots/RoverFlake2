# orion_follow: connecting Orion to the driving side

ROS 2 (Jazzy, `ament_python`) package for the URC 2027 Assist Astronaut task, mainly Follow!. It takes the front camera image and produces two things the driving side can use: where the astronaut is, and what the rover has been told to do.

This README is the interface description. If you are writing the driving side (Nav2, the Following Server, the arm), read sections 2 to 5 and 7. The protocol and the reasons for the rules are in [FOLLOW_PROTOCOL.md](https://github.com/UBC-Snowbots/LearnFlake2/blob/main/orion/docs/FOLLOW_PROTOCOL.md). Orion itself (the pose model, tracker and gesture classifier that `perception_node` runs) lives in [UBC-Snowbots/LearnFlake2 `orion/`](https://github.com/UBC-Snowbots/LearnFlake2/tree/main/orion).

## 1. Node graph

```mermaid
flowchart LR
  CAM["Front RealSense D415<br/>cameras_cpp<br/>/realsense415/image_raw_decoded"] --> PN[perception_node<br/>Orion pose + gesture]
  PN -->|/orion/tracks| TN[tracker_node<br/>lock, range, filter]
  PN -->|"/orion/command<br/>gesture FOLLOW"| MN[mission_node<br/>modes]
  CLI["send_command, voice, button"] -->|/astronaut/command| MN
  SCAN["Sweep lidar /scan<br/>(optional)"] --> TN
  MN -->|/astronaut/lock| TN
  TN -->|/astronaut/follow_status| MN
  TN -->|/astronaut/position| MN
  TN ==>|"/astronaut/position<br/>/astronaut/follow_status"| DRV["Driving side (Tim)<br/>lidar_follow, Nav2"]
  MN ==>|"/astronaut/mode (latched)<br/>/astronaut/come_goal"| DRV
  MN ==>|/arm/handoff_request| ARM[Arm side]
```

The thick arrows go to other teams. Everything else stays inside this package.

| Node | Executable | Config | What it does |
|---|---|---|---|
| `perception_node` | `perception_node` | `config/perception.yaml` | Runs Orion (YOLO11n-pose, then the wave classifier) on every camera frame. Publishes the tracks and, when the gesture fires, one FOLLOW command. |
| `tracker_node` | `tracker_node` | `config/tracker.yaml` | Holds a lock on one person, estimates their position in `camera_link` and publishes it only while the measurement is fresh. |
| `mission_node` | `mission_node` | `config/mission.yaml` | The mode state machine. Turns commands into a mode, lock requests, a come goal and handoff requests. |
| (tool) | `send_command` | | Publishes one command from a terminal. |

## 2. Topics

All names are ROS parameters with these defaults. "Frame" is the `frame_id` of the message, or the frame its numbers are in. `camera_link` is x forward, y left, z up (REP 103), in metres.

| Topic | Type | Publisher | Rate | QoS | Meaning |
|---|---|---|---|---|---|
| `/realsense415/image_raw_decoded` | `sensor_msgs/Image` | cameras_cpp (Ben) | about 30 Hz | best effort | Input. Colour, 640x480. |
| `/scan` | `sensor_msgs/LaserScan` | Tim's `sweep_driver`, frame `laser` | 2 to 10 Hz | sensor data | Optional input to `tracker_node`. Without it the range is monocular (or depth if configured). |
| `/orion/tracks` | `std_msgs/String` (JSON) | perception_node | every processed frame, also when nobody is in view | reliable | People in the image: boxes, keypoints, gesture score. Frame `camera_color_optical_frame`, pixels. |
| `/orion/command` | `std_msgs/String` (JSON) | perception_node | one message per gesture trigger | reliable | Command from the gesture. Only FOLLOW is sent from here today. |
| `/astronaut/command` | `std_msgs/String` (JSON) | `send_command`, voice, button | one message per command | reliable | Same schema as `/orion/command`. |
| `/astronaut/lock` | `std_msgs/String` (JSON) | mission_node | one message per lock request | reliable | Tells the tracker whom to lock on, or to release. |
| `/astronaut/follow_status` | `std_msgs/String` (JSON) | tracker_node | 10 Hz, always | reliable, volatile, depth 10 | Tracker state, range, range source and bearing. |
| `/astronaut/position` | `geometry_msgs/PointStamped` | tracker_node | at most 15 Hz, only while the target is locked and the measurement is fresh | reliable, volatile, depth 10 | The centre of the astronaut's torso. Frame `camera_link`. `header.stamp` is the image capture time. |
| `/astronaut/mode` | `std_msgs/String` (plain text) | mission_node | on every change, and once at startup as `IDLE` | reliable, transient local, depth 1 (latched) | `IDLE`, `FOLLOW`, `STAY`, `COME`, `FETCH` or `GIVE`. |
| `/astronaut/come_goal` | `geometry_msgs/PoseStamped` | mission_node | once per accepted COME | reliable, volatile | The last fresh astronaut position, with its original stamp. Frame `camera_link`. |
| `/arm/handoff_request` | `std_msgs/String` (JSON) | mission_node | once per FETCH or GIVE | reliable, volatile | What the arm should do, and where the astronaut is. |

The driving side reads `/astronaut/mode`, `/astronaut/position`, `/astronaut/come_goal` and `/astronaut/follow_status`.

Tim's `src/learn_drive/scripts/lidar_follow.py` reads `/astronaut/position` when you start it with `-p target_source:=astronaut`. Orion picks who to follow and the lidar tracks them. It only drives while `/astronaut/mode` is `FOLLOW`. Nav2's Following Server takes a `PoseStamped`, so using it later needs a small converter node from `PointStamped`.

A few things are easy to get wrong when you write a subscriber.

The mode is latched. Subscribe with QoS reliable + transient local, depth 1, or you will not get the current value until the next change. In C++ that is `rclcpp::QoS(1).reliable().transient_local()`. From the shell: `ros2 topic echo --qos-durability transient_local --qos-reliability reliable /astronaut/mode`.

`/astronaut/position` goes silent when the astronaut is not being measured. Nothing is republished to keep a consumer alive. If nothing arrives for 2 s, stop. That is the only liveness signal there is.

`/astronaut/come_goal` is not latched. If your node was not running when COME was accepted, it never sees the goal, and it should not drive. Only act on a come goal that arrives while the mode is `COME`.

There is no odometry on the mini rover, so nothing here is in `odom`. Positions are in `camera_link`, which is bolted to the rover body, so they are relative to the rover at the moment of the image. Look the transform up at `header.stamp`. The TF chain `base_link -> camera_link` comes from the draft camera mount (`urdf/camera_mount.urdf.xacro`, published by the launch file). Its numbers are guesses until someone measures the real mount ([CAMERA_MOUNT.md](https://github.com/UBC-Snowbots/LearnFlake2/blob/main/orion/docs/CAMERA_MOUNT.md)).

## 3. JSON schemas

Every JSON message has `"v": 1`. A message with another version is dropped with a warning. Times are floats, in seconds on the ROS clock.

Command (`/orion/command` and `/astronaut/command`):

```json
{"v": 1, "stamp": 1795430712.8, "command": "FOLLOW", "source": "gesture", "track_id": 4}
```

`command` is `FOLLOW`, `STAY`, `COME`, `FETCH`, `GIVE` or `CANCEL`. `source` is `gesture`, `voice`, `button` or `cli`. `track_id` is the Orion track that gave the gesture, or `null`. Only FOLLOW uses it.

Lock (`/astronaut/lock`):

```json
{"v": 1, "stamp": 1795430712.8, "track_id": 4, "reason": "FOLLOW"}
{"v": 1, "stamp": 1795430712.8, "track_id": null, "reason": "FOLLOW"}
{"v": 1, "stamp": 1795430760.1, "track_id": null, "reason": "RELEASE"}
```

`track_id: null` with reason `FOLLOW` means the tracker picks the most central person that has a valid range. `RELEASE` drops the lock.

Follow status (`/astronaut/follow_status`):

```json
{"v": 1, "stamp": 1795430713.1, "state": "TRACKING", "track_id": 4, "range_m": 4.62,
 "range_sigma_m": 0.31, "range_source": "monocular", "bearing_rad": 0.08, "age_s": 0.04}
```

`state` is `IDLE` (no lock), `SEARCHING` (lock requested, no measurement yet), `TRACKING`, `COASTING` (lock held, measurement briefly missing) or `LOST` (gave up). `range_source` is `none`, `lidar`, `depth`, `monocular` or `fused`. `age_s` is now minus the last measurement time. `range_m`, `range_sigma_m`, `bearing_rad` and `age_s` are `null` when unknown.

Handoff request (`/arm/handoff_request`):

```json
{"v": 1, "stamp": 1795430800.2, "action": "FETCH",
 "astronaut_pose": {"x": 2.5, "y": 0.75, "z": 0.1, "frame_id": "camera_link", "stamp": 1795430800.1}}
{"v": 1, "stamp": 1795430900.2, "action": "GIVE", "astronaut_pose": null}
```

`astronaut_pose` is `null` when there was no fresh position.

Tracks (`/orion/tracks`), for reference. Pixels, 17 COCO keypoints as `[x, y, confidence]`:

```json
{"v": 1, "stamp": 1795430712.7, "frame_id": "camera_color_optical_frame", "width": 640, "height": 480,
 "tracks": [{"id": 4, "box": [210.0, 80.0, 330.0, 440.0], "score": 0.91,
             "keypoints": [[270.0, 110.0, 0.9], "... 16 more ..."],
             "gesture_score": 0.07, "gesture_active": true}]}
```

## 4. Modes and what the driving side does

`mission_node` publishes one mode at a time on `/astronaut/mode`. It starts in `IDLE`.

| Mode | Meaning | Driving side |
|---|---|---|
| `IDLE` | No mission. Nothing has been asked, or the last command was CANCEL. The tracker has no lock. | Hold still. No autonomous motion. |
| `FOLLOW` | Follow the astronaut. | Follow `/astronaut/position`: today `lidar_follow.py` in astronaut mode, later maybe the Following Server (`FollowObject`) through a converter to `PoseStamped`. Stop when no position has arrived for 2 s, and carry on if positions come back. The mission side does the rest (section 5). |
| `STAY` | Hold still until the next command. | Cancel the Nav2 goal and zero the velocity. Ignore `/astronaut/position`. The tracker keeps tracking so that COME, FETCH, GIVE and a later FOLLOW work. |
| `COME` | Go to where the astronaut is now. | Cancel following. Send one Nav2 goal at the `/astronaut/come_goal` position, minus 2 m: the point 2 m short of the astronaut on the line from the rover to the astronaut, so the rover stops within the 3 m rule. Do not send a new goal for every position. When the mode changes to `STAY` (arrived or timed out), cancel whatever is left of the goal. |
| `FETCH` | The astronaut asked for an item. | Hold still like STAY. The arm side starts from `/arm/handoff_request` (action `FETCH`). |
| `GIVE` | The astronaut asked the rover to hand something over. | Hold still like STAY. The arm side starts from `/arm/handoff_request` (action `GIVE`). |

A mode change always cancels what the previous mode was doing. FOLLOW to COME to STAY is three separate actions, not one.

The Following Server's `static_object_timeout` should stay disabled. The astronaut stopping is not the end of Follow!. Follow! ends when the next command arrives (rule Q13), which shows up as a new mode.

`mission_node` publishes the come goal and the handoff request just before it publishes the mode. Different topics are not ordered relative to each other on the receiving side, so the goal can still arrive after the mode. Keep the newest come goal with its arrival time. Send your Nav2 goal once, when the mode is `COME` and you hold a goal that arrived no more than 2 s before the mode change, or at any time after it.

A node that starts late gets the current mode from the latched topic. If the mode is `COME` at that moment, there is no goal to act on, so wait for the next mode.

## 5. What mission_node decides

`orion_follow/mission.py` is a plain Python state machine (no ROS) that `mission_node` wraps. Commands come from `/orion/command` and `/astronaut/command`. Parameters are in `config/mission.yaml`. The full rules and the reasons are in [FOLLOW_PROTOCOL.md](https://github.com/UBC-Snowbots/LearnFlake2/blob/main/orion/docs/FOLLOW_PROTOCOL.md) section 5.6. Here is the short version.

What each command does:

- `FOLLOW` sends a lock request and sets `FOLLOW`. If the tracker already holds the lock on the same person (after STAY, for example), it only sets `FOLLOW` and does not send a new request.
- `STAY` sets `STAY`. The lock is kept.
- `COME` needs a position received within `pose_fresh_s` (0.5 s). It publishes `/astronaut/come_goal` once with that position and sets `COME`. Without a fresh position the command is rejected and nothing changes. It never starts a lock on whoever is in view.
- `FETCH` and `GIVE` publish `/arm/handoff_request` with the current position (or `null` if it is not fresh) and set the mode. The mode stays until the next command.
- `CANCEL` sends a lock `RELEASE` and sets `IDLE`.

Debounce. The same command with the same `track_id`, repeated within `debounce_s` (1 s) of the last one that was acted on, is ignored. A command that was rejected (COME without a position) does not start the window, so it can be repeated as soon as there is a position.

Gesture retargeting. While the tracker holds a lock (`TRACKING` or `COASTING`), a gesture FOLLOW from any other track is ignored in every mode, because judges and spectators walk with the astronaut. A gesture for the track that is already followed is a repeat and is ignored. A FOLLOW from voice, button or CLI that names a different `--track-id` does retarget. A gesture can take over only when the tracker does not have the lock: it is `SEARCHING` (so the first pick may be wrong, and Orion's track ids change), `LOST`, `IDLE` or silent. To switch person using only gestures, send CANCEL first.

Lost target. While in `FOLLOW` with no fresh position and a tracker state other than `TRACKING` or `COASTING`, the mode stays `FOLLOW` for `lost_hold_s` (8 s). Your side already stops after 2 s of silence and, in the Following Server, can rotate to search. The tracker itself reports `LOST` after about 3 s and only looks for the astronaut again after a new lock request. That comes from a re-beckon (a gesture FOLLOW is accepted while the tracker is `LOST`) or a FOLLOW command. After `lost_hold_s` the mission gives up. It sends a lock `RELEASE` (so the tracker cannot later pick up a bystander) and sets `STAY`.

COME completion. The driving side has no completion topic, so COME ends by itself and goes to `STAY`. It ends either when a `/astronaut/follow_status` received after the COME reports `TRACKING` with `range_m <= come_arrive_m` (2.5 m), or `come_timeout_s` (30 s) after the goal was published, whichever comes first. If you add a real completion signal later, it replaces these two.

| Parameter | Default | Meaning |
|---|---|---|
| `debounce_s` | 1.0 | Repeat window for identical commands. |
| `pose_fresh_s` | 0.5 | Age limit for a position to count as current (COME, FETCH, GIVE, lost detection). |
| `status_stale_s` | 2.0 | Age limit for a tracker status. |
| `lost_hold_s` | 8.0 | FOLLOW without a target for this long falls back to STAY. |
| `come_arrive_m` | 2.5 | Range at which COME counts as arrived. |
| `come_timeout_s` | 30.0 | COME ends after this long regardless. |
| `tick_hz` | 10.0 | Timer for the timeouts above. |
| `*_topic` | contract names | Topic names. |

Every mode change, ignored command and rejected command is logged at info level with its reason, for example `mode FOLLOW -> STAY: target lost for 8.0 s, lock released, waiting for FOLLOW`.

## 6. Running it

Build in the RoverFlake2 workspace (ROS 2 Jazzy, Python 3.12). `tracker_node` and `mission_node` need only ROS and numpy. `perception_node` also needs Orion from a [LearnFlake2](https://github.com/UBC-Snowbots/LearnFlake2) checkout, plus torch and OpenCV importable by that Python:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/RoverFlake2 && colcon build --packages-select orion_follow --symlink-install
source install/setup.bash
export ORION_HOME=<LearnFlake2>/orion                       # where orion_bench lives
export ORION_MODELS_DIR=<dir with yolo11n_pose_640 and attention_gcn_w48_s0>
```

Start everything:

```bash
ros2 launch orion_follow follow.launch.py
# options: image_topic:=/realsense415/image_raw_decoded  use_mount_tf:=true  device:=cpu
```

This starts `perception_node`, `tracker_node` and `mission_node`. With `use_mount_tf:=true` it also publishes the static transforms of the draft camera mount. Use `use_mount_tf:=false` if something else already publishes `camera_link` and the colour frames. How `perception_node` finds Orion and its models (`ORION_HOME`, `ORION_MODELS_DIR`) is described at the top of `orion_follow/perception_node.py`.

Send a command (works from any terminal that can see the ROS graph):

```bash
ros2 run orion_follow send_command FOLLOW                       # tracker picks the most central person
ros2 run orion_follow send_command FOLLOW --track-id 4 --source button
ros2 run orion_follow send_command STAY
ros2 run orion_follow send_command COME
ros2 run orion_follow send_command CANCEL
```

`send_command` waits up to `--timeout` seconds (default 5) for `mission_node` to be listening, publishes one message, waits for it to be acknowledged and exits 0. Exit code 1 means nobody was listening and nothing was sent.

To watch what is happening:

```bash
ros2 topic echo --qos-durability transient_local --qos-reliability reliable /astronaut/mode
ros2 topic echo /astronaut/follow_status
ros2 topic echo /astronaut/position
```

## 7. Testing the driving side without a camera

You don't need the camera, Orion or the tracker to test your side. Publish the inputs yourself.

First, a fake astronaut 5 m ahead and 0.5 m to the left, at 10 Hz. Stop it with Ctrl-C to simulate losing the astronaut. Your side must stop after 2 s.

```bash
ros2 topic pub -r 10 /astronaut/position geometry_msgs/msg/PointStamped \
  "{header: {stamp: now, frame_id: camera_link}, point: {x: 5.0, y: 0.5, z: 0.0}}"
```

Change `x` and `y` between runs to move the astronaut. The stamp is the current time, as it would be from the tracker.

Second, a mode, latched like the real one. Leave it running, because the mode disappears when the publisher exits.

```bash
ros2 topic pub -r 1 --qos-durability transient_local --qos-reliability reliable \
  /astronaut/mode std_msgs/msg/String "{data: FOLLOW}"
```

Replace `FOLLOW` with `STAY`, `COME`, `FETCH`, `GIVE` or `IDLE`. Stop one publisher before you start the next, otherwise your node sees two modes alternate.

Third, a come goal. Send it once, after setting the mode to `COME`.

```bash
ros2 topic pub --once /astronaut/come_goal geometry_msgs/msg/PoseStamped \
  "{header: {stamp: now, frame_id: camera_link}, pose: {position: {x: 6.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

You can also run the real `mission_node` and drive it by hand, with only the fake position above. It then produces the mode and the come goal the same way it does in the field:

```bash
ros2 run orion_follow mission_node --ros-args --params-file src/orion_follow/config/mission.yaml
ros2 run orion_follow send_command FOLLOW     # mode FOLLOW (the lock request has no tracker to answer it)
ros2 run orion_follow send_command COME       # needs the fake position to be running; one come goal, mode COME
ros2 run orion_follow send_command STAY
```

Without a tracker running, `FOLLOW` falls back to `STAY` after `lost_hold_s` unless the fake position is publishing (a fresh position counts as "target available"). `COME` goes back to `STAY` after `come_timeout_s`, or earlier if you publish a status:

```bash
ros2 topic pub --once /astronaut/follow_status std_msgs/msg/String \
  '{data: "{\"v\":1,\"stamp\":0.0,\"state\":\"TRACKING\",\"track_id\":1,\"range_m\":2.0}"}'
```

QoS for `/astronaut/position`: the tracker publishes reliable, `mission_node` subscribes best effort, and `ros2 topic pub` publishes reliable by default, so all of these connect. A reliable or best effort subscriber on your side both work.

## 8. Assumptions

We picked these so the pipeline works with the most basic hardware. Each one is a single line to change once the real answer is known.

The camera is on the rover body, level, facing forward and fixed (no pan or tilt). It is not on the arm. It is the front RealSense D415 (`cameras_cpp` name `realsense415`, topic `/realsense415/image_raw_decoded`; the HMI camera map labels it Front). Orion's own default, `--source ros2`, reads the same topic.

The mount is a draft. `config/tracker.yaml` and `urdf/camera_mount.urdf.xacro` hold guessed numbers (position on the rover, yaw, pitch, roll). A yaw error of 1 degree is 8.7 cm sideways at 5 m, so the numbers must be measured before any test that counts ([CAMERA_MOUNT.md](https://github.com/UBC-Snowbots/LearnFlake2/blob/main/orion/docs/CAMERA_MOUNT.md)).

There is no odometry on the mini rover. The tracker therefore filters in the rover-fixed `camera_link` frame, and `/astronaut/position` is in `camera_link`, not `odom`. When wheel encoders exist, a consumer can transform the position into `odom` with TF, and the topic does not change.

There is no aligned depth, because the RealSense runs as plain UVC video. Range comes from the lidar when `/scan` and its TF are present, and from the size of the torso in the image when they are not. With neither lidar nor depth the range is monocular only. That needs a person in view with shoulders and hips visible, and the error grows with distance (about 0.25 m at 5 m, more at 10 m). `range_source` says `monocular` so the consumer can lower its speed.

The only gesture is the stand-in wave, and it means FOLLOW. STAY, COME, FETCH, GIVE and CANCEL come from `/astronaut/command` (voice, button or `send_command`).

Messages are JSON in `std_msgs/String` for now, not new `rover_msgs` types. The schema version field `v` is there so they can be replaced without a silent mismatch.

## 9. Tests

```bash
cd src/orion_follow                           # from the RoverFlake2 root
python3 -m pytest test -q                     # all of them; the ROS tests skip without rclpy
source /opt/ros/jazzy/setup.bash && python3 -m pytest test/test_mission_ros.py -q    # mission_node with send_command, about 1 minute
```

`test/test_mission.py` covers every state machine transition without ROS. `test/test_mission_ros.py` starts `mission_node` and `send_command` as processes in a private ROS domain and checks the topics, including the latched mode seen by a late subscriber.
