# can

Controller Area Network. Generic SocketCAN hardware interface for the rover comms
library, plus translators. One `generic_can_hardware_interface` node per CAN loop:
it moves raw frames between the bus and ROS2 topics and does not encode or decode
payloads. That stays in the comms library, on whichever node owns the topic (the
translators below).

## Topics

| Topic | Direction | Contents |
|---|---|---|
| `/can/<loop_name>/incoming` | node → you | every frame that has no typed topic |
| `/can/<loop_name>/<message_type>` | node → you | optional per-type topics |
| `/can/<loop_name>/outgoing` | you → node | anything published here is written to the bus |

All topics use `rover_msgs/msg/GenericCommsMsg`.

## Layout

```
include/socket_can.h, src/socket_can.cpp     raw socket, no ROS2 in it
include/can_topic_routing.h                  the switch case: type -> topic name
include/generic_can_hardware_interface.hpp,
src/generic_can_hardware_interface.cpp       the loop node
src/ptz_translator.cpp                       Vector3 -> PTZ frames
src/mini_rover_translator.cpp                /cmd_vel -> mini rover drive frames
src/lighting_translator.cpp                  /lights/cmd <-> LED panel frames
config/can_loop_on_board.yaml                loop node params + link settings
config/lighting_translator.yaml              lighting translator params
launch/generic_can_interface_bringup_on_board.launch.py   one loop
launch/lighting_translator.launch.py         lighting translator
launch/can_bringup.sh                        ip link bring up
```

The message is `rover_msgs/msg/GenericCommsMsg`.

## Build

`comms.h`, `device_ids.h` and `comms.c` come from the FirmFlake submodule
(`FirmFlake/common_libraries/comms`); `comms.c` is compiled into each executable.
If the submodule is empty, run `git submodule update --init FirmFlake`. To use a
different checkout:

```bash
colcon build --packages-select can --cmake-args -DCOMMS_DIR=/abs/path/to/comms
```

## Run

Bring the interface up once after plugging in the CANable:

```bash
src/can/launch/can_bringup.sh --interface can0 --bitrate 500000 --sample-point 0.875 --restart-ms 100
```

Then:

```bash
ros2 launch can generic_can_interface_bringup_on_board.launch.py loop_name:=main can_interface:=can0
```

Or let the launch file do the bring-up (needs passwordless sudo for `ip`):

```bash
ros2 launch can generic_can_interface_bringup_on_board.launch.py loop_name:=main bring_up_interface:=true
```

Multiple loops: include the loop launch once per loop with a different
`loop_name`, `can_interface`, and optionally `config_file`.

No hardware? A virtual bus works for testing the ROS side:
`sudo ip link add vcan0 type vcan && sudo ip link set vcan0 up`, then launch
with `can_interface:=vcan0`.

## Adding a typed topic

Add a case to `type_to_topic_suffix()` in `can_topic_routing.h`. That is the
only edit — the node walks every message type at startup and creates a
publisher for anything that returns a name.

## Gotchas

- The interface is a udev-level thing. If the CANable is unplugged the node
  dies; the launch file sets `respawn=True` so it comes back once the interface
  returns (though you will need to re-run `can_bringup.sh`, since a re-enumerated
  interface comes back down).
- `ENOBUFS` on write means the tx queue filled up. Usually that means nothing
  else on the bus is ACKing frames — check termination and that another node is
  actually powered.
- The node only accepts 29-bit extended ids, because that is what comms uses.
  Standard-id traffic is logged (throttled) and dropped.
- If a message type you expected on its own topic keeps landing in `incoming`,
  look for the throttled "no typed topic" warning. It prints the type id that
  actually came off the bus, which is almost always a `msg_type_t` mismatch
  between the sender's firmware and this build.
- CAN FD frames longer than `MAX_MESSAGE_PAYLOAD_SIZE_BYTES` are dropped, since
  comms' `can_msg_t` cannot hold them.
- The node has no device id of its own. Frames on the outgoing topic go out
  with the `sender_id` the publisher filled in (29-bit id = `sender_id << 16 | type`),
  so each translator sets its own `device_id` parameter.