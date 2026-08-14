# BrainCo Revo2 Hand Integration Guide

This guide describes how to integrate the BrainCo Revo2 hands into a custom
whole-body controller or learned policy on a Unitree G1. It focuses on the ROS 2
Stark driver included in this repository and does not require the BrainCo UI,
SMACH state machine, cameras, IK, or vision models.

> **Safety:** Starting the driver does not move the hands, but publishing a
> command does. Keep the robot and hands clear, use conservative speed and
> position limits, and require an explicit enable signal before allowing a
> policy to publish commands.

## 1. Architecture

The BrainCo hand motors are not Unitree G1 joints. A 29-DOF G1 remains a
29-DOF robot in Unitree `LowCmd`; the 12 hand actuators use two separate serial
devices and ROS 2 topics.

```text
whole-body policy/controller
        |
        +-- G1 action ----------> Unitree LowCmd / arm controller
        |
        +-- 12 hand actions
              +-- first 6 -----> /left_hand/set_motor_multi_126
              +-- last 6 ------> /right_hand/set_motor_multi_127
```

Do not append the hand actions to `LowCmd.motor_cmd`. Split them from the
policy action and send them through the Stark hand driver.

For the robot configured in this repository:

| Side | Serial device | Slave ID | Baud rate |
|---|---|---:|---:|
| Left | `/dev/ttyUSB2` | 126 (`0x7e`) | 460800 |
| Right | `/dev/ttyUSB1` | 127 (`0x7f`) | 460800 |

The settings are stored in:

- `ros2_stark_ws/src/ros2_stark_controller_new/config/params_revo2_left.yaml`
- `ros2_stark_ws/src/ros2_stark_controller_new/config/params_revo2_right.yaml`

## 2. Start only the hand drivers

For a custom controller, launch the two Stark nodes without starting the
BrainCo arm state machine:

```bash
conda activate g1brainco
source ~/unitree_ros2/setup.sh
source ~/unitree-g1-brainco-hand/ros2_stark_ws/install/setup.bash
ros2 launch ros2_stark_controller_new stark_launch.py
```

Do not run `launch_robot.sh`, the UI/SMACH controller, and a custom policy as
simultaneous hand-command producers. Competing publishers can overwrite one
another's targets.

The hand-only driver can operate while the robot is suspended. Robot standing
mode requirements apply to Unitree arm/body control, not to the independent
serial hand devices.

## 3. Motor order and command units

Every multi-motor command contains six values in this order:

| Array index | Motor ID | Joint |
|---:|---:|---|
| 0 | 1 | Thumb main |
| 1 | 2 | Thumb auxiliary/rotation |
| 2 | 3 | Index |
| 3 | 4 | Middle |
| 4 | 5 | Ring |
| 5 | 6 | Pinky |

Publish `ros2_stark_msgs/msg/SetMotorMulti`. For policy control, the recommended
mode is mode 6:

```text
mode = 6: position target + desired speed
position: 0..1000 (0 fully open, 1000 fully closed)
speed:    1..1000
```

Avoid raw velocity, current, and PWM control for an initial policy integration:

| Mode | Control type |
|---:|---|
| 1 | Position |
| 2 | Velocity |
| 3 | Current |
| 4 | PWM |
| 5 | Position + duration |
| 6 | Position + speed |

Position control is safer because a stale command remains a position target
instead of continuously requesting motion or force.

## 4. Minimal Python interface

The following class can be used inside an `rclpy` controller. Constructing the
class does not publish a movement command. Movement happens only when
`command()` is called explicitly.

```python
import numpy as np
from ros2_stark_msgs.msg import MotorStatus, SetMotorMulti


class BrainCoHands:
    FINGERS = (
        "thumb",
        "thumb_aux",
        "index",
        "middle",
        "ring",
        "pinky",
    )

    def __init__(self, node):
        self.left_pub = node.create_publisher(
            SetMotorMulti,
            "/left_hand/set_motor_multi_126",
            10,
        )
        self.right_pub = node.create_publisher(
            SetMotorMulti,
            "/right_hand/set_motor_multi_127",
            10,
        )

        self.left_state = None
        self.right_state = None

        node.create_subscription(
            MotorStatus,
            "/left_hand/motor_status_126",
            self._left_status,
            10,
        )
        node.create_subscription(
            MotorStatus,
            "/right_hand/motor_status_127",
            self._right_status,
            10,
        )

    def _left_status(self, msg):
        self.left_state = np.asarray(msg.positions, dtype=np.float32)

    def _right_status(self, msg):
        self.right_state = np.asarray(msg.positions, dtype=np.float32)

    @staticmethod
    def _message(slave_id, positions, speed):
        positions = np.asarray(positions, dtype=np.float32)
        if positions.shape != (6,):
            raise ValueError("Expected exactly six hand positions")

        msg = SetMotorMulti()
        msg.slave_id = slave_id
        msg.mode = 6
        msg.positions = np.rint(
            np.clip(positions, 0, 1000)
        ).astype(np.uint16).tolist()

        # Mode 6 expects a positive desired speed, not a signed direction.
        speed = int(np.clip(speed, 1, 1000))
        msg.speeds = [speed] * 6
        return msg

    def command(self, left, right, speed=200):
        self.left_pub.publish(self._message(126, left, speed))
        self.right_pub.publish(self._message(127, right, speed))
```

An application must explicitly execute the following to request movement:

```python
hands.command(left_target, right_target, speed=200)
```

Start with a conservative speed such as `100` to `200`. The repository's
high-level state manager uses `990`, which is unnecessarily aggressive for an
initial policy test.

## 5. Mapping policy actions

A convenient policy action space is 12 values in `[-1, 1]`:

```text
[left thumb, left thumb_aux, left index, left middle, left ring, left pinky,
 right thumb, right thumb_aux, right index, right middle, right ring, right pinky]
```

Convert the normalized action to hardware units:

```python
def policy_to_hand_position(action):
    action = np.asarray(action, dtype=np.float32)
    return np.clip((action + 1.0) * 500.0, 0.0, 1000.0)


hand_action = policy_output[-12:]
left_target = policy_to_hand_position(hand_action[:6])
right_target = policy_to_hand_position(hand_action[6:])
```

Before enabling real movement, replace the theoretical `[0, 1000]` range with
measured safe limits for each joint and each hand:

```python
left_target = left_min + 0.5 * (hand_action[:6] + 1.0) * (
    left_max - left_min
)
right_target = right_min + 0.5 * (hand_action[6:] + 1.0) * (
    right_max - right_min
)
```

This matters especially for `thumb_aux`: its value controls thumb rotation, so
"1000" is not simply a stronger version of closing the fingers.

### Repository dataset convention

The LeRobot replay code expects six hand angles per side. Its canonical names
are:

```text
left_thumb_proximal_joint
left_thumb_metacarpal_joint
left_index_proximal_joint
left_middle_proximal_joint
left_ring_proximal_joint
left_pinky_proximal_joint

right_thumb_proximal_joint
right_thumb_metacarpal_joint
right_index_proximal_joint
right_middle_proximal_joint
right_ring_proximal_joint
right_pinky_proximal_joint
```

The repository maps radians into normalized positions using these approximate
ranges:

```python
HAND_JOINT_RANGE = [
    [0.0, 1.51],
    [0.0, 1.04],
    [0.0, 1.46],
    [0.0, 1.46],
    [0.0, 1.46],
    [0.0, 1.46],
]
```

For a newly trained policy, using explicit normalized hand units is simpler
than relying on inferred degree/radian conventions.

## 6. Timing and process separation

The BrainCo state manager publishes commands at 100 Hz, and the Stark driver
publishes motor/touch feedback every 100 ms (10 Hz).

Recommended integration:

- Keep the Unitree body loop at its required rate.
- Send hand targets at approximately 50 to 100 Hz, not at every high-rate WBC
  iteration.
- Put ROS/serial hand communication in a separate non-real-time node or
  executor if the whole-body loop is latency-sensitive.
- Interpolate action chunks between policy inference steps.
- Publish only when hand control has been explicitly enabled.

Rate-limit target changes before publishing:

```python
max_delta = 20  # normalized position units per hand update
target = previous + np.clip(target - previous, -max_delta, max_delta)
```

## 7. Feedback

Motor feedback topics:

```text
/left_hand/motor_status_126
/right_hand/motor_status_127
```

`MotorStatus` provides:

```text
positions[6]
speeds[6]
currents[6]
states[6]
```

Motor state values are:

| Value | State |
|---:|---|
| 0 | Idle |
| 1 | Running |
| 2 | Stall |
| 3 | Turbo |
| 255 | Unknown |

Touch feedback topics:

```text
/left_hand/touch_status_126
/right_hand/touch_status_127
```

### Interactive tactile dashboard

This repository includes a read-only terminal dashboard with color-coded bars
for normal force (`N`), tangential force (`T`), and proximity (`P`) on every
finger. Build the package after installing or updating the script:

```bash
cd ~/unitree-g1-brainco-hand/ros2_stark_ws
colcon build --packages-select ros2_stark_msgs ros2_stark_controller_new
source install/setup.bash
```

With `stark_launch.py` running in another terminal, start the dashboard:

```bash
ros2 run ros2_stark_controller_new tactile_monitor.py
```

The dashboard never publishes a motor command. Its keyboard controls are:

| Key | Action |
|---|---|
| `q` | Quit |
| `h` | Cycle between both, left, and right hand views |
| `d` | Toggle raw channel details |
| `b` | Capture the current unloaded values as the display baseline |
| `r` | Reset automatically learned bar scales |

Keep every fingertip unloaded and press `b`, then touch one fingertip at a time.
The default automatic scale makes small and large responses visible without
knowing the sensor's raw range in advance. Use `--fixed-scale` with
`--normal-max`, `--tangential-max`, and `--proximity-max` when repeatable scales
are needed for comparisons.

The touch messages expose normal force, tangential force/direction, proximity,
and status measurements for five fingertips. These observations can be added
to a manipulation policy or used by a separate grasp supervisor.

For the capacitive Revo2 Touch hand, normal and tangential force use `0.01 N`
units, so a value of `1000` represents `10 N`. A tangential direction of
`65535` means that no valid shear direction is available. Proximity is an
uncalibrated capacitive approach signal rather than a distance measurement.

The 16-bit tactile `status` value is not a simple enum. Its upper byte is a
packet sequence counter and its lower byte contains error flags: bit 0 means
raw data invalid, bit 1 means data has not updated for too long, and bit 2 means
trigger timeout. A value such as `0x0D00` therefore means sequence 13 with no
errors.

The capacitive `Revo2Touch` API exposes five fingertip sensors and no palm
entry. The SDK's pressure structures that mention a 46-point palm belong to the
separate pressure/modulus tactile hardware/API and cannot be obtained from a
capacitive hand through `TouchStatus`.

The repository's `RobotControl.LeftHandStateHandler` and
`RightHandStateHandler` currently do nothing, so the supplied high-level
controller does not use this feedback for closed-loop hand control.

## 8. Required safety behavior

A production policy bridge should implement all of the following:

1. Clamp positions and speeds before creating the ROS message.
2. Use measured, per-joint safe position envelopes.
3. Apply a per-update slew-rate limit.
4. Require fresh status from both hands before enabling policy control.
5. Require an explicit hand-enable/armed state before publishing.
6. Stop publishing when the policy input is stale; hold the last target rather
   than suddenly commanding fully open or fully closed.
7. Detect motor `STALL`/`UNKNOWN` states and excessive current.
8. Ensure only one node is publishing hand targets.
9. Disable hand publication when the whole-body emergency stop is activated.
10. Test each joint and its safe range individually before enabling a
    12-dimensional learned action.

Unitree damping or an arm-controller emergency state does not automatically
stop these independent serial devices. The whole-body safety supervisor must
explicitly disable the hand policy as well.

## 9. Driver limitations relevant to integration

- The driver does not validate or clamp incoming command values.
- In mode 6, the driver casts each speed to an unsigned value. Never send a
  negative mode-6 speed; use `1..1000`.
- The `slave_id` inside a topic message is not used for routing. Each Stark node
  uses the slave ID from its YAML configuration; the left/right topic selects
  the device. Fill the field correctly anyway for traceability.
- A `SetMotorMulti` service response of `success=true` means that the callback
  accepted and dispatched the command. It does not prove that the physical
  hand reached the requested position. Verify through `MotorStatus`.

## 10. Recommended implementation sequence

1. Launch only the two Stark hand nodes.
2. Confirm both `MotorStatus` topics are updating without publishing commands.
3. Implement the policy bridge with publishing disabled by default.
4. Record the current pose and deliberately determine safe limits for every
   motor, one joint at a time.
5. Validate the left/right and motor ordering.
6. Add command clamping, rate limiting, stale-action handling, and stall/current
   monitoring.
7. Enable low-speed scripted position trajectories.
8. Only then connect the learned policy output.
