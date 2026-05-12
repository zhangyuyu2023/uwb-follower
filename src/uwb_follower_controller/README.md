# uwb_follower_controller

`uwb_follower_controller` converts a relative UWB target pose into a standard ROS 2 `/cmd_vel` command for a robot that moves with:

- `linear.x`
- `angular.z`

This package assumes a differential-drive or skid-steer style robot that can move forward/backward and rotate about the vertical axis.

## Responsibilities

- subscribe to `/uwb/target_pose`
- compute the target bearing and distance relative to the robot
- generate smooth `geometry_msgs/msg/Twist` velocity commands
- rotate in place when the target is far to the side
- rotate around when the target moves behind the robot
- stop safely when target updates become stale

## Topics

| Topic | Type | Description |
|---|---|---|
| `/uwb/target_pose` | `geometry_msgs/msg/PoseStamped` | Filtered target pose from localization |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Follow command for the robot base |

## Control Behavior

The controller uses several simple but practical states:

### 1. Normal Following

If the target is in front of the robot and outside the distance deadband:

- `linear.x` is computed from distance error
- `angular.z` is computed from bearing error

### 2. Rotate-In-Place

If the target bearing is too large, the controller suppresses forward motion and rotates first. This helps avoid unstable side-following behavior.

### 3. Behind-Target Turnaround

If the target is behind the robot, the controller performs a turn-around behavior instead of trying to continue forward tracking.

### 4. Stale-Target Stop

If `/uwb/target_pose` stops updating for too long, the output is ramped back to zero.

## Parameter File

Main parameter file:

- [config/controller.yaml](config/controller.yaml)

The YAML file already contains detailed inline comments for every parameter. The most important groups are:

- topic settings:
  - `target_topic`
  - `cmd_vel_topic`
- geometry / follow distance:
  - `desired_distance_m`
  - `distance_deadband_m`
- turning logic:
  - `heading_deadband_rad`
  - `rotate_in_place_angle_rad`
  - `behind_heading_threshold_rad`
- gains:
  - `linear_kp`
  - `angular_kp`
  - `behind_angular_kp`
- limits:
  - `max_linear_speed_mps`
  - `max_reverse_speed_mps`
  - `max_angular_speed_rps`
  - `linear_accel_limit_mps2`
  - `angular_accel_limit_rps2`

## Launch

Run the controller only:

```bash
ros2 launch uwb_follower_controller uwb_follower_controller.launch.py
```

Run the full stack:

```bash
ros2 launch uwb_follower_controller uwb_follow_bringup.launch.py
```

## Tuning Order

Recommended tuning order:

1. keep speed limits low
2. verify target left/right sign from localization
3. verify positive `angular.z` turns the robot toward a target on the left
4. tune turning gains first:
   - `angular_kp`
   - `behind_angular_kp`
5. tune distance response:
   - `linear_kp`
6. tune deadbands and acceleration limits
7. finally raise speed limits

Good conservative starting values:

- `max_linear_speed_mps: 0.25`
- `max_reverse_speed_mps: 0.10`
- `max_angular_speed_rps: 0.80`

## Common Problems

### `/cmd_vel` is always zero

Check:

- `/uwb/target_pose` is actually updating
- target is not already inside the deadband
- target timeout is not too small
- the controller is subscribed to the correct topic

### Robot turns the wrong way

This is usually not a controller bug. Most of the time it means the localization left/right sign is inverted. Check:

- `front.aoa_sign`
- `rear.aoa_sign`

### Robot oscillates left and right

Reduce:

- `angular_kp`
- `behind_angular_kp`

and, if needed, slightly reduce:

- `max_angular_speed_rps`

### Robot surges forward and backward

Reduce:

- `linear_kp`

and/or increase:

- `distance_deadband_m`
- `linear_accel_limit_mps2`

## Safety Notes

This controller does not perform obstacle avoidance. It assumes the target pose from UWB is the only guidance source.

Please test carefully:

- start in open space
- use low speed first
- keep an emergency stop available
