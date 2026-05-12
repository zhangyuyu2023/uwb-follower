# uwb_follower_localization

`uwb_follower_localization` is the UWB parsing and target pose estimation package for this project.

It reads vendor PDOA serial frames from one or two anchors, converts the measurements into the robot `base_link` frame, fuses valid observations, and publishes:

- `/uwb/target_pose_raw`
- `/uwb/target_pose`

Both are published as `geometry_msgs/msg/PoseStamped`.

## Responsibilities

- open front and rear serial ports
- read vendor `MPxxxx,...` PDOA text frames
- parse:
  - `distance_cm`
  - `aoa_deg`
  - optional rear-anchor embedded fields such as `distance_cm_A1` and `aoa_deg_A1`
- transform observations into robot-relative coordinates
- fuse front and rear measurements
- apply optional low-pass filtering for smoother target output

## Input Assumptions

This package assumes:

- the robot uses ROS standard base coordinates:
  - `x` forward
  - `y` left
  - `z` up
- the front anchor faces the robot front
- the rear anchor faces the robot rear
- the serial stream contains vendor PDOA text frames beginning with `MP`

Example frame:

```text
MP0038,0,4,26,26,213,29.2,4.3,0,0,23,0,-28.2
```

## Topics

| Topic | Type | Description |
|---|---|---|
| `/uwb/target_pose_raw` | `geometry_msgs/msg/PoseStamped` | Raw target pose before low-pass filtering |
| `/uwb/target_pose` | `geometry_msgs/msg/PoseStamped` | Filtered target pose used by the controller |

## Parameter File

Main parameter file:

- [config/localization.yaml](config/localization.yaml)

The YAML file already contains detailed inline comments for each parameter. The most important groups are:

- serial configuration:
  - `front.port`
  - `rear.port`
  - `front.baud_rate`
  - `rear.baud_rate`
- robot geometry:
  - `front.mount_x_m`
  - `front.mount_y_m`
  - `front.mount_yaw_deg`
  - `rear.mount_x_m`
  - `rear.mount_y_m`
  - `rear.mount_yaw_deg`
- measurement filtering:
  - `min_range_m`
  - `max_range_m`
  - `max_abs_aoa_deg`
  - `measurement_timeout_s`
  - `position_lowpass_alpha`
- tag filtering:
  - `target_tag_id`

## How Fusion Works

- If only one valid anchor observation is available, that observation is used directly
- If both anchors are valid and geometrically consistent, a weighted average is used
- If both anchors disagree too much, the node keeps the observation with the better confidence score
- If the front anchor frame includes embedded rear-anchor data, that data can be used as a fallback source

## Launch

Run localization only:

```bash
ros2 launch uwb_follower_localization uwb_localization.launch.py
```

Run with a custom parameter file:

```bash
ros2 launch uwb_follower_localization uwb_localization.launch.py \
  params_file:=/absolute/path/to/localization.yaml
```

## Bringup Tips

Recommended first-test workflow:

1. connect only the front anchor
2. confirm the serial device exists
3. run the localization node
4. inspect `/uwb/target_pose_raw`
5. verify left/right correctness
6. add the rear anchor and verify again

## Common Problems

### Serial port cannot be opened

Typical causes:

- wrong device name
- USB driver not bound
- CH340/CH341 device occupied by another service
- permission problem

Check:

```bash
lsusb
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
dmesg -w
```

### Raw pose has no output

Typical causes:

- tag is not powered on
- anchor is not seeing the tag
- `target_tag_id` does not match
- `min_range_m` is too large
- raw serial data format differs from the expected `MP...` vendor format

### Left/right direction is inverted

Flip:

- `front.aoa_sign`
- `rear.aoa_sign`

from `1.0` to `-1.0`, or vice versa.
