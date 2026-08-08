# MCB Vision V1 Design

## Goal and scope

Add a first, independently verifiable MCB RGB detection node to the existing
ROS 2 Humble `vision` Python package. The node detects the configured target
class, publishes a deterministic 2D target representation and an annotated
image, and never controls the robot.

Version 1 does not consume depth or camera calibration, broadcast or query TF,
publish 3D poses, call MoveIt, command an arm or gripper, or modify the existing
production scene. The existing `obj_detect`, `obj_seg`, `det_tf`, launch files,
robot configuration, workcell, and conveyor code remain unchanged.

## Inspected baseline

The package already contains `obj_detect.py`, `obj_seg.py`, `det_tf.py`,
`point_cloud_processor.py`, two launch files, and a vendored YOLOv11 tree. Its
weight at `vision/yolov11/models/best.pt` is a regular Detect checkpoint:

- serialized model class: `ultralytics.nn.tasks.DetectionModel`
- head: `ultralytics.nn.modules.head.Detect`
- task metadata: `detect`
- class map: `{0: "cube"}`

Consequently the default target class is `cube`, even though the application
calls the physical target an MCB. This weight cannot provide a reliable object
orientation. Detect results therefore publish `angle_rad=0.0` and
`orientation_valid=0.0`; horizontal box dimensions must never be used to infer
the object's rotation.

## Architecture

The implementation is additive within the existing `vision` package:

- `mcb_detection_backend.py` owns Ultralytics loading and result conversion.
  It exposes a stable detection record independent of ROS and automatically
  handles Detect, Segment, and OBB tasks. Segment uses its detection box only.
  OBB uses four corners to derive true center, ordered side lengths, and the
  long-axis angle.
- `mcb_geometry.py` owns pure-Python planar geometry and temporal stability.
  Angles use radians and are normalized with a 180-degree period. Center,
  dimensions, and confidence use medians; OBB angle aggregation uses doubled
  angles so values around the period boundary do not cancel.
- `mcb_vision_node.py` owns ROS parameters, image conversion, filtering,
  highest-confidence selection, publication, and annotation. It does not know
  Ultralytics tensor internals.

The node accepts raw `sensor_msgs/msg/Image`. Every received image is processed
independently. If no matching detection passes the threshold, the stabilizer is
cleared and `valid=false` is published immediately; no previous coordinates are
republished as current.

## Configuration and model resolution

The parameters are:

- `model_path`
- `image_topic`
- `target_class_name`
- `confidence_threshold`
- `device`
- `annotated_image_topic`
- `target_topic`
- `valid_topic`
- `stability_window`
- `publish_annotated_image`

The YAML defaults `model_path` and `image_topic` to empty strings. An empty
model path is resolved through `ament_index_python` to
`share/vision/models/best.pt`, avoiding dependence on the current directory.
An empty image topic is rejected with a clear startup error rather than guessing
a camera topic. All key values can be overridden by launch arguments.

The reserved future parameters are documented but not declared or consumed in
version 1: `depth_topic`, `camera_info_topic`, `camera_frame`, and `world_frame`.

## Detection contract

The backend returns records containing class name, confidence, center, long and
short side lengths, angle, orientation validity, and either an axis-aligned box
or four OBB corners for drawing.

Candidate selection is deterministic:

1. exact class-name match with `target_class_name`
2. confidence greater than or equal to `confidence_threshold`
3. maximum confidence, with backend order breaking exact ties

For Detect and Segment, center and dimensions come from `xyxy`; long and short
sides are ordered by magnitude, angle is zero, and orientation is invalid. For
OBB, center is the mean of four corners, adjacent edge lengths determine long
and short sides, and the selected long-edge vector determines the normalized
angle. Orientation is valid only for a non-degenerate OBB.

## ROS interfaces

The node publishes:

- configured default `/vision/mcb/valid` as `std_msgs/msg/Bool`
- configured default `/vision/mcb/target_2d` as
  `std_msgs/msg/Float32MultiArray`
- configured default `/vision/mcb/annotated_image` as
  `sensor_msgs/msg/Image`

`target_2d.data` always has seven fields when a current target is valid:

```text
data[0] = center_u_px
data[1] = center_v_px
data[2] = long_side_px
data[3] = short_side_px
data[4] = angle_rad
data[5] = confidence
data[6] = orientation_valid  # 1.0 for reliable OBB, otherwise 0.0
```

No target array is published for an invalid frame. The separate false validity
message invalidates any older target message for downstream consumers.

When enabled, the annotated image preserves the input header and shows class,
confidence, center point, box, long/short axes, angle, and orientation state.
Detect and Segment annotations explicitly display `NO ORIENTATION`.

## Failure handling

Startup fails clearly for an absent model, empty image topic, unsupported model
task, non-positive stability window, or confidence outside `[0.0, 1.0]`.
Inference or image-conversion failures are logged and publish `valid=false` for
that frame without terminating the ROS process where recovery is possible.
No dependency installation is performed automatically.

## Packaging

`setup.py` installs the new console script, launch file, YAML file, and only the
required `best.pt` model into `share/vision`; backup files, caches, tests, and
temporary artifacts are excluded. `package.xml` declares the ROS runtime
dependencies used by the node. Ultralytics remains an externally supplied
Python dependency because no system-wide installation is authorized.

## Testing and verification

Pure-Python tests cover side ordering, angle normalization, 90-degree rotation,
0/180-degree equivalence, four-corner center calculation, and period-aware
stability. Tests are written and observed failing before implementation.

Final verification attempts the requested `py_compile`, focused `pytest`,
`colcon build`, environment sourcing, and package-prefix checks. Runtime topic
verification is attempted only if ROS 2 Humble, required Python dependencies,
an active RGB topic, and usable camera/model inputs exist. Missing conditions
are reported exactly and are never represented as successful runtime testing.

## Future extension points

Depth and camera calibration should enter as new input adapters in the ROS node,
using the selected 2D center from the existing result. Camera-to-world TF and
`/vision/mcb/target_pose` should be added after a real 3D camera-frame point is
available. Pregrasp, grasp, and lift poses remain downstream planning concerns.
The future yaw relationship is:

```text
gripper_yaw = object_yaw + camera_to_world_yaw + gripper_axis_offset
```

No placeholder 3D or world-frame values are published in version 1.
