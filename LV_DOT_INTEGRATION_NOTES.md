# LV-DOT Integration Notes

This note records the current LV-DOT integration state for the smart cane
navigation stack. It focuses on the planner-facing interface, sensor-topic
assumptions, and remaining perception-side caveats.

## Guided fusion (default)

Run `roslaunch onboard_detector run_detector.launch` to use guided fusion and
short-term person confirmation. Use `semantic_memory:=false` for fusion alone,
or `guided_fusion:=false` to compare with the legacy pipeline below. Disabling
the launched YOLO node, either geometry branch, or YOLO filtering also selects
the legacy path. The startup log reports the effective mode.

The implementation lives in [guidedFusion.cpp](onboard_detector/include/onboard_detector/guidedFusion.cpp).
The detector timer checks freshness and pairing before calling the following methods.

1. `locatePerson` maps a person box into the depth image, finds the dominant
   30 cm band in the torso region, and uses its median as the foreground
   depth. World-axis 2nd and 98th percentiles bound the foreground points.
2. `fusePeople` requires vertical overlap and mutual nearest horizontal
   neighbours within 35 cm, with an 8 cm margin on both sides. A matched
   box keeps the LiDAR footprint and combines the height ranges. Independent
   visual observations survive when no close height-compatible laser box exists.
   Ambiguity leaves the laser tracks without a transferred label.
3. The existing tracker and classifier run on these observations.
   `extendConfirmations` fills spare publication slots for nearby, size-compatible
   tracks with continuous, unambiguous LiDAR support. Confirmation requires two
   distinct image stamps within `max_yolo_skew`. It expires after 1.5 s without
   visual confirmation, on frame change, or after a tracking gap over 180 ms.
   Inferred labels never refresh the history.

The projection assumes rectified images sharing an optical centre and orientation.
Different configured camera transforms trigger a warning and legacy fusion.
Matching configuration values alone do not establish physical alignment. Verify
registration on hardware before use. Missing fresh YOLO boxes leave laser
observations available, but missing depth frames still block dual-sensor updates.

Regression coverage includes synthetic association and confirmation cases in
`onboard_detector/test/test_dynamic_detector.cpp`. Offline comparison used
1,892 cached demo observations with precomputed person boxes and demo calibration.
Matching prior replay output tests the port, not detection accuracy or live timing.

## Legacy core flow

```mermaid
flowchart TD
    START["ROS launch entry<br/>roslaunch onboard_detector run_detector.launch"] --> A["run_detector.launch"]
    A --> B["detector_node<br/>dynamicDetector"]
    A --> C["yolov11_detector_node.py"]

    B --> DENTRY["Depth callback path<br/>depthOdomCB / depthPoseCB<br/>then detectionCB"]
    B --> LENTRY["LiDAR callback path<br/>lidarOdomCB / lidarPoseCB<br/>then lidarDetectionCB"]
    C --> YENTRY["YOLO callback path<br/>image_callback<br/>then detect_callback"]

    subgraph YOLO["YOLO semantic detection branch"]
        YENTRY --> C1["Color image topic<br/>/camera/color/image_raw"]
        C1 --> C2["YOLOv11 inference<br/>detect person"]
        C2 --> C3["Publish 2D person boxes with the image capture stamp<br/>/yolo_detector/detected_bounding_boxes"]
    end

    subgraph DEPTH["Depth image detection branch"]
        DENTRY --> D0["Depth image topic<br/>/camera/depth/image_rect_raw"]
        D0 --> D1["UV-map branch"]
        D0 --> D2["DBSCAN branch"]

        D1 --> D11["Depth image -> U-map<br/>horizontal pixel x depth histogram"]
        D11 --> D12["Extract continuous regions<br/>on U-map"]
        D12 --> D13["Recover depth bbox / bird-view"]
        D13 --> D14["Generate 3D UV BBox"]

        D2 --> D21["Project depth image<br/>to 3D point cloud"]
        D21 --> D22["Voxel / height / range filtering"]
        D22 --> D23["DBSCAN point cloud clustering"]
        D23 --> D24["Generate 3D DBSCAN BBox"]

        D14 --> D3["Depth BBox fusion<br/>UV BBox + DBSCAN BBox"]
        D24 --> D3
    end

    subgraph LIDAR["LiDAR detection branch"]
        LENTRY --> L0["LiDAR point cloud topic<br/>/cloud_registered_body"]
        L0 --> L1["LiDAR DBSCAN clustering"]
        L1 --> L2["Size filtering"]
        L2 --> L3["Generate 3D LiDAR BBox"]
    end

    subgraph FUSION["Multi-source fusion and human confirmation"]
        D3 --> F1["Depth / LiDAR 3D BBox fusion<br/>based on 3D IoU"]
        L3 --> F1
        C3 --> F2["YOLO 2D boxes within the sensor time window"]
        F1 --> F3["Project 3D BBox<br/>to image plane"]
        F2 --> F4["2D IoU matching<br/>YOLO person box vs projected 3D box"]
        F3 --> F4
        F4 --> F5["Matched boxes are marked<br/>is_human = true<br/>is_dynamic = true"]
        F4 --> F6["If multiple YOLO boxes match one 3D box<br/>split 3D point cloud by projected points"]
    end

    subgraph TRACK["Tracking and dynamic classification"]
        F5 --> T1["Current filteredBBoxes"]
        F6 --> T1
        T1 --> T2["boxAssociation<br/>match current boxes to history"]
        T2 --> T3["Kalman Filter<br/>estimate position / velocity / acceleration"]
        T3 --> T4["Maintain boxHist / pcHist"]
        T4 --> T5["dynamic classification"]

        T5 --> T51["If is_human<br/>use as dynamic obstacle directly"]
        T5 --> T52["Otherwise compare current and history point clouds<br/>motion voting"]
        T52 --> T53["Combine with Kalman velocity threshold"]
        T53 --> T54["Multi-frame consistency check"]
        T51 --> T6["dynamicBBoxes"]
        T54 --> T6
    end

    subgraph OUTPUT["Planner output"]
        T6 --> O1["Publish DynamicObstacles in the detection callback"]
        O1 --> O2["/onboard_detector/dynamic_obstacles_info"]
        O2 --> O3["position[]<br/>velocity[]<br/>size[]"]
        O3 --> O4["cane_planner subscribes<br/>for dynamic avoidance"]
    end
```

## Planner Interface

LV-DOT publishes dynamic obstacles through:

```text
/onboard_detector/dynamic_obstacles_info
```

The message type is:

```text
onboard_detector/DynamicObstacles
```

The planner consumes the same interface, so the high-level connection between
LV-DOT and `cane_planner` is compatible. The message carries:

```text
position[]
velocity[]
size[]
```

## Current Defaults

The current detector configuration uses:

```text
lidar_pointcloud_topic: /cloud_registered_body
odom_topic: /Odometry
enable_lidar_detection: true
enable_depth_detection: true
enable_yolo_filtering: true
```

`run_detector.launch` also exposes lightweight runtime controls:

```text
enable_yolo
guided_fusion
semantic_memory
yolo_detection_rate
color_image_topic
publish_yolo_visualization
```

This allows YOLO to be disabled or retargeted without editing code.

## Point Cloud Frame Assumption

The default `lidar_input_frame: body` expects FAST-LIO's
`/cloud_registered_body`. FAST-LIO already applies LiDAR-to-IMU calibration
before publishing these points. LV-DOT applies the odometry pose once to
transform the body cloud into the odometry parent frame. The cloud's frame must
match odometry's `child_frame_id` (or `body` in PoseStamped mode).

For raw sensor coordinates, set `lidar_input_frame: lidar`, configure
`lidar_pointcloud_topic` with the raw topic, and provide the row-major 4×4
`body_to_lidar` matrix that maps LiDAR points into the body frame. LV-DOT
composes that matrix with the body pose.

## D455 camera extrinsics

The detector multiplies `body_to_camera_depth` and `body_to_camera_color`
by the body pose to place optical points in the odometry parent frame.
Each matrix maps optical right, down and forward to body right, down and
forward. The installed D455 faces body +X with no roll. Body +Y is left and
body +Z is up for this configuration.

The two translations share an initial estimate for the D455 housing center.
The measured offset from the Mid-360 center is 3 cm forward, 3 cm left and
5 cm down, expressed along the body axes. Adding the LiDAR origin from
`plan_manage/config/mid360.yaml` (`mapping.extrinsic_T`) gives
`[0.019, 0.00671, -0.00588]` m in the Mid-360 IMU frame. This calculation
uses the measured radar center as an approximation of the LiDAR frame
origin. Refine each optical origin and mounting angle from hardware alignment.
With the cane held still, compare the projected depth points and LiDAR points
on a box straight ahead and to the side, then check that the LiDAR projection
overlays the box in the color image.

## Global Cloud Caveat

These topics are global-frame clouds:

```text
/cloud_registered
/corrected_current_pcd
```

They are not suitable as direct LV-DOT LiDAR inputs under the current callback
logic, because LV-DOT would filter them as if they were local clouds and then
apply another body-to-map transform.

Use a global cloud only after adding an explicit "cloud already in map frame"
mode that skips the local-frame filtering and transform path.

## Detector observation timing

Each accepted detection runs tracking, classification and publication in order,
within the same callback. The depth and LiDAR detection timers still set their
respective processing rates. A fresh detection with no boxes clears tracking.
History is preserved between detections. The association prediction and Kalman
transition use the interval between accepted detections. Velocity differences
use raw measured centers and their timestamps. The detector no longer reads
`time_step`, `tracking_rate`, `classification_rate` or
`dynamic_obstacle_publish_rate`.

With both sensors enabled, each fused detection requires a new depth image and
a new processed LiDAR cloud in the same pose parent frame. Their capture times
must be within `max_sensor_skew` (default 0.15 s) and each must be within
`max_observation_age` (default 0.5 s). The fused message uses the older input's
stamp as a conservative timestamp and reports the actual pose parent frame
(typically `camera_init` with FAST-LIO). Ensure TF connects that frame to the
planner's `world`.

`/onboard_detector/dynamic_obstacles_info` publishes each classified result
at most once. If either enabled input stops advancing, output pauses and the
planner can expire the last observation. Fresh valid inputs with no classified
obstacles still publish an empty observation. For an intentional single-sensor
deployment, disable the other sensor in the detector settings. Color-based
labeling uses the camera pose from the depth branch.

Both YOLO publishers attach the input color image's header to their result,
including results with zero people. They process each capture at most once.
LV-DOT uses YOLO for labeling and splitting only while its result is fresh and
within `max_yolo_skew` (default 0.30 s) of each active geometry input.
Only boxes with a finite center depth greater than 0.10 m in the color optical
frame are projected for matching. Boxes skipped by this check still enter tracking.
Depth and LiDAR fusion continue through a missing or stale YOLO stream.
Only frames confirmed by motion detection can carry a dynamic classification
forward. The C++ detector copies and annotates the color image only with debug
visualization enabled.

At publication, boxes with finite nonnegative dimensions get a minimum full
extent of `min_published_box_extent` (default 0.10 m) along each axis. The
published box still has the original center. This handles thin detections
without expanding the boxes used by association or classification.

The dynamic obstacle topic publishes at most five boxes per observation. When
more are classified, it keeps the five closest box centers by horizontal
distance to the current body position. Tracking and classification still use
all detected boxes.

## Resolved Integration Issues

The following integration issues have been addressed in the current branch:

1. LiDAR input now defaults to `/cloud_registered_body`, matching the local cloud
   assumption.
2. `lidarOdomCB` and `lidarPoseCB` update the current LiDAR pose before
   transforming the incoming cloud, removing the previous one-frame pose lag.
3. Depth, LiDAR, YOLO filtering, debug visualization, and timer rates are exposed
   through ROS parameters.
4. YOLOv11 launch parameters now support configurable image topic, detection
   rate, visualization publishing, and launch-time disabling.

## Remaining Caveats

Full LiDAR-visual LV-DOT still requires valid RGB-D inputs:

```text
/camera/depth/image_rect_raw
/camera/color/image_raw
```

If these topics are not available, disable the unavailable branch in
`detector_param.yaml` or through launch arguments where supported.

For a full perception run, also verify:

1. Camera intrinsics match the actual RGB-D stream.
2. `body_to_camera_depth`, `body_to_camera_color`, and `body_to_lidar` extrinsics
   match the robot model. `body_to_lidar` is applied only in raw LiDAR mode.
3. YOLO runtime dependencies and `yolo11n.pt` are available.
4. `/Odometry` is consistent with the body-frame point cloud used by LV-DOT.
