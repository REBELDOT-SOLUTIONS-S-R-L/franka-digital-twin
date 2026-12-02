# fr3_cameras

The two cameras on the robot laptop (rebelfranka) as ROS 2 topics, with the hand-eye
calibrations from telekinesis-fr3 published as TF. Read-only: nothing here commands the robot.

| Camera | Device | Calibration (telekinesis-fr3/fr3/scripts) |
|---|---|---|
| Wrist webcam (eye in hand) | `/dev/v4l/by-id/usb-170428-_Integrated_Webcam_HD-video-index0`, 1280x720 MJPEG | `wrist_camera_extrinsics.yaml` (K, dist, flange_T_camera) |
| RealSense D435 (fixed, on the tripod) | serial 147122078084, USB 3.2, 640x480 | `camera_extrinsics.yaml` (base_T_camera of the color optical frame) |

## Run (on rebelfranka)

    source ~/fr3_ws/install/setup.bash
    ros2 launch fr3_cameras cameras.launch.py                     # both cameras
    ros2 launch fr3_cameras cameras.launch.py realsense:=false    # wrist only (or wrist:=false)
    ros2 launch fr3_cameras cameras.launch.py pointcloud:=true    # + colored point cloud
    ros2 launch fr3_cameras cameras.launch.py wrist_fps:=15 realsense_fps:=15   # lighter on Wi-Fi

Deploy from the workstation with `./run.sh deploy-robot` (builds only, starts nothing).

**The cameras are exclusive.** While this launch runs, the telekinesis-fr3 web app and scripts
cannot open the webcam or the RealSense, and vice versa. Stop one before starting the other.

## Topics

| Topic | Type | Rate, size |
|---|---|---|
| `/wrist_camera/image_raw/compressed` | CompressedImage (jpeg) | 30 Hz, ~200 kB: the camera's own JPEG, not re-encoded |
| `/wrist_camera/image_raw` | Image bgr8 | decoded only while subscribed (~12% CPU) |
| `/wrist_camera/camera_info` | CameraInfo | K and plumb_bob distortion from the calibration |
| `/realsense/color/image_raw` (+ `/compressed`) | Image rgb8 | 30 Hz, compressed ~70 kB |
| `/realsense/aligned_depth_to_color/image_raw` (+ `/compressedDepth`) | Image 16UC1, mm | 30 Hz, compressedDepth ~100 kB; pixel-aligned with color |
| `/realsense/depth/image_rect_raw`, `/realsense/*/camera_info` | | factory intrinsics |
| `/realsense/depth/color/points` | PointCloud2 | only with `pointcloud:=true` |

Image topics are **best effort** (sensor-data QoS); camera_info is reliable. `ros2 topic`,
rqt and Foxglove adapt automatically; a subscriber hard-wired to reliable (e.g. an RViz Image
display set to Reliable) receives nothing until it is switched to best effort.

**Over Wi-Fi, subscribe to the compressed topics.** The raw images are about 28 MB/s each
and would swamp the link the twin's live follow uses. Even compressed, the wrist camera is
about 6 MB/s (48 Mbit/s); use `wrist_fps:=15` if the twin's live follow gets laggy while you watch.

## TF

    fr3_link8 -> wrist_camera_optical_frame                     (flange_T_camera)
    fr3_link0 -> realsense_link -> realsense_color_optical_frame  (base_T_camera)
                               -> realsense_depth_optical_frame  (factory extrinsics)

Optical frames use the usual camera convention: z forward, x right, y down. The calibration gives the
color optical frame, but the driver already publishes realsense_link -> color optical frame.
So `camera_tf` publishes the fr3_link0 -> realsense_link pose that puts the color optical frame
exactly at the calibrated pose (checked: 0.0 mm, 0.0 rotation error). The wrist frame hangs off
fr3_link8, so it moves with the arm only while franka_ros2 publishes the arm's TF.

The calibration files are read at start: **restart the launch after recalibrating.** The
RealSense calibration also records `depth_scale` (about 1.02): the depth topics are the raw
driver values, so multiply camera-frame points by it to match the telekinesis-fr3 measurements.
