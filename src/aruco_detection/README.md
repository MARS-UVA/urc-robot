# ArUco detection overlays

Build and run in the ROS container from the workspace root:

```bash
colcon build --packages-select aruco_detection --symlink-install
source ./setup_terminal.sh
ros2 run aruco_detection aruco_overlay
```

Defaults target a physical camera and use wall time. This is a separate visualization
node; the existing `aruco_detection` node continues to publish RTAB-Map landmarks.

| Parameter | Default |
| --- | --- |
| `image_topic` | `/image_raw` |
| `camera_info_topic` | `/camera_info` |
| `overlay_topic` | `/aruco/overlay` |
| `marker_size` | `0.2` meters, black square side excluding white margin |

The output is a transparent `sensor_msgs/msg/Image` with `bgra8` encoding.
Green bounding boxes are labeled with the original ArUco ID and estimated
camera-to-tag-center distance in meters (the norm of the pose translation).
All detected `DICT_4X4_50` tags are assumed to have the configured physical size;
monocular detection cannot distinguish a small nearby tag from a larger distant
tag using its ID and image alone.

In Foxglove's Image panel:

1. Select `/image_raw` as the base topic.
2. Under **Image overlays**, add `/aruco/overlay`.
3. Select **Alpha** blending and full opacity.
4. Enable **Sync timestamps** to pair each overlay with its source frame.

The overlay retains the image header and dimensions. Every incoming frame gets
an overlay, including transparent frames when tags disappear. Calibration must
have matching dimensions and optical frame ID. Use raw, unrectified images and
their corresponding camera calibration.

For another camera, override all three topic parameters together. Both the
simulation and hardware launch files start this node alongside the landmark
detector. In simulation, both nodes run when `enable_rgbd:=true`, using simulation
time and explicit `/front_rgbd/color/image_raw` and `/front_rgbd/camera_info`
inputs. The simulation overlay remains `/front_rgbd/aruco/overlay`; use those
topics instead in Foxglove when viewing Gazebo.
