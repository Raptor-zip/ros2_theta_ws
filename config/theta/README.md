# THETA + stella_vslam_ros Configuration

This directory contains configuration files for running stella_vslam with RICOH THETA cameras.

## Files

- `ricoh_theta_z1.yaml`: stella_vslam camera configuration for THETA Z1 (equirectangular 3840×1920)
- `ros_params.yaml`: ROS2 node parameters (TF frames, topic remapping)

## Quick Start

### 1. Build stella_vslam_ros

```bash
cd /home/raptor-mouse/ros2_theta_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select stella_vslam_ros --cmake-args -DUSE_STACK_TRACE_LOGGER=ON
```

### 2. Launch THETA driver

```bash
source install/setup.bash
ros2 run theta_driver theta_driver_node
```

### 3. Launch stella_vslam (in another terminal)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run stella_vslam_ros run_slam \
  --ros-args \
  --params-file config/theta/ros_params.yaml \
  -p config_path:=$(pwd)/config/theta/ricoh_theta_z1.yaml \
  --remap /camera/image_raw:=/image_raw
```

Or use the launch script:

```bash
cd /home/raptor-mouse/ros2_theta_ws
./launch_theta_slam.sh
```

## Camera Configuration Details

### Equirectangular Model

stella_vslam supports equirectangular projection natively, which is perfect for THETA cameras. The config specifies:

- **Camera.model**: `equirectangular` - tells stella_vslam to use spherical projection
- **Camera.cols**: `3840`, **Camera.rows**: `1920` - full resolution from THETA Z1
- **Camera.fps**: `30.0` - THETA's video frame rate

### ORB Features

Equirectangular images have distortion at poles, so feature parameters are tuned:

- **max_num_keypoints**: `2000` - more features for wide FOV
- **scale_factor**: `1.2` - pyramid scale
- **num_levels**: `8` - multi-scale detection

### Topic Mapping

By default, stella_vslam_ros subscribes to `/camera/image_raw`, but theta_driver publishes to `/image_raw`. The launch command remaps:

```
--remap /camera/image_raw:=/image_raw
```

## Adjusting for Different THETA Models

### THETA V (1920×960)

Change in `ricoh_theta_z1.yaml`:
```yaml
Camera.cols: 1920
Camera.rows: 960
```

### THETA X (5760×2880)

```yaml
Camera.name: "RICOH THETA X"
Camera.cols: 5760
Camera.rows: 2880
Feature.max_num_keypoints: 3000  # More features for higher resolution
```

## Troubleshooting

- **No map building**: Ensure theta_driver is publishing images (`ros2 topic echo /image_raw`)
- **Poor tracking**: Increase `Feature.max_num_keypoints` or adjust FAST thresholds
- **High CPU usage**: Reduce resolution in theta_driver config or decrease keypoint count

## References

- [stella_vslam documentation](https://stella-cv.readthedocs.io/)
- [stella_vslam_ros ROS2 package](https://stella-cv.readthedocs.io/en/latest/ros2_package.html)
- [RICOH THETA specifications](https://theta360.com/en/about/theta/z1.html)
