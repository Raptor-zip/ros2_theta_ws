# theta_viewer

`theta_viewer` subscribes to the Ricoh THETA equirectangular stream published by `theta_driver`, reprojects it to a perspective (rectilinear) view, and shows the result via OpenCV.

## Parameters

All parameters can be updated at runtime with `ros2 param set`:

- `input_topic` (string, default `/image_raw`): image topic to subscribe to.
- `window_name` (string, default `theta_viewer`): OpenCV window title. Applied at startup.
- `output_width` / `output_height` (int): resolution of the rectilinear view.
- `fov_deg` (double): horizontal field of view of the virtual camera.
- `yaw_deg`, `pitch_deg`, `roll_deg` (double): rotation angles applied to the virtual camera (degrees).

## Usage

```
source install/setup.bash
ros2 run theta_viewer theta_viewer_node --ros-args -p input_topic:=/theta_driver/image_raw -p yaw_deg:=45.0 -p pitch_deg:=-15.0
```

While the node is running you can adjust parameters without restarting, for example:

```
ros2 param set /theta_viewer fov_deg 110.0
ros2 param set /theta_viewer yaw_deg -30.0
```

Make sure `libopencv-dev` (or the equivalent) is available so OpenCV windows can be displayed locally.
