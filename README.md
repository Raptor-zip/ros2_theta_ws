# ros2_theta_ws

RICOH THETA Z1 で Visual SLAM を動かすための ROS 2 ワークスペースです。

THETA の全天球映像を取得し、[stella_vslam](https://github.com/stella-cv/stella_vslam) でリアルタイム SLAM を実行します。オプションで全天球映像を透視投影に変換して表示するビューアも含まれています。

## パッケージ構成

| パッケージ | 説明 |
|---|---|
| [theta_driver](https://github.com/stella-cv/theta_driver) | THETA Z1 から USB 経由で全天球映像を取得し `/image_raw` に配信 (submodule) |
| [stella_vslam_ros](https://github.com/stella-cv/stella_vslam_ros) | stella_vslam の ROS 2 ラッパー (submodule) |
| theta_viewer | 全天球映像を透視投影 (rectilinear) に変換して OpenCV で表示するビューアノード |

## 前提条件

- Ubuntu 22.04
- ROS 2 Humble
- [libuvc-theta](https://github.com/ricohapi/libuvc-theta) / [libuvc-theta-sample](https://github.com/ricohapi/libuvc-theta-sample)
- [stella_vslam](https://github.com/stella-cv/stella_vslam) とその依存関係
- OpenCV

## ビルド

```bash
git clone --recursive https://github.com/Raptor-zip/ros2_theta_ws.git
cd ros2_theta_ws
source /opt/ros/humble/setup.bash
colcon build
```

## 使い方

### THETA SLAM の起動

THETA をUSB 接続した状態で、以下のスクリプトで `theta_driver` と `stella_vslam_ros` を同時に起動できます。

```bash
./launch_theta_slam.sh
```

または個別に起動:

```bash
# ターミナル 1: THETA ドライバ
source install/setup.bash
ros2 run theta_driver theta_driver_node

# ターミナル 2: SLAM
source install/setup.bash
ros2 run stella_vslam_ros run_slam \
  --ros-args \
  --params-file src/stella_vslam_ros/config/theta/ros_params.yaml \
  -p config_path:=src/stella_vslam_ros/config/theta/ricoh_theta_z1.yaml \
  --remap /camera/image_raw:=/image_raw
```

### theta_viewer (全天球ビューア)

全天球映像の一部を透視投影で切り出して表示します。視点はパラメータでリアルタイムに変更可能です。

```bash
source install/setup.bash
ros2 run theta_viewer theta_viewer_node \
  --ros-args -p input_topic:=/image_raw -p fov_deg:=90.0 -p yaw_deg:=0.0
```

パラメータの動的変更:

```bash
ros2 param set /theta_viewer yaw_deg 45.0
ros2 param set /theta_viewer fov_deg 110.0
```

## ライセンス

各サブモジュールは元リポジトリのライセンスに従います。
