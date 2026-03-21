# ddsm115_mecanum_drive_controller

`ddsm115_ros2_driver` と接続して、4 輪メカナム車体を `cmd_vel` で制御する ROS 2 パッケージです。

このノードは以下を行います。

- `cmd_vel` の `linear.x`, `linear.y`, `angular.z` をメカナム逆運動学で 4 輪の目標 RPM に変換
- `motor_1/command` から `motor_4/command` に速度指令を publish
- `motor_1/status` から `motor_4/status` の実測値を受け取り、順運動学で現在の機体速度を推定
- 現在速度を `current_twist` に publish
- ROS 2 標準の `/odom` (`nav_msgs/msg/Odometry`) を publish
- `odom -> base_link` の TF を broadcast
- launch で `base_link -> laser` の固定 TF を publish
- 各輪の現在角速度、角度、電流を `wheel_states` に publish

## 前提

- モータは 4 台
- 車体はメカナムホイール構成
- `ddsm115_ros2_driver` が別ノードで起動済み
- 各モータは `motor_<id>/command`, `motor_<id>/status` トピックで接続されている

## Subscribe

- `cmd_vel` (`geometry_msgs/msg/Twist`)
  - `linear.x`: 前後速度 `[m/s]`
  - `linear.y`: 横速度 `[m/s]`
  - `angular.z`: 角速度 `[rad/s]`

## Publish

- `current_twist` (`geometry_msgs/msg/TwistStamped`)
  - 実測ホイール速度から順運動学で復元した現在速度
- `/odom` (`nav_msgs/msg/Odometry`)
  - 推定速度を時間積分したオドメトリ
  - `frame_id` は `odom`、`child_frame_id` は `base_link`
- `/tf`
  - `odom -> base_link` を broadcast
  - `/odom` と同じ推定姿勢を使用
  - launch で `base_link -> laser` の固定 TF も publish
- `wheel_states` (`sensor_msgs/msg/JointState`)
  - `name`: `front_left_wheel`, `front_right_wheel`, `rear_left_wheel`, `rear_right_wheel`
  - `velocity`: 各輪角速度 `[rad/s]`
  - `position`: 各輪角度 `[rad]`
  - `effort`: 各モータ電流 `[A]`

## 使用トピック

このノードは以下の `ddsm115_ros2_driver` トピックを使います。

- `motor_1/command`
- `motor_2/command`
- `motor_3/command`
- `motor_4/command`
- `motor_1/status`
- `motor_2/status`
- `motor_3/status`
- `motor_4/status`

## パラメータ

デフォルト値は [ddsm115_mecanum_drive.yaml](/Users/yamato/ros2_kilted_pixi/src/ddsm115_mecanum_drive_controller/config/ddsm115_mecanum_drive.yaml) にあります。

- `front_left_motor_id`
- `front_right_motor_id`
- `rear_left_motor_id`
- `rear_right_motor_id`
- `wheel_radius`
  - ホイール半径 `[m]`
- `wheel_base`
  - 前後輪中心間距離 `[m]`
- `track_width`
  - 左右輪中心間距離 `[m]`
- `front_left_wheel_direction`
- `front_right_wheel_direction`
- `rear_left_wheel_direction`
- `rear_right_wheel_direction`
  - 実機の回転方向補正。正方向が逆なら `-1.0` に変更
- `command_publish_rate`
  - 指令 publish 周波数 `[Hz]`
- `command_timeout`
  - `cmd_vel` が途切れたときに 0 指令へ戻すまでの時間 `[s]`
- `brake_on_timeout`
  - タイムアウト時にブレーキロックするかどうか
- `velocity_low_pass_time_constant`
  - `position` 差分から計算した角速度にかける一次ローパスの時定数 `[s]`
  - `0.0` にするとフィルタなし

## 起動

まずドライバを起動します。

```bash
ros2 run ddsm115_ros2_driver ddsm115_driver_node
```

次にメカナム制御ノードを起動します。

```bash
ros2 launch ddsm115_mecanum_drive_controller ddsm115_mecanum_drive.launch.py
```

`slam_toolbox` までまとめて起動する場合:

```bash
ros2 launch ddsm115_mecanum_drive_controller slam_toolbox.launch.py
```

固定 TF をずらす場合:

```bash
ros2 launch ddsm115_mecanum_drive_controller ddsm115_mecanum_drive.launch.py \
  laser_x:=0.12 laser_z:=0.18 laser_yaw:=0.0
```

固定 TF の引数:

- `laser_frame_id`
  - 子フレーム名。デフォルトは `laser`
- `laser_x`, `laser_y`, `laser_z`
  - `base_link` から見た LiDAR の位置 `[m]`
- `laser_roll`, `laser_pitch`, `laser_yaw`
  - `base_link` から見た LiDAR の姿勢 `[rad]`

設定ファイルを切り替える場合:

```bash
ros2 launch ddsm115_mecanum_drive_controller ddsm115_mecanum_drive.launch.py \
  params_file:=/absolute/path/to/your_mecanum.yaml
```

## 制御モデル

このノードでは、車体速度を `vx`, `vy`, `wz`、ホイール半径を `r`、`k = (wheel_base + track_width) / 2` として、各輪の接線速度を次で求めています。

- front left: `vx - vy - k * wz`
- front right: `vx + vy + k * wz`
- rear left: `vx + vy - k * wz`
- rear right: `vx - vy + k * wz`

その後、各輪速度を RPM に変換して DDSM115 に送ります。

現在速度の推定は `status.position` の差分から計算しており、さらに一次ローパスで平滑化しています。

## SLAM中用

マッピング中は次を使います。

```bash
ros2 launch ddsm115_mecanum_drive_controller slam_toolbox.launch.py
```

この設定は `slam_toolbox` 専用です。

- `throttle_scans: 2`
  - URG の scan 密度をそのまま全部入れず、処理落ちと queue 詰まりを抑えます。
- `transform_timeout: 0.3`
  - `scan` 時刻で `odom -> base_link` を引けない瞬間を減らします。
- `minimum_travel_distance`, `minimum_travel_heading`
  - メカナムの細かい移動でも地図更新しやすいよう、やや小さめにしています。

## 地図保存後の Nav2 + AMCL 用

保存済み地図で自己位置推定と経路追従を行う場合は、
[nav2_amcl.yaml](/Users/yamato/ros2_kilted_pixi/src/ddsm115_mecanum_drive_controller/config/nav2_amcl.yaml) と
[nav2_amcl.launch.py](/Users/yamato/ros2_kilted_pixi/src/ddsm115_mecanum_drive_controller/launch/nav2_amcl.launch.py) を使います。

```bash
ros2 launch ddsm115_mecanum_drive_controller nav2_amcl.launch.py \
  map:=/absolute/path/to/your_map.yaml
```

この設定はメカナム前提で調整しています。

- `amcl.robot_model_type: nav2_amcl::OmniMotionModel`
  - 差動二輪ではなく全方向移動として自己位置推定します。
- `controller_server.FollowPath.motion_model: Omni`
  - Nav2 の局所制御も全方向移動モデルを使います。
- `PreferForwardCritic` は入れていません。
  - メカナムは横移動できるので、前進偏重は外しています。
- `local_costmap` は `obstacle_layer + inflation_layer`
  - 2D LiDAR 前提なので `voxel_layer` は使っていません。
- `vx_max`, `vy_max`, `wz_max`
  - まず安全側の値に落としてあります。実機確認後に上げてください。

Nav2 では `slam_toolbox` と `amcl` を同時に使いません。

- 地図作成中: `slam_toolbox.launch.py`
- 保存済み地図で自己位置推定と経路追従: `nav2_amcl.launch.py`

共通の前提は次です。

- `/scan` を `urg_node2` が publish
- `ddsm115_mecanum_drive_node` が `/odom` と `odom -> base_link` を publish
- launch 内で `base_link -> laser` の固定 TF を publish

フレーム構成は次です。

- `map -> odom -> base_link -> laser`

## 調整のコツ

- 前進で一部の車輪だけ逆に回るなら `*_wheel_direction` を見直してください。
- 横移動の向きが逆なら、左右どちらかのホイール方向設定が揃っていない可能性があります。
- 実速度が想定より大きい/小さい場合は `wheel_radius`, `wheel_base`, `track_width` を実測値に合わせてください。
