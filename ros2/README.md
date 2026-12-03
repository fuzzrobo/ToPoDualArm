# ToPoDualArm ROS 2

ROS 2 Humble／Jazzyに対応します。V-SidoまたはU2D2で実機を起動し、MoveItで左右それぞれ・両腕の軌道計画と実行ができます。 [V-Sido接続](../v-sido.md) · [U2D2のポート設定](../config/hardware/follower.yaml)

## Docker Compose

```sh
git clone https://github.com/fuzzrobo/ToPoDualArm.git
cd ToPoDualArm
# U2D2は末尾を u2d2 に変更。Humbleは先頭に ROS_DISTRO=humble を追加。
docker compose -f ros2/docker-compose.yaml up --build vsido
```

## ソースビルド

```sh
source /opt/ros/jazzy/setup.bash  # Humbleでは jazzy を humble に変更
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
git clone https://github.com/fuzzrobo/ToPoDualArm.git src/ToPoDualArm
sudo apt update
sudo apt install build-essential cmake python3-rosdep python3-colcon-common-extensions
sudo rosdep init  # 初回のみ
rosdep update --rosdistro "$ROS_DISTRO"
rosdep install --from-paths src/ToPoDualArm/ros2 --ignore-src --rosdistro "$ROS_DISTRO" -y
colcon build --base-paths src/ToPoDualArm/ros2
source install/setup.bash
```

## 実機起動

```sh
# Bringup。U2D2では backend:=u2d2 に変更。
ros2 launch topoarm_bringup hardware.launch.py backend:=vsido \
  config_file:="$PWD/src/ToPoDualArm/config/hardware/follower.yaml" torque:=true

# MoveIt（Bringupも起動）。U2D2では backend:=u2d2 に変更。
ros2 launch topoarm_moveit moveit.launch.py use_fake_hardware:=false backend:=vsido \
  config_file:="$PWD/src/ToPoDualArm/config/hardware/follower.yaml" torque:=true
```
