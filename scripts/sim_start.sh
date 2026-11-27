#!/bin/bash

cd -- "$(dirname -- "$0")/.." || exit 1
source ./configs/sim_start.conf || exit 1

# A launch argument can override the configured localization for one run.
localization_args=("localization_source:=${SIM_LOCALIZATION_SOURCE}")
for arg in "$@"; do
    if [[ "$arg" == localization_source:=* ]]; then
        localization_args=()
        break
    fi
done

echo "[STOP EXISTING NODES (IF ANY), TO AVOID CONFILICT]"
./scripts/stop.sh

source /opt/ros/humble/setup.bash
source ./install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/booster/BoosterRos2/fastdds_profile_udp_only.xml

echo "[START ROBOCUP NODES]"
echo "[START VISION]"

nohup ros2 launch vision launch.py sim:=true > vision.log 2>&1 &
# nohup ros2 launch detection_converter detection_converter.launch.py > vision.log 2>&1 &
echo "[START BRAIN]"
nohup ros2 launch brain launch.py sim:=true "${localization_args[@]}" "$@" > brain.log 2>&1 &
echo "[START GAME_CONTROLLER]"
nohup ros2 launch game_controller launch.py sim:=true port:="${GC_PORT:-$SIM_GC_PORT}" > game_controller.log 2>&1 &
echo "[DONE]"
