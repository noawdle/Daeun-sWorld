#!/usr/bin/env bash
# Internal tmux worker. No user-specific paths or world symlinks.
set -eo pipefail
role=$1
exec > >(tee "$VERTIPORT_SIM_LOG_DIR/$role.log") 2>&1
export PX4_GZ_MODELS="$PX4_DIR/Tools/simulation/gz/models"
export GZ_SIM_RESOURCE_PATH="$REPO/sim/models:$REPO/sim/worlds:$PX4_GZ_MODELS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
wait_world() {
  for ((i=0;i<45;i++)); do
    if timeout 5 gz topic -l 2>/dev/null | grep -x "/world/$PX4_GZ_WORLD/clock" >/dev/null &&
       timeout 3 gz service -s "/world/$PX4_GZ_WORLD/scene/info" --reqtype gz.msgs.Empty --reptype gz.msgs.Scene --timeout 1500 --req '' >/dev/null 2>&1; then return; fi
    sleep 1
  done
  echo "ERROR: Gazebo world startup failed: $WORLD_FILE. See $VERTIPORT_SIM_LOG_DIR/gazebo.log" >&2
  exit 1
}
case "$role" in
 gazebo)
   args=(-r "$WORLD_FILE")
   if [[ $HEADLESS == 1 || -z ${DISPLAY:-} ]]; then args+=(-s --headless-rendering); fi
   exec gz sim "${args[@]}";;
 agent) exec MicroXRCEAgent udp4 -p 8888;;
 demo)
   wait_world
   source "/opt/ros/$ROS_DISTRO/setup.bash"
   source "$REPO/ros2_ws/install/setup.bash"
   for ((i=0;i<30;i++)); do
     if timeout 5 ros2 topic list | grep -x '/vertiport/ground_truth' >/dev/null; then
       exec ros2 run vertiport_sim vp_scenario sequence demo_person_hold
     fi
     sleep 1
   done
   echo 'ERROR: scenario manager unavailable for demo sequence' >&2; exit 1;;
 px4)
   wait_world
   export PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4014 PX4_PARAM_COM_RCL_EXCEPT=4
   export PX4_GZ_MODEL_POSE="$SPAWN_X,$SPAWN_Y,0,0,0,0"
   cd "$PX4_DIR/build/px4_sitl_default/rootfs"
   exec ../bin/px4 -d;;
 ros)
   wait_world
   source "/opt/ros/$ROS_DISTRO/setup.bash"
   source "$REPO/ros2_ws/install/setup.bash"
   for ((i=0;i<30;i++)); do
     "$PX4_DIR/build/px4_sitl_default/bin/px4-param" set NAV_DLL_ACT 0 && break
     sleep 1
   done
   args=("spawn_x:=$SPAWN_X" "spawn_y:=$SPAWN_Y" "world:=$PX4_GZ_WORLD" "model:=${PX4_SIM_MODEL#gz_}")
   if [[ $DEMO == 1 ]]; then args+=(mock_judge:=true auto_mission:=true perception_stub:=true)
   else args+=(perception_yolo:=true); fi
   exec ros2 launch vertiport_sim sim.launch.py "${args[@]}";;
esac
