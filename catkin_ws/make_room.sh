#!/usr/bin/env bash
# Stage 3: build the room + 8 AprilTags, and a matching tag map.
# RUN INSIDE THE CONTAINER:
#     bash /catkin_ws/make_room.sh
set -e
source /opt/ros/noetic/setup.bash
PKG=/catkin_ws/src/pf_localization

# --- tools for making the tag texture ---
if ! command -v convert >/dev/null 2>&1 || ! command -v wget >/dev/null 2>&1; then
  echo "[make_room] Installing wget + imagemagick ..."
  apt-get update && apt-get install -y --no-install-recommends wget imagemagick
fi

MODELDIR="$PKG/models/apriltag"
mkdir -p "$MODELDIR/materials/scripts" "$MODELDIR/materials/textures" \
         "$PKG/worlds" "$PKG/config"

# --- AprilTag texture: tag36h11 id 0, crop the 1px quiet ring, upscale crisp ---
echo "[make_room] Fetching AprilTag image ..."
cd /tmp
if ! wget -q -O tag0_raw.png \
   https://raw.githubusercontent.com/AprilRobotics/apriltag-imgs/master/tag36h11/tag36_11_00000.png; then
  echo "[make_room] ERROR: could not download the tag image (no internet?)."
  echo "            Check your connection and re-run."
  exit 1
fi
# Original is 10x10 (8x8 marker + 1px white ring). Crop to the 8x8 marker,
# then scale up with NO smoothing so the pixels stay sharp.
convert tag0_raw.png -crop 8x8+1+1 +repage -filter point -scale 512x512 \
        "$MODELDIR/materials/textures/tag0.png"

# --- OGRE material that maps that texture (nearest-neighbour filtering) ---
cat > "$MODELDIR/materials/scripts/apriltag.material" << 'MAT'
material AprilTag/Tag0
{
  technique
  {
    pass
    {
      texture_unit
      {
        texture tag0.png
        filtering none none none
      }
    }
  }
}
MAT

# --- model.config ---
cat > "$MODELDIR/model.config" << 'CFG'
<?xml version="1.0"?>
<model>
  <name>apriltag</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>AprilTag 36h11 id 0 on a thin board</description>
</model>
CFG

# --- model.sdf: thin board (0.15 m), tag texture on its faces ---
cat > "$MODELDIR/model.sdf" << 'SDF'
<?xml version="1.0"?>
<sdf version="1.6">
  <model name="apriltag">
    <static>true</static>
    <link name="link">
      <visual name="tag_visual">
        <geometry><box><size>0.005 0.15 0.15</size></box></geometry>
        <material>
          <script>
            <uri>model://apriltag/materials/scripts</uri>
            <uri>model://apriltag/materials/textures</uri>
            <name>AprilTag/Tag0</name>
          </script>
        </material>
      </visual>
      <collision name="tag_collision">
        <geometry><box><size>0.005 0.15 0.15</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>
SDF

# ---------------------------------------------------------------------------
# Tag layout: "x y z yaw"  (yaw turns the board's face into the room)
#   West wall  (x=-2.95, face +X): yaw 0
#   East wall  (x=+2.95, face -X): yaw pi
#   South wall (y=-1.95, face +Y): yaw pi/2
#   North wall (y=+1.95, face -Y): yaw -pi/2
# Positions are deliberately asymmetric.
# ---------------------------------------------------------------------------
TAGS=(
  "-2.92 -0.50 0.40 0.0"
  "-2.92  1.40 0.40 0.0"
  " 2.92 -1.30 0.40 3.14159"
  " 2.92  0.80 0.40 3.14159"
  "-1.00 -1.92 0.40 1.5708"
  " 2.20 -1.92 0.40 1.5708"
  "-2.00  1.92 0.40 -1.5708"
  " 0.50  1.92 0.40 -1.5708"
)

TAG_INCLUDES=""
YAML_TAGS=""
i=0
for t in "${TAGS[@]}"; do
  set -- $t ; x=$1 ; y=$2 ; z=$3 ; yaw=$4
  TAG_INCLUDES="${TAG_INCLUDES}    <include>
      <uri>model://apriltag</uri>
      <name>tag${i}</name>
      <pose>${x} ${y} ${z} 0 0 ${yaw}</pose>
    </include>
"
  YAML_TAGS="${YAML_TAGS}  - {id: 0, x: ${x}, y: ${y}, z: ${z}, yaw: ${yaw}}
"
  i=$((i+1))
done

# --- worlds/room.world (4 white walls + the 8 tag includes) ---
cat > "$PKG/worlds/room.world" << WORLD
<?xml version="1.0"?>
<sdf version="1.6">
  <world name="room">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>

    <model name="walls">
      <static>true</static>
      <link name="north">
        <pose>0 2 0.5 0 0 0</pose>
        <collision name="c"><geometry><box><size>6.2 0.1 1.0</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>6.2 0.1 1.0</size></box></geometry>
          <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>
        </visual>
      </link>
      <link name="south">
        <pose>0 -2 0.5 0 0 0</pose>
        <collision name="c"><geometry><box><size>6.2 0.1 1.0</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>6.2 0.1 1.0</size></box></geometry>
          <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>
        </visual>
      </link>
      <link name="east">
        <pose>3 0 0.5 0 0 0</pose>
        <collision name="c"><geometry><box><size>0.1 4.0 1.0</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>0.1 4.0 1.0</size></box></geometry>
          <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>
        </visual>
      </link>
      <link name="west">
        <pose>-3 0 0.5 0 0 0</pose>
        <collision name="c"><geometry><box><size>0.1 4.0 1.0</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>0.1 4.0 1.0</size></box></geometry>
          <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>
        </visual>
      </link>
    </model>

${TAG_INCLUDES}
  </world>
</sdf>
WORLD

# --- config/tag_map.yaml (generated from the SAME list as the world) ---
cat > "$PKG/config/tag_map.yaml" << MAP
# Known world poses of the 8 AprilTags (all share id 0). Used by the filter.
tag_size: 0.15
tags:
${YAML_TAGS}
MAP

# --- launch/bringup.launch (now loads the room + sets the model path) ---
cat > "$PKG/launch/bringup.launch" << 'LAUNCH'
<launch>
  <!-- let Gazebo find our apriltag model -->
  <env name="GAZEBO_MODEL_PATH"
       value="$(find pf_localization)/models:$(optenv GAZEBO_MODEL_PATH)"/>

  <include file="$(find gazebo_ros)/launch/empty_world.launch">
    <arg name="world_name"   value="$(find pf_localization)/worlds/room.world"/>
    <arg name="paused"       value="false"/>
    <arg name="use_sim_time" value="true"/>
    <arg name="gui"          value="true"/>
  </include>

  <param name="robot_description"
         command="$(find xacro)/xacro $(find pf_localization)/urdf/robot.urdf.xacro"/>

  <node name="spawn_robot" pkg="gazebo_ros" type="spawn_model" output="screen"
        args="-urdf -param robot_description -model pfbot -x 0 -y 0 -z 0.08"/>

  <node name="joint_state_publisher" pkg="joint_state_publisher" type="joint_state_publisher"/>
  <node name="robot_state_publisher" pkg="robot_state_publisher" type="robot_state_publisher"/>
</launch>
LAUNCH

echo
echo "=========================================================="
echo " Room + 8 tags created. Stop the old Gazebo (Ctrl-C), then:"
echo "     roslaunch pf_localization bringup.launch"
echo " Drive around and check the tags in rqt_image_view."
echo "=========================================================="
