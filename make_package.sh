#!/usr/bin/env bash
# Stage 2: create the pf_localization package (robot + camera + odometry + launch).
# RUN THIS INSIDE THE CONTAINER, from anywhere:
#     bash make_package.sh
set -e
source /opt/ros/noetic/setup.bash

PKG=/catkin_ws/src/pf_localization
mkdir -p "$PKG/urdf" "$PKG/launch" "$PKG/scripts" "$PKG/worlds" "$PKG/config"

# ---------------------------------------------------------------------------
# package.xml
# ---------------------------------------------------------------------------
cat > "$PKG/package.xml" << 'EOF'
<?xml version="1.0"?>
<package format="2">
  <name>pf_localization</name>
  <version>0.0.1</version>
  <description>Particle filter localization with AR tags in Gazebo</description>
  <maintainer email="you@example.com">student</maintainer>
  <license>MIT</license>

  <buildtool_depend>catkin</buildtool_depend>

  <exec_depend>rospy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>visualization_msgs</exec_depend>
  <exec_depend>tf2_ros</exec_depend>
  <exec_depend>gazebo_ros</exec_depend>
  <exec_depend>xacro</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher</exec_depend>
  <exec_depend>teleop_twist_keyboard</exec_depend>
  <exec_depend>apriltag_ros</exec_depend>
</package>
EOF

# ---------------------------------------------------------------------------
# CMakeLists.txt  (no compiled code yet; Python nodes are run via rosrun)
# ---------------------------------------------------------------------------
cat > "$PKG/CMakeLists.txt" << 'EOF'
cmake_minimum_required(VERSION 3.0.2)
project(pf_localization)
find_package(catkin REQUIRED)
catkin_package()
EOF

# ---------------------------------------------------------------------------
# urdf/robot.urdf.xacro  (diff-drive base, rear wheels, front caster, camera)
# ---------------------------------------------------------------------------
cat > "$PKG/urdf/robot.urdf.xacro" << 'EOF'
<?xml version="1.0"?>
<robot name="pfbot" xmlns:xacro="http://ros.org/wiki/xacro">

  <!-- dimensions (metres) -->
  <xacro:property name="base_len"     value="0.25"/>
  <xacro:property name="base_wid"     value="0.18"/>
  <xacro:property name="base_hgt"     value="0.08"/>
  <xacro:property name="wheel_radius" value="0.035"/>
  <xacro:property name="wheel_width"  value="0.02"/>
  <xacro:property name="wheel_sep"    value="0.20"/>

  <material name="blue"><color rgba="0.2 0.4 0.9 1"/></material>
  <material name="black"><color rgba="0.1 0.1 0.1 1"/></material>

  <!-- ===================== Chassis ===================== -->
  <link name="base_link">
    <visual>
      <geometry><box size="${base_len} ${base_wid} ${base_hgt}"/></geometry>
      <material name="blue"/>
    </visual>
    <collision>
      <geometry><box size="${base_len} ${base_wid} ${base_hgt}"/></geometry>
    </collision>
    <inertial>
      <mass value="1.5"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>

  <!-- ===================== Wheels ===================== -->
  <xacro:macro name="wheel" params="name y_offset">
    <link name="${name}_wheel">
      <visual>
        <origin rpy="1.5708 0 0"/>
        <geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry>
        <material name="black"/>
      </visual>
      <collision>
        <origin rpy="1.5708 0 0"/>
        <geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry>
      </collision>
      <inertial>
        <mass value="0.1"/>
        <inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/>
      </inertial>
    </link>
    <joint name="${name}_wheel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${name}_wheel"/>
      <origin xyz="${-base_len/2 + wheel_radius} ${y_offset} ${-base_hgt/2}"/>
      <axis xyz="0 1 0"/>
    </joint>
    <gazebo reference="${name}_wheel">
      <mu1>1.0</mu1><mu2>1.0</mu2>
      <material>Gazebo/Black</material>
    </gazebo>
  </xacro:macro>

  <xacro:wheel name="left"  y_offset="${ wheel_sep/2}"/>
  <xacro:wheel name="right" y_offset="${-wheel_sep/2}"/>

  <!-- ===================== Front caster ===================== -->
  <link name="caster">
    <visual><geometry><sphere radius="0.02"/></geometry></visual>
    <collision><geometry><sphere radius="0.02"/></geometry></collision>
    <inertial>
      <mass value="0.05"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
  </link>
  <joint name="caster_joint" type="fixed">
    <parent link="base_link"/><child link="caster"/>
    <origin xyz="0.095 0 -0.055"/>
  </joint>
  <gazebo reference="caster">
    <mu1>0.0</mu1><mu2>0.0</mu2>
    <material>Gazebo/Grey</material>
  </gazebo>

  <!-- ===================== Camera ===================== -->
  <link name="camera_link">
    <visual>
      <geometry><box size="0.02 0.04 0.02"/></geometry>
      <material name="black"/>
    </visual>
  </link>
  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/><child link="camera_link"/>
    <origin xyz="${base_len/2} 0 ${base_hgt/2}"/>
  </joint>

  <!-- optical frame: ROS convention (z forward, x right, y down) -->
  <link name="camera_optical_link"/>
  <joint name="camera_optical_joint" type="fixed">
    <parent link="camera_link"/><child link="camera_optical_link"/>
    <origin xyz="0 0 0" rpy="-1.5708 0 -1.5708"/>
  </joint>

  <gazebo reference="base_link"><material>Gazebo/Blue</material></gazebo>

  <!-- ===================== Diff-drive plugin ===================== -->
  <gazebo>
    <plugin name="diff_drive_controller" filename="libgazebo_ros_diff_drive.so">
      <updateRate>50</updateRate>
      <leftJoint>left_wheel_joint</leftJoint>
      <rightJoint>right_wheel_joint</rightJoint>
      <wheelSeparation>0.20</wheelSeparation>
      <wheelDiameter>0.07</wheelDiameter>
      <wheelTorque>5</wheelTorque>
      <wheelAcceleration>1.0</wheelAcceleration>
      <commandTopic>cmd_vel</commandTopic>
      <odometryTopic>odom</odometryTopic>
      <odometryFrame>odom</odometryFrame>
      <robotBaseFrame>base_link</robotBaseFrame>
      <odometrySource>encoder</odometrySource>
      <publishWheelTF>false</publishWheelTF>
      <publishOdom>true</publishOdom>
      <publishOdomTF>true</publishOdomTF>
      <publishTf>1</publishTf>
      <legacyMode>false</legacyMode>
    </plugin>
  </gazebo>

  <!-- ===================== Camera plugin ===================== -->
  <gazebo reference="camera_link">
    <sensor type="camera" name="front_camera">
      <update_rate>30.0</update_rate>
      <camera name="front">
        <horizontal_fov>1.085</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.02</near><far>50</far></clip>
      </camera>
      <plugin name="camera_plugin" filename="libgazebo_ros_camera.so">
        <alwaysOn>true</alwaysOn>
        <updateRate>30.0</updateRate>
        <cameraName>camera</cameraName>
        <imageTopicName>image_raw</imageTopicName>
        <cameraInfoTopicName>camera_info</cameraInfoTopicName>
        <frameName>camera_optical_link</frameName>
        <hackBaseline>0.0</hackBaseline>
        <distortionK1>0.0</distortionK1>
        <distortionK2>0.0</distortionK2>
        <distortionK3>0.0</distortionK3>
        <distortionT1>0.0</distortionT1>
        <distortionT2>0.0</distortionT2>
      </plugin>
    </sensor>
  </gazebo>

</robot>
EOF

# ---------------------------------------------------------------------------
# launch/bringup.launch
# ---------------------------------------------------------------------------
cat > "$PKG/launch/bringup.launch" << 'EOF'
<launch>
  <!-- Gazebo with an empty world (room comes in Stage 3) -->
  <include file="$(find gazebo_ros)/launch/empty_world.launch">
    <arg name="paused"       value="false"/>
    <arg name="use_sim_time" value="true"/>
    <arg name="gui"          value="true"/>
  </include>

  <!-- Robot model -->
  <param name="robot_description"
         command="$(find xacro)/xacro $(find pf_localization)/urdf/robot.urdf.xacro"/>

  <!-- Spawn into Gazebo -->
  <node name="spawn_robot" pkg="gazebo_ros" type="spawn_model" output="screen"
        args="-urdf -param robot_description -model pfbot -x 0 -y 0 -z 0.08"/>

  <!-- TF for the fixed frames (base_link -> camera, etc.) -->
  <node name="joint_state_publisher"  pkg="joint_state_publisher"  type="joint_state_publisher"/>
  <node name="robot_state_publisher"  pkg="robot_state_publisher"  type="robot_state_publisher"/>
</launch>
EOF

# ---------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------
cd /catkin_ws
catkin init >/dev/null 2>&1 || true
catkin build pf_localization

echo
echo "=========================================================="
echo " Package built. Open a NEW shell (./dev.sh shell) so the"
echo " workspace is sourced, then run:"
echo "     roslaunch pf_localization bringup.launch"
echo "=========================================================="
