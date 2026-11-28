/**
 * Built-in URDF XML presets for RoboStudio (ROS Z-up coordinate convention).
 * Includes primitive and sculpted STL mesh variants for SO-101 arm and SimpleCar mobile base.
 */

/**
 * Built-in 6-DoF SO-101 Robotic Arm + Parallel Dual-Finger Gripper URDF (ROS Z-up).
 * Joints: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper.
 */
export const BUILTIN_URDF_SO101 = `<?xml version="1.0"?>
<robot name="so101_arm">
  <material name="slate_dark">
    <color rgba="0.18 0.23 0.28 1.0"/>
  </material>
  <material name="slate_body">
    <color rgba="0.28 0.35 0.42 1.0"/>
  </material>
  <material name="mineral_alloy">
    <color rgba="0.54 0.62 0.70 1.0"/>
  </material>
  <material name="amber_accent">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>
  <material name="sage_tip">
    <color rgba="0.49 0.66 0.51 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.025" rpy="0 0 0"/>
      <geometry><cylinder radius="0.095" length="0.05"/></geometry>
      <material name="slate_dark"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.068" rpy="0 0 0"/>
      <geometry><cylinder radius="0.072" length="0.042"/></geometry>
      <material name="slate_body"/>
    </visual>
  </link>

  <joint name="shoulder_pan" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0.095" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.4" upper="2.4" effort="12" velocity="3.0"/>
  </joint>

  <link name="shoulder_link">
    <visual>
      <origin xyz="0 0 0.042" rpy="0 0 0"/>
      <geometry><box size="0.088 0.082 0.084"/></geometry>
      <material name="slate_body"/>
    </visual>
    <visual>
      <origin xyz="0.032 0 0.072" rpy="0 0 0"/>
      <geometry><box size="0.048 0.096 0.052"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="shoulder_lift" type="revolute">
    <parent link="shoulder_link"/>
    <child link="upper_arm_link"/>
    <origin xyz="0.03 0 0.092" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.9" upper="1.9" effort="12" velocity="2.8"/>
  </joint>

  <link name="upper_arm_link">
    <visual>
      <origin xyz="0 0 0.14" rpy="0 0 0"/>
      <geometry><box size="0.054 0.062 0.28"/></geometry>
      <material name="mineral_alloy"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.14" rpy="0 0 0"/>
      <geometry><box size="0.062 0.026 0.22"/></geometry>
      <material name="slate_dark"/>
    </visual>
  </link>

  <joint name="elbow_flex" type="revolute">
    <parent link="upper_arm_link"/>
    <child link="lower_arm_link"/>
    <origin xyz="0 0 0.28" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="2.2" effort="10" velocity="3.0"/>
  </joint>

  <link name="lower_arm_link">
    <visual>
      <origin xyz="0.115 0 0" rpy="0 1.570796 0"/>
      <geometry><cylinder radius="0.028" length="0.23"/></geometry>
      <material name="slate_body"/>
    </visual>
    <visual>
      <origin xyz="0.115 0 0.024" rpy="0 0 0"/>
      <geometry><box size="0.18 0.036 0.016"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="wrist_flex" type="revolute">
    <parent link="lower_arm_link"/>
    <child link="wrist_link"/>
    <origin xyz="0.235 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.85" upper="1.85" effort="6" velocity="3.5"/>
  </joint>

  <link name="wrist_link">
    <visual>
      <origin xyz="0.045 0 0" rpy="0 0 0"/>
      <geometry><box size="0.088 0.056 0.052"/></geometry>
      <material name="mineral_alloy"/>
    </visual>
  </link>

  <joint name="wrist_roll" type="revolute">
    <parent link="wrist_link"/>
    <child link="gripper_base_link"/>
    <origin xyz="0.092 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-2.8" upper="2.8" effort="5" velocity="4.0"/>
  </joint>

  <link name="gripper_base_link">
    <visual>
      <origin xyz="0.028 0 0" rpy="0 1.570796 0"/>
      <geometry><cylinder radius="0.032" length="0.056"/></geometry>
      <material name="slate_dark"/>
    </visual>
    <visual>
      <origin xyz="0.062 0 0" rpy="0 0 0"/>
      <geometry><box size="0.024 0.092 0.044"/></geometry>
      <material name="slate_body"/>
    </visual>
    <!-- Fixed opposing jaw finger -->
    <visual>
      <origin xyz="0.115 0.034 0" rpy="0 0 0"/>
      <geometry><box size="0.092 0.014 0.028"/></geometry>
      <material name="sage_tip"/>
    </visual>
  </link>

  <joint name="gripper" type="revolute">
    <parent link="gripper_base_link"/>
    <child link="jaw_link"/>
    <origin xyz="0.072 -0.028 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.2" upper="1.25" effort="4" velocity="4.0"/>
  </joint>

  <link name="jaw_link">
    <visual>
      <origin xyz="0.045 -0.008 0" rpy="0 0 0"/>
      <geometry><box size="0.092 0.014 0.028"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gripper_base_link"/>
    <child link="ee_link"/>
    <origin xyz="0.155 0 0" rpy="0 0 0"/>
  </joint>

  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.014"/></geometry>
      <material name="sage_tip"/>
    </visual>
  </link>
</robot>`

/**
 * Built-in SimpleCar Articulated Mobile Data Collection Robot URDF (ROS Z-up).
 * Chassis + 4 continuous wheels + prismatic lift column + 3-axis gimbal head.
 */
export const BUILTIN_URDF_SIMPLECAR = `<?xml version="1.0"?>
<robot name="simplecar_mobile">
  <material name="chassis_slate">
    <color rgba="0.20 0.25 0.31 1.0"/>
  </material>
  <material name="deck_steel">
    <color rgba="0.30 0.37 0.44 1.0"/>
  </material>
  <material name="tire_charcoal">
    <color rgba="0.12 0.15 0.18 1.0"/>
  </material>
  <material name="column_alloy">
    <color rgba="0.48 0.56 0.64 1.0"/>
  </material>
  <material name="lidar_blue">
    <color rgba="0.31 0.43 0.58 1.0"/>
  </material>
  <material name="amber_trim">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.22" rpy="0 0 0"/>
      <geometry><box size="0.86 0.56 0.20"/></geometry>
      <material name="chassis_slate"/>
    </visual>
    <visual>
      <origin xyz="-0.02 0 0.34" rpy="0 0 0"/>
      <geometry><box size="0.78 0.50 0.04"/></geometry>
      <material name="deck_steel"/>
    </visual>
    <visual>
      <origin xyz="0.43 0 0.27" rpy="0 0 0"/>
      <geometry><box size="0.04 0.36 0.05"/></geometry>
      <material name="amber_trim"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.54" rpy="0 0 0"/>
      <geometry><cylinder radius="0.056" length="0.38"/></geometry>
      <material name="column_alloy"/>
    </visual>
  </link>

  <joint name="wheel_fl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fl_link"/>
    <origin xyz="0.28 0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fl_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_fr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fr_link"/>
    <origin xyz="0.28 -0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fr_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rl_link"/>
    <origin xyz="-0.28 0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rl_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rr_link"/>
    <origin xyz="-0.28 -0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rr_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="lift_joint" type="prismatic">
    <parent link="base_link"/>
    <child link="lift_carriage_link"/>
    <origin xyz="0 0 0.74" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.30" upper="1.00" effort="80" velocity="0.35"/>
  </joint>

  <link name="lift_carriage_link">
    <visual>
      <origin xyz="0 0 -0.18" rpy="0 0 0"/>
      <geometry><cylinder radius="0.038" length="0.42"/></geometry>
      <material name="column_alloy"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <geometry><box size="0.28 0.28 0.04"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_yaw" type="revolute">
    <parent link="lift_carriage_link"/>
    <child link="gimbal_yaw_link"/>
    <origin xyz="0 0 0.09" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_yaw_link">
    <visual>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry><cylinder radius="0.055" length="0.07"/></geometry>
      <material name="chassis_slate"/>
    </visual>
  </link>

  <joint name="gimbal_pitch" type="revolute">
    <parent link="gimbal_yaw_link"/>
    <child link="gimbal_pitch_link"/>
    <origin xyz="0 0 0.085" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_pitch_link">
    <visual>
      <origin xyz="0 0 0.02" rpy="0 0 0"/>
      <geometry><box size="0.14 0.16 0.08"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_roll" type="revolute">
    <parent link="gimbal_pitch_link"/>
    <child link="gimbal_head_link"/>
    <origin xyz="0.02 0 0.06" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="6" velocity="2.0"/>
  </joint>
  <link name="gimbal_head_link">
    <visual>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <geometry><cylinder radius="0.062" length="0.08"/></geometry>
      <material name="lidar_blue"/>
    </visual>
    <visual>
      <origin xyz="0.09 0 0.01" rpy="0 0 0"/>
      <geometry><box size="0.05 0.13 0.045"/></geometry>
      <material name="amber_trim"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gimbal_head_link"/>
    <child link="ee_link"/>
    <origin xyz="0.12 0 0.05" rpy="0 0 0"/>
  </joint>
  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.015"/></geometry>
      <material name="amber_trim"/>
    </visual>
  </link>
</robot>`

/**
 * Built-in 6-DoF SO-101 Pro CAD-Mesh URDF Preset (STL meshes via package://robostudio_models/...).
 * Uses real sculpted STL assets served from /api/urdf/assets/robostudio_models/meshes/*.stl.
 */
export const BUILTIN_URDF_SO101_MESH = `<?xml version="1.0"?>
<robot name="so101_mesh">
  <material name="slate_dark">
    <color rgba="0.20 0.25 0.31 1.0"/>
  </material>
  <material name="slate_body">
    <color rgba="0.31 0.39 0.47 1.0"/>
  </material>
  <material name="mineral_alloy">
    <color rgba="0.56 0.64 0.72 1.0"/>
  </material>
  <material name="amber_accent">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>
  <material name="sage_tip">
    <color rgba="0.49 0.66 0.51 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_base.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_dark"/>
    </visual>
  </link>

  <joint name="shoulder_pan" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0.084" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.4" upper="2.4" effort="12" velocity="3.0"/>
  </joint>

  <link name="shoulder_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_shoulder.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_body"/>
    </visual>
  </link>

  <joint name="shoulder_lift" type="revolute">
    <parent link="shoulder_link"/>
    <child link="upper_arm_link"/>
    <origin xyz="0 0 0.104" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.9" upper="1.9" effort="12" velocity="2.8"/>
  </joint>

  <link name="upper_arm_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_upper_arm.stl" scale="1 1 1"/>
      </geometry>
      <material name="mineral_alloy"/>
    </visual>
  </link>

  <joint name="elbow_flex" type="revolute">
    <parent link="upper_arm_link"/>
    <child link="lower_arm_link"/>
    <origin xyz="0 0 0.240" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="2.2" effort="10" velocity="3.0"/>
  </joint>

  <link name="lower_arm_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_forearm.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_body"/>
    </visual>
  </link>

  <joint name="wrist_flex" type="revolute">
    <parent link="lower_arm_link"/>
    <child link="wrist_link"/>
    <origin xyz="0 0 0.220" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.85" upper="1.85" effort="6" velocity="3.5"/>
  </joint>

  <link name="wrist_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_wrist.stl" scale="1 1 1"/>
      </geometry>
      <material name="mineral_alloy"/>
    </visual>
  </link>

  <joint name="wrist_roll" type="revolute">
    <parent link="wrist_link"/>
    <child link="gripper_base_link"/>
    <origin xyz="0 0 0.092" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.8" upper="2.8" effort="5" velocity="4.0"/>
  </joint>

  <link name="gripper_base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_gripper.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_dark"/>
    </visual>
  </link>

  <joint name="gripper" type="revolute">
    <parent link="gripper_base_link"/>
    <child link="jaw_link"/>
    <origin xyz="0 -0.024 0.056" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.2" upper="1.25" effort="4" velocity="4.0"/>
  </joint>

  <link name="jaw_link">
    <visual>
      <origin xyz="0 0 0.036" rpy="0 0 0"/>
      <geometry><box size="0.016 0.012 0.068"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gripper_base_link"/>
    <child link="ee_link"/>
    <origin xyz="0 0 0.128" rpy="0 0 0"/>
  </joint>

  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.014"/></geometry>
      <material name="sage_tip"/>
    </visual>
  </link>
</robot>`

/**
 * Built-in SimpleCar CAD-Mesh URDF Preset (STL meshes via package://robostudio_models/...).
 * Uses chassis_hull.stl, wheel_assembly.stl (x4), and lidar_turret.stl.
 */
export const BUILTIN_URDF_SIMPLECAR_MESH = `<?xml version="1.0"?>
<robot name="simplecar_mesh">
  <material name="chassis_slate">
    <color rgba="0.22 0.28 0.35 1.0"/>
  </material>
  <material name="deck_steel">
    <color rgba="0.34 0.41 0.49 1.0"/>
  </material>
  <material name="tire_charcoal">
    <color rgba="0.14 0.17 0.21 1.0"/>
  </material>
  <material name="column_alloy">
    <color rgba="0.50 0.58 0.66 1.0"/>
  </material>
  <material name="lidar_blue">
    <color rgba="0.33 0.46 0.62 1.0"/>
  </material>
  <material name="amber_trim">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/chassis_hull.stl" scale="1 1 1"/>
      </geometry>
      <material name="chassis_slate"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.54" rpy="0 0 0"/>
      <geometry><cylinder radius="0.052" length="0.36"/></geometry>
      <material name="column_alloy"/>
    </visual>
  </link>

  <joint name="wheel_fl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fl_link"/>
    <origin xyz="0.30 0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fl_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_fr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fr_link"/>
    <origin xyz="0.30 -0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fr_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rl_link"/>
    <origin xyz="-0.30 0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rl_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rr_link"/>
    <origin xyz="-0.30 -0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rr_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="lift_joint" type="prismatic">
    <parent link="base_link"/>
    <child link="lift_carriage_link"/>
    <origin xyz="0 0 0.74" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.30" upper="1.00" effort="80" velocity="0.35"/>
  </joint>

  <link name="lift_carriage_link">
    <visual>
      <origin xyz="0 0 -0.18" rpy="0 0 0"/>
      <geometry><cylinder radius="0.038" length="0.42"/></geometry>
      <material name="column_alloy"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <geometry><box size="0.28 0.28 0.04"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_yaw" type="revolute">
    <parent link="lift_carriage_link"/>
    <child link="gimbal_yaw_link"/>
    <origin xyz="0 0 0.09" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_yaw_link">
    <visual>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry><cylinder radius="0.055" length="0.07"/></geometry>
      <material name="chassis_slate"/>
    </visual>
  </link>

  <joint name="gimbal_pitch" type="revolute">
    <parent link="gimbal_yaw_link"/>
    <child link="gimbal_pitch_link"/>
    <origin xyz="0 0 0.085" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_pitch_link">
    <visual>
      <origin xyz="0 0 0.02" rpy="0 0 0"/>
      <geometry><box size="0.14 0.16 0.08"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_roll" type="revolute">
    <parent link="gimbal_pitch_link"/>
    <child link="gimbal_head_link"/>
    <origin xyz="0.02 0 0.06" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="6" velocity="2.0"/>
  </joint>
  <link name="gimbal_head_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/lidar_turret.stl" scale="1 1 1"/>
      </geometry>
      <material name="lidar_blue"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gimbal_head_link"/>
    <child link="ee_link"/>
    <origin xyz="0.12 0 0.05" rpy="0 0 0"/>
  </joint>
  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.015"/></geometry>
      <material name="amber_trim"/>
    </visual>
  </link>
</robot>`
