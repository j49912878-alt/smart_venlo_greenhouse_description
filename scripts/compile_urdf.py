#!/usr/bin/env python3
"""
Compile standalone URDF files matching smart_venlo_greenhouse.urdf.xacro:
  - urdf/smart_venlo_greenhouse.urdf          (ROS 2 package:// URIs + Gazebo/ros2_control)
  - urdf/smart_venlo_greenhouse_relative.urdf (Relative ../meshes/ URIs for standalone/PyBullet/Isaac)
"""

from pathlib import Path


def box_inertia_xml(m: float, x: float, y: float, z: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> str:
    ixx = m * (y * y + z * z) / 12.0
    iyy = m * (x * x + z * z) / 12.0
    izz = m * (x * x + y * y) / 12.0
    return (
        f'    <inertial>\n'
        f'      <origin xyz="{cx:.4f} {cy:.4f} {cz:.4f}" rpy="0 0 0"/>\n'
        f'      <mass value="{m:.4f}"/>\n'
        f'      <inertia ixx="{ixx:.6f}" ixy="0.0" ixz="0.0" iyy="{iyy:.6f}" iyz="0.0" izz="{izz:.6f}"/>\n'
        f'    </inertial>'
    )


def cyl_inertia_xml(m: float, r: float, h: float, axis: str = "z", cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> str:
    ia = 0.5 * m * r * r
    it = m * (3.0 * r * r + h * h) / 12.0
    ixx, iyy, izz = (ia, it, it) if axis == "x" else (it, it, ia)
    return (
        f'    <inertial>\n'
        f'      <origin xyz="{cx:.4f} {cy:.4f} {cz:.4f}" rpy="0 0 0"/>\n'
        f'      <mass value="{m:.4f}"/>\n'
        f'      <inertia ixx="{ixx:.6f}" ixy="0.0" ixz="0.0" iyy="{iyy:.6f}" iyz="0.0" izz="{izz:.6f}"/>\n'
        f'    </inertial>'
    )


def build_urdf(mesh_prefix: str, include_gazebo: bool) -> str:
    parts = [
        '<?xml version="1.0"?>',
        '<robot name="smart_venlo_greenhouse">',
        '  <!-- Compiled standalone URDF for Smart Multi-Span Venlo Glass Greenhouse (12.0m x 8.0m x 4.35m) -->',
        '',
        '  <link name="world"/>',
        '  <joint name="world_to_base_joint" type="fixed">',
        '    <parent link="world"/>',
        '    <child link="base_link"/>',
        '    <origin xyz="0 0 0" rpy="0 0 0"/>',
        '  </joint>',
    ]

    fixed_links = [
        ("base_link", None, None, "foundation", box_inertia_xml(28000.0, 12.7, 8.7, 0.30, cz=-0.02)),
        ("steel_structure_link", "base_link", "base_to_steel_structure_joint", "steel_structure", box_inertia_xml(3200.0, 12.2, 8.2, 4.35, cz=2.20)),
        ("glass_envelope_link", "steel_structure_link", "steel_to_glass_envelope_joint", "glass_envelope", box_inertia_xml(1650.0, 12.0, 8.0, 4.05, cz=2.30)),
        ("cultivation_benches_link", "base_link", "base_to_cultivation_benches_joint", "cultivation_benches", box_inertia_xml(680.0, 10.0, 7.1, 0.85, cz=0.45)),
        ("crops_and_lights_link", "cultivation_benches_link", "benches_to_crops_and_lights_joint", "crops_and_lights", box_inertia_xml(420.0, 10.0, 7.0, 2.40, cz=1.75)),
        ("fertigation_station_link", "base_link", "base_to_fertigation_station_joint", "fertigation_station", box_inertia_xml(240.0, 0.90, 1.60, 2.10, cx=5.40, cz=1.05)),
    ]

    for lname, parent, jname, mesh, inertia in fixed_links:
        parts.append(f'\n  <link name="{lname}">')
        parts.append(inertia)
        parts.append(f'    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{mesh_prefix}/visual/{mesh}.dae"/></geometry></visual>')
        parts.append(f'    <collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{mesh_prefix}/collision/{mesh}.stl"/></geometry></collision>')
        parts.append('  </link>')
        if parent is not None:
            parts.append(f'  <joint name="{jname}" type="fixed">')
            parts.append(f'    <parent link="{parent}"/>')
            parts.append(f'    <child link="{lname}"/>')
            parts.append('    <origin xyz="0 0 0" rpy="0 0 0"/>')
            parts.append('  </joint>')

    # 4 Roof vents
    vents = [
        ("roof_vent_left_outer", -3.0, 1),
        ("roof_vent_left_inner", -1.0, -1),
        ("roof_vent_right_inner", 1.0, 1),
        ("roof_vent_right_outer", 3.0, -1),
    ]
    for name, ry, sign in vents:
        tag = "pos" if sign > 0 else "neg"
        parts.append(f'\n  <link name="{name}_link">')
        parts.append(box_inertia_xml(42.0, 5.92, 1.14, 0.06, cy=sign * 0.50, cz=-0.275))
        parts.append(f'    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{mesh_prefix}/visual/roof_vent_{tag}.dae"/></geometry></visual>')
        parts.append(f'    <collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{mesh_prefix}/collision/roof_vent_{tag}.stl"/></geometry></collision>')
        parts.append('  </link>')
        parts.append(f'  <joint name="{name}_joint" type="revolute">')
        parts.append('    <parent link="steel_structure_link"/>')
        parts.append(f'    <child link="{name}_link"/>')
        parts.append(f'    <origin xyz="0.0 {ry:.2f} 4.35" rpy="0 0 0"/>')
        parts.append(f'    <axis xyz="{sign} 0 0"/>')
        parts.append('    <limit lower="0.0" upper="0.65" effort="600.0" velocity="0.18"/>')
        parts.append('    <dynamics damping="18.0" friction="4.0"/>')
        parts.append('  </joint>')

    # Telescoping internal shading screens (left & right spans)
    for side, base_y, axis_y in [("left", -3.28, 1), ("right", 3.28, -1)]:
        # Base tier
        parts.append(f'\n  <link name="shading_{side}_base_link">')
        parts.append(box_inertia_xml(14.0, 11.72, 1.28, 0.03))
        parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/shading_panel.dae"/></geometry></visual>')
        parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/shading_panel.stl"/></geometry></collision>')
        parts.append('  </link>')
        parts.append(f'  <joint name="shading_{side}_base_joint" type="fixed">')
        parts.append('    <parent link="steel_structure_link"/>')
        parts.append(f'    <child link="shading_{side}_base_link"/>')
        parts.append(f'    <origin xyz="0.0 {base_y:.2f} 3.35" rpy="0 0 0"/>')
        parts.append('  </joint>')

        # Mid mimic tier
        parts.append(f'\n  <link name="shading_{side}_mid_link">')
        parts.append(box_inertia_xml(14.0, 11.72, 1.28, 0.03))
        parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/shading_panel.dae"/></geometry></visual>')
        parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/shading_panel.stl"/></geometry></collision>')
        parts.append('  </link>')
        parts.append(f'  <joint name="shading_{side}_mid_joint" type="prismatic">')
        parts.append('    <parent link="steel_structure_link"/>')
        parts.append(f'    <child link="shading_{side}_mid_link"/>')
        parts.append(f'    <origin xyz="0.0 {base_y:.2f} 3.375" rpy="0 0 0"/>')
        parts.append(f'    <axis xyz="0 {axis_y} 0"/>')
        parts.append('    <limit lower="0.0" upper="1.26" effort="250.0" velocity="0.25"/>')
        parts.append(f'    <mimic joint="shading_screen_{side}_joint" multiplier="0.5" offset="0.0"/>')
        parts.append('    <dynamics damping="8.0" friction="2.0"/>')
        parts.append('  </joint>')

        # Active lead tier
        parts.append(f'\n  <link name="shading_screen_{side}_link">')
        parts.append(box_inertia_xml(16.0, 11.72, 1.28, 0.03))
        parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/shading_panel.dae"/></geometry></visual>')
        parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/shading_panel.stl"/></geometry></collision>')
        parts.append('  </link>')
        parts.append(f'  <joint name="shading_screen_{side}_joint" type="prismatic">')
        parts.append('    <parent link="steel_structure_link"/>')
        parts.append(f'    <child link="shading_screen_{side}_link"/>')
        parts.append(f'    <origin xyz="0.0 {base_y:.2f} 3.40" rpy="0 0 0"/>')
        parts.append(f'    <axis xyz="0 {axis_y} 0"/>')
        parts.append('    <limit lower="0.0" upper="2.52" effort="400.0" velocity="0.35"/>')
        parts.append('    <dynamics damping="10.0" friction="3.0"/>')
        parts.append('  </joint>')

    # 3-DOF Overhead Irrigation & Inspection Gantry
    parts.append('\n  <link name="irrigation_gantry_link">')
    parts.append(box_inertia_xml(85.0, 0.48, 7.58, 0.30, cz=-0.08))
    parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/irrigation_gantry.dae"/></geometry></visual>')
    parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/irrigation_gantry.stl"/></geometry></collision>')
    parts.append('  </link>')
    parts.append('  <joint name="irrigation_gantry_x_joint" type="prismatic">')
    parts.append('    <parent link="steel_structure_link"/>')
    parts.append('    <child link="irrigation_gantry_link"/>')
    parts.append('    <origin xyz="0.0 0.0 2.86" rpy="0 0 0"/>')
    parts.append('    <axis xyz="1 0 0"/>')
    parts.append('    <limit lower="-5.10" upper="5.10" effort="800.0" velocity="0.60"/>')
    parts.append('    <dynamics damping="25.0" friction="8.0"/>')
    parts.append('  </joint>')

    parts.append('\n  <link name="inspection_carriage_link">')
    parts.append(box_inertia_xml(8.5, 0.28, 0.36, 0.24, cz=-0.02))
    parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/inspection_carriage.dae"/></geometry></visual>')
    parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/inspection_carriage.stl"/></geometry></collision>')
    parts.append('  </link>')
    parts.append('  <joint name="inspection_carriage_y_joint" type="prismatic">')
    parts.append('    <parent link="irrigation_gantry_link"/>')
    parts.append('    <child link="inspection_carriage_link"/>')
    parts.append('    <origin xyz="0.0 0.0 -0.16" rpy="0 0 0"/>')
    parts.append('    <axis xyz="0 1 0"/>')
    parts.append('    <limit lower="-3.30" upper="3.30" effort="200.0" velocity="0.80"/>')
    parts.append('    <dynamics damping="6.0" friction="1.5"/>')
    parts.append('  </joint>')

    parts.append('\n  <link name="inspection_camera_link">')
    parts.append(box_inertia_xml(1.8, 0.20, 0.18, 0.24, cz=-0.12))
    parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/inspection_camera.dae"/></geometry></visual>')
    parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/inspection_camera.stl"/></geometry></collision>')
    parts.append('  </link>')
    parts.append('  <joint name="inspection_camera_pan_joint" type="revolute">')
    parts.append('    <parent link="inspection_carriage_link"/>')
    parts.append('    <child link="inspection_camera_link"/>')
    parts.append('    <origin xyz="0.0 0.0 -0.13" rpy="0 0 0"/>')
    parts.append('    <axis xyz="0 0 1"/>')
    parts.append('    <limit lower="-3.1416" upper="3.1416" effort="25.0" velocity="1.80"/>')
    parts.append('    <dynamics damping="0.8" friction="0.15"/>')
    parts.append('  </joint>')

    parts.append('\n  <link name="inspection_camera_optical_frame"/>')
    parts.append('  <joint name="inspection_camera_optical_joint" type="fixed">')
    parts.append('    <parent link="inspection_camera_link"/>')
    parts.append('    <child link="inspection_camera_optical_frame"/>')
    parts.append('    <origin xyz="0.0 0.0 -0.22" rpy="3.1416 0.0 -1.5708"/>')
    parts.append('  </joint>')

    # Twin Rear Exhaust Fans
    for side, fy in [("left", -2.20), ("right", 2.20)]:
        parts.append(f'\n  <link name="exhaust_fan_{side}_link">')
        parts.append(cyl_inertia_xml(12.5, 0.50, 0.12, axis="x"))
        parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/fan_rotor.dae"/></geometry></visual>')
        parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/fan_rotor.stl"/></geometry></collision>')
        parts.append('  </link>')
        parts.append(f'  <joint name="exhaust_fan_{side}_joint" type="continuous">')
        parts.append('    <parent link="steel_structure_link"/>')
        parts.append(f'    <child link="exhaust_fan_{side}_link"/>')
        parts.append(f'    <origin xyz="6.12 {fy:.2f} 1.65" rpy="0 0 0"/>')
        parts.append('    <axis xyz="1 0 0"/>')
        parts.append('    <limit effort="120.0" velocity="45.0"/>')
        parts.append('    <dynamics damping="0.6" friction="0.1"/>')
        parts.append('  </joint>')

    # Front Double Sliding Doors
    for side, dy, axis_y in [("left", -0.47, -1), ("right", 0.47, 1)]:
        parts.append(f'\n  <link name="front_door_{side}_link">')
        parts.append(box_inertia_xml(34.0, 0.06, 0.94, 2.40, cz=1.20))
        parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/sliding_door.dae"/></geometry></visual>')
        parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/sliding_door.stl"/></geometry></collision>')
        parts.append('  </link>')
        parts.append(f'  <joint name="front_door_{side}_joint" type="prismatic">')
        parts.append('    <parent link="steel_structure_link"/>')
        parts.append(f'    <child link="front_door_{side}_link"/>')
        parts.append(f'    <origin xyz="-6.08 {dy:.2f} 0.025" rpy="0 0 0"/>')
        parts.append(f'    <axis xyz="0 {axis_y} 0"/>')
        parts.append('    <limit lower="0.0" upper="0.92" effort="300.0" velocity="0.55"/>')
        parts.append('    <dynamics damping="12.0" friction="3.5"/>')
        parts.append('  </joint>')

    # Anemometer
    parts.append('\n  <link name="anemometer_link">')
    parts.append(cyl_inertia_xml(0.45, 0.18, 0.08, axis="z"))
    parts.append(f'    <visual><geometry><mesh filename="{mesh_prefix}/visual/anemometer.dae"/></geometry></visual>')
    parts.append(f'    <collision><geometry><mesh filename="{mesh_prefix}/collision/anemometer.stl"/></geometry></collision>')
    parts.append('  </link>')
    parts.append('  <joint name="anemometer_joint" type="continuous">')
    parts.append('    <parent link="steel_structure_link"/>')
    parts.append('    <child link="anemometer_link"/>')
    parts.append('    <origin xyz="-5.70 -3.70 5.14" rpy="0 0 0"/>')
    parts.append('    <axis xyz="0 0 1"/>')
    parts.append('    <limit effort="2.0" velocity="60.0"/>')
    parts.append('    <dynamics damping="0.02" friction="0.005"/>')
    parts.append('  </joint>')

    if include_gazebo:
        parts.append("""
  <gazebo reference="base_link"><mu1>0.90</mu1><mu2>0.90</mu2></gazebo>
  <gazebo reference="glass_envelope_link"><visual><transparency>0.72</transparency></visual></gazebo>
  <gazebo reference="inspection_camera_link">
    <sensor name="crop_phenotyping_rgbd" type="rgbd_camera">
      <always_on>true</always_on>
      <update_rate>15</update_rate>
      <visualize>true</visualize>
      <topic>greenhouse/inspection_camera</topic>
      <camera>
        <horizontal_fov>1.0472</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.10</near><far>15.0</far></clip>
      </camera>
    </sensor>
  </gazebo>""")

    parts.append('</robot>\n')
    return "\n".join(parts)


def main():
    pkg_root = Path(__file__).resolve().parent.parent
    urdf_dir = pkg_root / "urdf"
    (urdf_dir / "smart_venlo_greenhouse.urdf").write_text(
        build_urdf("package://smart_venlo_greenhouse_description/meshes", include_gazebo=True),
        encoding="utf-8",
    )
    (urdf_dir / "smart_venlo_greenhouse_relative.urdf").write_text(
        build_urdf("../meshes", include_gazebo=False),
        encoding="utf-8",
    )
    print("Compiled smart_venlo_greenhouse.urdf and smart_venlo_greenhouse_relative.urdf")


if __name__ == "__main__":
    main()
