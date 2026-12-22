# Smart Venlo Glass Greenhouse URDF (`smart_venlo_greenhouse_description`)

High-fidelity ROS 2 / Gazebo / RViz2 URDF & Xacro description package for a **12.0 m × 8.0 m × 4.35 m** clear-span Dutch **Venlo Smart Glass Greenhouse**, built with procedural multi-material COLLADA (`.dae`) visual meshes, procedural PNG textures, watertight binary `.stl` collision geometry, physically validated inertia tensors, and 16 actuated/mimic mechanical joints.

## Key Features

- **Structural & Architectural Fidelity**:
  - Concrete foundation slab, central trolley walkway, twin drainage grates, and perimeter stem-wall curb.
  - 8.0 m clear-span hot-dip galvanized steel Warren lattice trusses (column-free interior for ground AGVs and overhead gantry robots), U-channel aluminum gutters, rainwater downspouts, glazing mullions, and end-bay wind bracing.
  - Translucent tempered glass cladding on side walls, gables, and 4 Venlo roof ridges with precision cutouts for hinged roof vents, double sliding entrance doors, front evaporative cooling wet-pads, and rear exhaust fan shrouds.
- **Agricultural Equipment & Crops**:
  - 4 raised ebb-and-flow rolling benches with under-bench hot-water heating pipe loops and drip irrigation headers.
  - Front hydroponic lettuce rafts (90 multi-leaf 3D rosettes) + rear high-wire trellised cherry tomato canopies (32 plants with stems, foliage tiers, and red fruit clusters).
  - Suspended full-spectrum horticultural LED grow-light arrays, rear fertigation skid (Nutrient Tanks A/B, booster pump, solenoid manifold, PLC HMI cabinet), aspirated environmental sensor node, and external roof meteorological station.
- **14 Actuated Joints + 2 Mimic Joints** (`ros2_control` + Gazebo Harmonic ready):
  - **4 Motorized Roof Vents** (`revolute`, `[0, 0.65] rad`): `roof_vent_left_outer_joint`, `roof_vent_left_inner_joint`, `roof_vent_right_inner_joint`, `roof_vent_right_outer_joint`.
  - **2 Telescoping 3-Tier Thermal/Shading Screens** (`prismatic`, `[0, 2.52] m` + `0.5x` mimic mid tiers): `shading_screen_left_joint`, `shading_screen_right_joint`.
  - **3-DOF Overhead Irrigation & Inspection Gantry**: `irrigation_gantry_x_joint` (`[-5.10, +5.10] m`), `inspection_carriage_y_joint` (`[-3.30, +3.30] m`), `inspection_camera_pan_joint` (`[-3.1416, +3.1416] rad`) with downward RGB-D camera sensor & REP-103 optical frame.
  - **2 Industrial Rear Exhaust Fans** (`continuous`): `exhaust_fan_left_joint`, `exhaust_fan_right_joint`.
  - **2 Front Double Sliding Glass Doors** (`prismatic`, `[0, 0.92] m`): `front_door_left_joint`, `front_door_right_joint`.
  - **1 Roof Anemometer** (`continuous`): `anemometer_joint`.

## Quick Start (ROS 2 Humble / Jazzy)

```bash
# 1. Build inside your ROS 2 workspace
colcon build --packages-select smart_venlo_greenhouse_description
source install/setup.bash

# 2. Preview in RViz2 with interactive joint sliders
ros2 launch smart_venlo_greenhouse_description display.launch.py

# 3. Simulate in Gazebo Harmonic with ros2_control controllers
ros2 launch smart_venlo_greenhouse_description gazebo.launch.py
```

## Standalone Usage (PyBullet / Isaac Sim / Non-ROS)

Load `urdf/smart_venlo_greenhouse_relative.urdf` directly — it uses relative `../meshes/` paths with no `package://` dependency.

## Regenerating & Validating Assets

```bash
python3 scripts/generate_meshes.py
python3 scripts/compile_urdf.py
python3 scripts/validate_urdf.py
```
