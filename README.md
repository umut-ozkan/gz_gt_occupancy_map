# gz_gt_occupancy_map

Gazebo Sim system plugin that generates a 2D ground-truth occupancy grid from
collision geometry and publishes it over Gazebo Transport. A companion ROS 2
node (`gz_occupancy_grid_bridge`) is included to bridge the GZ map into
`nav_msgs/OccupancyGrid`.

## What it does

- Builds an axis-aligned 2D occupancy grid inside a user-defined XY bounding box.
- Marks cells as occupied when they intersect collision AABBs.
- Filters collisions by Z range and (optionally) by static-only and plane geometry.
- Publishes a `gz::msgs::OccupancyGrid` on the configured topic.

## Build

This is a standard ROS 2 `ament_cmake` package.

```bash
colcon build --packages-select gz_gt_occupancy_map
source install/setup.bash
```

Make sure Gazebo Sim can find the system plugin library:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:$(ros2 pkg prefix gz_gt_occupancy_map)/lib
```

## Add to an SDF world/model

Add the plugin to your world (or model) SDF. The `filename` must match the
installed shared library name, and the `name` must match the registered alias.

```xml
<plugin name="gz_gt_occupancy_map::sim::systems::OccupancyMap"
        filename="libgz_gt_occupancy_map_system.so">
  <topic>/map_gz</topic>
  <frame_id>map</frame_id>
  <resolution>0.05</resolution>
  <update_rate>1.0</update_rate>

  <!-- Map bounds in world coordinates (meters). Required. -->
  <min_x>-10.0</min_x>
  <max_x>10.0</max_x>
  <min_y>-10.0</min_y>
  <max_y>10.0</max_y>

  <!-- Optional filters -->
  <min_z>0.05</min_z>
  <max_z>2.5</max_z>
  <include_static_only>true</include_static_only>
  <include_planes>false</include_planes>

  <!-- Occupancy values -->
  <default_value>0</default_value>
  <occupied_value>100</occupied_value>

  <!-- Debug -->
  <debug_stats>false</debug_stats>
  <debug_stats_period>1.0</debug_stats_period>
</plugin>
```

Notes:
- The plugin will only publish if `max_x > min_x` and `max_y > min_y`.
- The map origin is set to `(min_x, min_y, 0)` with identity orientation.
- If `update_rate <= 0`, the map is published once; otherwise it is periodic.

## Parameters

All parameters are optional and have defaults:

- `topic` (string, default `/map_gz`): GZ transport topic.
- `frame_id` (string, default `map`): Frame id placed in the GZ header.
- `resolution` (double, default `0.05`): Cell size in meters.
- `min_x`, `max_x` (double, default `-10`, `10`): X bounds in meters.
- `min_y`, `max_y` (double, default `-10`, `10`): Y bounds in meters.
- `min_z`, `max_z` (double, default `0.05`, `2.5`): Z filtering bounds.
- `update_rate` (double, default `1.0`): Hz. Use `<= 0` for one-shot.
- `include_static_only` (bool, default `true`): If true, only static models are used.
- `include_planes` (bool, default `false`): If true, include plane geometry.
- `default_value` (int, default `0`): Cell value for empty/unknown (clamped to [-1, 100]).
- `occupied_value` (int, default `100`): Cell value for occupied (clamped to [-1, 100]).
- `debug_stats` (bool, default `false`): Periodic stats to stderr.
- `debug_stats_period` (double, default `1.0`): Stats period in seconds.

## ROS 2 bridge (optional)

The `gz_occupancy_grid_bridge` node subscribes to the GZ occupancy grid and
publishes a ROS 2 `nav_msgs/OccupancyGrid` with transient local QoS.

```bash
ros2 run gz_gt_occupancy_map gz_occupancy_grid_bridge \
  --ros-args \
  -p input_topic:=/map_gz \
  -p output_topic:=/map \
  -p frame_id:=map
```

Bridge parameters:
- `input_topic` (string, default `/map_gz`)
- `output_topic` (string, default `/map`)
- `frame_id` (string, default `map`), used when the GZ header lacks a frame id.

## Debugging tips

- Use `gz topic -e -t /map_gz` to inspect the raw GZ message.
- Enable `debug_stats` to print counts and bounds at a fixed rate.
- If the map is empty, confirm your bounds, resolution, and Z filter.
