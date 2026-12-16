# nav2_dynamic_footprint

A C++17 ROS 2 component and standalone node that publish a dynamic Nav2 footprint
from URDF collision geometry and TF supplied by `robot_state_publisher`.

<p align="center">
  <img src="docs/demo.gif" width="640" alt="Dynamic footprint following arm motion on a dual-arm robot in RViz">
</p>

## Distribution support

| Distribution | Status |
|--------------|--------|
| Humble | [![Humble](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-status-humble.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-ci.yaml) |
| Jazzy | [![Jazzy](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-status-jazzy.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-ci.yaml) |
| Lyrical | [![Lyrical](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-status-lyrical.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-ci.yaml) |
| Rolling | [![Rolling](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-status-rolling.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_dynamic_footprint/actions/workflows/ros2-ci.yaml) |

## Installation

```bash
export ROS_DISTRO=${ROS_DISTRO:-jazzy}
source /opt/ros/${ROS_DISTRO}/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro "${ROS_DISTRO}"
colcon build --packages-select nav2_dynamic_footprint --symlink-install
source install/setup.bash
```

## Usage

With `robot_state_publisher` running, the node subscribes to its `robot_description`
topic and TF:

```bash
ros2 launch nav2_dynamic_footprint dynamic_footprint.launch.py
```

Node parameters come from [config/footprint.yaml](config/footprint.yaml). To change
them, copy the file and pass it at launch:

```bash
ros2 launch nav2_dynamic_footprint dynamic_footprint.launch.py \
  params_file:=/absolute/path/to/footprint.yaml
```

**Upgrading:** `max_transform_age` is now `transform_tolerance`. The launch arguments
for individual node parameters and `urdf` were removed; use `params_file` instead.
ROS 2 silently ignores the old names, so an old `footprint_padding:=0.05` adds no padding.

Set `robot_description_topic` for a publisher in another namespace. Topic updates
reload the geometry. A nonempty `robot_description` parameter (URDF XML) takes
precedence over the topic.

Component: `nav2_dynamic_footprint::DynamicFootprint` (`rclcpp::NodeOptions`).
Standalone: `dynamic_footprint_node`. Output: `geometry_msgs/msg/Polygon` in
`base_frame`; match Nav2's `robot_base_frame`.

Parameter | Default
----------|--------
robot_description | Empty (subscribe to topic)
robot_description_topic | robot_description
base_frame | base_link
footprint_topic | dynamic_footprint
use_stamped_polygon | false
primitive_segments | 16
enable_concave | false
publish_rate | 10.0 Hz (1–1000)
transform_tolerance | 0.5 s
footprint_padding | 0.0 m

You can change `enable_concave`, `publish_rate`, `transform_tolerance`, and
`footprint_padding` at runtime. Frame, topic, message type, and description-source
parameters are read-only.

```bash
ros2 param set /dynamic_footprint publish_rate 20.0
ros2 param set /dynamic_footprint transform_tolerance 0.3
ros2 param set /dynamic_footprint footprint_padding 0.05
```
The public `convex_hull(std::vector<Point>)` API returns a counterclockwise hull
and rejects non-finite or degenerate input.

The footprint is convex by default. Set `enable_concave: true` to preserve
gaps between arms. The node merges the padded convex hulls of individual URDF
collision elements, fills holes, and falls back to one convex hull if the result
is disconnected or invalid.
**Nav2 footprint clearing can erase obstacles in concave gaps.**

<p align="center">
  <img src="docs/convex.png" width="48%" alt="Convex footprint spanning both arm tips">
  <img src="docs/concave.png" width="48%" alt="Concave footprint following each arm and leaving the gap open">
  <br>
  <strong>Convex</strong> (left, default) and <strong>concave</strong> (right) over URDF collision geometry in RViz TopDownOrtho.
</p>

***Performance notice** Footprint padding added negligible overhead in our benchmarks.
Concave mode requires additional polygon union operations and may noticeably
increase CPU usage depending on robot geometry and configuration.*

`primitive_segments` (3–1024, startup only) controls the sides of the circumscribed
polygons for spheres and prisms for cylinders. More sides give a tighter fit at
higher computational cost. Meshes cache 3D hull vertices when loaded.

A missing or invalid robot description, missing TF, or TF more than
`transform_tolerance` behind or ahead of the node clock withholds the entire
update. Nav2 retains its previous footprint. Logs report startup waiting, persistent failures, publishing interruptions, and recovery.

`footprint_padding` offsets each hull edge outward in metres, with conservative
mitered corners. It must be finite and nonnegative; zero preserves the original hull.
Set both Nav2
costmaps' `footprint_padding: 0.0` when this node supplies the margin; otherwise
Nav2 adds its own padding on top.

## Nav2 integration

By default the output is `Polygon`. Set `use_stamped_polygon: true` in the
params file to publish `PolygonStamped` on the same topic.
Its header contains `base_frame` and the common TF time used for the geometry
(current ROS time for entirely static geometry). On Lyrical/Rolling, also set
`subscribe_to_stamped_footprint: true` in both Nav2 costmaps. Keep the default
unstamped mode for Humble/Jazzy.

One publisher serves both costmaps on `/dynamic_footprint`. Add these remappings
to the Nav2 `controller_server` and `planner_server` launch definitions
(`Node` or `ComposableNode`):

```python
remappings=[
    ('/local_costmap/footprint', '/dynamic_footprint'),
    ('/global_costmap/footprint', '/dynamic_footprint'),
]
```

Set both costmaps' `robot_base_frame` to this node's `base_frame` (default
`base_link`). Their `global_frame` can differ (`odom` locally, `map` globally);
Nav2 transforms the shared footprint using TF. Adjust the remapping paths if
Nav2 runs under a namespace. The default topic is relative: with `namespace:=robot`
it is `/robot/dynamic_footprint`.

### Launch modes

One launch file supports all four modes:

Mode | use_lifecycle | use_composition
-----|---------------|----------------
Plain standalone (default) | false | false
Plain component | false | true
Lifecycle standalone | true | false
Lifecycle component | true | true

For a managed component:

```bash
ros2 launch nav2_dynamic_footprint dynamic_footprint.launch.py \
  use_lifecycle:=true use_composition:=true
```

Composition starts a dedicated container by default. Add
`container_name:=/nav2_container` to load into an existing container instead.
Use `namespace:=robot` to namespace the footprint node. In simulation, add
`use_sim_time:=true` so TF and the footprint publisher use the same `/clock`.

For lifecycle modes, add `dynamic_footprint` to your Nav2 lifecycle manager's
`node_names`, before the costmap hosts. The managed node supports Nav2 bonds and publishes only while
active; cleanup releases its resources. `use_lifecycle` is a launch argument,
not a node parameter. For composition, select
`nav2_dynamic_footprint::DynamicFootprintLifecycle`; its standalone executable is
`dynamic_footprint_lifecycle_node`. Both modes use the same implementation.
