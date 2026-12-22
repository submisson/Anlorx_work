# autoware_map_loader package

This package provides the features of loading various maps.

## pointcloud_map_loader

### Feature

`pointcloud_map_loader` provides pointcloud maps to the other Autoware nodes in various configurations.
Currently, it supports the following two types:

- Publish raw pointcloud map
- Publish downsampled pointcloud map
- Send partial pointcloud map loading via ROS 2 service
- Send differential pointcloud map loading via ROS 2 service

NOTE: **We strongly recommend to use divided maps when using large pointcloud map to enable the latter two features (partial and differential load). Please go through the prerequisites section for more details, and follow the instruction for dividing the map and preparing the metadata.**

### Prerequisites

#### Prerequisites on pointcloud map file(s)

You may provide either a single .pcd file or multiple .pcd files. If you are using multiple PCD data, it MUST obey the following rules:

1. **The pointcloud map should be projected on the same coordinate defined in `map_projection_loader`**, in order to be consistent with the lanelet2 map and other packages that converts between local and geodetic coordinates. For more information, please refer to [the readme of `map_projection_loader`](https://github.com/autowarefoundation/autoware_core/tree/main/map/autoware_map_projection_loader/README.md).
2. **It must be divided by straight lines parallel to the x-axis and y-axis**. The system does not support division by diagonal lines or curved lines.
3. **The division size along each axis should be equal.**
4. **The division size should be about 20m x 20m.** Particularly, care should be taken as using too large division size (for example, more than 100m) may have adverse effects on dynamic map loading features in [ndt_scan_matcher](https://github.com/autowarefoundation/autoware_core/tree/main/localization/autoware_ndt_scan_matcher) and [autoware_compare_map_segmentation](https://github.com/autowarefoundation/autoware_universe/tree/main/perception/autoware_compare_map_segmentation).
5. **All the split maps should not overlap with each other.**
6. **Metadata file should also be provided.** The metadata structure description is provided below.

#### Metadata structure

The metadata should look like this:

```yaml
x_resolution: 20.0
y_resolution: 20.0
A.pcd: [1200, 2500] # -> 1200 < x < 1220, 2500 < y < 2520
B.pcd: [1220, 2500] # -> 1220 < x < 1240, 2500 < y < 2520
C.pcd: [1200, 2520] # -> 1200 < x < 1220, 2520 < y < 2540
D.pcd: [1240, 2520] # -> 1240 < x < 1260, 2520 < y < 2540
```

where,

- `x_resolution` and `y_resolution`
- `A.pcd`, `B.pcd`, etc, are the names of PCD files.
- List such as `[1200, 2500]` are the values indicate that for this PCD file, x coordinates are between 1200 and 1220 (`x_resolution` + `x_coordinate`) and y coordinates are between 2500 and 2520 (`y_resolution` + `y_coordinate`).

You may use [pointcloud_divider](https://github.com/autowarefoundation/autoware_tools/tree/main/map/autoware_pointcloud_divider) for dividing pointcloud map as well as generating the compatible metadata.yaml.

#### Directory structure of these files

If you only have one pointcloud map, Autoware will assume the following directory structure by default.

```bash
sample-map-rosbag
├── lanelet2_map.osm
├── pointcloud_map.pcd
```

If you have multiple rosbags, an example directory structure would be as follows. Note that you need to have a metadata when you have multiple pointcloud map files.

```bash
sample-map-rosbag
├── lanelet2_map.osm
├── pointcloud_map.pcd
│ ├── A.pcd
│ ├── B.pcd
│ ├── C.pcd
│ └── ...
├── map_projector_info.yaml
└── pointcloud_map_metadata.yaml
```

### Specific features

#### Publish raw pointcloud map (ROS 2 topic)

The node publishes the raw pointcloud map loaded from the `.pcd` file(s).

#### Publish downsampled pointcloud map (ROS 2 topic)

The node publishes the downsampled pointcloud map loaded from the `.pcd` file(s). You can specify the downsample resolution by changing the `leaf_size` parameter.

#### Publish metadata of pointcloud map (ROS 2 topic)

The node publishes the pointcloud metadata attached with an ID. Metadata is loaded from the `.yaml` file. Please see [the description of `PointCloudMapMetaData.msg`](https://github.com/autowarefoundation/autoware_msgs/tree/main/autoware_map_msgs#pointcloudmapmetadatamsg) for details.

#### Send partial pointcloud map (ROS 2 service)

Here, we assume that the pointcloud maps are divided into grids.

Given a query from a client node, the node sends a set of pointcloud maps that overlaps with the queried area.
Please see [the description of `GetPartialPointCloudMap.srv`](https://github.com/autowarefoundation/autoware_msgs/tree/main/autoware_map_msgs#getpartialpointcloudmapsrv) for details.

#### Send differential pointcloud map (ROS 2 service)

Here, we assume that the pointcloud maps are divided into grids.

Given a query and set of map IDs, the node sends a set of pointcloud maps that overlap with the queried area and are not included in the set of map IDs.
Please see [the description of `GetDifferentialPointCloudMap.srv`](https://github.com/autowarefoundation/autoware_msgs/tree/main/autoware_map_msgs#getdifferentialpointcloudmapsrv) for details.

#### Send selected pointcloud map (ROS 2 service)

Here, we assume that the pointcloud maps are divided into grids.

Given IDs query from a client node, the node sends a set of pointcloud maps (each of which attached with unique ID) specified by query.
Please see [the description of `GetSelectedPointCloudMap.srv`](https://github.com/autowarefoundation/autoware_msgs/tree/main/autoware_map_msgs#getselectedpointcloudmapsrv) for details.

### Parameters

{{ json_to_markdown("map/autoware_map_loader/schema/pointcloud_map_loader.schema.json") }}

### Interfaces

- `output/pointcloud_map` (sensor_msgs/msg/PointCloud2) : Raw pointcloud map. Published only when `enable_whole_load` is true.
- `output/pointcloud_map_metadata` (autoware_map_msgs/msg/PointCloudMapMetaData) : Metadata of pointcloud map. Always published once, latched (`transient_local`), as soon as the PCD metadata is loaded. Because it does not depend on `enable_whole_load`, it is the delivery-independent signal that the map is loaded and servable, and it is what a deployment using only the differential/partial services can monitor for map-module health.
- `output/debug/downsampled_pointcloud_map` (sensor_msgs/msg/PointCloud2) : Downsampled pointcloud map
- `service/get_partial_pcd_map` (autoware_map_msgs/srv/GetPartialPointCloudMap) : Partial pointcloud map
- `service/get_differential_pcd_map` (autoware_map_msgs/srv/GetDifferentialPointCloudMap) : Differential pointcloud map
- `service/get_selected_pcd_map` (autoware_map_msgs/srv/GetSelectedPointCloudMap) : Selected pointcloud map
- pointcloud map file(s) (.pcd)
- metadata of pointcloud map(s) (.yaml)

---

## lanelet2_map_loader

### Feature

`lanelet2_map_loader` loads one or more Lanelet2 `.osm` files and publishes the merged map as an `autoware_map_msgs/LaneletMapBin` message.
The node projects lat/lon coordinates into the frame defined in `/map/map_projector_info` from `map_projection_loader`.
Please see [autoware_map_msgs/msg/MapProjectorInfo.msg](https://github.com/autowarefoundation/autoware_msgs/blob/main/autoware_map_msgs/msg/MapProjectorInfo.msg) for supported projector types.

`lanelet2_map_path` can point to either a single `.osm` file or a directory.
When a directory is given, all `.osm` files inside are loaded and merged into a single map before publishing.

If no `.osm` file is found at `lanelet2_map_path`, the node throws and exits.
Invalid configuration is treated as fail-fast so that operators notice and
fix it (consistent with the missing-metadata and unsupported-version cases).

#### Cell metadata

The node always builds a per-cell bounding-box dictionary at startup so that
downstream loaders (such as selected map loading, and future differential
map loading) can share the same information.

The bounding boxes are determined in one of two ways:

1. **From a metadata YAML file** — when `lanelet2_map_metadata_path` points to an
   existing file. The expected format is:

   ```yaml
   x_resolution: 100.0
   y_resolution: 100.0
   1.osm: [58700.0, 42500.0] # [min_x, min_y] of this cell
   2.osm: [58800.0, 42500.0]
   ```

   Relative filenames are resolved against the directory that contains the
   YAML file. The bounding box of each cell is
   `[min_x, min_y, min_x + x_resolution, min_y + y_resolution]`.

2. **Computed from the loaded map (single-file only)** — when
   `lanelet2_map_metadata_path` is empty or the file does not exist **and only a
   single `.osm` file is loaded**, the axis-aligned bounding box is derived
   from all points in that map. This is an exception so that users do not
   have to provide a metadata file for single-file maps.

   When multiple `.osm` files are loaded and the metadata file is missing,
   the node throws and exits. Provide a metadata YAML in that case.

Cell IDs equal the absolute file path of the corresponding `.osm` file.

#### Selected map loading (`enable_selected_map_loading`)

When `enable_selected_map_loading` is `true`, the node additionally:

- Publishes per-cell bounding-box metadata on `output/lanelet2_map_metadata`.
- Exposes the `service/get_selected_lanelet2_map` service
  (`autoware_map_msgs/srv/GetSelectedLanelet2Map`), which returns the binary
  map for the requested set of cell IDs.

### How to run

`ros2 run autoware_map_loader lanelet2_map_loader --ros-args -p lanelet2_map_path:=path/to/map.osm`

### Subscribed Topics

- ~input/map_projector_info (autoware_map_msgs/MapProjectorInfo) : Projection type for Autoware

### Published Topics

- `/map/vector_map` (autoware_map_msgs/LaneletMapBin) : Merged binary Lanelet2 map
- `output/lanelet2_map_metadata` (autoware_map_msgs/LaneletMapMetaData) : Per-cell bounding-box metadata (only available when `enable_selected_map_loading` is `true`)

### Services

- `service/get_selected_lanelet2_map` (autoware_map_msgs/srv/GetSelectedLanelet2Map) : Returns the binary map for a requested set of cell IDs (only available when `enable_selected_map_loading` is `true`)

### Parameters

{{ json_to_markdown("map/autoware_map_loader/schema/lanelet2_map_loader.schema.json") }}

`use_waypoints` decides how to handle a centerline.
This flag enables to use the `overwriteLaneletsCenterlineWithWaypoints` function instead of `overwriteLaneletsCenterline`. Please see [the document of the autoware_lanelet2_extension package](https://github.com/autowarefoundation/autoware_lanelet2_extension/blob/main/autoware_lanelet2_extension/docs/lanelet2_format_extension.md#centerline) in detail.

![overwrite_lanelets_centerline](docs/overwrite_lanelets_centerline.drawio.svg)

## grid_map_loader

`autoware_grid_map_loader` loads a static 2D map at startup. Supply a Nav2 map
YAML file and the PGM or PNG named in its `image` field. Relative image paths
are resolved from the YAML directory. The loader honors the map's resolution,
origin (x, y, yaw in radians), mode, negate flag and thresholds. When displaying
the grid with a PCD or Lanelet2 map, express its origin and yaw in the same
Autoware map coordinate system.

### Build and launch on ROS 2 Humble

Run these commands from the root of an Autoware workspace containing this
package and its dependencies.

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-nav2-map-server
colcon build --symlink-install --packages-up-to autoware_map_loader
source install/setup.bash
ros2 launch autoware_map_loader grid_map_loader.launch.xml \
  grid_map_path:="$(ros2 pkg prefix --share autoware_map_loader)/examples/grid_map.yaml"
```

Set `grid_map_path:=/absolute/path/to/map.yaml` to load your own map. To adjust
the costmap or frame, copy `config/grid_map_loader.param.yaml`, edit the copy
and pass `grid_map_loader_param_path:=/absolute/path/to/params.yaml` at launch.

| Startup parameter | Default | Meaning |
| --- | --- | --- |
| `grid_map_path` | Required launch argument | Map YAML file |
| `frame_id` | `map` | Frame for the YAML origin and both grids |
| `obstacle_threshold` | `65` | Cells with occupancy at or above this integer (1–100) seed the costmap |
| `inflation_radius` | `0.6` | Inflation radius in metres, measured between cell centres. Zero disables inflation |
| `use_wayarea` | `false` | Include road lanelets (`subtype=road`, using the Autoware query helper) in the drivable union |
| `use_parkinglot` | `false` | Include parking lots and width-expanded parking spaces in the drivable union |
| `inflate_lanelet_boundary` | `false` | Inflate non-drivable cells as obstacles before costmap generation; ignored if both area options are false |

### Published maps

| Default launch topic | ROS 2 message | Cell values |
| --- | --- | --- |
| `/map/global_grid_map` | `nav_msgs/msg/OccupancyGrid` | Occupancy from Nav2 MapIO, with unknown cells set to −1 |
| `/map/global_costmap` | `nav_msgs/msg/OccupancyGrid` | Unknown −1, clear 0, inflated 1–99, obstacle 100 |

The costmap uses the nearest obstacle's Euclidean distance and decreases
linearly to 1 at the inflation radius. Known cells outside that radius have
cost 0. Unknown cells retain −1 in the original mode or inside the selected
Lanelet area. Both grids share the same frame and map metadata; in the original
mode their timestamps also match. The launch arguments `grid_map_topic` and `costmap_topic`
override the names shown above.

Both publishers retain the latest sample for the lifetime of the node using
reliable, transient-local QoS with depth 1. The raw grid is sent once; with
Lanelet filtering enabled, the costmap is updated on each vector map message. In RViz2, set **Fixed Frame**
to the configured frame, add two **Map** displays and select **Transient Local**
durability for each. To read the cached metadata from a second terminal, run
the following commands after sourcing the workspace.

```bash
ros2 topic echo /map/global_grid_map nav_msgs/msg/OccupancyGrid --once --field info --qos-durability transient_local
ros2 topic echo /map/global_costmap nav_msgs/msg/OccupancyGrid --once --field info --qos-durability transient_local
```

### Lanelet-constrained global costmap

Enable either `use_wayarea` or `use_parkinglot` to subscribe to
`autoware_map_msgs/msg/LaneletMapBin` (launch argument `input_lanelet_map`,
default `/map/vector_map`). Both use the same extraction utilities as
`autoware_costmap_generator`. With both enabled, the allowed region is the
union of road, parking-lot and parking-space polygons. This is a static map,
not a route-specific or dynamic-obstacle costmap.

```bash
ros2 launch autoware_map_loader grid_map_loader.launch.xml \
  grid_map_path:=/absolute/path/to/grid_map.yaml \
  grid_map_loader_param_path:="$(ros2 pkg prefix --share autoware_map_loader)/examples/grid_map_lanelet.param.yaml" \
  input_lanelet_map:=/map/vector_map
```

The existing Lanelet2 loader must publish the complete map on that topic. The
raw occupancy grid is unchanged. The costmap is withheld until a Lanelet map
is received; reliable transient-local subscription also receives a previously
published map if its publisher is alive and DDS QoS is compatible. No timer is
required. Each incoming map is processed from the original grid, not from the
previous mask. Failed conversion, frame mismatch or no overlapping cell centers
produce an all-occupied costmap (100) rather than an unconstrained one.

The polygons are transformed from map coordinates into grid coordinates by the
inverse YAML origin translation and yaw, using the OccupancyGrid resolution.
The even-odd scanline algorithm tests cell centers and unions all polygons,
clipping the result to the original raster extent. It does not flip rows again
(the Nav2 loader already converts image rows). It ignores height and does not
account for vehicle footprint, lane direction or map topology; validate these
separately before planning. Grid and Lanelet must have the same frame and
projection; this implementation does not look up TF or reproject coordinates.
If the upstream map publisher disappears, DDS retains the last costmap in this
node; no freshness timeout is provided for static maps.

Default fusion (`inflate_lanelet_boundary=false`): outside = 100; inside =
original inflated PGM cost (including −1 and 100). This is equivalent to a
max operation for known occupancy, with explicit preservation of unknown cells
inside. Set `inflate_lanelet_boundary=true` to mark outside cells 100 before
running the existing Euclidean inflation algorithm. Unknown inside remains −1.
The edge of the raster itself is not an extra inflation source. Costmap updates
refresh `header.stamp` but keep `info.map_load_time` from the static raster.

Run the focused costmap, Lanelet mask, integration and late-subscriber tests
from the workspace root.

```bash
colcon test --packages-select autoware_map_loader --ctest-args -R 'grid_map_loader|grid_costmap|lanelet_mask|grid_lanelet_integration' --output-on-failure
colcon test-result --verbose
```
