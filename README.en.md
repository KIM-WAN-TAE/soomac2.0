[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Grasp poses for blocks and tools

I developed the perception logic for defining a grasp frame. Blocks use the top plane and its major axis. Tools use the shape difference between their ends. Tool pose estimation succeeded in 18 of 20 trials.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-axes.png" width="680" alt="ZEUS · Grasp poses for blocks and tools">

## System architecture

Block and tool detection are separate ROS 2 paths. Their outputs use different representations. Verify frame conventions and topic mappings before connecting a controller.

[![Two grasp frames from RGB-D](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["Aligned RGB and depth"] --> B["Instance mask"]
B --> C["Block top-face points"]
C --> D["Outlier rejection and plane fit"]
D --> E["PCA axes and camera reference"]
E --> F["Block pose matrix"]
B --> G["Tool mask and oriented box"]
G --> H["Compare end bands"]
H --> I["Handle direction and depth"]
I --> J["Tool position and roll"]
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Block geometry](src/vision_node/vision_node/block_detect.py) | Masked depth and camera intrinsics | Estimate a surface frame. Resolve the sign of the principal axis relative to the camera. |
| [Block node](src/vision_node/vision_node/block_detect_node.py) | `/zeus/string/block_order` and RGB-D | Publish matrix and pose on `/zeus/array/block_pose` and `/zeus/xyzrpy/block_pose`. |
| [Tool node](src/vision_node/vision_node/tool_detect.py) | `/info/string/obj_name` and RGB-D | Send XYZ in meters and roll in degrees to `/info/array/target_obj_array`. |

### Tool orientation

[![Finding the handle of a tool](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["Convex hull of tool mask"] --> B["Oriented box and major axis"]
B --> C["Sample bands near both ends"]
C --> D["Compare width, thickness and taper"]
D --> E["Choose handle and tip"]
E --> F["Combine direction with depth"]
```

</details>

## What to inspect

Inspect get_plane_axes for the minimum point count and choose_handle_tip for the end-band comparison. Check the camera extrinsics and axis directions on a known target before sending any pose to the arm.
