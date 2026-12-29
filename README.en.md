[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Grasp poses for blocks and tools

I developed the perception logic for defining a grasp frame. Blocks use the top plane and its major axis. Tools use the shape difference between their ends. Tool pose estimation succeeded in 18 of 20 trials.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-axes.png" width="680" alt="ZEUS · Grasp poses for blocks and tools">

## System architecture

The block path recovers a surface frame. The tool path estimates a 3D center and roll. The two ROS 2 nodes subscribe to different request topics.

[![Block frames and tool orientation from RGB-D](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Block request · /zeus/string/block_order"])
    B(["Tool request · /info/string/obj_name"])
    C["block_detect_node.py · Aligned RGB-D · block mask"]
    D["tool_detect.py · Aligned RGB-D · tool mask"]
    E["Surface points · Deproject · remove outliers"]
    F["Oriented box · Convex hull · major axis"]
    G["Plane + PCA · RANSAC · camera X reference"]
    H["choose_handle_tip · Compare both end bands"]
    I["Block frame · Origin · orthogonal axes"]
    J["Tool center · Median depth · roll"]
    K(["/zeus/array/block_pose · /zeus/xyzrpy/block_pose"])
    L(["/info/array/target_obj_array · x, y, z (m) · roll (°)"])
    A -->|"block order"| C
    B -->|"tool name"| D
    C -->|"depth + intrinsics"| E
    D -->|"mask"| F
    E -->|"3D points"| G
    F -->|"end bands"| H
    G -->|"normal + major axis"| I
    H -->|"handle → tip"| J
    I -->|"matrix · XYZRPY"| K
    J -->|"Float32MultiArray"| L
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Block geometry](src/vision_node/vision_node/block_detect.py) | Masked depth and camera intrinsics | Estimate a surface frame. Resolve the sign of the principal axis relative to the camera. |
| [Block node](src/vision_node/vision_node/block_detect_node.py) | `/zeus/string/block_order` and RGB-D | Publish matrix and pose on `/zeus/array/block_pose` and `/zeus/xyzrpy/block_pose`. |
| [Tool node](src/vision_node/vision_node/tool_detect.py) | `/info/string/obj_name` and RGB-D | Send XYZ in meters and roll in degrees to `/info/array/target_obj_array`. |

### Tool orientation

A box provides an unsigned axis. The two end regions identify the handle and tip. Depth supplies the 3D center independently of the direction score.

[![Disambiguating the tool axis](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Tool instance mask · Convex hull · oriented rectangle"])
    B["Major-axis projection · Form bands at opposite ends"]
    C["Head band · Width · radius · taper"]
    D["Tail band · Width · radius · taper"]
    E{"choose_handle_tip · Width first · combine scores for close widths"}
    F["Directed axis · Handle → tip · smooth roll"]
    G(["Aligned depth · Median depth · intrinsics"])
    H(["/info/array/target_obj_array · 3D midpoint (m) · roll (°)"])
    A -->|"mask points"| B
    B -->|"end A"| C
    B -->|"end B"| D
    C -->|"shape A"| E
    D -->|"shape B"| E
    E -->|"handle · tip"| F
    F -->|"midpoint · roll"| H
    G -->|"deprojection"| H
```

</details>

## What to inspect

Inspect get_plane_axes for the minimum point count and choose_handle_tip for the end-band comparison. Check the camera extrinsics and axis directions on a known target before sending any pose to the arm.
