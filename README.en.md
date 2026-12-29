[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Grasp poses for blocks and tools

## Code overview

These ROS 2 nodes convert RealSense color and depth frames into a block pose or a tool midpoint and roll angle. Tool pose estimation succeeded in 18 of 20 trials.

**Contribution** · I required at least 50 plane inliers for blocks and used end width, radius and pointedness to identify tool handles. The two ROS nodes expose different pose formats.

[`block_detect_node.py`](src/vision_node/vision_node/block_detect_node.py) · [`tool_detect.py`](src/vision_node/vision_node/tool_detect.py) · [`setup.py`](src/vision_node/setup.py)

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

**Why do blocks and tools need different grasp estimates?** Read the two columns independently. A block has a flat top that defines a 3D frame. A tool has two ends, so the detector compares their shapes to identify the handle and estimate the roll angle.

[![Block frames and tool orientation from RGB-D](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Block request · /zeus/string/block_order"])
    B(["Tool request · /info/string/obj_name"])
    C["block_detect_node.py · Extract the block from aligned RGB-D"]
    D["tool_detect.py · Extract the tool from aligned RGB-D"]
    E["Top surface points · Reconstruct 3D points and remove outliers"]
    F["Oriented box · Find the long axis of the tool mask"]
    G["Plane fit and principal axes · Fit with RANSAC and align to camera X"]
    H["choose_handle_tip · Compare the two ends of the tool"]
    I["Block frame · Origin and three perpendicular axes"]
    J["Tool center and angle · Use median depth and handle direction"]
    K(["/zeus/array/block_pose · Pose also on /zeus/xyzrpy/block_pose"])
    L(["/info/array/target_obj_array · x, y, z (m) · roll (°)"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class C,D,E,F,G,H,I,J operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class K,L result
    A -->|"block order"| C
    B -->|"tool name"| D
    C -->|"depth + intrinsics"| E
    D -->|"mask"| F
    E -->|"3D points"| G
    F -->|"end bands"| H
    G -->|"normal + major axis"| I
    H -->|"handle → tip"| J
    I -->|"matrix and pose"| K
    J -->|"position and roll"| L
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Block geometry](src/vision_node/vision_node/block_detect.py) | Masked depth and camera intrinsics | Estimate a surface frame. Resolve the sign of the principal axis relative to the camera. |
| [Block node](src/vision_node/vision_node/block_detect_node.py) | `/zeus/string/block_order` and RGB-D | Publish matrix and pose on `/zeus/array/block_pose` and `/zeus/xyzrpy/block_pose`. |
| [Tool node](src/vision_node/vision_node/tool_detect.py) | `/info/string/obj_name` and RGB-D | Send XYZ in meters and roll in degrees to `/info/array/target_obj_array`. |

### Tool orientation

**Which end is the handle?** A rotated rectangle shows the long axis but leaves two possible directions. The detector first compares widths at opposite ends. A close match brings thickness and taper into the decision. Depth then locates the midpoint in 3D.

[![Disambiguating the tool axis](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Tool mask · Fit a rotated rectangle to the outline"])
    B["Project along the long axis · Sample a narrow region at each end"]
    C["First end · Width, radius and taper"]
    D["Opposite end · Width, radius and taper"]
    E{"choose_handle_tip · Compare widths, then resolve close scores"}
    F["Handle-to-tip direction · Smooth the roll angle"]
    G(["Aligned depth · Median depth and camera calibration"])
    H(["/info/array/target_obj_array · 3D midpoint (m) · roll (°)"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,G source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class B,C,D,F operation
    classDef decision fill:#fff5dc,stroke:#b7761a,color:#7a4505,stroke-width:2px
    class E decision
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class H result
    A -->|"mask points"| B
    B -->|"end A"| C
    B -->|"end B"| D
    C -->|"shape A"| E
    D -->|"shape B"| E
    E -->|"handle · tip"| F
    F -->|"midpoint · roll"| H
    G -->|"recover 3D location"| H
```

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch project/zeus-vision --single-branch https://github.com/KIM-WAN-TAE/soomac2.0.git
cd soomac2.0
```

</details>

**Python 3.12** · From the repository root

```bash
python3 - <<'PY'
from pathlib import Path
import ast
for path in ('block_detect_node.py', 'tool_detect.py'):
    tree = ast.parse((Path('src/vision_node/vision_node') / path).read_text())
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, 'attr', '') in ('create_subscription', 'create_publisher'):
            print(path, call.func.attr, ast.unparse(call.args[1]))
PY
```

Inspect the topic declarations without a camera. Look for `/zeus/array/block_pose` and `/info/array/target_obj_array`.

### Run the system

Install the ROS 2 package dependencies first. Install RealSense bindings, Open3D and Ultralytics, then set each `WEIGHTS` path. For tools use `ros2 run vision_node vision_node` separately.

```bash
colcon build --base-paths src --packages-up-to vision_node
source install/setup.bash
ros2 run vision_node block_detect_node
```

## Reference image

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-axes.png" width="680" alt="ZEUS · Grasp poses for blocks and tools">

## What to inspect

Inspect get_plane_axes for the minimum point count and choose_handle_tip for the end-band comparison. Check the camera extrinsics and axis directions on a known target before sending any pose to the arm.
