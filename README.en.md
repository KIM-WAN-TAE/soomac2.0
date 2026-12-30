[한국어](README.md) · **English**　/　[Project overview](https://github.com/KIM-WAN-TAE/soomac2.0/blob/master/README.en.md)

# ZEUS · Grasp poses for blocks and tools

## When to use it

After detecting an object, the robot still needs a wrist orientation. A block calls for alignment with its top face. A tool calls for a grasp on the handle, away from the working end.

> **Example** · Rotate a screwdriver by 180 degrees and its long axis looks the same. Comparing the two ends resolves which way the handle points.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Block pose](src/vision_node/vision_node/block_detect_node.py#L79-L100) | Fit a plane to depth points. Reject the estimate if fewer than 50 points support that plane. |
| [Handle direction](src/vision_node/vision_node/tool_detect.py#L143-L193) | For standard tools, compare end widths first. When widths are close, include thickness and pointedness. |
| [Output](src/vision_node/setup.py) | The block node publishes a 3D pose. The tool node publishes a camera-frame midpoint and roll angle. |

**My contribution** · I implemented both estimators. The tool pose was correct in 18 of 20 trials. That measurement ends before physical pickup.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

Picking up a block from above requires its surface normal. A tool’s long axis leaves two possible orientations, so the detector **compares the width and shape of both ends** to identify the handle.

[![ZEUS · RGB-D · Estimating block orientation and tool handles](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Select the object** · Block requests arrive on `/zeus/string/block_order` and tool requests on `/info/string/obj_name`. The selected node isolates the object and samples aligned depth.
2. **Block path** · Reconstruct 3D points and remove outliers. RANSAC fits the top plane. Its normal and in-plane principal axes define the grasp frame. Reject fits with fewer than 50 inliers.
3. **Tool path** · Compare both ends of an oriented box to resolve the handle direction. Use median depth and camera calibration to reconstruct the 3D midpoint and compute wrist roll.
4. **Send the result** · Publish the block frame on `/zeus/array/block_pose`, or the tool midpoint in meters and roll in degrees on `/info/array/target_obj_array`. The downstream controller plans the motion.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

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
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class C,D,E,F,G,H,I,J operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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

### Resolving the 180-degree ambiguity

The long axis alone has two possible directions. For ordinary tools, a clear width difference favors the wider end. Close widths trigger a comparison of thickness and taper. The caliper-specific mode selects the narrower end instead.

[![ZEUS · Identifying the handle by comparing the two ends](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View detailed flow · Mermaid</summary>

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
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,G source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C,D,F operation
    classDef decision fill:#bdd3ea,stroke:#3c7bbe,color:#162d46,stroke-width:2px
    class E decision
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Block geometry](src/vision_node/vision_node/block_detect.py) | Masked depth and camera intrinsics | Estimate a surface frame. Resolve the sign of the principal axis relative to the camera. |
| [Block node](src/vision_node/vision_node/block_detect_node.py) | `/zeus/string/block_order` and RGB-D | Publish matrix and pose on `/zeus/array/block_pose` and `/zeus/xyzrpy/block_pose`. |
| [Tool node](src/vision_node/vision_node/tool_detect.py) | `/info/string/obj_name` and RGB-D | Send XYZ in meters and roll in degrees to `/info/array/target_obj_array`. |

[`block_detect_node.py`](src/vision_node/vision_node/block_detect_node.py) · [`tool_detect.py`](src/vision_node/vision_node/tool_detect.py) · [`setup.py`](src/vision_node/setup.py)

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
