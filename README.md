**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS · 블록과 공구의 파지 자세 추정

제가 맡은 비전 과제는 서로 다른 물체에 맞춰 그리퍼 기준점을 정하는 일이었습니다. 블록은 윗면의 평면과 장축을, 공구는 양 끝의 폭과 두께 차이를 이용했습니다. 공구 자세 추정은 20회 중 18회 성공했습니다.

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

## 코드에서 확인할 지점

깊이가 비거나 평면을 지지하는 점이 부족하면 자세를 신뢰하기 어렵습니다. 블록 노드의 get_plane_axes에서 최소 점 개수를, 공구 노드의 choose_handle_tip에서 양 끝을 비교하는 기준을 확인할 수 있습니다. 실제 제어 전에는 카메라 외부 보정과 축 방향을 점검해야 합니다.
