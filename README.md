**한국어** · [English](README.en.md)　/　[프로젝트 개요](https://github.com/KIM-WAN-TAE/soomac2.0)

# ZEUS · 블록과 공구의 파지 자세 추정

제가 맡은 비전 과제는 서로 다른 물체에 맞춰 그리퍼 기준점을 정하는 일이었습니다. 블록은 윗면의 평면과 장축을, 공구는 양 끝의 폭과 두께 차이를 이용했습니다. 공구 자세 추정은 20회 중 18회 성공했습니다.

<img src="https://raw.githubusercontent.com/KIM-WAN-TAE/soomac2.0/master/docs/portfolio/block-axes.png" width="680" alt="ZEUS · Grasp poses for blocks and tools">

## System architecture

Block and tool detection are separate ROS 2 paths. Their outputs use different representations. Verify frame conventions and topic mappings before connecting a controller.

[![Two grasp frames from RGB-D](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>Mermaid 다이어그램 펼치기</summary>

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
<summary>Mermaid 다이어그램 펼치기</summary>

```mermaid
flowchart TD
A["Convex hull of tool mask"] --> B["Oriented box and major axis"]
B --> C["Sample bands near both ends"]
C --> D["Compare width, thickness and taper"]
D --> E["Choose handle and tip"]
E --> F["Combine direction with depth"]
```

</details>

## 코드에서 확인할 지점

깊이가 비거나 평면을 지지하는 점이 부족하면 자세를 신뢰하기 어렵습니다. 블록 노드의 get_plane_axes에서 최소 점 개수를, 공구 노드의 choose_handle_tip에서 양 끝을 비교하는 기준을 확인할 수 있습니다. 실제 제어 전에는 카메라 외부 보정과 축 방향을 점검해야 합니다.
